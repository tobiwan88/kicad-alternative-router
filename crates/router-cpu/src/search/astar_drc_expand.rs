use crate::escape::SiteShield;
use crate::post::is_dogbone_ok;
use crate::search::{octile_heuristic, seeding, DIRS_8, TURN_PENALTY};
use crate::types::{AStarScratch, HeapEntry, RouteTask, TaskGoal};
use grid_core::{BoardIR, CompiledConstraints, NetConstraint, PadIR, PreferredDir, RoutingGrid};

/// Stamp generations that mark cells of the running search.
pub(super) struct Gens {
    pub(super) search: u32,
    pub(super) goal: u32,
    pub(super) live: u32,
    pub(super) ban: u32,
}

/// Neighbour expansion of the DRC-aware A*, fixed for one search.
pub(super) struct Expander<'a> {
    pub(super) board: &'a BoardIR,
    pub(super) grid: &'a RoutingGrid,
    pub(super) task: &'a RouteTask,
    pub(super) constraints: &'a CompiledConstraints,
    pub(super) net_c: Option<&'a NetConstraint>,
    pub(super) shield: Option<&'a SiteShield>,
    pub(super) is_plane_drop: bool,
    pub(super) drop_layer: usize,
    pub(super) has_inner_planes: bool,
    pub(super) xtalk_weight: u16,
    pub(super) crosstalk_halo: bool,
    /// Inclusive cell bounds `(x0, y0, x1, y1)`.
    pub(super) window: (i32, i32, i32, i32),
    pub(super) target: (usize, usize),
    pub(super) pad_owner: &'a [u32],
    pub(super) via_owner: &'a [u32],
    pub(super) gens: Gens,
    /// Live copper costs `enter_pen`, `stay_pen` and `via_pen` instead of blocking.
    pub(super) soft: bool,
    pub(super) enter_pen: u32,
    pub(super) stay_pen: u32,
    pub(super) via_pen: u32,
    pub(super) vias_allowed: bool,
    pub(super) via_cost: u32,
    pub(super) plane_layer_mult: u32,
    pub(super) dogbone_penalty: u32,
    pub(super) smd_via_pen: u32,
}

type Cell = (usize, usize, usize);

impl Expander<'_> {
    fn src_pad(&self) -> &PadIR {
        &self.board.pads[self.task.src_pad_id]
    }

    /// Near a pad with no allowed layer of its own, that pad's layers stay open.
    fn in_pad_escape(&self, (gx, gy, l): Cell) -> bool {
        let (xn, yn) = self.grid.cell_to_nm(gx, gy);
        let escape_r_nm = (self.grid.pitch_nm * 2) as f64;
        let net_id = self.task.net_id;
        let check_pad = |p: &PadIR| -> bool {
            let has_allowed = (0..self.board.num_layers()).any(|al| {
                (p.layer_mask & (1u64 << al)) != 0 && self.constraints.is_layer_allowed(net_id, al)
            });
            !has_allowed
                && (p.layer_mask & (1u64 << l)) != 0
                && ((xn - p.x_nm) as f64).hypot((yn - p.y_nm) as f64) <= escape_r_nm
        };
        check_pad(self.src_pad())
            || matches!(self.task.goal, TaskGoal::Pad(dst) if check_pad(&self.board.pads[dst]))
    }

    pub(super) fn via_fits(&self, sc: &AStarScratch, x: usize, y: usize) -> bool {
        let col = self.grid.col_idx(x, y);
        let owner = self.via_owner[col];
        !self.grid.is_via_blocked(x, y)
            && (owner == 0 || owner == self.task.net_id)
            && (self.soft || sc.dyn_via_stamp[col] != self.gens.live)
            && sc.ban_via_stamp[col] != self.gens.ban
    }

    fn cell_blocked(&self, sc: &AStarScratch, (x, y, l): Cell, idx: usize) -> bool {
        let owner = self.pad_owner[idx];
        self.grid.is_blocked(x, y, l)
            || (owner != 0 && owner != self.task.net_id)
            || (!self.soft && sc.dyn_stamp[idx] == self.gens.live)
            || sc.ban_stamp[idx] == self.gens.ban
    }

    /// Pours reach the source pad directly, so a plane drop next to it needs a dogbone.
    fn wants_dogbone(&self) -> bool {
        self.is_plane_drop
            && self.dogbone_penalty > 0
            && !self.src_pad().is_through_hole
            && self.board.outer_pour_covers_pad(self.src_pad())
    }

    fn relax(&self, sc: &mut AStarScratch, cur: &HeapEntry, to: (usize, Cell), g: u32, dir: u8) {
        let (idx, (x, y, _)) = to;
        if sc.seen_gen[idx] == self.gens.search && g >= sc.g_score[idx] {
            return;
        }
        sc.seen_gen[idx] = self.gens.search;
        sc.g_score[idx] = g;
        sc.parent[idx] = cur.idx as u32;
        let h = if self.is_plane_drop {
            0
        } else {
            octile_heuristic(x, y, self.target.0, self.target.1)
        };
        sc.heap.push(HeapEntry {
            f: g.saturating_add(h),
            g,
            idx,
            dir,
        });
    }

    /// Cost of one wire step into cell `idx`; `None` for a reversal.
    fn wire_cost(
        &self,
        sc: &AStarScratch,
        cur: &HeapEntry,
        dir_i: usize,
        (nx, ny, l): Cell,
        idx: usize,
    ) -> Option<u32> {
        let (grid, board, constraints) = (self.grid, self.board, self.constraints);
        let net_id = self.task.net_id;
        let (dx, dy, base_step) = DIRS_8[dir_i];
        let near_src = || {
            let sp = self.src_pad();
            let (nxn, nyn) = grid.cell_to_nm(nx, ny);
            (nxn - sp.x_nm).abs() <= 1_200_000 && (nyn - sp.y_nm).abs() <= 1_200_000
        };
        let p_owner = grid.plane_net[idx];
        let mut step = base_step;
        if p_owner != net_id && !(self.wants_dogbone() && near_src()) {
            step += u32::from(grid.pad_proximity_penalty[idx]);
        }
        if sc.dyn_stamp[idx] == self.gens.live {
            let on_live = sc.dyn_stamp[cur.idx] == self.gens.live;
            step = step.saturating_add(if on_live {
                self.stay_pen
            } else {
                self.enter_pen
            });
        }
        if let Some(shield) = self.shield {
            step = step.saturating_add(shield.wire_cost(grid.col_idx(nx, ny), net_id));
        }
        if cur.dir != 255 {
            let tp = TURN_PENALTY[cur.dir as usize][dir_i];
            if tp == u32::MAX {
                return None;
            }
            step = step.saturating_add(tp);
        }
        let plane_pen_applies =
            (p_owner != 0 && p_owner != net_id && board.layers[l].is_power_plane)
                || (constraints.active
                    && constraints.layer_foreign_mult[l] > 1
                    && constraints.layer_ref_net[l] != Some(net_id));
        if plane_pen_applies {
            let lm = if constraints.active {
                self.plane_layer_mult.max(constraints.layer_foreign_mult[l])
            } else {
                self.plane_layer_mult
            };
            let plane_floor = if self.plane_layer_mult <= 2 { 30 } else { 60 };
            step = step.saturating_add((base_step * lm).max(plane_floor));
        }
        if self.crosstalk_halo && !self.is_plane_drop {
            let along = |horizontal| grid.crosstalk.penalty_at(nx, ny, l, horizontal, net_id);
            let pen = if dx != 0 && dy != 0 {
                along(true).max(along(false))
            } else {
                along(dx != 0)
            };
            step = step.saturating_add(pen);
        }
        if self.has_inner_planes
            && !self.is_plane_drop
            && (l == 0 || l + 1 == grid.layers)
            && !grid.has_solid_ref_plane(nx, ny, l)
        {
            step += if self.xtalk_weight >= 2 { 40 } else { 10 };
        }
        if let Some(nc) = self.net_c {
            if (nc.preferred_layer_mask & (1u64 << l)) == 0 {
                step += nc.non_preferred_penalty;
            }
        }
        if constraints.active {
            match constraints.layer_pref_dir[l] {
                PreferredDir::Horizontal if dy != 0 && dx == 0 => step += 4,
                PreferredDir::Vertical if dx != 0 && dy == 0 => step += 4,
                _ => {}
            }
        }
        Some(step)
    }

    pub(super) fn expand_wires(&self, sc: &mut AStarScratch, cur: &HeapEntry, (x, y, l): Cell) {
        let (wx0, wy0, wx1, wy1) = self.window;
        for (dir_i, &(dx, dy, _)) in DIRS_8.iter().enumerate() {
            let (nx, ny) = (x as i32 + dx, y as i32 + dy);
            if nx < wx0 || nx > wx1 || ny < wy0 || ny > wy1 {
                continue;
            }
            let next = (nx as usize, ny as usize, l);
            let nidx = self.grid.cell_idx(next.0, next.1, l);
            if sc.closed_gen[nidx] == self.gens.search {
                continue;
            }
            if !self.is_plane_drop
                && self.constraints.active
                && !self.constraints.is_layer_allowed(self.task.net_id, l)
                && !self.in_pad_escape(next)
            {
                continue;
            }
            let is_goal = !self.is_plane_drop && sc.goal_stamp[nidx] == self.gens.goal;
            if !is_goal && self.cell_blocked(sc, next, nidx) {
                continue;
            }
            let Some(step) = self.wire_cost(sc, cur, dir_i, next, nidx) else {
                continue;
            };
            let extra = if is_goal {
                seeding::goal_extra(sc, nidx)
            } else {
                0
            };
            let ng = cur.g.saturating_add(step).saturating_add(extra);
            self.relax(sc, cur, (nidx, next), ng, dir_i as u8);
        }
    }

    fn via_step_cost(&self, sc: &AStarScratch, x: usize, y: usize) -> u32 {
        let grid = self.grid;
        let col = grid.col_idx(x, y);
        let (vx, vy) = grid.cell_to_nm(x, y);
        let (src, dia) = (self.task.src_pad_id, self.task.via_dia_nm);
        let dogbone = if self.wants_dogbone() && !is_dogbone_ok(self.board, src, dia, vx, vy) {
            self.dogbone_penalty
        } else {
            0
        };
        let smd_add = match grid.is_smd_via_penalized(x, y) {
            0 => 0,
            1 => self.smd_via_pen / 2,
            _ => self.smd_via_pen,
        };
        let live = if sc.dyn_via_stamp[col] == self.gens.live {
            self.via_pen
        } else {
            0
        };
        let shield = self.shield.map_or(0, |s| s.via_cost(col, self.task.net_id));
        self.via_cost
            .saturating_add(live)
            .saturating_add(shield)
            .saturating_add(dogbone)
            .saturating_add(smd_add)
    }

    pub(super) fn expand_vias(&self, sc: &mut AStarScratch, cur: &HeapEntry, (x, y, l): Cell) {
        if !self.vias_allowed || !self.via_fits(sc, x, y) {
            return;
        }
        let v_step = self.via_step_cost(sc, x, y);
        let net_id = self.task.net_id;
        for nl in (0..self.grid.layers).filter(|&nl| nl != l) {
            let layer_ok = if self.is_plane_drop {
                nl == self.drop_layer
            } else {
                !self.constraints.active || self.constraints.is_layer_allowed(net_id, nl)
            };
            let next = (x, y, nl);
            let nidx = self.grid.cell_idx(x, y, nl);
            if !layer_ok || sc.closed_gen[nidx] == self.gens.search {
                continue;
            }
            let is_goal = if self.is_plane_drop {
                self.grid.plane_net[nidx] == net_id
            } else {
                sc.goal_stamp[nidx] == self.gens.goal
            };
            if !is_goal && self.cell_blocked(sc, next, nidx) {
                continue;
            }
            let extra = if is_goal {
                seeding::goal_extra(sc, nidx)
            } else {
                0
            };
            let ng = cur.g.saturating_add(v_step).saturating_add(extra);
            self.relax(sc, cur, (nidx, next), ng, 255);
        }
    }
}
