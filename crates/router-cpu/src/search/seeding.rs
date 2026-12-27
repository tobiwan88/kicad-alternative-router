use crate::escape;
use crate::search::octile_heuristic;
use crate::types::AStarScratch;
use crate::types::GridPath;
use crate::types::HeapEntry;
use crate::types::RouteTask;
use crate::types::TapPort;
use crate::types::TaskGoal;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::RoutingGrid;
use std::collections::HashSet;

/// Start and goal cells of one A* search.
pub(crate) struct Seeder<'a> {
    pub(crate) board: &'a BoardIR,
    pub(crate) grid: &'a RoutingGrid,
    pub(crate) task: &'a RouteTask,
    pub(crate) ports: &'a [Vec<TapPort>],
    pub(crate) constraints: &'a CompiledConstraints,
    pub(crate) pres_fac: f32,
    pub(crate) force_layer: Option<usize>,
    /// Every access port costs a via, so via-free searches ignore them.
    pub(crate) vias_allowed: bool,
}

impl Seeder<'_> {
    fn is_plane_drop(&self) -> bool {
        matches!(self.task.goal, TaskGoal::PlaneDrop { .. })
    }

    fn cell(&self, p: &TapPort) -> usize {
        self.grid.cell_idx(p.gx, p.gy, p.layer)
    }

    fn is_usable(&self, sc: &AStarScratch, p: &TapPort) -> bool {
        self.force_layer.is_none_or(|fl| p.layer == fl)
            && (p.access.is_none()
                || (self.vias_allowed && !sc.dead_access.contains(&self.cell(p))))
    }

    /// Centre cell of the pad the heuristic aims at.
    pub(crate) fn target(&self) -> (usize, usize) {
        let pad_id = match self.task.goal {
            TaskGoal::Pad(dst) => dst,
            TaskGoal::PlaneDrop { .. } => self.task.src_pad_id,
        };
        let p = &self.board.pads[pad_id];
        self.grid.nm_to_cell_clamped(p.x_nm, p.y_nm)
    }

    pub(crate) fn stamp_port_goals(&self, sc: &mut AStarScratch, ggen: u32) {
        let TaskGoal::Pad(dst) = self.task.goal else {
            return;
        };
        for p in &self.ports[dst] {
            if !self.is_usable(sc, p) {
                continue;
            }
            let idx = self.cell(p);
            sc.goal_stamp[idx] = ggen;
            if p.access.is_some() {
                sc.goal_extra
                    .insert(idx, escape::port_cost(self.grid, p, self.pres_fac));
            }
        }
    }

    /// Adds `price(port, landing cell)` to every access port of either end.
    pub(crate) fn price_ports(
        &self,
        sc: &mut AStarScratch,
        price: impl Fn(&TapPort, usize) -> u32,
    ) {
        let goal_pad = match self.task.goal {
            TaskGoal::Pad(dst) => Some(dst),
            TaskGoal::PlaneDrop { .. } => None,
        };
        for pad_id in std::iter::once(self.task.src_pad_id).chain(goal_pad) {
            for p in self.ports.get(pad_id).into_iter().flatten() {
                let idx = self.cell(p);
                let pen = p.access.as_ref().map_or(0, |_| price(p, idx));
                if pen > 0 {
                    let extra = sc.goal_extra.entry(idx).or_insert(0);
                    *extra = extra.saturating_add(pen);
                }
            }
        }
    }

    /// Connectivity rescue lists tap ports as goal cells too. An access landing
    /// has no copper of its own, so only `stamp_port_goals` may open it.
    fn closed_landings(&self, sc: &AStarScratch, dst: usize) -> HashSet<usize> {
        let mut closed = HashSet::new();
        for pad_id in std::iter::once(dst).chain(sc.steiner_goal_pads.iter().copied()) {
            for p in self.ports.get(pad_id).into_iter().flatten() {
                if p.access.is_some() && (pad_id != dst || !self.is_usable(sc, p)) {
                    closed.insert(self.cell(p));
                }
            }
        }
        closed
    }

    /// `exact` keeps every listed cell: the caller names the endpoint itself.
    pub(crate) fn stamp_steiner_goals(&self, sc: &mut AStarScratch, ggen: u32, exact: bool) {
        let TaskGoal::Pad(dst) = self.task.goal else {
            return;
        };
        let closed = if exact {
            HashSet::new()
        } else {
            self.closed_landings(sc, dst)
        };
        for &idx in &sc.steiner_goals {
            if idx < sc.goal_stamp.len() && !closed.contains(&idx) {
                sc.goal_stamp[idx] = ggen;
            }
        }
    }

    fn push_start(&self, sc: &mut AStarScratch, gen: u32, p: &TapPort, cost: u32) {
        let idx = self.cell(p);
        let g = cost.saturating_add(goal_extra(sc, idx));
        let h = if self.is_plane_drop() {
            0
        } else {
            let (tx, ty) = self.target();
            octile_heuristic(p.gx, p.gy, tx, ty)
        };
        sc.seen_gen[idx] = gen;
        sc.g_score[idx] = g;
        sc.parent[idx] = u32::MAX;
        sc.heap.push(HeapEntry {
            f: g.saturating_add(h),
            g,
            idx,
            dir: 255,
        });
    }

    /// Seeds the source pad's ports. `dgen` marks live copper for plain ports;
    /// access ports were checked exactly and rely on `dead_access` instead.
    pub(crate) fn seed_ports(&self, sc: &mut AStarScratch, gen: u32, dgen: Option<u32>) -> usize {
        let allowed = |p: &TapPort| {
            !self.constraints.active || self.constraints.is_layer_allowed(self.task.net_id, p.layer)
        };
        let starts = &self.ports[self.task.src_pad_id];
        let any_allowed = starts.iter().any(|p| self.is_usable(sc, p) && allowed(p));
        let mut seeded = 0;
        for p in starts {
            if !self.is_usable(sc, p) || (any_allowed && !allowed(p)) {
                continue;
            }
            let idx = self.cell(p);
            if p.access.is_none()
                && dgen.is_some_and(|d| sc.dyn_stamp[idx] == d)
                && !self.is_plane_drop()
                && p.tap_dist_nm > self.grid.pitch_nm
            {
                continue;
            }
            let cost = escape::port_cost(self.grid, p, self.pres_fac);
            if sc.seen_gen[idx] != gen || cost < sc.g_score[idx] {
                self.push_start(sc, gen, p, cost);
                seeded += 1;
            }
        }
        seeded
    }

    /// Seeds free starts on already committed copper. `dgen` is `None` when live
    /// copper does not block; `soft_start` prices live starts instead of skipping.
    pub(crate) fn seed_extra(
        &self,
        sc: &mut AStarScratch,
        gen: u32,
        (dgen, bgen): (Option<u32>, u32),
        soft_start: Option<(u32, u32)>,
        extra: &[TapPort],
    ) -> usize {
        let mut seeded = 0;
        for p in extra {
            if self.force_layer.is_some_and(|fl| p.layer != fl)
                || (self.constraints.active
                    && !self.constraints.is_layer_allowed(self.task.net_id, p.layer))
            {
                continue;
            }
            let idx = self.cell(p);
            if dgen.is_some_and(|d| sc.dyn_stamp[idx] == d)
                || sc.ban_stamp[idx] == bgen
                || sc.seen_gen[idx] == gen
            {
                continue;
            }
            let cost = soft_start.map_or(
                0,
                |(live, pen)| if sc.dyn_stamp[idx] == live { pen } else { 0 },
            );
            self.push_start(sc, gen, p, cost);
            seeded += 1;
        }
        seeded
    }

    /// Direct access into the target plane, if one passes `is_free`.
    pub(crate) fn plane_drop(
        &self,
        sc: &AStarScratch,
        is_free: impl Fn(&TapPort) -> bool,
    ) -> Option<GridPath> {
        escape::plane_drop_path(self.grid, self.task, self.ports, |p| {
            self.is_usable(sc, p) && is_free(p)
        })
    }

    pub(crate) fn splice(&self, path: GridPath) -> GridPath {
        escape::splice_access(path, self.board, self.task, self.ports)
    }
}

/// Cost of the access geometry behind a goal cell; 0 for plain goals.
#[inline]
pub(crate) fn goal_extra(sc: &AStarScratch, idx: usize) -> u32 {
    sc.goal_extra.get(&idx).copied().unwrap_or(0)
}

pub(crate) fn column_is_unoccupied(grid: &RoutingGrid, p: &TapPort) -> bool {
    grid.via_occ_count[grid.col_idx(p.gx, p.gy)] == 0
        && (0..grid.layers).all(|l| grid.occ_count[grid.cell_idx(p.gx, p.gy, l)] == 0)
}

/// The retry loop bans the column of the off-grid via, not of the landing cell.
pub(crate) fn column_is_banned(
    grid: &RoutingGrid,
    sc: &AStarScratch,
    p: &TapPort,
    bgen: u32,
) -> bool {
    let banned_col = |x: usize, y: usize| sc.ban_via_stamp[grid.col_idx(x, y)] == bgen;
    let via_banned = p.access.as_ref().is_some_and(|a| {
        let (x, y) = grid.nm_to_cell_clamped(a.geom.via.x_nm, a.geom.via.y_nm);
        banned_col(x, y)
    });
    via_banned || banned_col(p.gx, p.gy) || sc.ban_stamp[grid.cell_idx(p.gx, p.gy, p.layer)] == bgen
}
