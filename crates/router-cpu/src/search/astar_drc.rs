use crate::post::is_dogbone_ok;
use crate::search::seeding::{self, Seeder};
use crate::search::{net_crosstalk_weight, octile_heuristic, reconstruct_path};
use crate::search::{DIRS_8, TURN_PENALTY};
use crate::types::{AStarScratch, HeapEntry, RouteTask, TapPort, TaskGoal};
use grid_core::{BoardIR, CompiledConstraints, PadIR, PreferredDir, RoutingGrid};
use std::collections::HashSet;

pub(crate) struct HardBlockedOpts<'a> {
    pub(crate) enable_crosstalk_halo: bool,
    pub(crate) extra_starts: &'a [TapPort],
    pub(crate) remaining_vias: Option<usize>,
}

/// Treatment of cells stamped with the live-copper generation `dgen`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum DynMode {
    #[default]
    Hard,
    Soft {
        wire: u32,
        via: u32,
    },
}

struct SearchMode<'a> {
    seed_tap_ports: bool,
    dyn_mode: DynMode,
    /// Landing cells of access ports whose geometry hits removable copper.
    occupied: Option<&'a HashSet<usize>>,
}

macro_rules! blocked_wrapper {
    ($name:ident, $mode:expr $(, $extra:ident: $ty:ty)*) => {
        #[allow(clippy::too_many_arguments)]
        pub(crate) fn $name(
            board: &BoardIR,
            grid: &RoutingGrid,
            task: &RouteTask,
            tap_ports: &[Vec<TapPort>],
            scratch: &mut AStarScratch,
            constraints: &CompiledConstraints,
            dgen: u32,
            bgen: u32,
            via_cost: u32,
            plane_layer_mult: u32,
            bbox_slack_nm: i64,
            dogbone_penalty: u32,
            force_layer: Option<usize>,
            smd_via_pen: u32,
            max_expand_override: Option<usize>,
            opts: HardBlockedOpts<'_>,
            $($extra: $ty,)*
        ) -> Option<Vec<(usize, usize, usize)>> {
            astar_hard_blocked_inner(
                board,
                grid,
                task,
                tap_ports,
                scratch,
                constraints,
                dgen,
                bgen,
                via_cost,
                plane_layer_mult,
                bbox_slack_nm,
                dogbone_penalty,
                force_layer,
                smd_via_pen,
                max_expand_override,
                opts,
                $mode,
            )
        }
    };
}
const fn hard(seed_tap_ports: bool) -> SearchMode<'static> {
    SearchMode {
        seed_tap_ports,
        dyn_mode: DynMode::Hard,
        occupied: None,
    }
}
blocked_wrapper!(astar_hard_blocked, hard(true));
blocked_wrapper!(astar_hard_blocked_exact, hard(false));
blocked_wrapper!(
    astar_soft_blocked,
    SearchMode { seed_tap_ports: true, dyn_mode, occupied: Some(occupied) },
    dyn_mode: DynMode,
    occupied: &HashSet<usize>
);

#[allow(clippy::too_many_arguments)]
fn astar_hard_blocked_inner(
    board: &BoardIR,
    grid: &RoutingGrid,
    task: &RouteTask,
    tap_ports: &[Vec<TapPort>],
    scratch: &mut AStarScratch,
    constraints: &CompiledConstraints,
    dgen: u32,
    bgen: u32,
    via_cost: u32,
    plane_layer_mult: u32,
    bbox_slack_nm: i64,
    dogbone_penalty: u32,
    force_layer: Option<usize>,
    smd_via_pen: u32,
    max_expand_override: Option<usize>,
    opts: HardBlockedOpts<'_>,
    mode: SearchMode<'_>,
) -> Option<Vec<(usize, usize, usize)>> {
    let (seed_tap_ports, occupied) = (mode.seed_tap_ports, mode.occupied);
    let (soft, wire_pen, via_pen) = match mode.dyn_mode {
        DynMode::Hard => (false, 0, 0),
        DynMode::Soft { wire, via } => (true, wire, via),
    };
    scratch.goal_extra.clear();
    let extra_starts = opts.extra_starts;
    let remaining_vias = opts.remaining_vias;
    let starts = &tap_ports[task.src_pad_id];
    if extra_starts.is_empty() && (!seed_tap_ports || starts.is_empty()) {
        return None;
    }

    let ggen = scratch.next_goal_gen();
    let is_plane_drop = matches!(task.goal, TaskGoal::PlaneDrop { .. });
    let drop_layer = match task.goal {
        TaskGoal::PlaneDrop { layer_idx } => layer_idx,
        _ => usize::MAX,
    };
    let has_inner_planes =
        grid.layers >= 4 && board.dominant_inner_plane_net.iter().any(|o| o.is_some());
    let xtalk_weight = net_crosstalk_weight(board, task, constraints);
    let net_c = if constraints.active {
        constraints.for_net(task.net_id)
    } else {
        None
    };
    let max_vias_zero = net_c.and_then(|nc| nc.max_vias) == Some(0);
    let vias_allowed = force_layer.is_none() && !max_vias_zero && remaining_vias != Some(0);
    let seeder = Seeder {
        board,
        grid,
        task,
        ports: tap_ports,
        constraints,
        pres_fac: 0.0,
        force_layer,
        vias_allowed,
    };
    if seed_tap_ports {
        if matches!(task.goal, TaskGoal::Pad(dst) if tap_ports[dst].is_empty()) {
            return None;
        }
        let free = |p: &TapPort| {
            !seeding::column_is_banned(grid, scratch, p, bgen)
                && occupied.is_none_or(|o| !o.contains(&grid.cell_idx(p.gx, p.gy, p.layer)))
        };
        if let Some(path) = seeder.plane_drop(scratch, free) {
            return Some(seeder.splice(path));
        }
        seeder.stamp_port_goals(scratch, ggen);
        if let Some(cells) = occupied {
            seeder.price_occupied(scratch, cells, via_pen);
        }
    }
    seeder.stamp_steiner_goals(scratch, ggen, !seed_tap_ports);
    let (target_x, target_y) = seeder.target();
    let finish = |path| {
        if seed_tap_ports {
            seeder.splice(path)
        } else {
            path
        }
    };

    let gx0 = (((task.bbox_nm.0.saturating_sub(bbox_slack_nm) - grid.origin_x_nm) / grid.pitch_nm)
        .max(0)) as usize;
    let gy0 = (((task.bbox_nm.1.saturating_sub(bbox_slack_nm) - grid.origin_y_nm) / grid.pitch_nm)
        .max(0)) as usize;
    let gx1 = (((task.bbox_nm.2.saturating_add(bbox_slack_nm) - grid.origin_x_nm) / grid.pitch_nm
        + 1)
    .min(grid.width as i64 - 1)) as usize;
    let gy1 = (((task.bbox_nm.3.saturating_add(bbox_slack_nm) - grid.origin_y_nm) / grid.pitch_nm
        + 1)
    .min(grid.height as i64 - 1)) as usize;

    let gen = scratch.next_gen();
    let pi = grid.net_to_profile[(task.net_id as usize - 1).min(grid.net_to_profile.len() - 1)];
    let pad_owner = &grid.profile_pad_owner[pi];
    let via_owner = &grid.profile_via_owner[pi];

    let eff_via_cost = net_c
        .map(|nc| {
            nc.via_cost_override
                .unwrap_or_else(|| via_cost.saturating_mul(nc.via_cost_mult))
        })
        .unwrap_or(via_cost);
    let src_pad_ref = &board.pads[task.src_pad_id];
    let dst_pad_opt = match task.goal {
        TaskGoal::Pad(pid) => Some(&board.pads[pid]),
        TaskGoal::PlaneDrop { .. } => None,
    };
    let escape_r_nm = (grid.pitch_nm * 2) as f64;
    let in_pad_escape = |gx: usize, gy: usize, l: usize| -> bool {
        let (xn, yn) = grid.cell_to_nm(gx, gy);
        let check_pad = |p: &PadIR| -> bool {
            let has_allowed = (0..board.num_layers()).any(|al| {
                (p.layer_mask & (1u64 << al)) != 0 && constraints.is_layer_allowed(task.net_id, al)
            });
            !has_allowed
                && (p.layer_mask & (1u64 << l)) != 0
                && ((xn - p.x_nm) as f64).hypot((yn - p.y_nm) as f64) <= escape_r_nm
        };
        check_pad(src_pad_ref) || dst_pad_opt.is_some_and(check_pad)
    };
    let mut seeded = 0;
    let seed_block = (!soft).then_some(dgen);
    if seed_tap_ports {
        seeded += seeder.seed_ports(scratch, gen, seed_block);
    }
    seeded += seeder.seed_extra(scratch, gen, (seed_block, bgen), extra_starts);
    if seeded == 0 {
        return None;
    }

    let w = grid.width;
    let h_grid = grid.height;
    let plane_sz = w * h_grid;
    let mut expanded = 0usize;
    let roi_cells = (gx1 - gx0 + 1) * (gy1 - gy0 + 1) * grid.layers;
    let (pad_cap, plane_cap) = if board.pads.len() >= 1_800 {
        (220_000, 60_000)
    } else if board.pads.len() >= 1_000 {
        (300_000, 80_000)
    } else {
        (420_000, 120_000)
    };
    let computed_max_expand = if is_plane_drop {
        (roi_cells / 2).clamp(30_000, plane_cap)
    } else {
        (roi_cells * 2).clamp(180_000, pad_cap)
    };
    let max_expand =
        max_expand_override.map_or(computed_max_expand, |cap| cap.min(computed_max_expand));

    while let Some(cur) = scratch.heap.pop() {
        if scratch.closed_gen[cur.idx] == gen {
            continue;
        }
        scratch.closed_gen[cur.idx] = gen;
        expanded += 1;
        if expanded > max_expand {
            return None;
        }

        let l = cur.idx / plane_sz;
        let rem = cur.idx % plane_sz;
        let y = rem / w;
        let x = rem % w;
        let col = y * w + x;

        if is_plane_drop {
            if l == drop_layer
                && grid.plane_net[cur.idx] == task.net_id
                && !grid.is_via_blocked(x, y)
                && (via_owner[col] == 0 || via_owner[col] == task.net_id)
                && (soft || scratch.dyn_via_stamp[col] != dgen)
                && scratch.ban_via_stamp[col] != bgen
            {
                return Some(finish(reconstruct_path(
                    cur.idx,
                    w,
                    h_grid,
                    &scratch.parent,
                )));
            }
        } else if scratch.goal_stamp[cur.idx] == ggen {
            return Some(finish(reconstruct_path(
                cur.idx,
                w,
                h_grid,
                &scratch.parent,
            )));
        }

        for (dir_i, &(dx, dy, base_step)) in DIRS_8.iter().enumerate() {
            let nx = x as i32 + dx;
            let ny = y as i32 + dy;
            if nx < gx0 as i32 || nx > gx1 as i32 || ny < gy0 as i32 || ny > gy1 as i32 {
                continue;
            }
            let (nxu, nyu) = (nx as usize, ny as usize);
            let nidx = grid.cell_idx(nxu, nyu, l);
            if scratch.closed_gen[nidx] == gen {
                continue;
            }
            let is_goal = !is_plane_drop && scratch.goal_stamp[nidx] == ggen;
            if !is_plane_drop
                && constraints.active
                && !constraints.is_layer_allowed(task.net_id, l)
                && !in_pad_escape(nxu, nyu, l)
            {
                continue;
            }
            let po = pad_owner[nidx];
            let on_live = scratch.dyn_stamp[nidx] == dgen;
            if !is_goal
                && (grid.is_blocked(nxu, nyu, l)
                    || (po != 0 && po != task.net_id)
                    || (on_live && !soft)
                    || scratch.ban_stamp[nidx] == bgen)
            {
                continue;
            }
            let skip_own_prox = is_plane_drop
                && dogbone_penalty > 0
                && !board.pads[task.src_pad_id].is_through_hole
                && board.outer_pour_covers_pad(&board.pads[task.src_pad_id])
                && {
                    let sp = &board.pads[task.src_pad_id];
                    let (nxn, nyn) = grid.cell_to_nm(nxu, nyu);
                    (nxn - sp.x_nm).abs() <= 1_200_000 && (nyn - sp.y_nm).abs() <= 1_200_000
                };
            let mut step = base_step
                + if skip_own_prox || grid.plane_net[nidx] == task.net_id {
                    0
                } else {
                    grid.pad_proximity_penalty[nidx] as u32
                };
            if on_live {
                step = step.saturating_add(wire_pen);
            }
            if cur.dir != 255 {
                let tp = TURN_PENALTY[cur.dir as usize][dir_i];
                if tp == u32::MAX {
                    continue;
                }
                step = step.saturating_add(tp);
            }
            let p_owner = grid.plane_net[nidx];
            let plane_pen_applies =
                (p_owner != 0 && p_owner != task.net_id && board.layers[l].is_power_plane)
                    || (constraints.active
                        && constraints.layer_foreign_mult[l] > 1
                        && constraints.layer_ref_net[l] != Some(task.net_id));
            if plane_pen_applies {
                let lm = if constraints.active {
                    plane_layer_mult.max(constraints.layer_foreign_mult[l])
                } else {
                    plane_layer_mult
                };
                let plane_floor = if plane_layer_mult <= 2 { 30 } else { 60 };
                step = step.saturating_add((base_step * lm).max(plane_floor));
            }
            if opts.enable_crosstalk_halo && !is_plane_drop {
                let pen = if dx != 0 && dy != 0 {
                    grid.crosstalk
                        .penalty_at(nxu, nyu, l, true, task.net_id)
                        .max(grid.crosstalk.penalty_at(nxu, nyu, l, false, task.net_id))
                } else {
                    grid.crosstalk.penalty_at(nxu, nyu, l, dx != 0, task.net_id)
                };
                step = step.saturating_add(pen);
            }
            if has_inner_planes
                && !is_plane_drop
                && (l == 0 || l + 1 == grid.layers)
                && !grid.has_solid_ref_plane(nxu, nyu, l)
            {
                step += if xtalk_weight >= 2 { 40 } else { 10 };
            }
            if let Some(nc) = net_c {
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
            let extra = if is_goal {
                seeding::goal_extra(scratch, nidx)
            } else {
                0
            };
            let ng = cur.g.saturating_add(step).saturating_add(extra);
            if scratch.seen_gen[nidx] != gen || ng < scratch.g_score[nidx] {
                scratch.seen_gen[nidx] = gen;
                scratch.g_score[nidx] = ng;
                scratch.parent[nidx] = cur.idx as u32;
                let h = if is_plane_drop {
                    0
                } else {
                    octile_heuristic(nxu, nyu, target_x, target_y)
                };
                scratch.heap.push(HeapEntry {
                    f: ng.saturating_add(h),
                    g: ng,
                    idx: nidx,
                    dir: dir_i as u8,
                });
            }
        }

        if vias_allowed
            && !grid.is_via_blocked(x, y)
            && (via_owner[col] == 0 || via_owner[col] == task.net_id)
            && (soft || scratch.dyn_via_stamp[col] != dgen)
            && scratch.ban_via_stamp[col] != bgen
        {
            let (vx, vy) = grid.cell_to_nm(x, y);
            let soft_db_pen = if is_plane_drop
                && dogbone_penalty > 0
                && !board.pads[task.src_pad_id].is_through_hole
                && board.outer_pour_covers_pad(&board.pads[task.src_pad_id])
                && !is_dogbone_ok(board, task.src_pad_id, task.via_dia_nm, vx, vy)
            {
                dogbone_penalty
            } else {
                0
            };
            let smd_p = grid.is_smd_via_penalized(x, y);
            let smd_add = if smd_p >= 2 {
                smd_via_pen
            } else if smd_p == 1 {
                smd_via_pen / 2
            } else {
                0
            };
            let on_live = scratch.dyn_via_stamp[col] == dgen;
            let v_step = eff_via_cost
                .saturating_add(if on_live { via_pen } else { 0 })
                .saturating_add(soft_db_pen)
                .saturating_add(smd_add);
            for nl in 0..grid.layers {
                if nl == l {
                    continue;
                }
                if is_plane_drop && nl != drop_layer {
                    continue;
                }
                if !is_plane_drop
                    && constraints.active
                    && !constraints.is_layer_allowed(task.net_id, nl)
                {
                    continue;
                }
                let nidx = grid.cell_idx(x, y, nl);
                if scratch.closed_gen[nidx] == gen {
                    continue;
                }
                let is_plane_goal =
                    is_plane_drop && nl == drop_layer && grid.plane_net[nidx] == task.net_id;
                let is_goal = (!is_plane_drop && scratch.goal_stamp[nidx] == ggen) || is_plane_goal;
                let po = pad_owner[nidx];
                if !is_goal
                    && (grid.is_blocked(x, y, nl)
                        || (po != 0 && po != task.net_id)
                        || (!soft && scratch.dyn_stamp[nidx] == dgen)
                        || scratch.ban_stamp[nidx] == bgen)
                {
                    continue;
                }
                let extra = if is_goal {
                    seeding::goal_extra(scratch, nidx)
                } else {
                    0
                };
                let ng = cur.g.saturating_add(v_step).saturating_add(extra);
                if scratch.seen_gen[nidx] != gen || ng < scratch.g_score[nidx] {
                    scratch.seen_gen[nidx] = gen;
                    scratch.g_score[nidx] = ng;
                    scratch.parent[nidx] = cur.idx as u32;
                    let h = if is_plane_drop {
                        0
                    } else {
                        octile_heuristic(x, y, target_x, target_y)
                    };
                    scratch.heap.push(HeapEntry {
                        f: ng.saturating_add(h),
                        g: ng,
                        idx: nidx,
                        dir: 255,
                    });
                }
            }
        }
    }
    None
}
