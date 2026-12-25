type RoutedGeometry = (Vec<SegmentIR>, Vec<ViaIR>, crate::types::GridPath);

use crate::geometry::path_to_geometry;
use crate::geometry::path_to_geometry_ex;
use crate::search::astar_hard_blocked;
use crate::search::astar_pathfinder;
use crate::search::committed_pad_exit_stems;
use crate::search::intra_path_bad_via;
use crate::search::pad_exit_stem_is_legal;
use crate::search::remaining_via_budget;
use crate::search::via_budget_excess_idx;
use crate::search::HardBlockedOpts;
use crate::types::AStarScratch;
use crate::types::RouteTask;
use crate::types::TapPort;
use crate::types::TaskGoal;
use drc_check::DrcEngine;
use grid_core::geom::dist_pt_seg;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::RoutingGrid;
use grid_core::SegmentIR;
use grid_core::ViaIR;

pub(crate) fn stamp_committed_into_dyn(
    grid: &RoutingGrid,
    board: &BoardIR,
    drc: &DrcEngine,
    task: &RouteTask,
    scratch: &mut AStarScratch,
    shrink_nm: i64,
) {
    let dgen = scratch.next_dyn_gen();
    let hw = task.width_nm / 2;
    let vr = task.via_dia_nm / 2;
    let dr = task.via_drill_nm / 2;
    let pitch = grid.pitch_nm;
    let w = grid.width;
    let h = grid.height;

    for seg in drc.segs.iter().flatten() {
        if seg.net_id == task.net_id {
            continue;
        }
        let clr = board.pair_clearance_nm(task.net_id, seg.net_id);
        let r_wire = (seg.width_nm / 2 + hw + clr - shrink_nm).max(0);
        let r_via =
            (seg.width_nm / 2 + vr + clr.max(board.rules.min_hole_clearance_nm) - shrink_nm).max(0);
        let r_max = r_wire.max(r_via);
        let gx0 = (((seg.ax_nm.min(seg.bx_nm) - r_max - grid.origin_x_nm) / pitch).max(0)) as usize;
        let gy0 = (((seg.ay_nm.min(seg.by_nm) - r_max - grid.origin_y_nm) / pitch).max(0)) as usize;
        let gx1 = (((seg.ax_nm.max(seg.bx_nm) + r_max - grid.origin_x_nm) / pitch + 1)
            .min(w as i64 - 1)) as usize;
        let gy1 = (((seg.ay_nm.max(seg.by_nm) + r_max - grid.origin_y_nm) / pitch + 1)
            .min(h as i64 - 1)) as usize;
        if gx0 > gx1 || gy0 > gy1 {
            continue;
        }
        let rw_f = r_wire as f64 + 500.0;
        let rv_f = r_via as f64 + 500.0;
        for y in gy0..=gy1 {
            let yn = grid.origin_y_nm + y as i64 * pitch;
            for x in gx0..=gx1 {
                let xn = grid.origin_x_nm + x as i64 * pitch;
                let d = dist_pt_seg(xn, yn, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm);
                if d <= rw_f {
                    scratch.dyn_stamp[grid.cell_idx(x, y, seg.layer_idx)] = dgen;
                }
                if d <= rv_f {
                    scratch.dyn_via_stamp[grid.col_idx(x, y)] = dgen;
                }
            }
        }
    }

    for v in drc.vias.iter().flatten() {
        if v.net_id == task.net_id {
            continue;
        }
        let clr = board.pair_clearance_nm(task.net_id, v.net_id);
        let r_wire = (v.diameter_nm / 2 + hw + clr.max(board.rules.min_hole_clearance_nm)
            - shrink_nm)
            .max(0);
        let r_via = ((v.diameter_nm / 2 + vr + clr)
            .max(v.drill_nm / 2 + dr + board.rules.min_hole_to_hole_nm)
            .max(v.drill_nm / 2 + vr + board.rules.min_hole_clearance_nm)
            - shrink_nm)
            .max(0);
        let r_max = r_wire.max(r_via);
        let gx0 = (((v.x_nm - r_max - grid.origin_x_nm) / pitch).max(0)) as usize;
        let gy0 = (((v.y_nm - r_max - grid.origin_y_nm) / pitch).max(0)) as usize;
        let gx1 = (((v.x_nm + r_max - grid.origin_x_nm) / pitch + 1).min(w as i64 - 1)) as usize;
        let gy1 = (((v.y_nm + r_max - grid.origin_y_nm) / pitch + 1).min(h as i64 - 1)) as usize;
        if gx0 > gx1 || gy0 > gy1 {
            continue;
        }
        let rw_f = r_wire as f64 + 500.0;
        let rv_f = r_via as f64 + 500.0;
        for y in gy0..=gy1 {
            let yn = grid.origin_y_nm + y as i64 * pitch;
            for x in gx0..=gx1 {
                let xn = grid.origin_x_nm + x as i64 * pitch;
                let d = ((xn - v.x_nm) as f64).hypot((yn - v.y_nm) as f64);
                if d <= rw_f {
                    for l in 0..grid.layers {
                        scratch.dyn_stamp[grid.cell_idx(x, y, l)] = dgen;
                    }
                }
                if d <= rv_f {
                    scratch.dyn_via_stamp[grid.col_idx(x, y)] = dgen;
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn route_task_drc_clean(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    task: &RouteTask,
    tap_ports: &[Vec<TapPort>],
    scratch: &mut AStarScratch,
    constraints: &CompiledConstraints,
    via_cost: u32,
    plane_layer_mult: u32,
    round: usize,
    dogbone_penalty: u32,
    force_layer: Option<usize>,
    smd_via_pen: u32,
    fast_mode: bool,
    enable_crosstalk_halo: bool,
) -> Option<RoutedGeometry> {
    let stems = committed_pad_exit_stems(board, grid, drc, task.src_pad_id, task.net_id);
    let rem = remaining_via_budget(drc, constraints, task.net_id);
    route_task_drc_clean_seeded(
        board,
        grid,
        drc,
        task,
        tap_ports,
        scratch,
        constraints,
        via_cost,
        plane_layer_mult,
        round,
        dogbone_penalty,
        force_layer,
        smd_via_pen,
        fast_mode,
        &stems,
        rem,
        enable_crosstalk_halo,
    )
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn route_task_drc_clean_seeded(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    task: &RouteTask,
    tap_ports: &[Vec<TapPort>],
    scratch: &mut AStarScratch,
    constraints: &CompiledConstraints,
    via_cost: u32,
    plane_layer_mult: u32,
    round: usize,
    dogbone_penalty: u32,
    force_layer: Option<usize>,
    smd_via_pen: u32,
    fast_mode: bool,
    extra_starts: &[TapPort],
    remaining_vias: Option<usize>,
    enable_crosstalk_halo: bool,
) -> Option<RoutedGeometry> {
    let bgen = scratch.next_ban_gen();
    let dgen = scratch.dyn_gen;
    let slack = if matches!(task.goal, TaskGoal::PlaneDrop { .. }) {
        if round < 3 {
            3_500_000
        } else {
            8_000_000
        }
    } else if round < 2 {
        5_000_000
    } else if round < 5 {
        14_000_000
    } else {
        i64::MAX / 4
    };
    let tries = if fast_mode || round < 2 { 4 } else { 8 };

    for _attempt in 0..tries {
        let gpath = astar_hard_blocked(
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
            slack,
            dogbone_penalty,
            force_layer,
            smd_via_pen,
            if fast_mode { Some(220_000) } else { None },
            HardBlockedOpts {
                enable_crosstalk_halo,
                extra_starts,
                remaining_vias,
            },
        )?;
        if let Some((mut segs, vias)) = path_to_geometry_ex(
            board,
            grid,
            task,
            &gpath,
            tap_ports,
            Some(&*drc),
            &scratch.steiner_goal_pads,
            &scratch.steiner_goals,
        ) {
            if !extra_starts.is_empty()
                && segs
                    .first()
                    .is_some_and(|s| pad_exit_stem_is_legal(board, grid, drc, task.src_pad_id, s))
            {
                segs.remove(0);
            }
            let mut bad_seg_idx = None;
            let mut bad_via_idx = None;
            for (i, s) in segs.iter().enumerate() {
                if !drc.is_segment_legal(s, None) {
                    bad_seg_idx = Some(i);
                    break;
                }
            }
            if bad_seg_idx.is_none() {
                for (i, v) in vias.iter().enumerate() {
                    if !drc.is_via_legal(v, None) {
                        bad_via_idx = Some(i);
                        break;
                    }
                }
            }
            if bad_via_idx.is_none() {
                bad_via_idx = via_budget_excess_idx(drc, &vias, remaining_vias);
            }
            if bad_via_idx.is_none() {
                bad_via_idx = intra_path_bad_via(&vias, board.rules.min_hole_to_hole_nm);
            }
            if bad_seg_idx.is_none() && bad_via_idx.is_none() {
                return Some((segs, vias, gpath));
            }
            if let Some(vi) = bad_via_idx {
                let v = &vias[vi];
                let (cx, cy) = grid.nm_to_cell_clamped(v.x_nm, v.y_nm);
                scratch.ban_via_stamp[grid.col_idx(cx, cy)] = bgen;
            } else if let Some(si) = bad_seg_idx {
                let s = &segs[si];
                let mx = (s.ax_nm + s.bx_nm) / 2;
                let my = (s.ay_nm + s.by_nm) / 2;
                let (cx, cy) = grid.nm_to_cell_clamped(mx, my);
                let idx = grid.cell_idx(cx, cy, s.layer_idx);
                if scratch.ban_stamp[idx] == bgen {
                    let (ax, ay) = grid.nm_to_cell_clamped(s.ax_nm, s.ay_nm);
                    let (bx, by) = grid.nm_to_cell_clamped(s.bx_nm, s.by_nm);
                    scratch.ban_stamp[grid.cell_idx(ax, ay, s.layer_idx)] = bgen;
                    scratch.ban_stamp[grid.cell_idx(bx, by, s.layer_idx)] = bgen;
                } else {
                    scratch.ban_stamp[idx] = bgen;
                }
            }
        } else {
            return None;
        }
    }
    None
}

#[derive(Debug, Clone)]
pub(crate) enum BlockerProbe {
    Blockers(Vec<usize>),
    StaticBlocked,
    Capped,
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn find_blocking_tasks(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    task: &RouteTask,
    tap_ports: &[Vec<TapPort>],
    scratch: &mut AStarScratch,
    constraints: &CompiledConstraints,
    seg_to_task: &[usize],
    via_owners: &[Vec<usize>],
    via_cost: u32,
    plane_layer_mult: u32,
    bbox_slack_nm: i64,
    dogbone_penalty: u32,
    smd_via_pen: u32,
    enable_crosstalk_halo: bool,
) -> BlockerProbe {
    let Some(gpath) = astar_pathfinder(
        board,
        grid,
        task,
        tap_ports,
        scratch,
        constraints,
        0.0,
        via_cost,
        plane_layer_mult,
        bbox_slack_nm,
        dogbone_penalty,
        smd_via_pen,
        enable_crosstalk_halo,
    ) else {
        return BlockerProbe::Capped;
    };
    let Some((segs, vias)) = path_to_geometry(board, grid, task, &gpath, tap_ports, Some(&*drc))
    else {
        return BlockerProbe::Capped;
    };
    let mut blockers: Vec<usize> = Vec::new();
    let push_owner = |tid: usize, blockers: &mut Vec<usize>| {
        if tid != usize::MAX && !blockers.contains(&tid) && blockers.len() < 12 {
            blockers.push(tid);
        }
    };
    for s in &segs {
        for (bs, bv, _kind) in drc.find_all_segment_conflicts(s, None) {
            match (bs, bv) {
                (None, None) => return BlockerProbe::StaticBlocked,
                (Some(sid), _) => {
                    if sid < drc.fixed_seg_count {
                        return BlockerProbe::StaticBlocked;
                    }
                    match seg_to_task.get(sid) {
                        Some(&tid) if tid != usize::MAX => push_owner(tid, &mut blockers),
                        _ => return BlockerProbe::StaticBlocked,
                    }
                }
                (None, Some(vid)) => {
                    if vid < drc.fixed_via_count {
                        return BlockerProbe::StaticBlocked;
                    }
                    match via_owners.get(vid) {
                        Some(owners) if !owners.is_empty() => {
                            for &tid in owners {
                                push_owner(tid, &mut blockers);
                            }
                        }
                        _ => return BlockerProbe::StaticBlocked,
                    }
                }
            }
        }
    }
    for v in &vias {
        for (bs, bv, _kind) in drc.find_all_via_conflicts(v, None) {
            match (bs, bv) {
                (None, None) => return BlockerProbe::StaticBlocked,
                (Some(sid), _) => {
                    if sid < drc.fixed_seg_count {
                        return BlockerProbe::StaticBlocked;
                    }
                    match seg_to_task.get(sid) {
                        Some(&tid) if tid != usize::MAX => push_owner(tid, &mut blockers),
                        _ => return BlockerProbe::StaticBlocked,
                    }
                }
                (None, Some(vid)) => {
                    if vid < drc.fixed_via_count {
                        return BlockerProbe::StaticBlocked;
                    }
                    match via_owners.get(vid) {
                        Some(owners) if !owners.is_empty() => {
                            for &tid in owners {
                                push_owner(tid, &mut blockers);
                            }
                        }
                        _ => return BlockerProbe::StaticBlocked,
                    }
                }
            }
        }
    }
    BlockerProbe::Blockers(blockers)
}

pub(crate) fn stamp_xtalk(
    g: &mut RoutingGrid,
    b: &BoardIR,
    c: &CompiledConstraints,
    on: bool,
    segs: &[SegmentIR],
    add: bool,
) {
    if on {
        super::halos::stamp_segs_crosstalk(g, b, c, segs, add);
    }
}

pub(crate) fn stamp_xtalk_ids(
    g: &mut RoutingGrid,
    b: &BoardIR,
    c: &CompiledConstraints,
    on: bool,
    drc: &DrcEngine,
    ids: &[usize],
    add: bool,
) {
    if on {
        super::halos::stamp_drc_segs_crosstalk(g, b, c, drc, ids, add);
    }
}
