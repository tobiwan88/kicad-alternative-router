use super::ripup::stamp_blocks;
use crate::types::profile_index;
use crate::types::AStarScratch;
use crate::types::RouteTask;
use crate::types::TaskGoal;
use drc_check::DrcEngine;
use grid_core::geom::dist_pt_seg;
use grid_core::{BoardIR, RoutingGrid, SegmentIR, ViaIR};

pub(crate) fn seg_clearance_radii(
    board: &BoardIR,
    task: &RouteTask,
    seg: &SegmentIR,
    shrink_nm: i64,
    exact: bool,
) -> (i64, i64) {
    let hw = task.width_nm / 2;
    let vr = task.via_dia_nm / 2;
    let dr = task.via_drill_nm / 2;
    let seg_hw = seg.width_nm / 2;
    let clr = board.pair_clearance_nm(task.net_id, seg.net_id);
    let rw = (seg_hw + hw + clr - shrink_nm).max(0);
    if !exact {
        return (
            rw,
            (seg_hw + vr + clr.max(board.rules.min_hole_clearance_nm) - shrink_nm).max(0),
        );
    }
    let hclr = board
        .hole_clearance_for_net(task.net_id)
        .max(board.hole_clearance_for_net(seg.net_id));
    let rv_hole = if dr > 0 { seg_hw + dr + hclr } else { 0 };
    let rv = ((seg_hw + vr + clr).max(rv_hole) - shrink_nm).max(0);
    (rw, rv)
}

pub(crate) fn via_clearance_radii(
    board: &BoardIR,
    task: &RouteTask,
    v: &ViaIR,
    shrink_nm: i64,
    exact: bool,
) -> (i64, i64) {
    let hw = task.width_nm / 2;
    let vr = task.via_dia_nm / 2;
    let dr = task.via_drill_nm / 2;
    let o_vr = v.diameter_nm / 2;
    let o_dr = v.drill_nm / 2;
    let clr = board.pair_clearance_nm(task.net_id, v.net_id);
    if !exact {
        let hole = board.rules.min_hole_clearance_nm;
        let rw = (o_vr + hw + clr.max(hole) - shrink_nm).max(0);
        let rv = ((o_vr + vr + clr)
            .max(o_dr + dr + board.rules.min_hole_to_hole_nm)
            .max(o_dr + vr + hole)
            - shrink_nm)
            .max(0);
        return (rw, rv);
    }
    let hclr = board
        .hole_clearance_for_net(task.net_id)
        .max(board.hole_clearance_for_net(v.net_id));
    let rw_hole = if o_dr > 0 { hw + o_dr + hclr } else { 0 };
    let rw = ((hw + o_vr + clr).max(rw_hole) - shrink_nm).max(0);
    let rv_h2h = if dr > 0 && o_dr > 0 {
        dr + o_dr + board.rules.min_hole_to_hole_nm
    } else {
        0
    };
    let rv_hole = dr.max(o_dr) + vr.max(o_vr) + hclr;
    let rv = ((vr + o_vr + clr).max(rv_h2h).max(rv_hole) - shrink_nm).max(0);
    (rw, rv)
}

/// Same slack schedule as `ripup::route_task_drc_clean_seeded`.
pub(crate) fn slack_for(task: &RouteTask, round: usize) -> i64 {
    match (matches!(task.goal, TaskGoal::PlaneDrop { .. }), round) {
        (true, 0..=2) => 3_500_000,
        (true, _) => 8_000_000,
        (false, 0..=1) => 5_000_000,
        (false, 2..=4) => 14_000_000,
        (false, _) => i64::MAX / 4,
    }
}

fn halo_pad_cells(grid: &RoutingGrid, task: &RouteTask) -> usize {
    let pi = profile_index(grid, task.net_id);
    let stamps = [
        grid.profile_wire_halo_stamps.get(pi),
        grid.profile_via_halo_stamps.get(pi),
    ];
    stamps
        .into_iter()
        .flatten()
        .flatten()
        .map(|&(dx, dy)| dx.unsigned_abs().max(dy.unsigned_abs()) as usize)
        .max()
        .unwrap_or(0)
}

/// Inclusive A* window: task bbox + slack, unioned with `extra_cells`, halo-padded.
pub(crate) fn roi_window(
    grid: &RoutingGrid,
    task: &RouteTask,
    round: usize,
    extra_cells: &[usize],
) -> (usize, usize, usize, usize) {
    let slack = slack_for(task, round);
    let lo = |v: i64, o: i64| (((v.saturating_sub(slack) - o) / grid.pitch_nm).max(0)) as usize;
    let hi = |v: i64, lim: i64, o: i64| {
        (((v.saturating_add(slack) - o) / grid.pitch_nm + 1).min(lim)) as usize
    };
    let mut gx0 = lo(task.bbox_nm.0, grid.origin_x_nm);
    let mut gy0 = lo(task.bbox_nm.1, grid.origin_y_nm);
    let mut gx1 = hi(task.bbox_nm.2, grid.width as i64 - 1, grid.origin_x_nm);
    let mut gy1 = hi(task.bbox_nm.3, grid.height as i64 - 1, grid.origin_y_nm);
    let plane = (grid.width * grid.height).max(1);
    for &idx in extra_cells {
        let x = (idx % plane) % grid.width.max(1);
        let y = (idx % plane) / grid.width.max(1);
        gx0 = gx0.min(x);
        gy0 = gy0.min(y);
        gx1 = gx1.max(x);
        gy1 = gy1.max(y);
    }
    let pad = halo_pad_cells(grid, task);
    (
        gx0.saturating_sub(pad),
        gy0.saturating_sub(pad),
        gx1.saturating_add(pad).min(grid.width.saturating_sub(1)),
        gy1.saturating_add(pad).min(grid.height.saturating_sub(1)),
    )
}

/// `stamp_committed_into_dyn` clipped to (and skipping copper outside) the A* window.
#[allow(clippy::too_many_arguments)]
pub(crate) fn stamp_committed_into_dyn_roi(
    grid: &RoutingGrid,
    board: &BoardIR,
    drc: &DrcEngine,
    task: &RouteTask,
    scratch: &mut AStarScratch,
    shrink_nm: i64,
    round: usize,
    extra_cells: &[usize],
) {
    let dgen = scratch.next_dyn_gen();
    let (wx0, wy0, wx1, wy1) = roi_window(grid, task, round, extra_cells);
    let stamp = |(ax, ay, bx, by, layer, rw, rv): (i64, i64, i64, i64, Option<usize>, i64, i64),
                 sc: &mut AStarScratch| {
        let r_max = rw.max(rv);
        let gx0 = (((ax.min(bx) - r_max - grid.origin_x_nm) / grid.pitch_nm).max(0)) as usize;
        let gy0 = (((ay.min(by) - r_max - grid.origin_y_nm) / grid.pitch_nm).max(0)) as usize;
        let gx1 = (((ax.max(bx) + r_max - grid.origin_x_nm) / grid.pitch_nm + 1)
            .min(grid.width as i64 - 1)) as usize;
        let gy1 = (((ay.max(by) + r_max - grid.origin_y_nm) / grid.pitch_nm + 1)
            .min(grid.height as i64 - 1)) as usize;
        let (ix0, iy0, ix1, iy1) = (gx0.max(wx0), gy0.max(wy0), gx1.min(wx1), gy1.min(wy1));
        if ix0 > ix1 || iy0 > iy1 {
            return;
        }
        for y in iy0..=iy1 {
            let yn = grid.origin_y_nm + y as i64 * grid.pitch_nm;
            for x in ix0..=ix1 {
                let xn = grid.origin_x_nm + x as i64 * grid.pitch_nm;
                let d = dist_pt_seg(xn, yn, ax, ay, bx, by);
                if stamp_blocks(d, rw, sc.strict_boundary) {
                    match layer {
                        Some(l) => sc.dyn_stamp[grid.cell_idx(x, y, l)] = dgen,
                        None => (0..grid.layers)
                            .for_each(|l| sc.dyn_stamp[grid.cell_idx(x, y, l)] = dgen),
                    }
                }
                if stamp_blocks(d, rv, sc.strict_boundary) {
                    sc.dyn_via_stamp[grid.col_idx(x, y)] = dgen;
                }
            }
        }
    };
    for seg in drc.segs.iter().flatten() {
        if seg.net_id == task.net_id {
            continue;
        }
        let (rw, rv) = seg_clearance_radii(board, task, seg, shrink_nm, scratch.exact_stamps);
        stamp(
            (
                seg.ax_nm,
                seg.ay_nm,
                seg.bx_nm,
                seg.by_nm,
                Some(seg.layer_idx),
                rw,
                rv,
            ),
            scratch,
        );
    }
    for v in drc.vias.iter().flatten() {
        if v.net_id == task.net_id {
            continue;
        }
        let (rw, rv) = via_clearance_radii(board, task, v, shrink_nm, scratch.exact_stamps);
        stamp((v.x_nm, v.y_nm, v.x_nm, v.y_nm, None, rw, rv), scratch);
    }
}

#[cfg(test)]
mod tests;
