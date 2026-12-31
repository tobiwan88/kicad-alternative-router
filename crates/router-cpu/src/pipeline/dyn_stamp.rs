use super::ripup::stamp_blocks;
use crate::types::{profile_index, AStarScratch, RouteTask, TaskGoal};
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
    let is_inner = seg.layer_idx > 0 && seg.layer_idx + 1 < board.num_layers();
    let clr_seg = board.seg_seg_clearance_nm(task.net_id, seg.net_id);
    let clr_via = board.seg_via_clearance_nm(seg.net_id, task.net_id);
    let rw = seg_hw
        .saturating_add(hw)
        .saturating_add(clr_seg)
        .saturating_sub(shrink_nm)
        .max(0);
    if !exact {
        let leaf = if is_inner {
            board.rules.type_rules.via_track_inner_nm
        } else {
            board.rules.type_rules.via_track_outer_nm
        };
        let hole = board.rules.min_hole_clearance_nm.max(leaf);
        let rv = seg_hw
            .saturating_add(vr)
            .saturating_add(clr_via.max(hole))
            .saturating_sub(shrink_nm)
            .max(0);
        return (rw, rv);
    }
    let hclr = board.seg_via_hole_clearance_nm(seg.net_id, task.net_id, is_inner);
    let rv_hole = if dr > 0 {
        seg_hw.saturating_add(dr).saturating_add(hclr)
    } else {
        0
    };
    let rv = seg_hw
        .saturating_add(vr)
        .saturating_add(clr_via)
        .max(rv_hole)
        .saturating_sub(shrink_nm)
        .max(0);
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
    let clr_sw = board.seg_via_clearance_nm(task.net_id, v.net_id);
    let clr_vv = board.via_via_clearance_nm(task.net_id, v.net_id);
    let h2h_diff = board.via_via_hole_to_hole_nm(false);
    let tr = &board.rules.type_rules;
    let n_layers = board.num_layers();
    let lo = v.top_layer.min(v.bottom_layer);
    let hi = v.top_layer.max(v.bottom_layer);
    let has_inner = n_layers > 2 && lo <= hi && lo < n_layers - 1 && hi > 0;
    if !exact {
        let leaf_sw = tr
            .via_track_outer_nm
            .max(if has_inner { tr.via_track_inner_nm } else { 0 });
        let hole = board.rules.min_hole_clearance_nm.max(leaf_sw);
        let leaf_vv = tr
            .via_via_outer_nm
            .max(if has_inner { tr.via_via_inner_nm } else { 0 });
        let hole_vv = board.rules.min_hole_clearance_nm.max(leaf_vv);
        let rw = o_vr
            .saturating_add(hw)
            .saturating_add(clr_sw.max(hole))
            .saturating_sub(shrink_nm)
            .max(0);
        let rv = o_vr
            .saturating_add(vr)
            .saturating_add(clr_vv)
            .max(o_dr.saturating_add(dr).saturating_add(h2h_diff))
            .max(o_dr.saturating_add(vr).saturating_add(hole_vv))
            .saturating_sub(shrink_nm)
            .max(0);
        return (rw, rv);
    }
    let hclr_sw = board
        .seg_via_hole_clearance_nm(task.net_id, v.net_id, false)
        .max(if has_inner {
            board.seg_via_hole_clearance_nm(task.net_id, v.net_id, true)
        } else {
            0
        });
    let hclr_vv = board.via_via_hole_clearance_nm(task.net_id, v.net_id, has_inner);
    let rw_hole = if o_dr > 0 {
        hw.saturating_add(o_dr).saturating_add(hclr_sw)
    } else {
        0
    };
    let rw = hw
        .saturating_add(o_vr)
        .saturating_add(clr_sw)
        .max(rw_hole)
        .saturating_sub(shrink_nm)
        .max(0);
    let rv_h2h = if dr > 0 && o_dr > 0 {
        dr.saturating_add(o_dr).saturating_add(h2h_diff)
    } else {
        0
    };
    let rv_hole = grid_core::via_pair_hole_reach_nm(vr, dr, o_vr, o_dr, hclr_vv);
    let rv = vr
        .saturating_add(o_vr)
        .saturating_add(clr_vv)
        .max(rv_h2h)
        .max(rv_hole)
        .saturating_sub(shrink_nm)
        .max(0);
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
    [
        grid.profile_wire_halo_stamps.get(pi),
        grid.profile_via_halo_stamps.get(pi),
    ]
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

fn worth_spatial(qbox: (i64, i64, i64, i64), board_bbox: (i64, i64, i64, i64)) -> bool {
    let bw = board_bbox.2.saturating_sub(board_bbox.0);
    let bh = board_bbox.3.saturating_sub(board_bbox.1);
    if bw <= 0 || bh <= 0 {
        return false;
    }
    let qw = qbox
        .2
        .min(board_bbox.2)
        .saturating_sub(qbox.0.max(board_bbox.0))
        .max(0);
    let qh = qbox
        .3
        .min(board_bbox.3)
        .saturating_sub(qbox.1.max(board_bbox.1))
        .max(0);
    (qw as i128).saturating_mul(qh as i128).saturating_mul(2)
        < (bw as i128).saturating_mul(bh as i128)
}

struct StampCtx<'a> {
    grid: &'a RoutingGrid,
    board: &'a BoardIR,
    task: &'a RouteTask,
    shrink_nm: i64,
    window: (usize, usize, usize, usize),
    dgen: u32,
}

fn stamp_seg(sctx: &StampCtx<'_>, scratch: &mut AStarScratch, seg: &SegmentIR) {
    let (grid, board, task, window, dgen) =
        (sctx.grid, sctx.board, sctx.task, sctx.window, sctx.dgen);
    let (rw, rv) = seg_clearance_radii(board, task, seg, sctx.shrink_nm, scratch.exact_stamps);
    let r_max = rw.max(rv);
    let (Some((gx0, gx1)), Some((gy0, gy1))) = (
        grid.span_x(
            seg.ax_nm.min(seg.bx_nm).saturating_sub(r_max),
            seg.ax_nm.max(seg.bx_nm).saturating_add(r_max),
        ),
        grid.span_y(
            seg.ay_nm.min(seg.by_nm).saturating_sub(r_max),
            seg.ay_nm.max(seg.by_nm).saturating_add(r_max),
        ),
    ) else {
        return;
    };
    let (ix0, iy0, ix1, iy1) = (
        gx0.max(window.0),
        gy0.max(window.1),
        gx1.min(window.2),
        gy1.min(window.3),
    );
    if ix0 > ix1 || iy0 > iy1 {
        return;
    }
    for y in iy0..=iy1 {
        let yn = grid.origin_y_nm.saturating_add(y as i64 * grid.pitch_nm);
        for x in ix0..=ix1 {
            let xn = grid.origin_x_nm.saturating_add(x as i64 * grid.pitch_nm);
            let d = dist_pt_seg(xn, yn, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm);
            if stamp_blocks(d, rw, scratch.strict_boundary) {
                scratch.dyn_stamp[grid.cell_idx(x, y, seg.layer_idx)] = dgen;
            }
            if stamp_blocks(d, rv, scratch.strict_boundary) {
                scratch.dyn_via_stamp[grid.col_idx(x, y)] = dgen;
            }
        }
    }
}

fn stamp_via(sctx: &StampCtx<'_>, scratch: &mut AStarScratch, v: &ViaIR) {
    let (grid, board, task, window, dgen) =
        (sctx.grid, sctx.board, sctx.task, sctx.window, sctx.dgen);
    let (rw, rv) = via_clearance_radii(board, task, v, sctx.shrink_nm, scratch.exact_stamps);
    let r_max = rw.max(rv);
    let (Some((gx0, gx1)), Some((gy0, gy1))) = (
        grid.span_x(v.x_nm.saturating_sub(r_max), v.x_nm.saturating_add(r_max)),
        grid.span_y(v.y_nm.saturating_sub(r_max), v.y_nm.saturating_add(r_max)),
    ) else {
        return;
    };
    let (ix0, iy0, ix1, iy1) = (
        gx0.max(window.0),
        gy0.max(window.1),
        gx1.min(window.2),
        gy1.min(window.3),
    );
    if ix0 > ix1 || iy0 > iy1 {
        return;
    }
    for y in iy0..=iy1 {
        let yn = grid.origin_y_nm.saturating_add(y as i64 * grid.pitch_nm);
        for x in ix0..=ix1 {
            let xn = grid.origin_x_nm.saturating_add(x as i64 * grid.pitch_nm);
            let d = ((xn - v.x_nm) as f64).hypot((yn - v.y_nm) as f64);
            if stamp_blocks(d, rw, scratch.strict_boundary) {
                for l in 0..grid.layers {
                    scratch.dyn_stamp[grid.cell_idx(x, y, l)] = dgen;
                }
            }
            if stamp_blocks(d, rv, scratch.strict_boundary) {
                scratch.dyn_via_stamp[grid.col_idx(x, y)] = dgen;
            }
        }
    }
}

pub(crate) fn stamp_committed_in_window(
    grid: &RoutingGrid,
    board: &BoardIR,
    drc: &DrcEngine,
    task: &RouteTask,
    scratch: &mut AStarScratch,
    shrink_nm: i64,
    window: (usize, usize, usize, usize),
) {
    let dgen = scratch.next_dyn_gen();
    let sctx = StampCtx {
        grid,
        board,
        task,
        shrink_nm,
        window,
        dgen,
    };
    stamp_window_inner(&sctx, drc, scratch, false);
}

#[cfg(test)]
pub(super) fn stamp_committed_in_window_spatial(
    grid: &RoutingGrid,
    board: &BoardIR,
    drc: &DrcEngine,
    task: &RouteTask,
    scratch: &mut AStarScratch,
    shrink_nm: i64,
    window: (usize, usize, usize, usize),
) {
    let dgen = scratch.next_dyn_gen();
    let sctx = StampCtx {
        grid,
        board,
        task,
        shrink_nm,
        window,
        dgen,
    };
    stamp_window_inner(&sctx, drc, scratch, true);
}

fn stamp_window_inner(
    sctx: &StampCtx<'_>,
    drc: &DrcEngine,
    scratch: &mut AStarScratch,
    force_spatial: bool,
) {
    let (grid, board, task, shrink_nm) = (sctx.grid, sctx.board, sctx.task, sctx.shrink_nm);
    let (wx0, wy0, wx1, wy1) = sctx.window;
    if grid.width == 0 || grid.height == 0 || grid.layers == 0 || wx0 > wx1 || wy0 > wy1 {
        return;
    }
    let rx0 = grid
        .origin_x_nm
        .saturating_add((wx0 as i64).saturating_mul(grid.pitch_nm));
    let ry0 = grid
        .origin_y_nm
        .saturating_add((wy0 as i64).saturating_mul(grid.pitch_nm));
    let rx1 = grid
        .origin_x_nm
        .saturating_add((wx1 as i64).saturating_mul(grid.pitch_nm));
    let ry1 = grid
        .origin_y_nm
        .saturating_add((wy1 as i64).saturating_mul(grid.pitch_nm));
    let base_clr = drc.max_clearance_nm();
    let neg_shrink = 0i64.saturating_sub(shrink_nm);
    let task_r = (task.width_nm / 2)
        .max(task.via_dia_nm / 2)
        .max(task.via_drill_nm / 2)
        .max(0);
    let seg_pad = task_r
        .saturating_add(base_clr)
        .saturating_add(neg_shrink)
        .saturating_add(grid.pitch_nm)
        .saturating_add(1_000);
    let seg_qbox = (
        rx0.saturating_sub(seg_pad),
        ry0.saturating_sub(seg_pad),
        rx1.saturating_add(seg_pad),
        ry1.saturating_add(seg_pad),
    );
    let via_extra = task_r
        .max(drc.max_via_drill_r_nm())
        .saturating_add(drc.max_via_drill_excess_nm());
    let via_pad = task_r
        .saturating_add(via_extra)
        .saturating_add(base_clr)
        .saturating_add(neg_shrink)
        .saturating_add(grid.pitch_nm)
        .saturating_add(1_000);
    let via_qbox = (
        rx0.saturating_sub(via_pad),
        ry0.saturating_sub(via_pad),
        rx1.saturating_add(via_pad),
        ry1.saturating_add(via_pad),
    );
    let mut ids = Vec::new();
    if force_spatial || worth_spatial(seg_qbox, board.bbox_nm) {
        for l in 0..grid.layers {
            drc.query_segs_in_bbox(l, seg_qbox, &mut ids);
            for &sid in &ids {
                let Some(seg) = drc.segs.get(sid as usize).and_then(Option::as_ref) else {
                    continue;
                };
                if seg.layer_idx == l && seg.net_id != task.net_id {
                    stamp_seg(sctx, scratch, seg);
                }
            }
        }
    } else {
        for seg in drc.segs.iter().flatten() {
            if seg.net_id != task.net_id && seg.layer_idx < grid.layers {
                stamp_seg(sctx, scratch, seg);
            }
        }
    }
    if force_spatial || worth_spatial(via_qbox, board.bbox_nm) {
        drc.query_vias_in_bbox(via_qbox, &mut ids);
        for &vid in &ids {
            let Some(v) = drc.vias.get(vid as usize).and_then(Option::as_ref) else {
                continue;
            };
            if v.net_id != task.net_id {
                stamp_via(sctx, scratch, v);
            }
        }
    } else {
        for v in drc.vias.iter().flatten() {
            if v.net_id != task.net_id {
                stamp_via(sctx, scratch, v);
            }
        }
    }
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
    let window = roi_window(grid, task, round, extra_cells);
    stamp_committed_in_window(grid, board, drc, task, scratch, shrink_nm, window);
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_spatial;
