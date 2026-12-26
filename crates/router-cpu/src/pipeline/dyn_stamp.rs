use crate::types::profile_index;
use crate::types::AStarScratch;
use crate::types::RouteTask;
use crate::types::TaskGoal;
use drc_check::DrcEngine;
use grid_core::geom::dist_pt_seg;
use grid_core::BoardIR;
use grid_core::RoutingGrid;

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
    let hw = task.width_nm / 2;
    let vr = task.via_dia_nm / 2;
    let dr = task.via_drill_nm / 2;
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
                if d <= rw as f64 + 500.0 {
                    match layer {
                        Some(l) => sc.dyn_stamp[grid.cell_idx(x, y, l)] = dgen,
                        None => (0..grid.layers)
                            .for_each(|l| sc.dyn_stamp[grid.cell_idx(x, y, l)] = dgen),
                    }
                }
                if d <= rv as f64 + 500.0 {
                    sc.dyn_via_stamp[grid.col_idx(x, y)] = dgen;
                }
            }
        }
    };
    for seg in drc.segs.iter().flatten() {
        if seg.net_id == task.net_id {
            continue;
        }
        let clr = board.pair_clearance_nm(task.net_id, seg.net_id);
        let rw = (seg.width_nm / 2 + hw + clr - shrink_nm).max(0);
        let rv =
            (seg.width_nm / 2 + vr + clr.max(board.rules.min_hole_clearance_nm) - shrink_nm).max(0);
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
        let clr = board.pair_clearance_nm(task.net_id, v.net_id);
        let rw = (v.diameter_nm / 2 + hw + clr.max(board.rules.min_hole_clearance_nm) - shrink_nm)
            .max(0);
        let rv = ((v.diameter_nm / 2 + vr + clr)
            .max(v.drill_nm / 2 + dr + board.rules.min_hole_to_hole_nm)
            .max(v.drill_nm / 2 + vr + board.rules.min_hole_clearance_nm)
            - shrink_nm)
            .max(0);
        stamp((v.x_nm, v.y_nm, v.x_nm, v.y_nm, None, rw, rv), scratch);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pipeline::ripup::stamp_committed_into_dyn;
    use crate::search::{astar_hard_blocked, HardBlockedOpts};
    use crate::types::TapPort;
    use grid_core::{RoutingGrid, SegmentIR};

    #[test]
    fn roi_stamp_same_path() {
        let dsn = r#"
        (pcb roi_4l
          (resolution um 10)
          (structure
            (layer F.Cu (type signal))
            (layer In1.Cu (type power))
            (layer In2.Cu (type power))
            (layer B.Cu (type signal))
            (boundary (path pcb 0 0 0 80000 0 80000 -60000 0 -60000 0 0))
            (rule (width 200) (clearance 150))
          )
          (library
            (image P (pin P1 1 0 0))
            (padstack P1 (shape (circle F.Cu 600)))
            (padstack V1 (shape (circle F.Cu 500)) (shape (circle B.Cu 500)) (hole 250))
          )
          (placement
            (component P (place A1 10000 -30000 front 0))
            (component P (place A2 70000 -30000 front 0))
            (component P (place G1 10000 -55000 front 0))
            (component P (place G2 70000 -55000 front 0))
          )
          (network
            (net SIG_A (pins A1-1 A2-1))
            (net GND (pins G1-1 G2-1))
          )
        )
        "#;
        let parsed = dsn_ses_io::parse_dsn(dsn).expect("valid DSN");
        let board = BoardIR::from_dsn_with_wiring(&parsed, None, None, true);
        let grid = RoutingGrid::build(&board, 500_000);
        let constraints = grid_core::CompiledConstraints::empty(&board);
        let (src, dst) = (&board.pads[0], &board.pads[1]);
        let (sx, sy, dx, dy) = (src.x_nm, src.y_nm, dst.x_nm, dst.y_nm);
        let mid_x = (sx + dx) / 2;
        let y_out = board.bbox_nm.3 - 1_000_000;
        let mut drc = DrcEngine::new(&board);
        let seg = |ax: i64, ay: i64, bx: i64, by: i64| SegmentIR {
            net_id: 2,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: ax,
            ay_nm: ay,
            bx_nm: bx,
            by_nm: by,
        };
        drc.add_segment(seg(mid_x - 2_000_000, sy, mid_x + 2_000_000, sy));
        drc.add_segment(seg(sx, y_out, dx, y_out));
        let task = RouteTask {
            id: 0,
            net_id: 1,
            class_id: 0,
            width_nm: 200_000,
            via_dia_nm: 600_000,
            via_drill_nm: 300_000,
            via_def_idx: 0,
            src_pad_id: 0,
            goal: TaskGoal::Pad(1),
            est_dist_nm: (dx - sx).abs(),
            bbox_nm: (
                sx.min(dx),
                sy.min(dy) - 1_000_000,
                sx.max(dx),
                sy.max(dy) + 1_000_000,
            ),
        };
        let ports: Vec<Vec<TapPort>> = (0..2)
            .map(|pid| {
                let (gx, gy) = grid.nm_to_cell_clamped(board.pads[pid].x_nm, board.pads[pid].y_nm);
                vec![TapPort::plain(gx, gy, 0, 0)]
            })
            .collect();
        let run = |roi: bool| {
            let mut sc = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
            if roi {
                stamp_committed_into_dyn_roi(&grid, &board, &drc, &task, &mut sc, 0, 0, &[]);
            } else {
                stamp_committed_into_dyn(&grid, &board, &drc, &task, &mut sc, 0);
            }
            let (dgen, bgen) = (sc.dyn_gen, sc.next_ban_gen());
            let (ox, oy) = grid.nm_to_cell_clamped(mid_x, y_out);
            let stamped_outside = sc.dyn_stamp[grid.cell_idx(ox, oy, 0)] == dgen;
            let path = astar_hard_blocked(
                &board,
                &grid,
                &task,
                &ports,
                &mut sc,
                &constraints,
                dgen,
                bgen,
                120,
                4,
                slack_for(&task, 0),
                0,
                None,
                750,
                None,
                HardBlockedOpts {
                    enable_crosstalk_halo: false,
                    extra_starts: &[],
                    remaining_vias: None,
                },
            );
            (path, stamped_outside)
        };
        let (full, full_out) = run(false);
        let (roi_path, roi_out) = run(true);
        assert!(full.is_some(), "full stamping must route");
        assert_eq!(roi_path, full, "ROI stamp yields identical A* path");
        assert!(full_out, "outside copper stamped by full stamping");
        assert!(!roi_out, "outside copper skipped by ROI stamping");
    }
}
