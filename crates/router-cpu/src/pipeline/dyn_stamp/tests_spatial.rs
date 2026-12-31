use super::*;
use crate::pipeline::ripup::stamp_blocks;
use crate::types::{AStarScratch, RouteTask, TaskGoal};
use drc_check::DrcEngine;
use grid_core::geom::dist_pt_seg;
use grid_core::{BoardIR, RoutingGrid, SegmentIR, ViaIR};

fn full_scan_reference(
    grid: &RoutingGrid,
    board: &BoardIR,
    drc: &DrcEngine,
    task: &RouteTask,
    window: (usize, usize, usize, usize),
    exact: bool,
    strict: bool,
) -> (Vec<bool>, Vec<bool>) {
    let mut cell_hit = vec![false; grid.total_cells()];
    let mut via_hit = vec![false; grid.width * grid.height];
    for seg in drc.segs.iter().flatten() {
        if seg.net_id == task.net_id || seg.layer_idx >= grid.layers {
            continue;
        }
        let (rw, rv) = seg_clearance_radii(board, task, seg, 0, exact);
        for y in window.1..=window.3 {
            let yn = grid.origin_y_nm + y as i64 * grid.pitch_nm;
            for x in window.0..=window.2 {
                let xn = grid.origin_x_nm + x as i64 * grid.pitch_nm;
                let d = dist_pt_seg(xn, yn, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm);
                if stamp_blocks(d, rw, strict) {
                    cell_hit[grid.cell_idx(x, y, seg.layer_idx)] = true;
                }
                if stamp_blocks(d, rv, strict) {
                    via_hit[grid.col_idx(x, y)] = true;
                }
            }
        }
    }
    for v in drc.vias.iter().flatten() {
        if v.net_id == task.net_id {
            continue;
        }
        let (rw, rv) = via_clearance_radii(board, task, v, 0, exact);
        for y in window.1..=window.3 {
            let yn = grid.origin_y_nm + y as i64 * grid.pitch_nm;
            for x in window.0..=window.2 {
                let xn = grid.origin_x_nm + x as i64 * grid.pitch_nm;
                let d = ((xn - v.x_nm) as f64).hypot((yn - v.y_nm) as f64);
                if stamp_blocks(d, rw, strict) {
                    for l in 0..grid.layers {
                        cell_hit[grid.cell_idx(x, y, l)] = true;
                    }
                }
                if stamp_blocks(d, rv, strict) {
                    via_hit[grid.col_idx(x, y)] = true;
                }
            }
        }
    }
    (cell_hit, via_hit)
}

fn test_board(name: &str, a2_x: i64) -> BoardIR {
    let dsn = format!(
        r#"
        (pcb {name}
          (resolution um 10)
          (structure
            (layer F.Cu (type signal))
            (layer In1.Cu (type power))
            (layer In2.Cu (type power))
            (layer B.Cu (type signal))
            (boundary (path pcb 0 0 0 40000 0 40000 -40000 0 -40000 0 0))
            (rule (width 200) (clearance 150))
          )
          (library
            (image P (pin P1 1 0 0))
            (padstack P1 (shape (circle F.Cu 600)))
            (padstack V1 (shape (circle F.Cu 600)) (shape (circle B.Cu 600)) (hole 500))
          )
          (placement
            (component P (place A1 18000 -20000 front 0))
            (component P (place A2 {a2_x} -20000 front 0))
            (component P (place B1 10000 -10000 front 0))
            (component P (place B2 30000 -30000 front 0))
          )
          (network
            (net SIG_A (pins A1-1 A2-1))
            (net SIG_B (pins B1-1 B2-1))
          )
        )
        "#
    );
    let parsed = dsn_ses_io::parse_dsn(&dsn).expect("valid DSN");
    BoardIR::from_dsn_with_wiring(&parsed, None, None, true)
}

#[test]
fn spatial_dyn_stamp_matches_full_scan_across_rules_and_modes() {
    let mut board = test_board("spatial_4l", 24000);
    board.nets[1].class_id = 1;
    board.rules.class_pair_clearances.insert((0, 1), 3_000_000);
    board.rules.net_hole_clearances.insert(2, 1_800_000);
    let grid = RoutingGrid::build(&board, 500_000);
    let mut drc = DrcEngine::new(&board);
    drc.add_segment(SegmentIR {
        net_id: 2,
        layer_idx: 0,
        width_nm: 200_001,
        ax_nm: 14_000_000,
        ay_nm: 16_000_000,
        bx_nm: 14_000_000,
        by_nm: 24_000_000,
    });
    // Oversized drill (drill > diameter) and large normal via (exercising rv_hole).
    drc.add_via(ViaIR {
        net_id: 2,
        x_nm: 16_000_000,
        y_nm: 20_000_000,
        diameter_nm: 300_001,
        drill_nm: 700_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 3,
    });
    drc.add_via(ViaIR {
        net_id: 2,
        x_nm: 26_000_000,
        y_nm: 20_000_000,
        diameter_nm: 1_000_000,
        drill_nm: 800_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 3,
    });
    // Smaller foreign via where task's larger vr/dr dominate rv_hole.
    drc.add_via(ViaIR {
        net_id: 2,
        x_nm: 21_000_000,
        y_nm: 24_000_000,
        diameter_nm: 400_000,
        drill_nm: 200_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 3,
    });
    let task = RouteTask {
        id: 0,
        net_id: 1,
        class_id: 0,
        width_nm: 200_000,
        via_dia_nm: 600_000,
        via_drill_nm: 500_000,
        via_def_idx: 0,
        src_pad_id: 0,
        goal: TaskGoal::Pad(1),
        est_dist_nm: 6_000_000,
        bbox_nm: (18_000_000, 20_000_000, 24_000_000, 20_000_000),
    };
    let (x0, y0) = grid.nm_to_cell_clamped(17_000_000, 17_000_000);
    let (x1, y1) = grid.nm_to_cell_clamped(25_000_000, 23_000_000);
    let window = (x0, y0, x1, y1);
    for exact in [false, true] {
        for strict in [false, true] {
            let mut sc = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
            sc.exact_stamps = exact;
            sc.strict_boundary = strict;
            stamp_committed_in_window_spatial(&grid, &board, &drc, &task, &mut sc, 0, window);
            let got_cells: Vec<bool> = sc.dyn_stamp.iter().map(|&g| g == sc.dyn_gen).collect();
            let got_vias: Vec<bool> = sc.dyn_via_stamp.iter().map(|&g| g == sc.dyn_gen).collect();
            let (exp_cells, exp_vias) =
                full_scan_reference(&grid, &board, &drc, &task, window, exact, strict);
            assert_eq!(got_cells, exp_cells, "exact={exact} strict={strict}");
            assert_eq!(got_vias, exp_vias, "exact={exact} strict={strict}");
        }
    }

    // Extreme clearance with populated copper and shifted nonzero-origin ROI must saturate cleanly.
    board.rules.min_hole_clearance_nm = i64::MAX / 2;
    board
        .rules
        .class_pair_clearances
        .insert((0, 1), i64::MAX / 2);
    let roi =
        RoutingGrid::build_roi(&board, (10_000_000, 10_000_000), 500_000, 32, 32, 100_000).unwrap();
    let mut drc_ext = DrcEngine::new(&board);
    drc_ext.add_segment(SegmentIR {
        net_id: 2,
        layer_idx: 0,
        width_nm: 200_000,
        ax_nm: 14_000_000,
        ay_nm: 16_000_000,
        bx_nm: 14_000_000,
        by_nm: 24_000_000,
    });
    drc_ext.add_via(ViaIR {
        net_id: 2,
        x_nm: 18_000_000,
        y_nm: 18_000_000,
        diameter_nm: 400_000,
        drill_nm: 200_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 3,
    });
    let roi_win = (0, 0, roi.width - 1, roi.height - 1);
    let mut sc_ext = AStarScratch::new(roi.total_cells(), roi.width * roi.height);
    stamp_committed_in_window_spatial(&roi, &board, &drc_ext, &task, &mut sc_ext, 0, roi_win);
    let got_cells: Vec<bool> = sc_ext
        .dyn_stamp
        .iter()
        .map(|&g| g == sc_ext.dyn_gen)
        .collect();
    let got_vias: Vec<bool> = sc_ext
        .dyn_via_stamp
        .iter()
        .map(|&g| g == sc_ext.dyn_gen)
        .collect();
    let (exp_cells, exp_vias) =
        full_scan_reference(&roi, &board, &drc_ext, &task, roi_win, false, false);
    assert_eq!(got_cells, exp_cells);
    assert_eq!(got_vias, exp_vias);
}

#[test]
fn negative_via_diameter_stays_indexed_across_add_rollback_and_remove() {
    use drc_check::edit::DrcTxn;

    let board = test_board("neg_via_4l", 22000);
    let grid = RoutingGrid::build(&board, 500_000);
    let task = RouteTask {
        id: 0,
        net_id: 1,
        class_id: 0,
        width_nm: 200_000,
        via_dia_nm: 600_000,
        via_drill_nm: 500_000,
        via_def_idx: 0,
        src_pad_id: 0,
        goal: TaskGoal::Pad(1),
        est_dist_nm: 4_000_000,
        bbox_nm: (18_000_000, 20_000_000, 22_000_000, 20_000_000),
    };
    let (x0, y0) = grid.nm_to_cell_clamped(18_000_000, 18_000_000);
    let (x1, y1) = grid.nm_to_cell_clamped(22_000_000, 22_000_000);
    let window = (x0, y0, x1, y1);
    let check_parity = |drc: &DrcEngine, expect_hit: bool, label: &str| {
        let mut sc = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
        sc.exact_stamps = true;
        stamp_committed_in_window_spatial(&grid, &board, drc, &task, &mut sc, 0, window);
        let got_cells: Vec<bool> = sc.dyn_stamp.iter().map(|&g| g == sc.dyn_gen).collect();
        let got_vias: Vec<bool> = sc.dyn_via_stamp.iter().map(|&g| g == sc.dyn_gen).collect();
        let (exp_cells, exp_vias) =
            full_scan_reference(&grid, &board, drc, &task, window, true, false);
        assert_eq!(got_cells, exp_cells, "{label} cells");
        assert_eq!(got_vias, exp_vias, "{label} vias");
        assert_eq!(got_vias.iter().any(|&h| h), expect_hit, "{label} hit");
    };

    let mut drc = DrcEngine::new(&board);
    // Straddles the 2 mm spatial bucket boundary with a negative diameter.
    let vid = drc.add_via(ViaIR {
        net_id: 2,
        x_nm: 19_950_000,
        y_nm: 20_000_000,
        diameter_nm: -400_000,
        drill_nm: 700_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 3,
    });
    check_parity(&drc, true, "after add_via");
    {
        let mut tx = DrcTxn::begin(&mut drc);
        assert!(tx.remove_via(vid));
        check_parity(tx.query(), false, "inside txn after remove_via");
    }
    check_parity(&drc, true, "after rollback restore_via");
    drc.remove_via(vid);
    check_parity(&drc, false, "after remove_via");
}

#[test]
fn spatial_dyn_stamp_includes_type_rules_beyond_base_clearance() {
    let mut board = test_board("type_rules_spatial", 24000);
    board.rules.type_rules.track_to_track_clearance_nm = 2_600_000;
    board.rules.type_rules.via_track_outer_nm = 2_400_000;
    board.rules.type_rules.via_diff_net_hole_to_hole_nm = 2_800_000;
    let grid = RoutingGrid::build(&board, 500_000);
    let mut drc = DrcEngine::new(&board);
    drc.add_segment(SegmentIR {
        net_id: 2,
        layer_idx: 0,
        width_nm: 200_000,
        ax_nm: 15_000_000,
        ay_nm: 18_000_000,
        bx_nm: 15_000_000,
        by_nm: 22_000_000,
    });
    drc.add_via(ViaIR {
        net_id: 2,
        x_nm: 25_000_000,
        y_nm: 20_000_000,
        diameter_nm: 400_000,
        drill_nm: 300_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 3,
    });
    let task = RouteTask {
        id: 0,
        net_id: 1,
        class_id: 0,
        width_nm: 200_000,
        via_dia_nm: 600_000,
        via_drill_nm: 500_000,
        via_def_idx: 0,
        src_pad_id: 0,
        goal: TaskGoal::Pad(1),
        est_dist_nm: 6_000_000,
        bbox_nm: (18_000_000, 20_000_000, 24_000_000, 20_000_000),
    };
    let (x0, y0) = grid.nm_to_cell_clamped(17_000_000, 18_000_000);
    let (x1, y1) = grid.nm_to_cell_clamped(24_000_000, 22_000_000);
    let window = (x0, y0, x1, y1);
    for exact in [false, true] {
        let mut sc = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
        sc.exact_stamps = exact;
        stamp_committed_in_window_spatial(&grid, &board, &drc, &task, &mut sc, 0, window);
        let got_cells: Vec<bool> = sc.dyn_stamp.iter().map(|&g| g == sc.dyn_gen).collect();
        let got_vias: Vec<bool> = sc.dyn_via_stamp.iter().map(|&g| g == sc.dyn_gen).collect();
        let (exp_cells, exp_vias) =
            full_scan_reference(&grid, &board, &drc, &task, window, exact, false);
        assert_eq!(got_cells, exp_cells, "exact={exact} cells");
        assert_eq!(got_vias, exp_vias, "exact={exact} vias");
    }
}
