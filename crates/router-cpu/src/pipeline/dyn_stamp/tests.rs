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
    let run = |roi: bool, strict: bool| {
        let mut sc = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
        sc.strict_boundary = strict;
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
    for strict in [false, true] {
        let (full, full_out) = run(false, strict);
        let (roi_path, roi_out) = run(true, strict);
        assert!(full.is_some(), "full stamping must route");
        assert_eq!(roi_path, full, "ROI stamp yields identical A* path");
        assert!(full_out, "outside copper stamped by full stamping");
        assert!(!roi_out, "outside copper skipped by ROI stamping");
    }
}

fn clearance_fixture() -> (BoardIR, RoutingGrid, RouteTask, SegmentIR, ViaIR) {
    let dsn = r#"
        (pcb p0_clr
          (resolution um 10)
          (structure
            (layer F.Cu (type signal))
            (layer B.Cu (type signal))
            (boundary (path pcb 0 0 0 100000 0 100000 -100000 0 -100000 0 0))
            (rule (width 120) (clearance 100))
          )
          (library
            (image P (pin P1 1 0 0))
            (padstack P1 (shape (circle F.Cu 400)))
            (padstack V1 (shape (circle F.Cu 450)) (shape (circle B.Cu 450)) (hole 150))
          )
          (placement
            (component P (place A1 10000 -50000 front 0))
            (component P (place A2 90000 -50000 front 0))
          )
          (network
            (net SIG_A (pins A1-1 A2-1))
            (net SIG_B (pins))
          )
        )
        "#;
    let parsed = dsn_ses_io::parse_dsn(dsn).expect("valid DSN");
    let mut board = BoardIR::from_dsn_with_wiring(&parsed, None, None, true);
    board.rules.min_clearance_nm = 100_000;
    board.rules.min_hole_clearance_nm = 200_000;
    board.rules.min_hole_to_hole_nm = 200_000;
    let grid = RoutingGrid::build(&board, 100_000);
    let task = RouteTask {
        id: 0,
        net_id: 1,
        class_id: 0,
        width_nm: 120_000,
        via_dia_nm: 450_000,
        via_drill_nm: 150_000,
        via_def_idx: 0,
        src_pad_id: 0,
        goal: TaskGoal::Pad(1),
        est_dist_nm: 8_000_000,
        bbox_nm: (0, 0, 10_000_000, 10_000_000),
    };
    let fseg = SegmentIR {
        net_id: 2,
        layer_idx: 0,
        width_nm: 120_000,
        ax_nm: 5_000_000,
        ay_nm: 5_000_000,
        bx_nm: 5_000_000,
        by_nm: 5_500_000,
    };
    let fvia = ViaIR {
        net_id: 2,
        x_nm: 5_000_000,
        y_nm: 5_000_000,
        diameter_nm: 450_000,
        drill_nm: 150_000,
        top_layer: 0,
        bottom_layer: 1,
        via_def_idx: 0,
    };
    (board, grid, task, fseg, fvia)
}

#[test]
fn full_and_roi_agree_at_clearance_boundaries() {
    let (board, grid, task, mut seg, mut via) = clearance_fixture();
    let (x, y) = grid.nm_to_cell_clamped(seg.ax_nm, seg.ay_nm);
    let mut sc = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    sc.exact_stamps = true;
    for (obstacle_via, probe_via, radius) in [
        (false, false, 220_000),
        (false, true, 385_000),
        (true, false, 385_000),
        (true, true, 550_000),
    ] {
        for delta in [-1, 0, 1, 500, 501] {
            let mut drc = DrcEngine::new(&board);
            let obstacle_x = grid.cell_to_nm(x, y).0 + radius + delta;
            if obstacle_via {
                via.x_nm = obstacle_x;
                drc.add_via(via.clone());
            } else {
                seg.ax_nm = obstacle_x;
                seg.bx_nm = obstacle_x;
                drc.add_segment(seg.clone());
            }
            for strict in [false, true] {
                sc.strict_boundary = strict;
                let blocked = |sc: &AStarScratch| {
                    if probe_via {
                        sc.dyn_via_stamp[grid.col_idx(x, y)] == sc.dyn_gen
                    } else {
                        sc.dyn_stamp[grid.cell_idx(x, y, 0)] == sc.dyn_gen
                    }
                };
                stamp_committed_into_dyn(&grid, &board, &drc, &task, &mut sc, 0);
                assert_eq!(blocked(&sc), if strict { delta < 0 } else { delta <= 500 });
                stamp_committed_into_dyn_roi(&grid, &board, &drc, &task, &mut sc, 0, 0, &[]);
                assert_eq!(blocked(&sc), if strict { delta < 0 } else { delta <= 500 });
            }
        }
    }
}

#[test]
fn clearance_radii_match_drc_without_hole_copper_bloat() {
    let (board, grid, task, fseg, fvia) = clearance_fixture();
    assert_eq!(
        seg_clearance_radii(&board, &task, &fseg, 0, true),
        (220_000, 385_000)
    );
    assert_eq!(
        via_clearance_radii(&board, &task, &fvia, 0, true),
        (385_000, 550_000)
    );

    let mut asym_task = task.clone();
    asym_task.via_dia_nm = 600_000;
    asym_task.via_drill_nm = 500_000;
    let small_fvia = ViaIR {
        diameter_nm: 400_000,
        drill_nm: 150_000,
        ..fvia.clone()
    };
    // Matches `drc-check` `find_via_conflict` (`via_pair_hole_reach_nm` = `max(dr+o_vr, o_dr+vr) + hclr`).
    assert_eq!(
        via_clearance_radii(&board, &asym_task, &small_fvia, 0, true),
        (360_000, 650_000)
    );

    let mut drc = DrcEngine::new(&board);
    drc.add_via(fvia.clone());
    let probe_seg = SegmentIR {
        net_id: 1,
        ax_nm: 5_400_000,
        bx_nm: 5_400_000,
        by_nm: 5_000_000,
        ..fseg
    };
    assert!(drc.is_segment_legal(&probe_seg, None));
    let mut sc = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    let (gx, gy) = grid.nm_to_cell_clamped(5_400_000, 5_000_000);
    assert_eq!(grid.cell_to_nm(gx, gy), (5_400_000, 5_000_000));
    for exact in [false, true] {
        sc.exact_stamps = exact;
        stamp_committed_into_dyn(&grid, &board, &drc, &task, &mut sc, 0);
        assert_eq!(sc.dyn_stamp[grid.cell_idx(gx, gy, 0)] == sc.dyn_gen, !exact);
        stamp_committed_into_dyn_roi(&grid, &board, &drc, &task, &mut sc, 0, 0, &[]);
        assert_eq!(sc.dyn_stamp[grid.cell_idx(gx, gy, 0)] == sc.dyn_gen, !exact);
    }
    let legal_via = ViaIR {
        net_id: 1,
        x_nm: 5_650_000,
        diameter_nm: 600_000,
        drill_nm: 500_000,
        ..fvia
    };
    let mut asym_drc = DrcEngine::new(&board);
    asym_drc.add_via(small_fvia);
    assert!(asym_drc.is_via_legal(&legal_via, None));
    let illegal_via = ViaIR {
        x_nm: 5_600_000,
        ..legal_via
    };
    assert!(!asym_drc.is_via_legal(&illegal_via, None));
}
