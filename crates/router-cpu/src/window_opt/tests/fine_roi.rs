use super::*;

fn fine_smd_pad(id: usize, net_id: u32, x_nm: i64, y_nm: i64) -> PadIR {
    PadIR {
        id,
        reference: format!("U{id}"),
        pad_num: "1".to_string(),
        net_id,
        x_nm,
        y_nm,
        layer_mask: 0b01,
        shape: PadShape::Circle,
        hx_nm: 120_000,
        hy_nm: 120_000,
        corner_r_nm: 0,
        angle_deg: 0.0,
        is_through_hole: false,
        is_npth: false,
        drill_nm: 0,
        bound_r_nm: 120_000,
        local_clearance_nm: 0,
    }
}

#[test]
fn build_roi_culls_out_of_bounds_objects_without_underflow_and_solves_subgrid_gap() {
    let mut board = make_board(false);
    board.rules.min_track_width_nm = 100_000;
    board.rules.default_track_width_nm = 100_000;
    board.rules.min_clearance_nm = 100_000;
    board.netclasses[0].width_nm = 100_000;
    board.netclasses[0].clearance_nm = 100_000;
    board.nets.truncate(2);
    board.nets[0].width_nm = 100_000;
    board.nets[0].clearance_nm = 100_000;
    board.nets[1].width_nm = 100_000;
    board.nets[1].clearance_nm = 100_000;
    board.pads.clear();

    // Open Net 1 at x = 5.6..8.4 mm so its 3.5 mm ROI starts at x = 2.0 mm, y = 1.6 mm.
    board.pads.push(fine_smd_pad(0, 1, 5_600_000, 5_100_000));
    board.pads.push(fine_smd_pad(1, 1, 8_400_000, 5_100_000));
    board.nets[0].pad_ids = vec![0, 1];

    // Single-pad foreign Net 2 + keepout strictly to the top-left of the cropped ROI (x < 2.0 mm, y < 1.6 mm).
    board.pads.push(pad(2, 2, 500_000, 1_200_000));
    board.nets[1].pad_ids = vec![2];
    board.keepouts.push(grid_core::KeepoutIR {
        layer_mask: 0b11,
        polygon_nm: vec![
            (200_000, 200_000),
            (600_000, 200_000),
            (600_000, 600_000),
            (200_000, 600_000),
        ],
        holes_nm: vec![],
        circle: None,
        bbox_nm: (200_000, 200_000, 600_000, 600_000),
        clearance_nm: 100_000,
        block_tracks: true,
        block_vias: true,
        is_board_cutout: false,
    });

    // F.Cu keepout walls seal y <= 4.930 mm and y >= 5.270 mm across x = 6.6..7.4 mm:
    // with 100 um clearance + 50 um half-width (= 150 um), both 200 um coarse lines
    // (5.000 mm -> 70 um gap, 5.200 mm -> 70 um gap) are blocked, while the 100 um
    // fine sub-grid line at 5.100 mm has 170 um clearance on both sides.
    board.keepouts.push(grid_core::KeepoutIR {
        layer_mask: 0b01,
        polygon_nm: vec![
            (6_600_000, 0),
            (7_400_000, 0),
            (7_400_000, 4_930_000),
            (6_600_000, 4_930_000),
        ],
        holes_nm: vec![],
        circle: None,
        bbox_nm: (6_600_000, 0, 7_400_000, 4_930_000),
        clearance_nm: 100_000,
        block_tracks: true,
        block_vias: true,
        is_board_cutout: false,
    });
    board.keepouts.push(grid_core::KeepoutIR {
        layer_mask: 0b01,
        polygon_nm: vec![
            (6_600_000, 5_270_000),
            (7_400_000, 5_270_000),
            (7_400_000, 10_000_000),
            (6_600_000, 10_000_000),
        ],
        holes_nm: vec![],
        circle: None,
        bbox_nm: (6_600_000, 5_270_000, 7_400_000, 10_000_000),
        clearance_nm: 100_000,
        block_tracks: true,
        block_vias: true,
        is_board_cutout: false,
    });

    let mut constraints = CompiledConstraints::empty(&board);
    constraints.active = true;
    constraints.net_constraints[0].allowed_layer_mask = 0b01;
    constraints.net_constraints[0].max_vias = Some(0);

    let coarse_grid = RoutingGrid::build(&board, 200_000);
    let mut drc_coarse = DrcEngine::new(&board);
    let ports_coarse = build_tap_ports(&board, &coarse_grid, &mut drc_coarse);
    let off = run_window_optimizer(
        &board,
        &coarse_grid,
        &mut drc_coarse,
        &ports_coarse,
        &constraints,
        None,
        &WindowOptConfig {
            window_v2: true,
            window_fine_pitch: false,
            ..Default::default()
        },
        &[],
        &policy_api::HeuristicWindowRanker,
    );
    assert_eq!(off.windows_accepted, 0, "{off:?}");
    assert_eq!(off.after_score.unwrap().open_components, 1, "{off:?}");

    let mut drc_fine = DrcEngine::new(&board);
    // Committed foreign segment + via far to the top-left of the cropped ROI exercises negative-offset culling
    // in `stamp_committed_into_dyn` during soft-cross / ripup reroutes.
    drc_fine.add_segment(SegmentIR {
        net_id: 2,
        layer_idx: 0,
        width_nm: 100_000,
        ax_nm: 500_000,
        ay_nm: 1_200_000,
        bx_nm: 1_300_000,
        by_nm: 1_200_000,
    });
    drc_fine.add_via(grid_core::ViaIR {
        net_id: 2,
        x_nm: 1_300_000,
        y_nm: 1_200_000,
        diameter_nm: 500_000,
        drill_nm: 250_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 1,
    });
    assert!(drc_fine.check_all().is_empty());
    let ports_fine = build_tap_ports(&board, &coarse_grid, &mut drc_fine);
    let on = run_window_optimizer(
        &board,
        &coarse_grid,
        &mut drc_fine,
        &ports_fine,
        &constraints,
        None,
        &WindowOptConfig {
            window_v2: true,
            window_fine_pitch: true,
            ..Default::default()
        },
        &[],
        &policy_api::HeuristicWindowRanker,
    );
    assert_eq!(on.windows_accepted, 1, "{on:?}");
    assert_eq!(on.after_score.unwrap().open_components, 0, "{on:?}");
    assert_eq!(on.shove_diagnostics.get("fine_roi_accepted"), Some(&1));
    assert!(drc_fine.check_all().is_empty());
}
