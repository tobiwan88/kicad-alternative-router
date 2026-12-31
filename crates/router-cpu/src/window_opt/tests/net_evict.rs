use super::*;
use crate::geometry::connectivity::{ContactMode, NetPartition};
use grid_core::ViaIR;

fn smd_pad(id: usize, net_id: u32, x_nm: i64, y_nm: i64, layer_mask: u64) -> PadIR {
    PadIR {
        id,
        reference: format!("U{id}"),
        pad_num: "1".to_string(),
        net_id,
        x_nm,
        y_nm,
        layer_mask,
        shape: PadShape::Circle,
        hx_nm: 150_000,
        hy_nm: 150_000,
        corner_r_nm: 0,
        angle_deg: 0.0,
        is_through_hole: false,
        is_npth: false,
        drill_nm: 0,
        bound_r_nm: 150_000,
        local_clearance_nm: 0,
    }
}

fn through_via(net_id: u32, x_nm: i64, y_nm: i64, bottom_layer: usize) -> ViaIR {
    ViaIR {
        net_id,
        x_nm,
        y_nm,
        diameter_nm: 500_000,
        drill_nm: 250_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer,
    }
}

#[test]
fn net_evict_displaces_blocking_movable_via_and_preserves_blocker_connectivity() {
    let mut board = make_board(false);
    board.nets.truncate(2);
    board.pads.clear();
    // Open Net 1 (F.Cu only, 0 vias) must pass through the narrow F.Cu throat at x = 4.2..5.8, y = 5.0 mm.
    board.pads.push(smd_pad(0, 1, 3_000_000, 5_000_000, 0b01));
    board.pads.push(smd_pad(1, 1, 7_500_000, 5_000_000, 0b01));
    board.nets[0].pad_ids = vec![0, 1];
    // Blocker Net 2 enters on B.Cu from (5.0, 2.0), placed an early via right inside the throat at (5.0, 5.0),
    // and exits on F.Cu to (8.0, 7.5). Local via shove cannot push the via out of the throat, whereas
    // whole-net eviction moves Net 2's via outside the keepouts near (8.0, 7.5).
    board.pads.push(smd_pad(2, 2, 5_000_000, 2_000_000, 0b10));
    board.pads.push(smd_pad(3, 2, 8_000_000, 7_500_000, 0b01));
    board.nets[1].pad_ids = vec![2, 3];

    board.keepouts.push(grid_core::KeepoutIR {
        layer_mask: 0b01,
        polygon_nm: vec![
            (4_200_000, 0),
            (5_800_000, 0),
            (5_800_000, 4_400_000),
            (4_200_000, 4_400_000),
        ],
        holes_nm: vec![],
        circle: None,
        bbox_nm: (4_200_000, 0, 5_800_000, 4_400_000),
        clearance_nm: 100_000,
        block_tracks: true,
        block_vias: true,
        is_board_cutout: false,
    });
    board.keepouts.push(grid_core::KeepoutIR {
        layer_mask: 0b01,
        polygon_nm: vec![
            (4_200_000, 5_600_000),
            (5_800_000, 5_600_000),
            (5_800_000, 10_000_000),
            (4_200_000, 10_000_000),
        ],
        holes_nm: vec![],
        circle: None,
        bbox_nm: (4_200_000, 5_600_000, 5_800_000, 10_000_000),
        clearance_nm: 100_000,
        block_tracks: true,
        block_vias: true,
        is_board_cutout: false,
    });

    let mut constraints = CompiledConstraints::empty(&board);
    constraints.active = true;
    constraints.net_constraints[0].allowed_layer_mask = 0b01;
    constraints.net_constraints[0].max_vias = Some(0);

    let add_blocker = |drc: &mut DrcEngine<'_>| {
        drc.add_segment(SegmentIR {
            net_id: 2,
            layer_idx: 1,
            width_nm: 200_000,
            ax_nm: 5_000_000,
            ay_nm: 2_000_000,
            bx_nm: 5_000_000,
            by_nm: 5_000_000,
        });
        drc.add_via(through_via(2, 5_000_000, 5_000_000, 1));
        drc.add_segment(SegmentIR {
            net_id: 2,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: 5_000_000,
            ay_nm: 5_000_000,
            bx_nm: 5_900_000,
            by_nm: 5_000_000,
        });
        drc.add_segment(SegmentIR {
            net_id: 2,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: 5_900_000,
            ay_nm: 5_000_000,
            bx_nm: 8_000_000,
            by_nm: 7_500_000,
        });
    };

    let grid = RoutingGrid::build(&board, 250_000);
    let mut drc_off = DrcEngine::new(&board);
    add_blocker(&mut drc_off);
    assert!(drc_off.check_all().is_empty());
    let ports_off = build_tap_ports(&board, &grid, &mut drc_off);
    let off = run_window_optimizer(
        &board,
        &grid,
        &mut drc_off,
        &ports_off,
        &constraints,
        None,
        &WindowOptConfig {
            window_v2: true,
            window_soft_cross: true,
            window_net_evict: false,
            ..Default::default()
        },
        &[],
        &policy_api::HeuristicWindowRanker,
    );
    assert_eq!(off.windows_accepted, 0, "{off:?}");

    let mut drc_on = DrcEngine::new(&board);
    add_blocker(&mut drc_on);
    let before_net2 = NetPartition::of(&board, &drc_on, 2, ContactMode::Exact);
    let ports_on = build_tap_ports(&board, &grid, &mut drc_on);
    let on = run_window_optimizer(
        &board,
        &grid,
        &mut drc_on,
        &ports_on,
        &constraints,
        None,
        &WindowOptConfig {
            window_v2: true,
            window_soft_cross: true,
            window_net_evict: true,
            ..Default::default()
        },
        &[],
        &policy_api::HeuristicWindowRanker,
    );
    assert_eq!(on.windows_accepted, 1, "{on:?}");
    assert_eq!(on.after_score.unwrap().open_components, 0, "{on:?}");
    assert_eq!(on.shove_diagnostics.get("net_evict_accepted"), Some(&1));
    assert_eq!(
        NetPartition::of(&board, &drc_on, 2, ContactMode::Exact),
        before_net2
    );
    assert_eq!(
        NetPartition::of(&board, &drc_on, 1, ContactMode::Exact).len(),
        1
    );
    assert!(drc_on.check_all().is_empty());
}

#[test]
fn plane_drop_window_connects_isolated_smd_ground_pad_directly_to_inner_plane() {
    let layer_names = vec![
        "F.Cu".to_string(),
        "In1.Cu".to_string(),
        "In2.Cu".to_string(),
        "B.Cu".to_string(),
    ];
    let layers: Vec<LayerIR> = layer_names
        .iter()
        .enumerate()
        .map(|(index, name)| LayerIR {
            index,
            name: name.clone(),
            is_power_plane: index == 1,
        })
        .collect();
    let gnd_plane = PlaneIR {
        pad_connection: Default::default(),
        id: 0,
        net_id: 1,
        layer_idx: 1,
        polygon_nm: vec![
            (500_000, 500_000),
            (19_500_000, 500_000),
            (19_500_000, 19_500_000),
            (500_000, 19_500_000),
        ],
        bbox_nm: (500_000, 500_000, 19_500_000, 19_500_000),
        area_nm2: 3.61e14,
        clearance_nm: 200_000,
        is_inner: true,
        thermal_gap_nm: 250_000,
        thermal_bridge_width_nm: 200_000,
        min_thickness_nm: 150_000,
        priority: 0,
        thermal_min_spokes: 2,
    };
    let board = grid_core::BoardIR {
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
        name: "plane_drop_4l".into(),
        layers,
        outline_nm: vec![
            (0, 0),
            (20_000_000, 0),
            (20_000_000, 20_000_000),
            (0, 20_000_000),
        ],
        bbox_nm: (0, 0, 20_000_000, 20_000_000),
        rules: DesignRules::default(),
        netclasses: vec![NetClassIR {
            id: 0,
            name: "Default".into(),
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_def_idx: 0,
        }],
        nets: vec![NetIR {
            id: 1,
            name: "GND".into(),
            class_id: 0,
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_def_idx: 0,
            pad_ids: vec![0, 1, 2],
        }],
        // Two distant GND pads (14..16 mm) already connected to In1.Cu via through-holes,
        // plus one isolated SMD GND pad at (3 mm, 3 mm) outside any surface pad-to-pad ROI!
        pads: vec![
            smd_pad(0, 1, 3_000_000, 3_000_000, 0b0001),
            PadIR {
                layer_mask: 0b1111,
                ..pad(1, 1, 15_000_000, 15_000_000)
            },
            PadIR {
                layer_mask: 0b1111,
                ..pad(2, 1, 17_000_000, 15_000_000)
            },
        ],
        keepouts: vec![],
        planes: vec![gnd_plane],
        via_defs: vec![DsnViaDef {
            name: "V".into(),
            diameter_nm: 500_000,
            drill_nm: 250_000,
            layers: layer_names.clone(),
        }],
        dominant_inner_plane_net: vec![None, Some(1), None, None],
        ref_pad_pair_clearance_nm: Default::default(),
        stackup: StackupIR::default_fr4(&layer_names),
        fixed_segments: vec![],
        fixed_vias: vec![],
        tuning_profiles: Default::default(),
    };
    let grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    assert_eq!(
        NetPartition::of(&board, &drc, 1, ContactMode::Exact).len(),
        2
    );
    let ports = build_tap_ports(&board, &grid, &mut drc);
    let constraints = CompiledConstraints::empty(&board);
    let mut metal = MetalBackend::new().ok();
    let stats = run_window_optimizer(
        &board,
        &grid,
        &mut drc,
        &ports,
        &constraints,
        metal.as_mut(),
        &WindowOptConfig {
            window_v2: true,
            ..Default::default()
        },
        &[],
        &policy_api::HeuristicWindowRanker,
    );
    assert_eq!(stats.windows_accepted, 1, "{stats:?}");
    assert_eq!(stats.after_score.unwrap().open_components, 0, "{stats:?}");
    assert_eq!(
        NetPartition::of(&board, &drc, 1, ContactMode::Exact).len(),
        1
    );
    // Should drop a local via near (3 mm, 3 mm) instead of running a 17 mm surface trace to (15 mm, 15 mm).
    assert!(
        stats.after_score.unwrap().total_wl_um < 3_000,
        "expected short local dogbone plane drop, got {:?}",
        stats.after_score
    );
    assert!(drc.check_all().is_empty());
}

#[test]
fn net_evict_rolls_back_exact_slots_when_blocker_has_no_legal_detour() {
    let mut board = make_board(false);
    board.nets.truncate(2);
    board.pads.clear();
    board.pads.push(smd_pad(0, 1, 3_000_000, 5_000_000, 0b01));
    board.pads.push(smd_pad(1, 1, 7_500_000, 5_000_000, 0b01));
    board.nets[0].pad_ids = vec![0, 1];
    board.pads.push(smd_pad(2, 2, 5_000_000, 2_000_000, 0b10));
    board.pads.push(smd_pad(3, 2, 8_000_000, 7_500_000, 0b01));
    board.nets[1].pad_ids = vec![2, 3];

    // Seal F.Cu everywhere outside the throat except Net 2's pad so Net 2 has nowhere else to transition.
    board.keepouts.push(grid_core::KeepoutIR {
        layer_mask: 0b01,
        polygon_nm: vec![
            (4_200_000, 0),
            (5_800_000, 0),
            (5_800_000, 4_400_000),
            (4_200_000, 4_400_000),
        ],
        holes_nm: vec![],
        circle: None,
        bbox_nm: (4_200_000, 0, 5_800_000, 4_400_000),
        clearance_nm: 100_000,
        block_tracks: true,
        block_vias: true,
        is_board_cutout: false,
    });
    board.keepouts.push(grid_core::KeepoutIR {
        layer_mask: 0b01,
        polygon_nm: vec![
            (4_200_000, 5_600_000),
            (5_800_000, 5_600_000),
            (5_800_000, 10_000_000),
            (4_200_000, 10_000_000),
        ],
        holes_nm: vec![],
        circle: None,
        bbox_nm: (4_200_000, 5_600_000, 5_800_000, 10_000_000),
        clearance_nm: 100_000,
        block_tracks: true,
        block_vias: true,
        is_board_cutout: false,
    });
    // Also block B.Cu outside x = 4.4..5.6 mm so Net 2 cannot detour on B.Cu.
    board.keepouts.push(grid_core::KeepoutIR {
        layer_mask: 0b10,
        polygon_nm: vec![
            (5_600_000, 0),
            (10_000_000, 0),
            (10_000_000, 10_000_000),
            (5_600_000, 10_000_000),
        ],
        holes_nm: vec![],
        circle: None,
        bbox_nm: (5_600_000, 0, 10_000_000, 10_000_000),
        clearance_nm: 100_000,
        block_tracks: true,
        block_vias: true,
        is_board_cutout: false,
    });
    board.keepouts.push(grid_core::KeepoutIR {
        layer_mask: 0b10,
        polygon_nm: vec![
            (0, 0),
            (4_400_000, 0),
            (4_400_000, 10_000_000),
            (0, 10_000_000),
        ],
        holes_nm: vec![],
        circle: None,
        bbox_nm: (0, 0, 4_400_000, 10_000_000),
        clearance_nm: 100_000,
        block_tracks: true,
        block_vias: true,
        is_board_cutout: false,
    });

    let mut constraints = CompiledConstraints::empty(&board);
    constraints.active = true;
    constraints.net_constraints[0].allowed_layer_mask = 0b01;
    constraints.net_constraints[0].max_vias = Some(0);

    let grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    drc.add_segment(SegmentIR {
        net_id: 2,
        layer_idx: 1,
        width_nm: 200_000,
        ax_nm: 5_000_000,
        ay_nm: 2_000_000,
        bx_nm: 5_000_000,
        by_nm: 5_000_000,
    });
    drc.add_via(through_via(2, 5_000_000, 5_000_000, 1));
    drc.add_segment(SegmentIR {
        net_id: 2,
        layer_idx: 0,
        width_nm: 200_000,
        ax_nm: 5_000_000,
        ay_nm: 5_000_000,
        bx_nm: 5_900_000,
        by_nm: 5_000_000,
    });
    drc.add_segment(SegmentIR {
        net_id: 2,
        layer_idx: 0,
        width_nm: 200_000,
        ax_nm: 5_900_000,
        ay_nm: 5_000_000,
        bx_nm: 8_000_000,
        by_nm: 7_500_000,
    });
    assert!(drc.check_all().is_empty());

    let before_segs = format!("{:?}", drc.segs);
    let before_vias = format!("{:?}", drc.vias);
    let ports = build_tap_ports(&board, &grid, &mut drc);
    let stats = run_window_optimizer(
        &board,
        &grid,
        &mut drc,
        &ports,
        &constraints,
        None,
        &WindowOptConfig {
            window_v2: true,
            window_soft_cross: true,
            window_net_evict: true,
            ..Default::default()
        },
        &[],
        &policy_api::HeuristicWindowRanker,
    );
    assert_eq!(stats.windows_accepted, 0, "{stats:?}");
    assert_eq!(format!("{:?}", drc.segs), before_segs);
    assert_eq!(format!("{:?}", drc.vias), before_vias);
    assert!(drc.check_all().is_empty());
}
