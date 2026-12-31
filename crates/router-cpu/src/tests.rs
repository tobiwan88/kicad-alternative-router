use crate::config::RouterConfig;
use crate::geometry::commit_geometry;
use crate::geometry::final_connectivity_rescue;
use crate::geometry::record_owner;
use crate::geometry::remove_task_copper;
use crate::pipeline::sol::sol_copper_matches;
use crate::portfolio::route_board;
use crate::post::compute_thermal_and_split_risk;
use crate::search::intra_path_bad_via;
use crate::tasks::build_tap_ports;
use crate::types::AStarScratch;
use drc_check::DrcEngine;
use dsn_ses_io::parse_dsn;
use grid_core::BoardIR;
use grid_core::ImpedanceSolution;
use grid_core::NetId;
use grid_core::PadIR;
use grid_core::RoutingGrid;
use grid_core::SegmentIR;
use grid_core::ViaIR;

#[test]
fn incremental_skips_connected_net_and_emits_only_new_copper() {
    let dsn = r#"
    (pcb inc_test
      (resolution um 10)
      (structure
        (layer F.Cu (type signal))
        (layer B.Cu (type signal))
        (boundary (path pcb 0 0 0 20000 0 20000 -10000 0 -10000 0 0))
        (rule (width 200) (clearance 150))
      )
      (library
        (image P (pin P1 1 0 0))
        (padstack P1 (shape (circle F.Cu 600)))
      )
      (placement
        (component P (place J1 3000 -3000 front 0))
        (component P (place J2 15000 -3000 front 0))
        (component P (place J3 3000 -7000 front 0))
        (component P (place J4 15000 -7000 front 0))
      )
      (network
        (net NET_FIXED (pins J1-1 J2-1))
        (net NET_NEW (pins J3-1 J4-1))
      )
      (wiring
        (wire (path F.Cu 200 3000 -3000 15000 -3000) (net NET_FIXED))
      )
    )
    "#;
    let parsed = parse_dsn(dsn).unwrap();
    let board = BoardIR::from_dsn_with_wiring(&parsed, None, None, true);
    assert_eq!(board.fixed_segments.len(), 1);
    let res = route_board(
        &board,
        &RouterConfig {
            threads: 1,
            portfolio_size: 1,
            ..Default::default()
        },
    );
    assert_eq!(res.metrics.tasks_skipped_already_connected, 1);
    assert_eq!(res.metrics.routed_tasks, 1);
    assert_eq!(res.metrics.internal_drc_violations, 0);
    // Must only emit NEW copper (NET_NEW), never duplicate NET_FIXED.
    let fixed_nid = board
        .nets
        .iter()
        .find(|n| n.name == "NET_FIXED")
        .unwrap()
        .id;
    assert!(res.segments.iter().all(|s| s.net_id != fixed_nid));
}

#[test]
fn outer_pour_smd_pad_starved_thermals_add_risk() {
    use grid_core::{LayerIR, NetClassIR, NetIR, PadShape, PlaneIR};
    let w: i64 = 200_000;
    let mk_seg = |net: NetId, a: (i64, i64), b: (i64, i64)| SegmentIR {
        net_id: net,
        layer_idx: 0,
        width_nm: w,
        ax_nm: a.0,
        ay_nm: a.1,
        bx_nm: b.0,
        by_nm: b.1,
    };
    let smd = PadIR {
        id: 0,
        reference: "U6".into(),
        pad_num: "1".into(),
        net_id: 1,
        x_nm: 5_000_000,
        y_nm: 5_000_000,
        layer_mask: 0b01, // F.Cu only
        shape: PadShape::Circle,
        hx_nm: 400_000,
        hy_nm: 400_000,
        corner_r_nm: 400_000,
        angle_deg: 0.0,
        is_through_hole: false,
        is_npth: false,
        drill_nm: 0,
        bound_r_nm: 400_000,
        local_clearance_nm: 0,
    };
    let pour = |id: usize, net_id: NetId, half: i64| PlaneIR {
        pad_connection: Default::default(),
        id,
        net_id,
        layer_idx: 0,
        polygon_nm: vec![
            (5_000_000 - half, 5_000_000 - half),
            (5_000_000 + half, 5_000_000 - half),
            (5_000_000 + half, 5_000_000 + half),
            (5_000_000 - half, 5_000_000 + half),
        ],
        bbox_nm: (
            5_000_000 - half,
            5_000_000 - half,
            5_000_000 + half,
            5_000_000 + half,
        ),
        area_nm2: 1e12,
        clearance_nm: 250_000,
        is_inner: false,
        thermal_gap_nm: 0,
        thermal_bridge_width_nm: 0,
        min_thickness_nm: 0,
        priority: 0,
        thermal_min_spokes: 2,
    };
    // Smaller foreign polygon listed first would shadow `plane_owner_at`;
    // the explicit per-layer outer-pour check must still see the SMD pad.
    let board = BoardIR {
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
        name: "thermal_smd_test".into(),
        layers: (0..2)
            .map(|i| LayerIR {
                index: i,
                name: if i == 0 { "F.Cu".into() } else { "B.Cu".into() },
                is_power_plane: false,
            })
            .collect(),
        outline_nm: vec![
            (0, 0),
            (10_000_000, 0),
            (10_000_000, 10_000_000),
            (0, 10_000_000),
        ],
        bbox_nm: (0, 0, 10_000_000, 10_000_000),
        rules: grid_core::DesignRules::default(),
        netclasses: vec![NetClassIR {
            id: 0,
            name: "Default".into(),
            width_nm: w,
            clearance_nm: 200_000,
            via_def_idx: 0,
        }],
        nets: vec![
            NetIR {
                id: 1,
                name: "SIG".into(),
                class_id: 0,
                width_nm: w,
                clearance_nm: 200_000,
                via_def_idx: 0,
                pad_ids: vec![0],
            },
            NetIR {
                id: 2,
                name: "OTHER".into(),
                class_id: 0,
                width_nm: w,
                clearance_nm: 200_000,
                via_def_idx: 0,
                pad_ids: vec![],
            },
        ],
        pads: vec![smd],
        keepouts: vec![],
        planes: vec![pour(0, 2, 600_000), pour(1, 1, 3_000_000)],
        via_defs: vec![dsn_ses_io::dsn::DsnViaDef {
            name: "V".into(),
            diameter_nm: 600_000,
            drill_nm: 300_000,
            layers: vec!["F.Cu".into(), "B.Cu".into()],
        }],
        dominant_inner_plane_net: vec![None; 2],
        ref_pad_pair_clearance_nm: Default::default(),
        stackup: grid_core::StackupIR::default_fr4(&["F.Cu".to_string(), "B.Cu".to_string()]),
        fixed_segments: vec![],
        fixed_vias: vec![],
        tuning_profiles: Default::default(),
    };
    // Clean arm: no foreign copper near the four cardinal spokes.
    assert_eq!(compute_thermal_and_split_risk(&board, &[], &[]), 0);
    // Foreign segs blocking east/west/north spokes (south stays clear):
    // clear_spokes = 1 < 2, so the outer-pour SMD pad must add risk.
    let blocking = vec![
        mk_seg(2, (5_600_000, 4_500_000), (5_600_000, 5_500_000)),
        mk_seg(2, (4_400_000, 4_500_000), (4_400_000, 5_500_000)),
        mk_seg(2, (4_500_000, 5_600_000), (5_500_000, 5_600_000)),
    ];
    assert!(compute_thermal_and_split_risk(&board, &blocking, &[]) >= 4);
}

fn minimal_board() -> BoardIR {
    use grid_core::{LayerIR, NetClassIR, NetIR, StackupIR};
    BoardIR {
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
        name: "minimal_test".into(),
        layers: (0..2)
            .map(|i| LayerIR {
                index: i,
                name: if i == 0 { "F.Cu".into() } else { "B.Cu".into() },
                is_power_plane: false,
            })
            .collect(),
        outline_nm: vec![
            (0, 0),
            (20_000_000, 0),
            (20_000_000, 20_000_000),
            (0, 20_000_000),
        ],
        bbox_nm: (0, 0, 20_000_000, 20_000_000),
        rules: grid_core::DesignRules::default(),
        netclasses: vec![NetClassIR {
            id: 0,
            name: "Default".into(),
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_def_idx: 0,
        }],
        nets: vec![
            NetIR {
                id: 1,
                name: "SIG".into(),
                class_id: 0,
                width_nm: 200_000,
                clearance_nm: 200_000,
                via_def_idx: 0,
                pad_ids: vec![],
            },
            NetIR {
                id: 2,
                name: "OTHER".into(),
                class_id: 0,
                width_nm: 200_000,
                clearance_nm: 200_000,
                via_def_idx: 0,
                pad_ids: vec![],
            },
        ],
        pads: vec![],
        keepouts: vec![],
        planes: vec![],
        via_defs: vec![dsn_ses_io::dsn::DsnViaDef {
            name: "V".into(),
            diameter_nm: 600_000,
            drill_nm: 300_000,
            layers: vec!["F.Cu".into(), "B.Cu".into()],
        }],
        dominant_inner_plane_net: vec![None; 2],
        ref_pad_pair_clearance_nm: Default::default(),
        stackup: StackupIR::default_fr4(&["F.Cu".into(), "B.Cu".into()]),
        fixed_segments: vec![],
        fixed_vias: vec![],
        tuning_profiles: Default::default(),
    }
}

fn mk_via(net_id: NetId, x: i64, y: i64) -> ViaIR {
    ViaIR {
        net_id,
        x_nm: x,
        y_nm: y,
        diameter_nm: 600_000,
        drill_nm: 300_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 1,
    }
}

#[test]
fn shared_via_refcounting_keeps_via_until_last_owner_removed() {
    let board = minimal_board();
    let mut drc = DrcEngine::new(&board);
    let via = mk_via(1, 5_000_000, 5_000_000);
    let seg1 = SegmentIR {
        net_id: 1,
        layer_idx: 0,
        width_nm: 200_000,
        ax_nm: 1_000_000,
        ay_nm: 5_000_000,
        bx_nm: 5_000_000,
        by_nm: 5_000_000,
    };
    let seg2 = SegmentIR {
        net_id: 1,
        layer_idx: 0,
        width_nm: 200_000,
        ax_nm: 5_000_000,
        ay_nm: 5_000_000,
        bx_nm: 9_000_000,
        by_nm: 5_000_000,
    };
    let (sids1, vids1) = commit_geometry(&mut drc, &[seg1], std::slice::from_ref(&via));
    let (sids2, vids2) = commit_geometry(&mut drc, &[seg2], &[via]);
    assert_eq!(vids1.len(), 1);
    assert_eq!(vids2, vids1, "coincident same-net via must be shared");
    let vid = vids1[0];
    let mut seg_to_task = vec![usize::MAX; drc.segs.len()];
    let mut via_owners: Vec<Vec<usize>> = vec![Vec::new(); drc.vias.len()];
    record_owner(&mut seg_to_task, &mut via_owners, &sids1, &vids1, 0);
    record_owner(&mut seg_to_task, &mut via_owners, &sids2, &vids2, 1);
    assert_eq!(via_owners[vid], vec![0, 1]);
    remove_task_copper(
        &mut drc,
        &mut seg_to_task,
        &mut via_owners,
        &sids1,
        &vids1,
        0,
    );
    assert!(drc.segs[sids1[0]].is_none());
    assert!(
        drc.vias[vid].is_some(),
        "shared via must survive first owner removal"
    );
    assert_eq!(via_owners[vid], vec![1]);
    remove_task_copper(
        &mut drc,
        &mut seg_to_task,
        &mut via_owners,
        &sids2,
        &vids2,
        1,
    );
    assert!(
        drc.vias[vid].is_none(),
        "via removed only when last owner removed"
    );
    assert!(via_owners[vid].is_empty());
}

#[test]
fn intra_path_candidate_drill_overlap_rejected() {
    // route_task_drc_clean calls intra_path_bad_via right after the
    // is_via_legal loop and bans the returned cell, so overlapping
    // candidate drills are never committed.
    let v0 = mk_via(1, 5_000_000, 5_000_000);
    let close = mk_via(1, 5_200_000, 5_000_000); // 200 um apart, drills overlap
    assert_eq!(intra_path_bad_via(&[v0.clone(), close], 150_000), Some(1));
    let coincident = mk_via(1, 5_000_500, 5_000_000); // <= 1 um: exempt
    assert_eq!(intra_path_bad_via(&[v0.clone(), coincident], 150_000), None);
    let far = mk_via(1, 7_000_000, 5_000_000);
    assert_eq!(intra_path_bad_via(&[v0, far], 150_000), None);
}

#[test]
fn final_connectivity_rescue_respects_max_vias_budget() {
    use grid_core::{CompiledConstraints, PadIR, PadShape};
    fn rescue_board() -> BoardIR {
        let mut board = minimal_board();
        let mk_pad = |id: usize, x: i64, layer_mask: u64| PadIR {
            id,
            reference: format!("J{}", id + 1),
            pad_num: "1".into(),
            net_id: 1,
            x_nm: x,
            y_nm: 10_000_000,
            layer_mask,
            shape: PadShape::Circle,
            hx_nm: 400_000,
            hy_nm: 400_000,
            corner_r_nm: 400_000,
            angle_deg: 0.0,
            is_through_hole: false,
            is_npth: false,
            drill_nm: 0,
            bound_r_nm: 400_000,
            local_clearance_nm: 0,
        };
        // A on F.Cu only, B on B.Cu only: any bridge needs >= 1 via.
        board.pads = vec![mk_pad(0, 2_000_000, 0b01), mk_pad(1, 18_000_000, 0b10)];
        board.nets[0].pad_ids = vec![0, 1];
        board
    }
    fn scenario(max_vias: Option<usize>) -> (usize, usize) {
        let board = rescue_board();
        let grid = RoutingGrid::build(&board, 250_000);
        let mut tap_drc = DrcEngine::new(&board);
        let tap_ports = build_tap_ports(&board, &grid, &mut tap_drc);
        let mut drc = DrcEngine::new(&board);
        // One pre-existing mutable via on net 1 already uses the budget.
        drc.add_via(mk_via(1, 2_000_000, 2_000_000));
        let mut constraints = CompiledConstraints::empty(&board);
        if let Some(mv) = max_vias {
            constraints.net_constraints[0].max_vias = Some(mv);
        }
        let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
        let bridges = final_connectivity_rescue(
            &board,
            &grid,
            &mut drc,
            &tap_ports,
            &constraints,
            65,
            &mut scratch,
            false,
        );
        let via_count = drc.vias[drc.fixed_via_count..]
            .iter()
            .flatten()
            .filter(|v| v.net_id == 1)
            .count();
        (bridges, via_count)
    }
    // max_vias=1 already spent by the pre-existing via: rescue must
    // reject its 1-via candidate and commit nothing.
    assert_eq!(scenario(Some(1)), (0, 1));
    // Control: max_vias=2 leaves room for exactly the rescue via.
    let (bridges, via_count) = scenario(Some(2));
    assert!(bridges >= 1, "control rescue should bridge");
    assert_eq!(via_count, 2);
}

#[test]
fn impedance_verification_is_net_specific() {
    let mk_seg = |net_id: NetId, layer_idx: usize, width_nm: i64| SegmentIR {
        net_id,
        layer_idx,
        width_nm,
        ax_nm: 0,
        ay_nm: 0,
        bx_nm: 5_000_000,
        by_nm: 0,
    };
    let mut sol = ImpedanceSolution {
        name: "Z1".into(),
        kind: "single_ended".into(),
        layer: "F.Cu".into(),
        geometry: String::new(),
        h_um: 0.0,
        er: 4.0,
        width_nm: 200_000,
        gap_nm: None,
        target_ohm: 50.0,
        achieved_ohm: 50.0,
        error_ohm: 0.0,
        clamped: false,
        verified: false,
        status: "planned".into(),
        net_ids: vec![2],
    };
    let unrelated = mk_seg(1, 0, 200_000);
    assert!(
        !sol_copper_matches(&sol, 0, &[unrelated], &[]),
        "matching-width copper of an unrelated net must not verify"
    );
    let target_fixed = mk_seg(2, 0, 205_000);
    assert!(sol_copper_matches(
        &sol,
        0,
        &[],
        std::slice::from_ref(&target_fixed)
    ));
    assert!(!sol_copper_matches(&sol, 1, &[target_fixed], &[]));
    sol.net_ids = Vec::new();
    assert!(!sol_copper_matches(&sol, 0, &[mk_seg(2, 0, 200_000)], &[]));
}
