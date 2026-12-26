use super::candidates::discover_hot_windows;
use super::metal_dispatch::{collect_live_blocks, resolve_path_terminals};
use super::{evaluate_board_oracle, run_window_optimizer, WindowOptConfig, WindowRejectCounts};
use crate::tasks::build_tap_ports;
use crate::types::AStarScratch;
use drc_check::DrcEngine;
use dsn_ses_io::dsn::DsnViaDef;
use grid_core::{
    BoardIR, CompiledConstraints, LayerIR, NetClassIR, NetIR, PadIR, PadShape, PlaneIR,
    RoutingGrid, SegmentIR, StackupIR,
};
use std::time::Instant;
fn pad(id: usize, net_id: u32, x_nm: i64, y_nm: i64, mask: u64, th: bool) -> PadIR {
    PadIR {
        id,
        reference: format!("U{}", id),
        pad_num: "1".to_string(),
        net_id,
        x_nm,
        y_nm,
        layer_mask: mask,
        shape: PadShape::Circle,
        hx_nm: 300_000,
        hy_nm: 300_000,
        corner_r_nm: 0,
        angle_deg: 0.0,
        is_through_hole: th,
        drill_nm: if th { 300_000 } else { 0 },
        bound_r_nm: 300_000,
        local_clearance_nm: 0,
    }
}
fn net(id: u32, name: &str, pad_ids: Vec<usize>) -> NetIR {
    NetIR {
        id,
        name: name.to_string(),
        class_id: 0,
        width_nm: 200_000,
        clearance_nm: 200_000,
        via_def_idx: 0,
        pad_ids,
    }
}
fn seg(net_id: u32, layer: usize, a: (i64, i64), b: (i64, i64), width: i64) -> SegmentIR {
    SegmentIR {
        net_id,
        layer_idx: layer,
        width_nm: width,
        ax_nm: a.0,
        ay_nm: a.1,
        bx_nm: b.0,
        by_nm: b.1,
    }
}
fn mk_board(n_layers: usize, nets: Vec<NetIR>, pads: Vec<PadIR>, planes: Vec<PlaneIR>) -> BoardIR {
    let names: Vec<String> = if n_layers >= 4 {
        ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"]
            .iter()
            .map(|s| s.to_string())
            .collect()
    } else {
        vec!["F.Cu".to_string(), "B.Cu".to_string()]
    };
    let layers: Vec<LayerIR> = names
        .iter()
        .enumerate()
        .map(|(i, name)| LayerIR {
            index: i,
            name: name.clone(),
            is_power_plane: n_layers >= 4 && i == 1,
        })
        .collect();
    BoardIR {
        pad_zone_connections: Vec::new(),
        name: "w5_test".to_string(),
        layers,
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
            name: "Default".to_string(),
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_def_idx: 0,
        }],
        nets,
        pads,
        keepouts: Vec::new(),
        planes,
        via_defs: vec![DsnViaDef {
            name: "Via".to_string(),
            diameter_nm: 600_000,
            drill_nm: 300_000,
            layers: names.clone(),
        }],
        dominant_inner_plane_net: vec![None; n_layers],
        ref_pad_pair_clearance_nm: std::collections::HashMap::new(),
        stackup: StackupIR::default_fr4(&names),
        fixed_segments: Vec::new(),
        fixed_vias: Vec::new(),
        tuning_profiles: Default::default(),
    }
}
#[test]
fn multi_pad_open_window_resolves_reachable_second_pad() {
    // Component A = pads {0,1} (already linked); pad 0 sits in a net-2 fence
    // (east wall gapped only for its own link), pad 1 is the closest pad to B.
    let board = mk_board(
        2,
        vec![net(1, "/SIG", vec![0, 1, 2]), net(2, "/GND", vec![3])],
        vec![
            pad(0, 1, 2_000_000, 5_000_000, 0b11, true),
            pad(1, 1, 4_000_000, 5_000_000, 0b11, true),
            pad(2, 1, 8_000_000, 5_000_000, 0b11, true),
            pad(3, 2, 9_000_000, 9_500_000, 0b11, true),
        ],
        Vec::new(),
    );
    let grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    drc.add_segment(seg(
        1,
        0,
        (2_000_000, 5_000_000),
        (4_000_000, 5_000_000),
        200_000,
    ));
    for s in [
        seg(
            2,
            0,
            (1_300_000, 5_900_000),
            (2_700_000, 5_900_000),
            200_000,
        ),
        seg(
            2,
            0,
            (1_300_000, 4_100_000),
            (2_700_000, 4_100_000),
            200_000,
        ),
        seg(
            2,
            0,
            (1_300_000, 4_100_000),
            (1_300_000, 5_900_000),
            200_000,
        ),
        seg(
            2,
            0,
            (2_700_000, 4_100_000),
            (2_700_000, 4_500_000),
            200_000,
        ),
        seg(
            2,
            0,
            (2_700_000, 5_500_000),
            (2_700_000, 5_900_000),
            200_000,
        ),
    ] {
        drc.add_segment(s);
    }
    let tap_ports = build_tap_ports(&board, &grid, &mut drc);
    let constraints = CompiledConstraints::empty(&board);
    let hot = discover_hot_windows(&board, &grid, &drc, &[], &policy_api::HeuristicWindowRanker)
        .into_iter()
        .find(|w| w.kind == "open" && w.net_id == 1)
        .expect("open window for net 1");
    assert_eq!(hot.src_pad_ids[0], 1, "closest comp-A pad first: {hot:?}");
    assert_eq!(hot.dst_pad_ids[0], 2);
    let cell = |pid: usize| {
        let p = &tap_ports[pid][0];
        (p.gx, p.gy, p.layer)
    };
    let path = vec![cell(1), cell(2)];
    assert_eq!(
        resolve_path_terminals(&board, &grid, &tap_ports, &hot, &path),
        Some((1, 2))
    );
    let stats = run_window_optimizer(
        &board,
        &grid,
        &mut drc,
        &tap_ports,
        &constraints,
        None,
        &WindowOptConfig::default(),
        &[],
        &policy_api::HeuristicWindowRanker,
    );
    assert!(stats.windows_attempted >= 1, "{stats:?}");
    assert!(stats.windows_accepted >= 1, "{stats:?}");
    assert_eq!(
        stats.after_score.expect("after").open_components,
        0,
        "{stats:?}"
    );
}
#[test]
fn plane_cut_window_selects_offending_net_and_reroutes() {
    let plane = PlaneIR {
        pad_connection: Default::default(),
        id: 0,
        net_id: 2,
        layer_idx: 1,
        polygon_nm: vec![
            (0, 0),
            (10_000_000, 0),
            (10_000_000, 10_000_000),
            (0, 10_000_000),
        ],
        bbox_nm: (0, 0, 10_000_000, 10_000_000),
        area_nm2: 1e14,
        clearance_nm: 250_000,
        is_inner: true,
        thermal_gap_nm: 0,
        thermal_bridge_width_nm: 0,
        min_thickness_nm: 0,
        priority: 0,
        thermal_min_spokes: 2,
    };
    let board = mk_board(
        4,
        vec![net(1, "/SIG", vec![0, 1]), net(2, "/GND", vec![2])],
        vec![
            pad(0, 1, 1_000_000, 2_000_000, 0b0001, false),
            pad(1, 1, 9_000_000, 2_000_000, 0b0001, false),
            pad(2, 2, 5_000_000, 9_000_000, 0b1111, true),
        ],
        vec![plane],
    );
    let grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    drc.add_segment(seg(
        1,
        0,
        (1_000_000, 2_000_000),
        (2_000_000, 5_000_000),
        200_000,
    ));
    drc.add_segment(seg(
        1,
        1,
        (2_000_000, 5_000_000),
        (8_000_000, 5_000_000),
        200_000,
    ));
    drc.add_segment(seg(
        1,
        0,
        (8_000_000, 5_000_000),
        (9_000_000, 2_000_000),
        200_000,
    ));
    let tap_ports = build_tap_ports(&board, &grid, &mut drc);
    let constraints = CompiledConstraints::empty(&board);
    let hot = discover_hot_windows(&board, &grid, &drc, &[], &policy_api::HeuristicWindowRanker)
        .into_iter()
        .find(|w| w.kind == "plane_cut" && w.net_id == 1)
        .expect("plane_cut window for offender net 1");
    let cands = super::foreign::candidates(&board, &grid, &drc, &hot, &constraints);
    assert!(
        cands.iter().any(|s| s.net_id == 1 && s.layer_idx == 1),
        "offending segment must be selected, got {cands:?}"
    );
    let mut best = evaluate_board_oracle(&board, &mut drc, &constraints);
    let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    let ok = super::foreign::try_foreign_reroute(
        &board,
        &grid,
        &mut drc,
        &tap_ports,
        &constraints,
        &hot,
        &mut scratch,
        false,
        &mut best,
        Instant::now(),
        u64::MAX,
    );
    assert!(ok, "offender rerouted off inner plane");
    assert!(
        !drc.segs
            .iter()
            .flatten()
            .any(|s| s.net_id == 1 && s.layer_idx == 1),
        "no net-1 copper left on inner plane layer"
    );
    assert!(drc.check_all().is_empty(), "{:?}", drc.check_all());
}
#[test]
fn collect_live_blocks_inflates_by_wire_width_and_clearance() {
    let board = mk_board(
        2,
        vec![net(1, "/SIG", vec![0, 1]), net(2, "/GND", vec![2])],
        vec![
            pad(0, 1, 500_000, 500_000, 0b01, false),
            pad(1, 1, 9_500_000, 9_500_000, 0b01, false),
            pad(2, 2, 9_500_000, 500_000, 0b01, false),
        ],
        Vec::new(),
    );
    let grid = RoutingGrid::build(&board, 100_000);
    let mut drc = DrcEngine::new(&board);
    drc.add_segment(seg(
        2,
        0,
        (1_000_000, 5_000_000),
        (2_000_000, 5_000_000),
        300_000,
    ));
    let constraints = CompiledConstraints::empty(&board);
    let roi = (0, 0, grid.width - 1, grid.height - 1);
    let (cells, _) = collect_live_blocks(&board, &grid, &drc, roi, 1, &constraints, false);
    let (cx, cy) = grid.nm_to_cell_clamped(1_500_000, 5_000_000);
    assert!(cells.contains(&(cx, cy, 0)), "centerline blocked");
    assert!(
        cells.contains(&(cx, cy + 2, 0)),
        "off-centerline cell y+2 blocked by inflated radius, cells={cells:?}"
    );
}
#[test]
fn rejection_telemetry_counts_attempts_and_deadline_skips() {
    let fence = |drc: &mut DrcEngine| {
        for s in [
            seg(
                2,
                0,
                (1_100_000, 5_900_000),
                (2_900_000, 5_900_000),
                200_000,
            ),
            seg(
                2,
                0,
                (1_100_000, 4_100_000),
                (2_900_000, 4_100_000),
                200_000,
            ),
            seg(
                2,
                0,
                (1_100_000, 4_100_000),
                (1_100_000, 5_900_000),
                200_000,
            ),
            seg(
                2,
                0,
                (2_900_000, 4_100_000),
                (2_900_000, 5_900_000),
                200_000,
            ),
        ] {
            drc.add_segment(s);
        }
    };
    let board = mk_board(
        2,
        vec![net(1, "/SIG", vec![0, 1]), net(2, "/GND", vec![2])],
        vec![
            pad(0, 1, 2_000_000, 5_000_000, 0b11, true),
            pad(1, 1, 8_000_000, 5_000_000, 0b11, true),
            pad(2, 2, 9_000_000, 9_500_000, 0b11, true),
        ],
        Vec::new(),
    );
    let grid = RoutingGrid::build(&board, 250_000);
    let mut constraints = CompiledConstraints::empty(&board);
    constraints.active = true;
    constraints.net_constraints[0].allowed_layer_mask = 0b01;
    constraints.net_constraints[1].allowed_layer_mask = 0b01;
    let mut drc1 = DrcEngine::new(&board);
    fence(&mut drc1);
    let tap_ports = build_tap_ports(&board, &grid, &mut drc1);
    let cfg = WindowOptConfig {
        max_windows: 4,
        max_elapsed_ms: 60_000,
        allow_via_in_pad: false,
    };
    let stats = run_window_optimizer(
        &board,
        &grid,
        &mut drc1,
        &tap_ports,
        &constraints,
        None,
        &cfg,
        &[],
        &policy_api::HeuristicWindowRanker,
    );
    assert!(stats.windows_attempted >= 1, "{stats:?}");
    assert_eq!(stats.windows_scanned, stats.windows_attempted, "{stats:?}");
    assert_eq!(stats.windows_accepted, 0, "{stats:?}");
    assert!(stats.rejects.no_path >= 1, "{stats:?}");
    // Zero-deadline run: windows are deadline-skipped (or, if the clock has
    // not ticked past 0 ms yet, honestly counted as no_path attempts).
    let mut drc2 = DrcEngine::new(&board);
    fence(&mut drc2);
    let tap2 = build_tap_ports(&board, &grid, &mut drc2);
    let cfg0 = WindowOptConfig {
        max_windows: 4,
        max_elapsed_ms: 0,
        allow_via_in_pad: false,
    };
    let stats0 = run_window_optimizer(
        &board,
        &grid,
        &mut drc2,
        &tap2,
        &constraints,
        None,
        &cfg0,
        &[],
        &policy_api::HeuristicWindowRanker,
    );
    assert_eq!(
        stats0.windows_scanned, stats0.windows_attempted,
        "{stats0:?}"
    );
    assert!(
        stats0.rejects.deadline > 0 || stats0.rejects.no_path > 0,
        "{stats0:?}"
    );
    let counts = WindowRejectCounts {
        no_path: 2,
        deadline: 1,
        ..Default::default()
    };
    let map = counts.to_map();
    assert_eq!(map.len(), 2);
    assert_eq!(map.get("no_path"), Some(&2));
    assert_eq!(map.get("deadline"), Some(&1));
    assert!(!map.contains_key("drc_conflict"));
}
#[test]
fn local_endpoint_reroute_same_pad_stub_never_teleports() {
    const M: i64 = 10_000_000;
    let plane = PlaneIR {
        pad_connection: Default::default(),
        id: 0,
        net_id: 2,
        layer_idx: 1,
        polygon_nm: vec![(0, 0), (M, 0), (M, M), (0, M)],
        bbox_nm: (0, 0, M, M),
        area_nm2: 1e14,
        clearance_nm: 250_000,
        is_inner: true,
        thermal_gap_nm: 0,
        thermal_bridge_width_nm: 0,
        min_thickness_nm: 0,
        priority: 0,
        thermal_min_spokes: 2,
    };
    let board = mk_board(
        4,
        vec![net(1, "/SIG", vec![0]), net(2, "/GND", vec![1])],
        vec![
            pad(0, 1, 2_000_000, 5_000_000, 0b1111, true),
            pad(1, 2, 9_500_000, 9_500_000, 0b1111, true),
        ],
        vec![plane],
    );
    let grid = RoutingGrid::build(&board, 250_000);
    let mk = |net_id: u32, a: (i64, i64), b: (i64, i64)| seg(net_id, 1, a, b, 200_000);
    let orig = mk(1, (2_000_000, 5_000_000), (8_000_000, 5_000_000));
    let wall = mk(2, (5_000_000, 3_000_000), (5_000_000, 7_000_000));
    let mut drc = DrcEngine::new(&board);
    drc.add_segment(wall.clone());
    let tap_ports = build_tap_ports(&board, &grid, &mut drc);
    let constraints = CompiledConstraints::empty(&board);
    let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    let (segs, vias) = super::foreign::local_endpoint_reroute(
        &board,
        &grid,
        &drc,
        &orig,
        &tap_ports,
        &constraints,
        &mut scratch,
        false,
    )
    .expect("same-pad stub reroutes endpoint-to-endpoint");
    assert!(segs.len() >= 2, "multi-segment detour, got {segs:?}");
    assert_eq!((segs[0].ax_nm, segs[0].ay_nm), (orig.ax_nm, orig.ay_nm));
    let last = segs.len() - 1;
    assert_eq!(
        (segs[last].bx_nm, segs[last].by_nm),
        (orig.bx_nm, orig.by_nm)
    );
    let mut drc2 = DrcEngine::new(&board);
    drc2.add_segment(wall);
    segs.iter().for_each(|s| {
        drc2.add_segment(s.clone());
    });
    vias.iter().for_each(|v| {
        drc2.add_via(v.clone());
    });
    assert!(drc2.check_all().is_empty(), "{:?}", drc2.check_all());
}
