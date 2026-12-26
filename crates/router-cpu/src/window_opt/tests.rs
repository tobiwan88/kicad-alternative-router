use super::*;
#[cfg(target_os = "macos")]
use crate::tasks::build_tap_ports;
use drc_check::DrcEngine;
use dsn_ses_io::dsn::DsnViaDef;
use grid_core::{
    CompiledConstraints, CompiledDiffPair, CompiledLengthGroup, DesignRules, LayerIR, NetClassIR,
    NetIR, PadIR, PadShape, PlaneIR, RoutingGrid, SegmentIR, StackupIR,
};
use std::time::Instant;

fn pad(id: usize, net_id: u32, x_nm: i64, y_nm: i64) -> PadIR {
    PadIR {
        id,
        reference: format!("U{}", id),
        pad_num: "1".to_string(),
        net_id,
        x_nm,
        y_nm,
        layer_mask: 0b11,
        shape: PadShape::Circle,
        hx_nm: 300_000,
        hy_nm: 300_000,
        corner_r_nm: 0,
        angle_deg: 0.0,
        is_through_hole: true,
        drill_nm: 300_000,
        bound_r_nm: 300_000,
        local_clearance_nm: 0,
    }
}

fn make_board(starved: bool) -> grid_core::BoardIR {
    let gnd_xy = if starved {
        (5_000_000, 5_000_000)
    } else {
        (9_000_000, 9_000_000)
    };
    let planes = if starved {
        vec![PlaneIR {
            pad_connection: Default::default(),
            id: 0,
            net_id: 2,
            layer_idx: 0,
            polygon_nm: vec![
                (0, 0),
                (10_000_000, 0),
                (10_000_000, 10_000_000),
                (0, 10_000_000),
            ],
            bbox_nm: (0, 0, 10_000_000, 10_000_000),
            area_nm2: 1e14,
            clearance_nm: 250_000,
            is_inner: false,
            thermal_gap_nm: 0,
            thermal_bridge_width_nm: 0,
            min_thickness_nm: 0,
            priority: 0,
            thermal_min_spokes: 2,
        }]
    } else {
        Vec::new()
    };
    grid_core::BoardIR {
        pad_zone_connections: Vec::new(),
        name: "window_opt_test".to_string(),
        layers: vec![
            LayerIR {
                index: 0,
                name: "F.Cu".to_string(),
                is_power_plane: false,
            },
            LayerIR {
                index: 1,
                name: "B.Cu".to_string(),
                is_power_plane: false,
            },
        ],
        outline_nm: vec![
            (0, 0),
            (10_000_000, 0),
            (10_000_000, 10_000_000),
            (0, 10_000_000),
        ],
        bbox_nm: (0, 0, 10_000_000, 10_000_000),
        rules: DesignRules::default(),
        netclasses: vec![NetClassIR {
            id: 0,
            name: "Default".to_string(),
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_def_idx: 0,
        }],
        nets: vec![
            NetIR {
                id: 1,
                name: "/SIG".to_string(),
                class_id: 0,
                width_nm: 200_000,
                clearance_nm: 200_000,
                via_def_idx: 0,
                pad_ids: vec![0, 1],
            },
            NetIR {
                id: 2,
                name: "/GND".to_string(),
                class_id: 0,
                width_nm: 200_000,
                clearance_nm: 200_000,
                via_def_idx: 0,
                pad_ids: vec![2],
            },
        ],
        pads: vec![
            pad(0, 1, 2_000_000, 5_000_000),
            pad(1, 1, 8_000_000, 5_000_000),
            pad(2, 2, gnd_xy.0, gnd_xy.1),
        ],
        keepouts: Vec::new(),
        planes,
        via_defs: vec![DsnViaDef {
            name: "Via".to_string(),
            diameter_nm: 600_000,
            drill_nm: 300_000,
            layers: vec!["F.Cu".to_string(), "B.Cu".to_string()],
        }],
        dominant_inner_plane_net: vec![None, None],
        ref_pad_pair_clearance_nm: std::collections::HashMap::new(),
        stackup: StackupIR::default_fr4(&["F.Cu".to_string(), "B.Cu".to_string()]),
        fixed_segments: Vec::new(),
        fixed_vias: Vec::new(),
        tuning_profiles: Default::default(),
    }
}

fn seg(net_id: u32, a: (i64, i64), b: (i64, i64)) -> SegmentIR {
    SegmentIR {
        net_id,
        layer_idx: 0,
        width_nm: 200_000,
        ax_nm: a.0,
        ay_nm: a.1,
        bx_nm: b.0,
        by_nm: b.1,
    }
}

#[test]
fn oracle_score_is_lexicographic() {
    let base = OracleScore {
        hard_drc: 1,
        open_components: 9,
        thermal_spoke_risk: 9,
        inner_plane_cuts_um: 9,
        small_smd_vip: 9,
        acute_corners: 9,
        signal_vias: 9,
        total_wl_um: 9,
    };
    let better = OracleScore {
        hard_drc: 0,
        ..base
    };
    assert!(better.is_strictly_better(&base));
    assert!(!base.is_strictly_better(&better));
    let wl_better = OracleScore {
        total_wl_um: 1,
        ..base
    };
    assert!(wl_better.is_strictly_better(&base));
    assert_eq!(OracleScore { ..base }, base);
}

#[test]
fn discover_finds_open_and_starved_thermal() {
    let board = make_board(true);
    let grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    for s in [
        seg(1, (5_600_000, 5_000_000), (6_500_000, 5_000_000)),
        seg(1, (3_500_000, 5_000_000), (4_400_000, 5_000_000)),
        seg(1, (5_000_000, 5_600_000), (5_000_000, 6_500_000)),
    ] {
        drc.add_segment(s);
    }
    let hot = discover_hot_windows(&board, &grid, &drc, &[], &policy_api::HeuristicWindowRanker);
    assert!(
        hot.iter().any(|w| w.kind == "open" && w.net_id == 1),
        "{hot:?}"
    );
    assert!(
        hot.iter()
            .any(|w| w.kind == "starved_thermal" && w.net_id == 2),
        "{hot:?}"
    );
}

#[cfg(target_os = "macos")]
#[test]
fn optimizer_closes_disconnected_net_via_metal() {
    use router_metal::MetalBackend;
    let board = make_board(false);
    let grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    let tap_ports = build_tap_ports(&board, &grid, &mut drc);
    let constraints = CompiledConstraints::empty(&board);
    let mut metal = MetalBackend::new().expect("Metal device available on Apple Silicon");
    let stats = run_window_optimizer(
        &board,
        &grid,
        &mut drc,
        &tap_ports,
        &constraints,
        Some(&mut metal),
        &WindowOptConfig::default(),
        &[],
        &policy_api::HeuristicWindowRanker,
    );
    assert!(
        stats.before_score.is_some_and(|s| s.open_components >= 1),
        "{stats:?}"
    );
    assert!(stats.metal_batches >= 1, "{stats:?}");
    assert!(stats.windows_accepted >= 1, "{stats:?}");
    let after = stats.after_score.expect("after score");
    assert_eq!(after.open_components, 0, "{stats:?}");
    assert_eq!(after.hard_drc, 0, "{stats:?}");
}

fn hot_window() -> candidates::HotWindow {
    candidates::HotWindow {
        window_id: 0,
        kind: "starved_thermal".to_string(),
        net_id: 1,
        src_pad_ids: vec![0],
        dst_pad_ids: vec![1],
        roi_cells: (0, 0, 39, 39),
        feature: policy_api::WindowFeature {
            window_id: 0,
            kind: "starved_thermal".to_string(),
            open_count: 0,
            thermal_risk: 0,
            plane_cut_mm: 0.0,
            crosstalk_3w_mm: 0.0,
            cell_count: 0,
            priority_hint: 0.0,
        },
    }
}

fn seg_count(drc: &DrcEngine, s: &SegmentIR) -> usize {
    drc.segs
        .iter()
        .flatten()
        .filter(|o| {
            o.net_id == s.net_id
                && o.layer_idx == s.layer_idx
                && o.width_nm == s.width_nm
                && o.ax_nm == s.ax_nm
                && o.ay_nm == s.ay_nm
                && o.bx_nm == s.bx_nm
                && o.by_nm == s.by_nm
        })
        .count()
}

#[test]
fn foreign_candidates_skip_diff_pair_and_length_match_nets() {
    let board = make_board(false);
    let grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    let victim = seg(2, (3_000_000, 5_000_000), (4_000_000, 5_000_000));
    drc.add_segment(victim.clone());
    let hot = hot_window();
    let mut constraints = CompiledConstraints::empty(&board);
    assert_eq!(
        foreign::candidates(&board, &grid, &drc, &hot, &constraints).len(),
        1
    );
    constraints.diff_pairs = vec![CompiledDiffPair {
        name: "DP".to_string(),
        pos_net: 2,
        neg_net: 1,
        width_nm: 200_000,
        gap_nm: 200_000,
        layer_gaps_nm: Vec::new(),
        max_skew_nm: 250_000,
        allowed_layer_mask: 0b11,
        preferred_layer_mask: 0b11,
    }];
    assert!(
        foreign::candidates(&board, &grid, &drc, &hot, &constraints).is_empty(),
        "diff-pair net must be protected"
    );
    constraints.diff_pairs.clear();
    constraints.length_groups = vec![CompiledLengthGroup {
        name: "LM".to_string(),
        net_ids: vec![2],
        target_nm: None,
        max_skew_nm: 250_000,
    }];
    assert!(
        foreign::candidates(&board, &grid, &drc, &hot, &constraints).is_empty(),
        "length-matched net must be protected"
    );
    let mut best = evaluate_board_oracle(&board, &mut drc, &constraints);
    let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    let ok = foreign::try_foreign_reroute(
        &board,
        &grid,
        &mut drc,
        &[],
        &constraints,
        &hot,
        &mut scratch,
        false,
        &mut best,
        Instant::now(),
        u64::MAX,
    );
    assert!(!ok);
    assert_eq!(seg_count(&drc, &victim), 1);
}

#[test]
fn partial_removal_failure_does_not_duplicate_untouched_segment() {
    let board = make_board(false);
    let grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    let first = seg(2, (3_000_000, 5_000_000), (4_000_000, 5_000_000));
    let second = seg(2, (4_500_000, 5_000_000), (5_500_000, 5_000_000));
    drc.add_segment(first.clone());
    drc.add_segment(second.clone());
    let hot = hot_window();
    let constraints = CompiledConstraints::empty(&board);
    let mut best = evaluate_board_oracle(&board, &mut drc, &constraints);
    let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    let ok = foreign::try_foreign_reroute(
        &board,
        &grid,
        &mut drc,
        &[],
        &constraints,
        &hot,
        &mut scratch,
        false,
        &mut best,
        Instant::now(),
        u64::MAX,
    );
    assert!(!ok);
    assert_eq!(seg_count(&drc, &first), 1, "removed segment restored once");
    assert_eq!(
        seg_count(&drc, &second),
        1,
        "untouched segment must not be duplicated"
    );
}

fn ripup_board(net1_left: i64, net1_right: i64) -> grid_core::BoardIR {
    let mut board = make_board(false);
    board.pads[0].x_nm = net1_left;
    board.pads[1].x_nm = net1_right;
    board.pads[2].x_nm = 5_000_000;
    board.pads[2].y_nm = 500_000;
    board.pads.push(pad(3, 2, 5_000_000, 9_500_000));
    board.nets[1].pad_ids = vec![2, 3];
    board
}

fn ripup_constraints(board: &grid_core::BoardIR, net2_layer1: bool) -> CompiledConstraints {
    let mut constraints = CompiledConstraints::empty(board);
    constraints.active = true;
    constraints.net_constraints[0].allowed_layer_mask = 0b01;
    if !net2_layer1 {
        constraints.net_constraints[1].allowed_layer_mask = 0b01;
    }
    constraints
}

fn ripup_barrier() -> SegmentIR {
    seg(2, (5_000_000, 500_000), (5_000_000, 9_500_000))
}

#[cfg(target_os = "macos")]
#[test]
fn open_ripup_closes_fenced_open_net_and_keeps_blocker_connected() {
    use router_metal::MetalBackend;
    let board = ripup_board(4_000_000, 6_000_000);
    let grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    drc.add_segment(ripup_barrier());
    let tap_ports = build_tap_ports(&board, &grid, &mut drc);
    let constraints = ripup_constraints(&board, true);
    let mut metal = MetalBackend::new().ok();
    let stats = run_window_optimizer(
        &board,
        &grid,
        &mut drc,
        &tap_ports,
        &constraints,
        metal.as_mut(),
        &WindowOptConfig::default(),
        &[],
        &policy_api::HeuristicWindowRanker,
    );
    assert!(stats.windows_accepted >= 1, "{stats:?}");
    assert!(stats.metal_batches >= 1, "{stats:?}");
    let after = stats.after_score.expect("after score");
    assert_eq!(after.open_components, 0, "{stats:?}");
    assert!(drc.check_all().is_empty());
}

#[cfg(target_os = "macos")]
#[test]
fn open_ripup_rolls_back_atomically_when_blocker_unroutable() {
    use router_metal::MetalBackend;
    let board = ripup_board(2_000_000, 8_000_000);
    let grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    let barrier = ripup_barrier();
    drc.add_segment(barrier.clone());
    let tap_ports = build_tap_ports(&board, &grid, &mut drc);
    let constraints = ripup_constraints(&board, false);
    let before_segs = drc.segs.iter().flatten().count();
    let before_vias = drc.vias.iter().flatten().count();
    let mut metal = MetalBackend::new().ok();
    let stats = run_window_optimizer(
        &board,
        &grid,
        &mut drc,
        &tap_ports,
        &constraints,
        metal.as_mut(),
        &WindowOptConfig::default(),
        &[],
        &policy_api::HeuristicWindowRanker,
    );
    assert_eq!(stats.windows_accepted, 0, "{stats:?}");
    assert_eq!(
        seg_count(&drc, &barrier),
        1,
        "blocker restored exactly once"
    );
    assert_eq!(drc.segs.iter().flatten().count(), before_segs);
    assert_eq!(drc.vias.iter().flatten().count(), before_vias);
    assert_eq!(
        drc.segs.iter().flatten().filter(|s| s.net_id == 1).count(),
        0,
        "candidate copper rolled back"
    );
    assert!(drc.check_all().is_empty());
}

#[cfg(target_os = "macos")]
#[test]
fn open_ripup_rejects_displaced_interior_branch_disconnect() {
    use router_metal::MetalBackend;
    let mut board = ripup_board(2_000_000, 8_000_000);
    // Add a 3rd Net 2 pad touching the interior midpoint of the barrier segment.
    board.pads.push(pad(4, 2, 5_000_000, 5_000_000));
    board.nets[1].pad_ids.push(4);
    let grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    let barrier = ripup_barrier();
    drc.add_segment(barrier.clone());
    let tap_ports = build_tap_ports(&board, &grid, &mut drc);
    let constraints = ripup_constraints(&board, false);
    let mut metal = MetalBackend::new().ok();
    let stats = run_window_optimizer(
        &board,
        &grid,
        &mut drc,
        &tap_ports,
        &constraints,
        metal.as_mut(),
        &WindowOptConfig::default(),
        &[],
        &policy_api::HeuristicWindowRanker,
    );
    assert_eq!(stats.windows_accepted, 0, "{stats:?}");
    assert_eq!(seg_count(&drc, &barrier), 1);
    assert_eq!(
        crate::geometry::connectivity::net_pad_components(&board, &drc, 2).len(),
        1
    );
}
