use super::*;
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

#[test]
fn open_ripup_closes_fenced_open_net_and_keeps_blocker_connected() {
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

#[test]
fn open_ripup_rolls_back_atomically_when_blocker_unroutable() {
    let board = ripup_board(2_000_000, 8_000_000);
    let grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    let barrier = ripup_barrier();
    drc.add_segment(barrier.clone());
    let tap_ports = build_tap_ports(&board, &grid, &mut drc);
    let constraints = ripup_constraints(&board, false);
    let before_segs = drc.segs.iter().flatten().count();
    let before_vias = drc.vias.iter().flatten().count();
    let before_slots = format!("{:?}", drc.segs);
    let before_via_slots = format!("{:?}", drc.vias);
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
        format!("{:?}", drc.segs),
        before_slots,
        "segment slots exact after rejection"
    );
    assert_eq!(
        format!("{:?}", drc.vias),
        before_via_slots,
        "via slots exact after rejection"
    );
    assert_eq!(
        drc.segs.iter().flatten().filter(|s| s.net_id == 1).count(),
        0,
        "candidate copper rolled back"
    );
    assert!(drc.check_all().is_empty());
}

#[test]
fn open_ripup_rejects_displaced_interior_branch_disconnect() {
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

#[test]
fn t49_crossing_falls_back_to_segment_reroute() {
    check_clock_crossing(false);
}

#[test]
fn guarded_window_keeps_original_clock_barrier() {
    check_clock_crossing(true);
}

fn check_clock_crossing(window_guard_pairs: bool) {
    let mut board = ripup_board(4_000_000, 6_000_000);
    board.nets[1].name = "MCLK".into();
    let grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    drc.add_segment(ripup_barrier());
    let ports = build_tap_ports(&board, &grid, &mut drc);
    let mut metal = MetalBackend::new().ok();
    let stats = run_window_optimizer(
        &board,
        &grid,
        &mut drc,
        &ports,
        &ripup_constraints(&board, true),
        metal.as_mut(),
        &WindowOptConfig {
            window_guard_pairs,
            window_v2: true,
            ..Default::default()
        },
        &[],
        &policy_api::HeuristicWindowRanker,
    );
    if window_guard_pairs {
        assert_eq!(seg_count(&drc, &ripup_barrier()), 1);
        assert_eq!(
            drc.segs.iter().flatten().filter(|s| s.net_id == 2).count(),
            1
        );
        assert!(!drc.vias.iter().flatten().any(|v| v.net_id == 2));
    } else {
        assert_eq!(stats.after_score.unwrap().open_components, 0, "{stats:?}");
    }
    assert!(drc.check_all().is_empty());
}
