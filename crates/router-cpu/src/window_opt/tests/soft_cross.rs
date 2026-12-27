use super::*;
use crate::geometry::connectivity::{ContactMode, NetPartition};
use std::collections::HashSet;

fn small_pad(id: usize, net_id: u32, x_nm: i64, y_nm: i64, layer_mask: u64, tht: bool) -> PadIR {
    PadIR {
        id,
        reference: format!("P{id}"),
        pad_num: "1".to_string(),
        net_id,
        x_nm,
        y_nm,
        layer_mask,
        shape: PadShape::Circle,
        hx_nm: 100_000,
        hy_nm: 100_000,
        corner_r_nm: 0,
        angle_deg: 0.0,
        is_through_hole: tht,
        drill_nm: if tht { 100_000 } else { 0 },
        bound_r_nm: 100_000,
        local_clearance_nm: 0,
    }
}

fn add_net(board: &mut grid_core::BoardIR, id: u32, name: &str, pad_ids: Vec<usize>) {
    board.nets.push(NetIR {
        id,
        name: name.to_string(),
        class_id: 0,
        width_nm: 200_000,
        clearance_nm: 200_000,
        via_def_idx: 0,
        pad_ids,
    });
}

#[test]
fn crossing_diagnostics_separate_zero_blockers_from_over_budget() {
    let mut board = make_board(false);
    board.nets.truncate(1);
    board.pads.truncate(2);
    board.pads[0].x_nm = 2_000_000;
    board.pads[1].x_nm = 8_000_000;
    add_net(&mut board, 2, "B", vec![2, 3]);
    add_net(&mut board, 3, "C", vec![4, 5]);
    board.pads.extend([
        small_pad(2, 2, 4_000_000, 1_000_000, 0b11, true),
        small_pad(3, 2, 4_000_000, 9_000_000, 0b11, true),
        small_pad(4, 3, 5_000_000, 1_000_000, 0b11, true),
        small_pad(5, 3, 5_000_000, 9_000_000, 0b11, true),
    ]);
    let grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    let constraints = CompiledConstraints::empty(&board);
    let hot = candidates::HotWindow {
        window_id: 0,
        kind: "open".to_string(),
        net_id: 1,
        src_pad_ids: vec![0],
        dst_pad_ids: vec![1],
        roi_cells: (0, 0, 39, 39),
        feature: policy_api::WindowFeature {
            window_id: 0,
            kind: "open".to_string(),
            open_count: 1,
            thermal_risk: 0,
            plane_cut_mm: 0.0,
            crosstalk_3w_mm: 0.0,
            cell_count: 0,
            priority_hint: 0.0,
        },
    };
    let mut stats = WindowOptStats::default();
    let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    let mut best = evaluate_board_oracle(&board, &mut drc, &constraints);
    let protected = HashSet::new();
    let cache = oracle::WindowOracle::new(&board, &drc);
    let ctx = WindowCtx {
        board: &board,
        grid: &grid,
        tap_ports: &[],
        constraints: &constraints,
        allow_via_in_pad: false,
        alternate_bend: false,
        window_pin_vias: false,
        window_soft_cross: false,
        window_merge_chains: false,
        window_v2: Some(&cache),
        t0: Instant::now(),
        max_elapsed_ms: 10_000,
    };
    let cand = seg(1, (2_000_000, 5_000_000), (8_000_000, 5_000_000));
    assert!(!super::super::crossing::Crossing {
        ctx,
        hot: &hot,
        protected: &protected,
        stats: &mut stats,
        scratch: &mut scratch,
        best_score: &mut best,
    }
    .reroute(&mut drc, None, std::slice::from_ref(&cand), &[]));
    assert_eq!(stats.shove_diagnostics["crossing_zero_blockers"], 1);
    assert_eq!(stats.rejects.blocker_limit, 1);

    let five = [
        seg(2, (3_800_000, 1_000_000), (3_800_000, 9_000_000)),
        seg(2, (4_300_000, 1_000_000), (4_300_000, 9_000_000)),
        seg(2, (4_800_000, 1_000_000), (4_800_000, 9_000_000)),
        seg(3, (5_300_000, 1_000_000), (5_300_000, 9_000_000)),
        seg(3, (5_800_000, 1_000_000), (5_800_000, 9_000_000)),
    ];
    let ids: Vec<_> = five.iter().map(|s| drc.add_segment(s.clone())).collect();
    assert!(!super::super::crossing::Crossing {
        ctx,
        hot: &hot,
        protected: &protected,
        stats: &mut stats,
        scratch: &mut scratch,
        best_score: &mut best,
    }
    .reroute(&mut drc, None, std::slice::from_ref(&cand), &[]));
    assert_eq!(stats.shove_diagnostics["crossing_over_budget"], 1);
    assert_eq!(stats.shove_diagnostics["crossing_over_budget_segs"], 5);
    assert_eq!(stats.shove_diagnostics["crossing_over_budget_nets"], 2);
    assert_eq!(stats.rejects.blocker_limit, 2);

    for id in ids.into_iter().skip(1) {
        drc.remove_segment(id);
    }
    let cache = oracle::WindowOracle::new(&board, &drc);
    let mut best = evaluate_board_oracle(&board, &mut drc, &constraints);
    let ports = build_tap_ports(&board, &grid, &mut drc);
    let ctx = WindowCtx {
        tap_ports: &ports,
        window_v2: Some(&cache),
        ..ctx
    };
    assert!(super::super::crossing::Crossing {
        ctx,
        hot: &hot,
        protected: &protected,
        stats: &mut stats,
        scratch: &mut scratch,
        best_score: &mut best,
    }
    .reroute(&mut drc, None, &[cand], &[]));
    assert_eq!(stats.shove_diagnostics["crossing_attempted"], 1);
    assert_eq!(stats.shove_diagnostics["crossing_attempted_nets"], 1);
    assert_eq!(stats.shove_diagnostics["crossing_accepted_nets"], 1);
    assert!(drc.check_all().is_empty());
}

fn six_track_wall_board() -> (grid_core::BoardIR, RoutingGrid, CompiledConstraints) {
    let mut board = make_board(false);
    board.outline_nm = vec![
        (0, 0),
        (12_000_000, 0),
        (12_000_000, 10_000_000),
        (0, 10_000_000),
    ];
    board.bbox_nm = (0, 0, 12_000_000, 10_000_000);
    board.nets.truncate(1);
    board.pads.truncate(2);
    board.pads[0].x_nm = 1_500_000;
    board.pads[0].y_nm = 5_000_000;
    board.pads[1].x_nm = 10_500_000;
    board.pads[1].y_nm = 5_000_000;
    for i in 0..6 {
        let x = 3_500_000 + i * 1_000_000;
        let pid = board.pads.len();
        add_net(
            &mut board,
            2 + i as u32,
            &format!("W{i}"),
            vec![pid, pid + 1],
        );
        board
            .pads
            .push(small_pad(pid, 2 + i as u32, x, 2_750_000, 0b01, false));
        board
            .pads
            .push(small_pad(pid + 1, 2 + i as u32, x, 9_250_000, 0b01, false));
    }
    let pid = board.pads.len();
    add_net(&mut board, 8, "DETOUR", vec![pid, pid + 1]);
    board
        .pads
        .push(small_pad(pid, 8, 6_000_000, 750_000, 0b11, true));
    board
        .pads
        .push(small_pad(pid + 1, 8, 6_000_000, 2_250_000, 0b11, true));
    let grid = RoutingGrid::build(&board, 250_000);
    let mut constraints = CompiledConstraints::empty(&board);
    constraints.active = true;
    for nc in &mut constraints.net_constraints {
        nc.allowed_layer_mask = 0b01;
    }
    constraints.net_constraints[7].allowed_layer_mask = 0b11;
    (board, grid, constraints)
}

fn populate_six_track_wall(drc: &mut DrcEngine<'_>) {
    for i in 0..6 {
        let x = 3_500_000 + i * 1_000_000;
        drc.add_segment(seg(2 + i as u32, (x, 2_750_000), (x, 9_250_000)));
    }
    drc.add_segment(seg(8, (6_000_000, 750_000), (6_000_000, 2_250_000)));
}

#[test]
fn soft_cross_prefers_single_blocker_detour_over_six_track_wall() {
    for use_metal in [false, true] {
        let (board, grid, constraints) = six_track_wall_board();
        let mut drc = DrcEngine::new(&board);
        populate_six_track_wall(&mut drc);
        assert!(drc.check_all().is_empty());
        let ports = build_tap_ports(&board, &grid, &mut drc);
        let mut metal = use_metal.then(|| MetalBackend::new().ok()).flatten();
        let off = run_window_optimizer(
            &board,
            &grid,
            &mut drc,
            &ports,
            &constraints,
            metal.as_mut(),
            &WindowOptConfig {
                window_v2: true,
                window_soft_cross: false,
                ..Default::default()
            },
            &[],
            &policy_api::HeuristicWindowRanker,
        );
        assert_eq!(off.windows_accepted, 0, "use_metal={use_metal} {off:?}");
        assert!(
            off.shove_diagnostics
                .get("crossing_over_budget")
                .copied()
                .unwrap_or(0)
                >= 1,
            "use_metal={use_metal} {off:?}"
        );

        let mut drc = DrcEngine::new(&board);
        populate_six_track_wall(&mut drc);
        let ports = build_tap_ports(&board, &grid, &mut drc);
        let before_parts: Vec<_> = (2..=8)
            .map(|nid| (nid, NetPartition::of(&board, &drc, nid, ContactMode::Exact)))
            .collect();
        let on = run_window_optimizer(
            &board,
            &grid,
            &mut drc,
            &ports,
            &constraints,
            metal.as_mut(),
            &WindowOptConfig {
                window_v2: true,
                window_soft_cross: true,
                ..Default::default()
            },
            &[],
            &policy_api::HeuristicWindowRanker,
        );
        assert!(on.windows_accepted >= 1, "use_metal={use_metal} {on:?}");
        assert_eq!(
            on.after_score.unwrap().open_components,
            0,
            "use_metal={use_metal} {on:?}"
        );
        assert!(
            on.shove_diagnostics
                .get("crossing_accepted_nets")
                .copied()
                .unwrap_or(0)
                >= 1,
            "use_metal={use_metal} {on:?}"
        );
        assert!(drc.check_all().is_empty());
        for (nid, before) in before_parts {
            assert_eq!(
                NetPartition::of(&board, &drc, nid, ContactMode::Exact),
                before,
                "displaced net {nid} partition changed"
            );
        }
    }
}

#[test]
fn soft_cross_keeps_protected_copper_hard_blocked() {
    let mut board = make_board(false);
    board.outline_nm = vec![
        (0, 0),
        (10_000_000, 0),
        (10_000_000, 12_000_000),
        (0, 12_000_000),
    ];
    board.bbox_nm = (0, 0, 10_000_000, 12_000_000);
    board.pads[0].x_nm = 2_500_000;
    board.pads[1].x_nm = 7_500_000;
    board.nets[1].name = "MCLK".into();
    board.pads[2] = small_pad(2, 2, 5_000_000, 600_000, 0b01, false);
    board
        .pads
        .push(small_pad(3, 2, 5_000_000, 6_300_000, 0b01, false));
    board.nets[1].pad_ids = vec![2, 3];
    add_net(&mut board, 3, "SIG3", vec![4, 5]);
    board.pads.push(pad(4, 3, 5_000_000, 7_250_000));
    board.pads.push(pad(5, 3, 5_000_000, 11_000_000));
    let mut drc = DrcEngine::new(&board);
    let mclk_barrier = seg(2, (5_000_000, 600_000), (5_000_000, 6_300_000));
    drc.add_segment(mclk_barrier.clone());
    drc.add_segment(seg(3, (5_000_000, 7_250_000), (5_000_000, 11_000_000)));
    assert!(drc.check_all().is_empty());
    let grid = RoutingGrid::build(&board, 250_000);
    let ports = build_tap_ports(&board, &grid, &mut drc);
    let mut constraints = CompiledConstraints::empty(&board);
    constraints.active = true;
    constraints.net_constraints[0].allowed_layer_mask = 0b01;
    constraints.net_constraints[1].allowed_layer_mask = 0b01;
    constraints.net_constraints[2].allowed_layer_mask = 0b11;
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
            window_guard_pairs: true,
            window_soft_cross: true,
            ..Default::default()
        },
        &[],
        &policy_api::HeuristicWindowRanker,
    );
    assert!(stats.windows_accepted >= 1, "{stats:?}");
    assert_eq!(stats.after_score.unwrap().open_components, 0, "{stats:?}");
    assert_eq!(seg_count(&drc, &mclk_barrier), 1);
    assert_eq!(
        drc.segs.iter().flatten().filter(|s| s.net_id == 2).count(),
        1
    );
    assert!(!drc.vias.iter().flatten().any(|v| v.net_id == 2));
    assert!(drc.check_all().is_empty());
}
