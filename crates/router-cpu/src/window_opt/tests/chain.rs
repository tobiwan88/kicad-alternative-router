use super::*;
use crate::geometry::connectivity::{ContactMode, NetPartition};

fn corner_board() -> (grid_core::BoardIR, RoutingGrid, CompiledConstraints) {
    let mut board = make_board(false);
    board.pads[0].x_nm = 2_000_000;
    board.pads[0].y_nm = 5_000_000;
    board.pads[1].x_nm = 8_000_000;
    board.pads[1].y_nm = 5_000_000;
    board.pads[2].x_nm = 5_000_000;
    board.pads[2].y_nm = 1_000_000;
    board.pads.push(pad(3, 2, 5_000_000, 9_000_000));
    board.nets[1].pad_ids = vec![2, 3];
    let grid = RoutingGrid::build(&board, 250_000);
    let mut constraints = CompiledConstraints::empty(&board);
    constraints.active = true;
    constraints.net_constraints[0].allowed_layer_mask = 0b01;
    constraints.net_constraints[1].allowed_layer_mask = 0b11;
    (board, grid, constraints)
}

fn populate_corner(drc: &mut DrcEngine<'_>) {
    drc.add_segment(seg(2, (5_000_000, 1_000_000), (5_000_000, 5_000_000)));
    drc.add_segment(seg(2, (5_000_000, 5_000_000), (5_000_000, 9_000_000)));
}

#[test]
fn merge_chains_closes_corner_crossing_and_preserves_partition() {
    let (board, grid, constraints) = corner_board();
    let mut drc = DrcEngine::new(&board);
    populate_corner(&mut drc);
    let ports = build_tap_ports(&board, &grid, &mut drc);
    let off = run_window_optimizer(
        &board,
        &grid,
        &mut drc,
        &ports,
        &constraints,
        None,
        &WindowOptConfig {
            window_v2: true,
            window_merge_chains: false,
            ..Default::default()
        },
        &[],
        &policy_api::HeuristicWindowRanker,
    );
    assert_eq!(off.windows_accepted, 0, "{off:?}");
    assert!(
        off.shove_diagnostics
            .get("ripup_shared_vertex")
            .copied()
            .unwrap_or(0)
            >= 1,
        "{off:?}"
    );
    assert!(
        off.shove_diagnostics
            .get("ripup_endpoint_blocked")
            .copied()
            .unwrap_or(0)
            >= 1,
        "{off:?}"
    );
    assert!(off.rejects.ripup_failed >= 1, "{off:?}");

    for use_metal in [false, true] {
        let mut drc = DrcEngine::new(&board);
        populate_corner(&mut drc);
        let ports = build_tap_ports(&board, &grid, &mut drc);
        let before = NetPartition::of(&board, &drc, 2, ContactMode::Exact);
        let mut metal = use_metal.then(|| MetalBackend::new().ok()).flatten();
        let on = run_window_optimizer(
            &board,
            &grid,
            &mut drc,
            &ports,
            &constraints,
            metal.as_mut(),
            &WindowOptConfig {
                window_v2: true,
                window_merge_chains: true,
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
                .get("ripup_chains_merged")
                .copied()
                .unwrap_or(0)
                >= 1,
            "use_metal={use_metal} {on:?}"
        );
        assert_eq!(
            on.shove_diagnostics
                .get("ripup_endpoint_blocked")
                .copied()
                .unwrap_or(0),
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
        assert_eq!(
            NetPartition::of(&board, &drc, 2, ContactMode::Exact),
            before
        );
    }
}

#[test]
fn local_endpoint_reroute_unblocks_snapped_start_cell() {
    let (board, grid, mut constraints) = corner_board();
    constraints.net_constraints[0].allowed_layer_mask = 0b11;
    let mut drc = DrcEngine::new(&board);
    let blocker = seg(2, (1_000_000, 5_400_000), (3_000_000, 5_400_000));
    drc.add_segment(blocker);
    let orig = seg(1, (2_000_000, 4_900_000), (6_000_000, 5_000_000));
    assert!(drc.is_segment_legal(&orig, None));
    let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    scratch.release_start = true;
    let empty_ports: Vec<Vec<crate::types::TapPort>> = vec![Vec::new(); board.pads.len()];
    let res = foreign::local_endpoint_reroute(
        &board,
        &grid,
        &drc,
        &orig,
        &empty_ports,
        &constraints,
        &mut scratch,
        false,
    );
    let (segs, vias) = res.expect("snapped start cell must be unblocked for local reroute");
    assert!(!segs.is_empty());
    for s in &segs {
        assert!(drc.is_segment_legal(s, None), "illegal segment: {s:?}");
    }
    for v in &vias {
        assert!(drc.is_via_legal(v, None), "illegal via: {v:?}");
    }
}
