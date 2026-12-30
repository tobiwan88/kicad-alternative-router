use super::test_fixtures::{assert_clean_connected, board_2l, net, pad, seg, via};
use super::{polish_2l_layer_swaps, Swap2lCtx};
use crate::geometry::commit_geometry;
use crate::tasks::build_tap_ports;
use crate::types::AStarScratch;
use drc_check::DrcEngine;
use grid_core::{CompiledConstraints, RoutingGrid};
use std::collections::HashSet;

#[test]
fn swaps_mutual_crossing_tht_and_smd_nets_to_zero_vias() {
    let nets = vec![net(1, "H_SMD", vec![0, 1]), net(2, "V_THT", vec![2, 3])];
    let pads = vec![
        pad(0, 1, 1_500_000, 1_500_000, 0b01),
        pad(1, 1, 8_500_000, 1_500_000, 0b01),
        pad(2, 2, 5_000_000, 600_000, 0b11),
        pad(3, 2, 5_000_000, 2_400_000, 0b11),
    ];
    let board = board_2l(10_000_000, 3_000_000, nets, pads);
    let grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    let ports = build_tap_ports(&board, &grid, &mut drc);
    let constraints = CompiledConstraints::empty(&board);
    let init_segs = vec![
        seg(1, 0, (1_500_000, 1_500_000), (3_750_000, 1_500_000)),
        seg(1, 1, (3_750_000, 1_500_000), (6_250_000, 1_500_000)),
        seg(1, 0, (6_250_000, 1_500_000), (8_500_000, 1_500_000)),
        seg(2, 0, (5_000_000, 600_000), (5_000_000, 2_400_000)),
    ];
    let init_vias = vec![via(1, 3_750_000, 1_500_000), via(1, 6_250_000, 1_500_000)];
    commit_geometry(&mut drc, &init_segs, &init_vias);
    assert_clean_connected(&board, &mut drc);
    let exempt = HashSet::new();
    let ctx = Swap2lCtx {
        board: &board,
        grid: &grid,
        tap_ports: &ports,
        constraints: &constraints,
        exempt_nets: &exempt,
        smd_via_pen: 750,
        allow_via_in_pad: false,
    };
    let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    assert_eq!(polish_2l_layer_swaps(&ctx, &mut drc, &mut scratch), 2);
    assert_eq!(drc.vias.iter().flatten().count(), 0);
    assert_clean_connected(&board, &mut drc);
}

#[test]
fn swaps_single_fcu_trunk_crossing_two_bcu_jumpers_from_four_vias_to_two() {
    let nets = vec![
        net(1, "H1", vec![0, 1]),
        net(2, "H2", vec![2, 3]),
        net(3, "V_TRUNK", vec![4, 5]),
    ];
    let pads = vec![
        pad(0, 1, 600_000, 1_500_000, 0b01),
        pad(1, 1, 9_400_000, 1_500_000, 0b01),
        pad(2, 2, 600_000, 3_500_000, 0b01),
        pad(3, 2, 9_400_000, 3_500_000, 0b01),
        pad(4, 3, 5_000_000, 600_000, 0b01),
        pad(5, 3, 5_000_000, 4_400_000, 0b01),
    ];
    let board = board_2l(10_000_000, 5_000_000, nets, pads);
    let grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    let ports = build_tap_ports(&board, &grid, &mut drc);
    let constraints = CompiledConstraints::empty(&board);
    let init_segs = vec![
        seg(1, 0, (600_000, 1_500_000), (3_750_000, 1_500_000)),
        seg(1, 1, (3_750_000, 1_500_000), (6_250_000, 1_500_000)),
        seg(1, 0, (6_250_000, 1_500_000), (9_400_000, 1_500_000)),
        seg(2, 0, (600_000, 3_500_000), (3_750_000, 3_500_000)),
        seg(2, 1, (3_750_000, 3_500_000), (6_250_000, 3_500_000)),
        seg(2, 0, (6_250_000, 3_500_000), (9_400_000, 3_500_000)),
        seg(3, 0, (5_000_000, 600_000), (5_000_000, 4_400_000)),
    ];
    let init_vias = vec![
        via(1, 3_750_000, 1_500_000),
        via(1, 6_250_000, 1_500_000),
        via(2, 3_750_000, 3_500_000),
        via(2, 6_250_000, 3_500_000),
    ];
    commit_geometry(&mut drc, &init_segs, &init_vias);
    assert_clean_connected(&board, &mut drc);
    let exempt = HashSet::new();
    let ctx = Swap2lCtx {
        board: &board,
        grid: &grid,
        tap_ports: &ports,
        constraints: &constraints,
        exempt_nets: &exempt,
        smd_via_pen: 750,
        allow_via_in_pad: false,
    };
    let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    assert_eq!(polish_2l_layer_swaps(&ctx, &mut drc, &mut scratch), 2);
    assert_eq!(drc.vias.iter().flatten().count(), 2);
    assert!(drc.vias.iter().flatten().all(|v| v.net_id == 3));
    assert_clean_connected(&board, &mut drc);
}
