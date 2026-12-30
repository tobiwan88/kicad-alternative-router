use super::test_fixtures::{assert_clean_connected, board_2l, net, pad, seg, via};
use super::{polish_2l_layer_swaps, Swap2lCtx};
use crate::geometry::commit_geometry;
use crate::post::is_via_in_smd_pad;
use crate::tasks::build_tap_ports;
use crate::types::AStarScratch;
use drc_check::DrcEngine;
use grid_core::{BoardIR, CompiledConstraints, KeepoutIR, RoutingGrid, ViaIR};
use std::collections::HashSet;

fn fcu_keepout(x0: i64, y0: i64, x1: i64, y1: i64) -> KeepoutIR {
    KeepoutIR {
        layer_mask: 0b01,
        polygon_nm: vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)],
        holes_nm: vec![],
        circle: None,
        bbox_nm: (x0, y0, x1, y1),
        clearance_nm: 0,
        block_tracks: true,
        block_vias: false,
        is_board_cutout: false,
    }
}

fn vip_fixture() -> BoardIR {
    let nets = vec![net(1, "SIG", vec![0, 1])];
    let mut p0 = pad(0, 1, 2_000_000, 2_500_000, 0b01);
    let mut p1 = pad(1, 1, 8_000_000, 2_500_000, 0b01);
    p0.hx_nm = 150_000;
    p0.hy_nm = 150_000;
    p0.bound_r_nm = 150_000;
    p1.hx_nm = 150_000;
    p1.hy_nm = 150_000;
    p1.bound_r_nm = 150_000;
    let mut board = board_2l(10_000_000, 5_000_000, nets, vec![p0, p1]);
    // Wall off F.Cu outside the two SMD pad centers and a central pocket so only via-in-pad can exit.
    board.keepouts = vec![
        fcu_keepout(0, 0, 1_850_000, 5_000_000),
        fcu_keepout(2_150_000, 0, 4_500_000, 5_000_000),
        fcu_keepout(6_500_000, 0, 7_850_000, 5_000_000),
        fcu_keepout(8_150_000, 0, 10_000_000, 5_000_000),
        fcu_keepout(1_850_000, 0, 2_150_000, 2_350_000),
        fcu_keepout(1_850_000, 2_650_000, 2_150_000, 5_000_000),
        fcu_keepout(7_850_000, 0, 8_150_000, 2_350_000),
        fcu_keepout(7_850_000, 2_650_000, 8_150_000, 5_000_000),
    ];
    board
}

fn init_four_via_route(drc: &mut DrcEngine) {
    let segs = vec![
        seg(1, 1, (2_000_000, 2_500_000), (5_000_000, 2_500_000)),
        seg(1, 0, (5_000_000, 2_500_000), (6_000_000, 2_500_000)),
        seg(1, 1, (6_000_000, 2_500_000), (8_000_000, 2_500_000)),
    ];
    let vias = vec![
        via(1, 2_000_000, 2_500_000),
        via(1, 5_000_000, 2_500_000),
        via(1, 6_000_000, 2_500_000),
        via(1, 8_000_000, 2_500_000),
    ];
    commit_geometry(drc, &segs, &vias);
}

fn run_polish(
    board: &BoardIR,
    drc: &mut DrcEngine,
    constraints: &CompiledConstraints,
    allow_via_in_pad: bool,
) -> usize {
    let grid = RoutingGrid::build(board, 250_000);
    let ports = build_tap_ports(board, &grid, drc);
    let exempt = HashSet::new();
    let ctx = Swap2lCtx {
        board,
        grid: &grid,
        tap_ports: &ports,
        constraints,
        exempt_nets: &exempt,
        smd_via_pen: 0,
        allow_via_in_pad,
    };
    let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    polish_2l_layer_swaps(&ctx, drc, &mut scratch)
}

#[test]
fn fallback_via_in_smd_pad_gated_by_allow_via_in_pad() {
    let board = vip_fixture();
    let constraints = CompiledConstraints::empty(&board);

    let mut drc_off = DrcEngine::new(&board);
    init_four_via_route(&mut drc_off);
    assert_clean_connected(&board, &mut drc_off);
    let before_segs = format!("{:?}", drc_off.segs);
    let before_vias = format!("{:?}", drc_off.vias);
    assert_eq!(run_polish(&board, &mut drc_off, &constraints, false), 0);
    assert_eq!(format!("{:?}", drc_off.segs), before_segs);
    assert_eq!(format!("{:?}", drc_off.vias), before_vias);

    let mut drc_on = DrcEngine::new(&board);
    init_four_via_route(&mut drc_on);
    let saved = run_polish(&board, &mut drc_on, &constraints, true);
    assert!(saved > 0);
    assert!(drc_on.vias.iter().flatten().count() < 4);
    assert!(drc_on.vias.iter().flatten().any(|v| is_via_in_smd_pad(
        &board,
        v.x_nm,
        v.y_nm,
        v.diameter_nm
    )));
    assert_clean_connected(&board, &mut drc_on);
}

#[test]
fn fallback_rejects_via_forbidden_budget_and_non_through_def() {
    let board = vip_fixture();
    let mut forbidden = CompiledConstraints::empty(&board);
    forbidden.via_forbidden = vec![true];
    let mut drc = DrcEngine::new(&board);
    init_four_via_route(&mut drc);
    assert_eq!(run_polish(&board, &mut drc, &forbidden, true), 0);

    let mut capped = CompiledConstraints::empty(&board);
    capped.net_constraints[0].max_vias = Some(1);
    let mut drc_cap = DrcEngine::new(&board);
    init_four_via_route(&mut drc_cap);
    assert_eq!(run_polish(&board, &mut drc_cap, &capped, true), 0);

    let mut non_through = vip_fixture();
    non_through.via_defs[0].layers = vec!["F.Cu".to_string()];
    let c_nt = CompiledConstraints::empty(&non_through);
    let mut drc_nt = DrcEngine::new(&non_through);
    init_four_via_route(&mut drc_nt);
    assert_eq!(run_polish(&non_through, &mut drc_nt, &c_nt, true), 0);
}

#[test]
fn fallback_rejects_coincident_fixed_blind_via() {
    let mut board = vip_fixture();
    board.fixed_vias.push(ViaIR {
        net_id: 1,
        x_nm: 2_000_000,
        y_nm: 2_500_000,
        diameter_nm: 500_000,
        drill_nm: 250_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 0,
    });
    let constraints = CompiledConstraints::empty(&board);
    let mut drc = DrcEngine::new(&board);
    commit_geometry(
        &mut drc,
        &[
            seg(1, 1, (2_000_000, 2_500_000), (5_000_000, 2_500_000)),
            seg(1, 0, (5_000_000, 2_500_000), (6_000_000, 2_500_000)),
            seg(1, 1, (6_000_000, 2_500_000), (8_000_000, 2_500_000)),
        ],
        &[
            via(1, 5_000_000, 2_500_000),
            via(1, 6_000_000, 2_500_000),
            via(1, 8_000_000, 2_500_000),
        ],
    );
    assert_eq!(run_polish(&board, &mut drc, &constraints, true), 0);
    assert_eq!(drc.vias[drc.fixed_via_count..].iter().flatten().count(), 3);
}
