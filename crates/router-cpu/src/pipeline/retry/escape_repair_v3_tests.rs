use super::{
    escape_repair::run_escape_repair,
    escape_step::{route_pair_step, Step},
    mask::{apply_avoid_zones, AvoidZone},
    route::{search_main_grid, LocalRouteCtx},
};
use crate::{
    config::RouterConfig,
    escape::tests::{ball_grid, board, segment},
    geometry::connectivity::{ContactMode, NetPartition},
    plane::make_pair_task,
    tasks::{build_fixed_connectivity, build_tap_ports, build_tasks},
    types::AStarScratch,
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{BoardIR, CompiledConstraints, KeepoutIR, NetId, PadIR, RoutingGrid, ViaIR};
use std::collections::BTreeMap;

fn pad(n: NetId, x: i64, y: i64) -> PadIR {
    let mut p = ball_grid(1, 0, 200_000).remove(0);
    (p.net_id, p.x_nm, p.y_nm, p.layer_mask) = (n, x, y, 1);
    p
}

fn part(b: &BoardIR, d: &DrcEngine, n: NetId) -> usize {
    NetPartition::of(b, d, n, ContactMode::Exact).len()
}

#[test]
fn pad_edge_voronoi_protects_400um_pitch_elongated_neighbor() {
    let mut pads = ball_grid(2, 4_000_000, 100_000);
    for (i, x) in [4_000_000, 4_400_000].into_iter().enumerate() {
        pads[i].x_nm = x;
        pads[i].y_nm = 4_000_000;
        pads[i].shape = grid_core::PadShape::Obb;
        pads[i].hx_nm = 100_000;
        pads[i].hy_nm = 440_000;
        pads[i].corner_r_nm = 0;
        pads[i].angle_deg = 0.0;
        pads[i].bound_r_nm = 460_000;
        pads[i].layer_mask = 1;
    }
    let b = board(2, (500_000, 250_000), pads);
    let mut g = RoutingGrid::build_roi(&b, (3_000_000, 3_000_000), 50_000, 60, 40, 10_000).unwrap();
    apply_avoid_zones(
        &b,
        &mut g,
        [0, 0],
        &[AvoidZone {
            pad_id: 1,
            radius_nm: 450_000,
        }],
    );
    let (nx, ny) = g.nm_to_cell_clamped(4_650_000, 4_000_000);
    let (ox, oy) = g.nm_to_cell_clamped(4_000_000, 4_000_000);
    let (hx, hy) = g.nm_to_cell_clamped(3_850_000, 4_000_000);
    let (tx, ty) = g.nm_to_cell_clamped(4_400_000, 4_800_000);
    let (otx, oty) = g.nm_to_cell_clamped(4_000_000, 4_800_000);
    assert!(g.is_blocked(nx, ny, 0) && g.is_via_blocked(nx, ny));
    assert!(!g.is_blocked(nx, ny, 1));
    assert!(!g.is_blocked(ox, oy, 0) && !g.is_blocked(hx, hy, 0));
    assert!(g.is_blocked(tx, ty, 0) && g.is_via_blocked(tx, ty) && !g.is_blocked(tx, ty, 1));
    assert!(!g.is_blocked(otx, oty, 0));
}

#[test]
fn six_pad_blocker_reconnects_all_five_edges() {
    let ys = [
        1_000_000, 2_800_000, 4_600_000, 6_400_000, 8_200_000, 10_000_000,
    ];
    let mut pads = vec![pad(1, 5_000_000, 5_500_000), pad(1, 8_000_000, 5_500_000)];
    pads.extend(ys.iter().map(|&y| pad(2, 5_800_000, y)));
    let mut b = board(2, (500_000, 250_000), pads);
    b.nets[0].name = "signal".into();
    b.nets[1].name = "blk6".into();
    let h = b.bbox_nm.3;
    b.keepouts.push(KeepoutIR {
        layer_mask: 2,
        block_tracks: true,
        block_vias: true,
        polygon_nm: vec![
            (6_200_000, 0),
            (6_500_000, 0),
            (6_500_000, h),
            (6_200_000, h),
        ],
        holes_nm: vec![],
        circle: None,
        bbox_nm: (6_200_000, 0, 6_500_000, h),
        is_board_cutout: false,
        clearance_nm: 0,
    });
    let mut d = DrcEngine::new(&b);
    for w in ys.windows(2) {
        d.add_segment(segment(2, 0, (5_800_000, w[0]), (5_800_000, w[1])));
    }
    d.add_via(ViaIR {
        net_id: 2,
        x_nm: 5_800_000,
        y_nm: 5_500_000,
        diameter_nm: 500_000,
        drill_nm: 250_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 1,
    });
    assert!((part(&b, &d, 1), part(&b, &d, 2)) == (2, 1) && d.check_all().is_empty());
    let (c, cfg) = (CompiledConstraints::empty(&b), RouterConfig::default());
    let (tasks, ..) = build_tasks(&b, &build_fixed_connectivity(&b), &[]);
    let ctx = LocalRouteCtx {
        board: &b,
        cfg: &cfg,
        constraints: &c,
        via_cost: 500,
        main: None,
    };
    let mut rep = BTreeMap::new();
    let rec = run_escape_repair(&ctx, &mut d, &tasks, &mut rep);
    assert!(
        !rec.is_empty() && rep["signal"].contains("evicted=[blk6]"),
        "{rep:?}"
    );
    assert!((part(&b, &d, 1), part(&b, &d, 2)) == (1, 1) && d.check_all().is_empty());
}

#[test]
fn main_scratch_reuse_is_deterministic_across_multiple_fallback_calls() {
    let pads = vec![
        pad(1, 2_000_000, 2_000_000),
        pad(1, 160_000_000, 2_000_000),
        pad(2, 2_000_000, 10_000_000),
        pad(2, 160_000_000, 10_000_000),
    ];
    let b = board(2, (500_000, 250_000), pads);
    let grid = RoutingGrid::build_roi(&b, (0, 0), 1_000_000, 165, 20, 20_000).unwrap();
    let c = CompiledConstraints::empty(&b);
    let cfg = RouterConfig::default();
    let run_pair = |reuse: bool| {
        let mut d = DrcEngine::new(&b);
        let taps = build_tap_ports(&b, &grid, &mut d);
        let ctx = LocalRouteCtx {
            board: &b,
            cfg: &cfg,
            constraints: &c,
            via_cost: 500,
            main: Some((&grid, &taps)),
        };
        let mut shared: Option<AStarScratch> = None;
        for (n, src, dst) in [(1, 0, 1), (2, 2, 3)] {
            let before = NetPartition::of(&b, &d, n, ContactMode::Exact);
            let task = make_pair_task(&b, n, 100_000, (src, dst, 158_000_000));
            let step = Step {
                pair: super::roi::RepairPair::Target(None),
                task: &task,
                dst,
                before: &before,
                avoid: &[],
            };
            let mut tx = DrcTxn::begin(&mut d);
            let mut fresh = None;
            let slot = if reuse { &mut shared } else { &mut fresh };
            let after = route_pair_step(&ctx, &mut tx, &step, slot)
                .0
                .expect("main_grid fallback must route");
            assert_eq!(after.len(), 1);
            tx.commit();
        }
        assert!(d.check_all().is_empty());
        format!("{:?} {:?}", d.segs, d.vias)
    };
    assert_eq!(run_pair(true), run_pair(false));
}

#[test]
fn search_main_grid_reports_zero_visits_when_astar_exits_early() {
    let pads = vec![pad(1, 2_000_000, 2_000_000), pad(1, 6_000_000, 2_000_000)];
    let b = board(2, (500_000, 250_000), pads);
    let grid = RoutingGrid::build_roi(&b, (0, 0), 500_000, 20, 20, 10_000).unwrap();
    let (c, cfg) = (CompiledConstraints::empty(&b), RouterConfig::default());
    let mut d = DrcEngine::new(&b);
    let mut taps = build_tap_ports(&b, &grid, &mut d);
    taps[1].clear();
    let ctx = LocalRouteCtx {
        board: &b,
        cfg: &cfg,
        constraints: &c,
        via_cost: 500,
        main: Some((&grid, &taps)),
    };
    let mut sc = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    sc.next_gen();
    assert!(sc.close(0));
    let mut slot = Some(sc);
    let task = make_pair_task(&b, 1, 100_000, (0, 1, 4_000_000));
    let res = search_main_grid(&ctx, &mut d, &task, true, &mut slot);
    assert_eq!(res.err(), Some(("search_or_drc", 0)));
}
