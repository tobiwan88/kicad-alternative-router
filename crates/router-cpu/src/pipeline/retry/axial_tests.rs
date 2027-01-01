use super::{axial, cage::collect_targets, roi::RepairPair};
use crate::{
    escape::tests::{ball_grid, board, qfn, segment},
    geometry::{bend, path_to_geometry},
    plane::make_pair_task,
    types::{TapPort, TapShape},
};
use drc_check::DrcEngine;
use grid_core::{BoardIR, CompiledConstraints, PadShape, RoutingGrid};

pub(super) fn leads() -> BoardIR {
    let mut pads = ball_grid(2, 2_000_000, 100_000);
    for (i, p) in pads.iter_mut().enumerate() {
        p.net_id = if i < 2 { 1 } else { 2 };
        p.y_nm = 5_000_000 + if i < 2 { 0 } else { 300_000 };
        p.shape = PadShape::Obb;
        p.hx_nm = 400_000;
        p.hy_nm = 100_000;
        p.bound_r_nm = 412_311;
    }
    board(2, (500_000, 250_000), pads)
}

#[test]
fn qfn_filter_excludes_other_packages_and_prioritizes_the_lead() {
    let b = leads();
    assert!(collect_targets(
        &b,
        &CompiledConstraints::empty(&b),
        &DrcEngine::new(&b),
        true
    )
    .is_empty());
    let b = board(
        4,
        (500_000, 250_000),
        qfn(6, 800_000, 400_000, (100_000, 400_000)),
    );
    let ids = axial::perimeter_leads(&b);
    assert_eq!(ids.len(), 24);
    let targets = collect_targets(
        &b,
        &CompiledConstraints::empty(&b),
        &DrcEngine::new(&b),
        true,
    );
    assert!(!targets.is_empty());
    assert!(targets
        .iter()
        .all(|t| ids.contains(&t.4) && !ids.contains(&t.5)));
}

#[test]
fn axial_landing_avoids_neighbor_in_both_directions() {
    let b = leads();
    let g = RoutingGrid::build_roi(&b, (4_000_000, 4_000_000), 100_000, 41, 21, 10000).unwrap();
    let mut drc = DrcEngine::new(&b);
    let cell = (20, 14, 0);
    for (src, dst) in [(0, 1), (1, 0)] {
        let task = make_pair_task(&b, 1, 100_000, (src, dst, 2_000_000));
        let mut taps = vec![vec![]; b.pads.len()];
        for pid in [src, dst] {
            let pad = &b.pads[pid];
            let line = segment(1, 0, (pad.x_nm, pad.y_nm), g.cell_to_nm(cell.0, cell.1));
            assert!(!drc.is_segment_legal(&line, None));
            taps[pid].push(TapPort {
                shape: TapShape::Axial,
                ..TapPort::plain(cell.0, cell.1, 0, 1_165_685)
            });
        }
        let (s, v) = path_to_geometry(&b, &g, &task, &[cell], &taps, Some(&drc)).unwrap();
        assert_eq!(s.len(), 4);
        assert!(v.is_empty() && s.iter().all(|s| drc.is_segment_legal(s, None)));
        assert_eq!(
            (s[0].ax_nm, s[0].ay_nm),
            (b.pads[src].x_nm, b.pads[src].y_nm)
        );
        assert_eq!(
            (s[3].bx_nm, s[3].by_nm),
            (b.pads[dst].x_nm, b.pads[dst].y_nm)
        );
        assert_eq!(s[0].by_nm, 5_000_000);
        assert_eq!(s[3].ay_nm, 5_000_000);
    }
}

#[test]
fn live_copper_blocks_the_axial_leg_and_keeps_the_other_side() {
    let b = leads();
    let g = RoutingGrid::build(&b, 75_000);
    let task = make_pair_task(&b, 1, 100_000, (0, 1, 2_000_000));
    let p = &b.pads[0];
    let mut d = DrcEngine::new(&b);
    let collect = |d: &mut DrcEngine| {
        let mut taps = vec![];
        axial::append(&g, d, &task, p, &mut taps, RepairPair::Target(None));
        assert!(!taps.is_empty() && taps.len() <= 16);
        taps.into_iter()
            .map(|t| {
                assert_eq!(t.shape, TapShape::Axial);
                let xy = g.cell_to_nm(t.gx, t.gy);
                let legs = bend::split(segment(1, 0, (p.x_nm, p.y_nm), xy), true);
                assert!(legs.iter().all(|s| d.is_segment_legal(s, None)));
                assert_eq!(legs[0].by_nm, p.y_nm);
                assert!(legs[0].bx_nm.abs_diff(p.x_nm) >= 400_000);
                xy
            })
            .collect::<Vec<_>>()
    };
    let before = collect(&mut d);
    assert!(before.iter().any(|pt| pt.0 > p.x_nm));
    let sid = d.add_segment(segment(
        2,
        0,
        (5_600_000, 4_000_000),
        (5_600_000, 6_000_000),
    ));
    assert!(collect(&mut d).iter().all(|pt| pt.0 < p.x_nm));
    d.remove_segment(sid);
    assert_eq!(before, collect(&mut d));
}

#[test]
fn qfn_repair_connects_the_lead_and_leaves_an_unrelated_open_alone() {
    use super::{escape_repair::run_escape_repair, route::LocalRouteCtx};
    use crate::config::RouterConfig;

    let mut pads = qfn(6, 800_000, 400_000, (100_000, 400_000));
    pads.truncate(25);
    pads[24].x_nm = pads[0].x_nm;
    for x in [10_000_000, 12_000_000] {
        let mut p = pads[24].clone();
        p.net_id = 25;
        p.x_nm = x;
        pads.push(p);
    }
    let b = board(2, (500_000, 250_000), pads);
    let tasks = [
        make_pair_task(&b, 1, 100_000, (0, 24, 2_000_000)),
        make_pair_task(&b, 25, 100_000, (25, 26, 2_000_000)),
    ];
    let mut cfg = RouterConfig::default();
    cfg.phase6.qfn_repair = true;
    let ctx = LocalRouteCtx {
        board: &b,
        cfg: &cfg,
        constraints: &CompiledConstraints::empty(&b),
        via_cost: 500,
        main: None,
    };
    let mut d = DrcEngine::new(&b);
    let mut report = Default::default();
    let recovered = run_escape_repair(&ctx, &mut d, &tasks, &mut report);
    assert_eq!(recovered, [0]);
    assert_eq!(report.len(), 1);
    assert_eq!(report["N1"], "direct connected");
    assert!(d.segs.iter().flatten().all(|s| s.net_id == 1));
    assert!(d.vias.is_empty() && d.check_all().is_empty());
}

#[test]
fn an_existing_surface_tap_does_not_consume_an_axial_slot() {
    let b = leads();
    let g = RoutingGrid::build(&b, 50_000);
    let task = make_pair_task(&b, 1, 100_000, (0, 1, 2_000_000));
    let mut d = DrcEngine::new(&b);
    let mut ports = Vec::new();
    let target = RepairPair::Target(None);
    axial::append(&g, &mut d, &task, &b.pads[0], &mut ports, target);
    let first = &ports[0];
    let cell = (first.gx, first.gy, first.layer);
    let mut taps = vec![TapPort::plain(cell.0, cell.1, cell.2, first.tap_dist_nm)];
    axial::append(&g, &mut d, &task, &b.pads[0], &mut taps, target);
    assert_eq!(taps.len(), 17);
    assert!(taps[1..].iter().all(|p| (p.gx, p.gy, p.layer) != cell));
}
