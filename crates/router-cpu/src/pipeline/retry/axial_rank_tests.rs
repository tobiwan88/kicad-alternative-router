use super::{
    axial,
    axial_tests::leads,
    cage::{collect_targets, BlockerSeed},
    roi::RepairPair,
    route::LocalRouteCtx,
};
use crate::{
    config::RouterConfig,
    escape::tests::{board, qfn, segment},
    plane::make_pair_task,
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{CompiledConstraints, RoutingGrid, ViaIR};

fn ranking_board() -> grid_core::BoardIR {
    let mut b = leads();
    for id in 3..=8 {
        let mut other = b.nets[1].clone();
        other.id = id;
        other.name = format!("other{id}");
        other.pad_ids.clear();
        b.nets.push(other);
    }
    b
}

#[test]
fn six_destination_blockers_do_not_hide_the_source_escape() {
    let b = ranking_board();
    let g = RoutingGrid::build(&b, 75_000);
    let mut d = DrcEngine::new(&b);
    let mut cfg = RouterConfig::default();
    cfg.phase6.qfn_repair = true;
    let ctx = LocalRouteCtx {
        board: &b,
        cfg: &cfg,
        constraints: &CompiledConstraints::empty(&b),
        via_cost: 500,
        main: Some((&g, &[])),
    };
    let task = make_pair_task(&b, 1, 100_000, (0, 1, 2_000_000));
    let mut seed = |net_id, pad_id, x| BlockerSeed {
        net_id,
        pad_id,
        min_dist_nm: if pad_id == 0 { 200_000 } else { 100_000 },
        seg_ids: vec![d.add_segment(segment(net_id, 0, (x, 4_000_000), (x, 6_000_000)))],
        via_ids: Default::default(),
    };
    let mut seeds: Vec<_> = (3..=8)
        .map(|n| seed(n, 1, 7_000_000 + i64::from(n) * 150_000))
        .collect();
    seeds.push(seed(2, 0, 5_600_000));
    let before = format!("{:?}", d.segs);
    for _ in 0..2 {
        let ranked = axial::rank_trials(&ctx, &mut d, &task, &seeds, 1);
        assert_eq!(ranked.len(), 1);
        assert_eq!(ranked[0].1.len(), 1);
        assert_eq!(ranked[0].1[0].net_id, 2);
        assert_eq!(format!("{:?}", d.segs), before);
    }
}

#[test]
fn closer_non_array_pads_do_not_hide_an_open_lead() {
    let mut pads = qfn(6, 800_000, 400_000, (100_000, 400_000));
    pads.truncate(25);
    let mut third = pads[24].clone();
    third.x_nm += 1_000_000;
    pads.push(third);
    let b = board(4, (500_000, 250_000), pads);
    let c = CompiledConstraints::empty(&b);
    let d = DrcEngine::new(&b);
    let pair = |only| {
        let t = collect_targets(&b, &c, &d, only)
            .into_iter()
            .find(|t| t.2 == 1)
            .unwrap();
        (t.4, t.5)
    };
    assert_eq!(pair(false), (24, 25));
    assert_eq!(pair(true), (0, 24));
}

fn via(net_id: u32, x_nm: i64, y_nm: i64) -> ViaIR {
    ViaIR {
        net_id,
        x_nm,
        y_nm,
        diameter_nm: 500_000,
        drill_nm: 250_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 1,
    }
}

#[test]
fn own_pad_via_rejected_even_on_large_exposed_pad() {
    let mut b = leads();
    b.pads.truncate(2);
    b.nets.truncate(1);
    let p = &mut b.pads[0];
    p.hx_nm = 1_100_000;
    p.hy_nm = 1_100_000;
    p.bound_r_nm = 1_560_000;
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
    let mut tx = DrcTxn::begin(&mut d);
    let result = super::escape_tx::add_validated(
        &ctx,
        &mut tx,
        1,
        vec![],
        vec![via(1, 5_000_000, 5_000_000)],
    );
    assert_eq!(result, Err("pad_overlap"));
    assert!(tx.query().vias.is_empty());
}

#[test]
fn via_removal_reveals_exits_beyond_a_full_quadrant_quota() {
    let b = ranking_board();
    let mut d = DrcEngine::new(&b);
    let g = RoutingGrid::build(&b, 50_000);
    let cfg = RouterConfig::default();
    let ctx = LocalRouteCtx {
        board: &b,
        cfg: &cfg,
        constraints: &CompiledConstraints::empty(&b),
        via_cost: 500,
        main: Some((&g, &[])),
    };
    let task = make_pair_task(&b, 1, 100_000, (0, 1, 2_000_000));
    let mut seed = |net_id, x| BlockerSeed {
        net_id,
        pad_id: 0,
        min_dist_nm: 0,
        seg_ids: vec![],
        via_ids: [d.add_via(via(net_id, x, 4_600_000))].into(),
    };
    let seeds = [seed(3, 8_000_000), seed(2, 6_300_000)];
    let before = format!("{:?}", d.vias);
    let mut ports = Vec::new();
    let target = RepairPair::Target(None);
    axial::append(&g, &mut d, &task, &b.pads[0], &mut ports, target);
    assert_eq!(ports.len(), 16);
    let ranked = axial::rank_trials(&ctx, &mut d, &task, &seeds, 1);
    assert_eq!(ranked[0].1[0].net_id, 2);
    assert_eq!(format!("{:?}", d.vias), before);
}

#[test]
fn reconnect_keeps_short_exits_and_adds_longer_legal_ones() {
    let b = leads();
    let mut d = DrcEngine::new(&b);
    let g = RoutingGrid::build(&b, 50_000);
    let task = make_pair_task(&b, 1, 100_000, (0, 1, 2_000_000));
    let pad = &b.pads[0];
    let mut exits = |pair| {
        let mut ports = Vec::new();
        axial::append(&g, &mut d, &task, pad, &mut ports, pair);
        let mut quadrants = [0; 4];
        for port in &ports {
            let (x, y) = g.cell_to_nm(port.gx, port.gy);
            let q = 2 * usize::from(x > pad.x_nm) + usize::from(y > pad.y_nm);
            quadrants[q] += 1;
            let leg = segment(1, 0, (pad.x_nm, pad.y_nm), (x, y));
            for s in crate::geometry::bend::split(leg, true) {
                assert!(d.is_segment_legal(&s, None));
            }
        }
        (ports, quadrants)
    };
    let (short, counts) = exits(RepairPair::Target(None));
    assert_eq!(counts, [4; 4]);
    let (long, counts) = exits(RepairPair::Reconnect);
    assert_eq!(counts, [16; 4]);
    assert!(short
        .iter()
        .all(|p| long.iter().any(|q| (p.gx, p.gy) == (q.gx, q.gy))));
}
