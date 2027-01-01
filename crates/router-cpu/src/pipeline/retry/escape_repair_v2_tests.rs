use super::{
    cage::{build_blocker_trials, collect_cage_blockers, collect_targets},
    escape_repair::run_escape_repair,
    escape_tx::add_validated,
    route::LocalRouteCtx,
};
use crate::{
    config::RouterConfig,
    escape::tests::{ball_grid, board, segment},
    geometry::connectivity::{ContactMode, NetPartition},
    post::is_via_in_smd_pad,
    tasks::{build_fixed_connectivity, build_tasks},
    window_opt::{connected_mutable_branch, MAX_BRANCH_SEGS},
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{BoardIR, CompiledConstraints, KeepoutIR, NetId, PadIR, ViaIR};
use std::collections::{BTreeMap, HashSet};

fn pad(n: NetId, x: i64, y: i64) -> PadIR {
    let mut p = ball_grid(1, 0, 200_000).remove(0);
    (p.net_id, p.x_nm, p.y_nm, p.layer_mask) = (n, x, y, 1);
    p
}
fn add_ko(b: &mut BoardIR, rects: &[(u64, i64, i64, i64, i64)]) {
    let extra = rects.iter().map(|&(m, x0, y0, x1, y1)| KeepoutIR {
        layer_mask: m,
        block_tracks: true,
        block_vias: true,
        polygon_nm: vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)],
        holes_nm: vec![],
        circle: None,
        bbox_nm: (x0, y0, x1, y1),
        is_board_cutout: false,
        clearance_nm: 0,
    });
    b.keepouts.extend(extra);
}
fn via(net_id: NetId, x_nm: i64, y_nm: i64) -> ViaIR {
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
fn mk_board(pads: Vec<PadIR>, names: &[&str]) -> BoardIR {
    let mut b = board(2, (500_000, 250_000), pads);
    names
        .iter()
        .enumerate()
        .for_each(|(i, n)| b.nets[i].name = (*n).into());
    b
}
fn run(b: &BoardIR, d: &mut DrcEngine) -> (Vec<usize>, BTreeMap<String, String>) {
    let (c, cfg) = (CompiledConstraints::empty(b), RouterConfig::default());
    let (tasks, ..) = build_tasks(b, &build_fixed_connectivity(b), &[]);
    let ctx = LocalRouteCtx {
        board: b,
        cfg: &cfg,
        constraints: &c,
        via_cost: 500,
        main: None,
    };
    let mut rep = BTreeMap::new();
    (run_escape_repair(&ctx, d, &tasks, &mut rep), rep)
}
fn part(b: &BoardIR, d: &DrcEngine, n: NetId) -> usize {
    NetPartition::of(b, d, n, ContactMode::Exact).len()
}
fn cross_board(block_b: bool) -> BoardIR {
    let pads = vec![
        pad(1, 5_000_000, 5_500_000),
        pad(1, 9_000_000, 5_500_000),
        pad(2, 5_800_000, 1_000_000),
        pad(2, 5_800_000, 10_000_000),
        pad(3, 8_200_000, 1_000_000),
        pad(3, 8_200_000, 10_000_000),
    ];
    let mut b = mk_board(pads, &["signal", "blk_a", "blk_b"]);
    let (w, h) = (b.bbox_nm.2, b.bbox_nm.3);
    add_ko(
        &mut b,
        &[
            (2, 6_150_000, 0, 6_450_000, h),
            (2, 7_550_000, 0, 7_850_000, h),
        ],
    );
    if block_b {
        add_ko(
            &mut b,
            &[
                (3, 0, 5_300_000, 4_750_000, 5_700_000),
                (3, 9_250_000, 5_300_000, w, 5_700_000),
                (2, 4_750_000, 5_300_000, 9_250_000, 5_700_000),
            ],
        );
    }
    b
}
fn seed_cross(d: &mut DrcEngine) {
    for (n, x) in [(2, 5_800_000), (3, 8_200_000)] {
        d.add_segment(segment(n, 0, (x, 1_000_000), (x, 10_000_000)));
        d.add_via(via(n, x, 5_500_000));
    }
}
#[test]
fn forbid_smd_allows_tangent_via_but_blocks_smd_pad_hit() {
    let b = mk_board(vec![pad(1, 5_000_000, 5_500_000)], &["signal"]);
    let (c, cfg) = (CompiledConstraints::empty(&b), RouterConfig::default());
    let ctx = LocalRouteCtx {
        board: &b,
        cfg: &cfg,
        constraints: &c,
        via_cost: 500,
        main: None,
    };
    let (hit, tan) = (via(1, 5_250_000, 5_500_000), via(1, 5_300_000, 5_500_000));
    assert!(!cfg.allow_via_in_pad && is_via_in_smd_pad(&b, hit.x_nm, hit.y_nm, hit.diameter_nm));
    assert!(!is_via_in_smd_pad(&b, tan.x_nm, tan.y_nm, tan.diameter_nm));
    let mut d = DrcEngine::new(&b);
    let mut tx = DrcTxn::begin(&mut d);
    assert_eq!(
        add_validated(&ctx, &mut tx, 1, vec![], vec![hit]),
        Err("pad_overlap")
    );
    assert!(add_validated(&ctx, &mut tx, 1, vec![], vec![tan]).is_ok());
    tx.commit();
    assert!(d.vias.iter().flatten().count() == 1 && d.check_all().is_empty());
}
#[test]
fn evicts_and_reconnects_blocker_above_window_branch_cap() {
    let pads = vec![
        pad(1, 5_000_000, 5_500_000),
        pad(1, 8_000_000, 5_500_000),
        pad(2, 5_800_000, 1_000_000),
        pad(2, 5_800_000, 10_000_000),
    ];
    let mut b = mk_board(pads, &["signal", "neigh"]);
    let h = b.bbox_nm.3;
    add_ko(&mut b, &[(2, 6_200_000, 0, 6_500_000, h)]);
    let mut d = DrcEngine::new(&b);
    let mut seed_sid = 0;
    for i in 0..28_i64 {
        let (y0, y1) = (
            1_000_000 + i * 9_000_000 / 28,
            1_000_000 + (i + 1) * 9_000_000 / 28,
        );
        let sid = d.add_segment(segment(2, 0, (5_800_000, y0), (5_800_000, y1)));
        if i == 14 {
            seed_sid = sid;
        }
    }
    let (sids, _) = connected_mutable_branch(&d, 2, &[seed_sid], &HashSet::new());
    assert!(
        sids.len() > MAX_BRANCH_SEGS && sids.len() < 28,
        "{}",
        sids.len()
    );
    assert!((part(&b, &d, 1), part(&b, &d, 2)) == (2, 1) && d.check_all().is_empty());
    let (rec, rep) = run(&b, &mut d);
    assert!(
        !rec.is_empty() && rep["signal"].contains("evicted=[neigh]"),
        "{rep:?}"
    );
    assert!((part(&b, &d, 1), part(&b, &d, 2)) == (1, 1) && d.check_all().is_empty());
}
#[test]
fn cross_endpoint_pair_eviction_closes_two_end_boxed_target() {
    let b = cross_board(false);
    let mut d = DrcEngine::new(&b);
    seed_cross(&mut d);
    assert!(
        (part(&b, &d, 1), part(&b, &d, 2), part(&b, &d, 3)) == (2, 1, 1)
            && d.check_all().is_empty()
    );
    let (rec, rep) = run(&b, &mut d);
    assert!(!rec.is_empty() && d.check_all().is_empty(), "{rep:?}");
    assert_eq!(
        (part(&b, &d, 1), part(&b, &d, 2), part(&b, &d, 3)),
        (1, 1, 1)
    );
    assert!(
        rep["signal"].contains("blk_a") && rep["signal"].contains("blk_b"),
        "{rep:?}"
    );
    let bu = cross_board(true);
    let mut du = DrcEngine::new(&bu);
    seed_cross(&mut du);
    let before = format!("{:?} {:?}", du.segs, du.vias);
    let (rec_u, rep_u) = run(&bu, &mut du);
    assert!(
        rec_u.is_empty() && rep_u["signal"].starts_with("evict_failed"),
        "{rep_u:?}"
    );
    assert_eq!(format!("{:?} {:?}", du.segs, du.vias), before);
}
#[test]
fn keepaway_swap_order_and_fair_budget_work() {
    let bp = cross_board(false);
    let mut dp = DrcEngine::new(&bp);
    seed_cross(&mut dp);
    let seeds = collect_cage_blockers(
        &bp,
        &dp,
        &CompiledConstraints::empty(&bp),
        1,
        [0, 1],
        &HashSet::new(),
    );
    assert!(build_blocker_trials(&seeds, [0, 1], 4)
        .iter()
        .any(|(_, v)| v.len() == 2 && v[0].pad_id != v[1].pad_id));
    let pads10 = (0..10_i64)
        .flat_map(|i| {
            let y = 2_000_000 + i * 2_000_000;
            let (tn, bn) = ((2 * i + 1) as NetId, (2 * i + 2) as NetId);
            [
                pad(tn, 5_000_000, y),
                pad(tn, 8_000_000, y),
                pad(bn, 5_800_000, y - 400_000),
                pad(bn, 5_800_000, y + 400_000),
            ]
        })
        .collect();
    let mut b10 = mk_board(pads10, &[]);
    let w10 = b10.bbox_nm.2;
    for i in 0..10_i64 {
        let y = 2_000_000 + i * 2_000_000;
        add_ko(
            &mut b10,
            &[
                (3, 6_300_000, y - 1_000_000, 6_700_000, y + 1_000_000),
                (3, 0, y + 900_000, w10, y + 1_100_000),
            ],
        );
    }
    let mut d10 = DrcEngine::new(&b10);
    for i in 0..10_i64 {
        let y = 2_000_000 + i * 2_000_000;
        let bn = (2 * i + 2) as NetId;
        d10.add_segment(segment(
            bn,
            0,
            (5_800_000, y - 400_000),
            (5_800_000, y + 400_000),
        ));
    }
    assert_eq!(
        collect_targets(&b10, &CompiledConstraints::empty(&b10), &d10, false).len(),
        10
    );
    let (_, rep10) = run(&b10, &mut d10);
    assert!(
        rep10.len() == 10
            && rep10.values().all(|v| !v.contains("budget=1")
                && !v.contains("trials=0")
                && !v.contains("no_blockers")),
        "{rep10:?}"
    );
    let pads = vec![
        pad(1, 4_500_000, 5_500_000),
        pad(1, 7_100_000, 5_500_000),
        pad(2, 5_800_000, 5_100_000),
        pad(2, 5_800_000, 11_000_000),
    ];
    let mut b = mk_board(pads, &["signal", "blk"]);
    let h = b.bbox_nm.3;
    add_ko(
        &mut b,
        &[
            (3, 5_200_000, 0, 6_400_000, 4_800_000),
            (3, 5_200_000, 4_800_000, 5_400_000, 5_300_000),
            (3, 6_200_000, 4_800_000, 6_400_000, 5_300_000),
            (2, 5_200_000, 4_800_000, 6_400_000, 5_550_000),
            (1, 5_300_000, 5_700_000, 5_400_000, h),
            (1, 6_200_000, 5_700_000, 6_300_000, h),
        ],
    );
    let mut d = DrcEngine::new(&b);
    d.add_segment(segment(
        2,
        0,
        (5_800_000, 5_100_000),
        (5_800_000, 11_000_000),
    ));
    d.add_via(via(2, 5_800_000, 5_850_000));
    d.add_segment(segment(
        2,
        1,
        (5_800_000, 5_850_000),
        (5_800_000, 11_000_000),
    ));
    assert!(d.check_all().is_empty());
    let (rec, rep) = run(&b, &mut d);
    assert!(
        !rec.is_empty() && d.check_all().is_empty() && (part(&b, &d, 1), part(&b, &d, 2)) == (1, 1),
        "{rep:?}"
    );
    assert!(
        rep["signal"].contains("avoid_b connected")
            || rep["signal"].contains("swap_order connected"),
        "{rep:?} segs={:?} vias={:?}",
        d.segs,
        d.vias
    );
}

#[test]
fn main_grid_fallback_enforces_smd_policy_and_rolls_back() {
    use super::escape_step::{route_pair_step, Step};
    use crate::plane::make_pair_task;
    use grid_core::RoutingGrid;
    let mut p1 = pad(1, 160_000_000, 160_000_000);
    p1.layer_mask = 2;
    let pads = vec![
        pad(1, 2_000_000, 2_000_000),
        p1,
        pad(1, 80_000_000, 80_000_000),
    ];
    let mut b = mk_board(pads, &["big"]);
    let (w, h) = (b.bbox_nm.2, b.bbox_nm.3);
    for (x0, y0, x1, y1) in [
        (0, 0, 79_500_000, h),
        (80_500_000, 0, w, h),
        (79_500_000, 0, 80_500_000, 79_500_000),
        (79_500_000, 80_500_000, 80_500_000, h),
    ] {
        b.keepouts.push(KeepoutIR {
            layer_mask: 3,
            block_tracks: false,
            block_vias: true,
            polygon_nm: vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)],
            holes_nm: vec![],
            circle: None,
            bbox_nm: (x0, y0, x1, y1),
            is_board_cutout: false,
            clearance_nm: 0,
        });
    }
    let grid = RoutingGrid::build_roi(&b, (0, 0), 1_000_000, 165, 165, 100_000).unwrap();
    let mut d = DrcEngine::new(&b);
    let taps = crate::tasks::build_tap_ports(&b, &grid, &mut d);
    let before = NetPartition::of(&b, &d, 1, ContactMode::Exact);
    let task = make_pair_task(&b, 1, 100_000, (0, 1, 223_000_000));
    let c = CompiledConstraints::empty(&b);
    let step = Step {
        pair: super::roi::RepairPair::Target(None),
        task: &task,
        dst: 1,
        before: &before,
        avoid: &[],
    };
    for allow_vip in [false, true] {
        let cfg = RouterConfig {
            allow_via_in_pad: allow_vip,
            ..Default::default()
        };
        let ctx = LocalRouteCtx {
            board: &b,
            cfg: &cfg,
            constraints: &c,
            via_cost: 500,
            main: Some((&grid, &taps)),
        };
        let mut tx = DrcTxn::begin(&mut d);
        let res = route_pair_step(&ctx, &mut tx, &step, &mut None).0;
        if !allow_vip {
            let err = res.expect_err("forbid_smd must reject via on pad 2");
            assert!(err.contains("+main:t_val:pad_overlap"), "{err}");
            drop(tx);
            assert!(d.segs.iter().flatten().count() == 0 && d.vias.iter().flatten().count() == 0);
        } else {
            let after = res.expect("allow_via_in_pad must succeed via main_grid");
            assert!(after.len() < before.len(), "{after:?}");
            tx.commit();
            assert!(d.check_all().is_empty() && d.vias.iter().flatten().count() >= 1);
        }
    }
}
