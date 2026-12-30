use super::{escape_repair::run_escape_repair, route::LocalRouteCtx};
use crate::{
    config::RouterConfig,
    escape::tests::{ball_grid, board, segment},
    geometry::connectivity::{ContactMode, NetPartition},
    plane::Islands,
    tasks::{build_fixed_connectivity, build_tasks},
};
use drc_check::DrcEngine;
use grid_core::{
    BoardIR, CompiledConstraints, KeepoutIR, NetIR, NetId, PadIR, PlaneIR, ViaIR, ZoneConnection,
};
use std::collections::BTreeMap;

fn pad(net_id: NetId, x_nm: i64, y_nm: i64, layer_mask: u64) -> PadIR {
    let mut p = ball_grid(1, 0, 200_000).remove(0);
    (p.net_id, p.x_nm, p.y_nm, p.layer_mask) = (net_id, x_nm, y_nm, layer_mask);
    p
}
fn add_ko(b: &mut BoardIR, rects: &[(u64, i64, i64, i64, i64)]) {
    for &(layer_mask, x0, y0, x1, y1) in rects {
        b.keepouts.push(KeepoutIR {
            layer_mask,
            block_tracks: true,
            block_vias: true,
            polygon_nm: vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)],
            holes_nm: vec![],
            circle: None,
            bbox_nm: (x0, y0, x1, y1),
            is_board_cutout: false,
            clearance_nm: 0,
        });
    }
}
fn push_plane(b: &mut BoardIR, net_id: NetId) {
    let (x0, y0, x1, y1) = b.bbox_nm;
    b.planes.push(PlaneIR {
        id: 0,
        net_id,
        layer_idx: 1,
        polygon_nm: b.outline_nm.clone(),
        bbox_nm: b.bbox_nm,
        area_nm2: (x1 - x0) as f64 * (y1 - y0) as f64,
        clearance_nm: 100_000,
        is_inner: true,
        thermal_gap_nm: 0,
        thermal_bridge_width_nm: 0,
        min_thickness_nm: 150_000,
        priority: 0,
        thermal_min_spokes: 0,
        pad_connection: ZoneConnection::Solid,
    });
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
fn cage(layers: usize, names: &[&str], tracks: &[(NetId, i64)], ko_x: (i64, i64)) -> BoardIR {
    let mut pads = vec![
        pad(1, 5_000_000, 5_500_000, 1),
        pad(1, 8_000_000, 5_500_000, 1),
    ];
    for &(n, x) in tracks {
        pads.extend([pad(n, x, 1_000_000, 1), pad(n, x, 10_000_000, 1)]);
    }
    let mut b = board(layers, (500_000, 250_000), pads);
    names
        .iter()
        .enumerate()
        .for_each(|(i, n)| b.nets[i].name = (*n).into());
    let h = b.bbox_nm.3;
    if ko_x.0 < ko_x.1 {
        add_ko(&mut b, &[(2, ko_x.0, 0, ko_x.1, h)]);
    }
    b
}
fn seed(d: &mut DrcEngine, tracks: &[(NetId, i64)], with_via: bool) {
    for &(n, x) in tracks {
        d.add_segment(segment(n, 0, (x, 1_000_000), (x, 10_000_000)));
    }
    if with_via {
        let (net_id, x_nm) = tracks[0];
        d.add_via(ViaIR {
            net_id,
            x_nm,
            y_nm: 5_500_000,
            diameter_nm: 500_000,
            drill_nm: 250_000,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 1,
        });
    }
}
fn check_rollback(b: &BoardIR, d: &mut DrcEngine) -> BTreeMap<String, String> {
    let before = format!("{:?} {:?}", d.segs, d.vias);
    let (rec, rep) = run(b, d);
    assert!(rec.is_empty());
    assert_eq!(format!("{:?} {:?}", d.segs, d.vias), before);
    rep
}

#[test]
fn single_blocker_eviction_closes_caged_open_and_restores_neighbor() {
    let b = cage(
        2,
        &["signal", "neigh"],
        &[(2, 5_800_000)],
        (6_200_000, 6_500_000),
    );
    let mut d = DrcEngine::new(&b);
    seed(&mut d, &[(2, 5_800_000)], true);
    assert!((part(&b, &d, 1), part(&b, &d, 2)) == (2, 1) && d.check_all().is_empty());
    let (rec, rep) = run(&b, &mut d);
    assert!(
        !rec.is_empty() && rep["signal"].contains("evicted="),
        "{rep:?}"
    );
    assert!((part(&b, &d, 1), part(&b, &d, 2)) == (1, 1) && d.check_all().is_empty());
}
#[test]
fn protected_or_plane_blocker_is_never_evicted() {
    for owned in [false, true] {
        let name = if owned { "neigh" } else { "MCLK" };
        let mut b = cage(
            2,
            &["signal", name],
            &[(2, 5_800_000)],
            (6_200_000, 6_500_000),
        );
        if owned {
            push_plane(&mut b, 2);
        }
        let mut d = DrcEngine::new(&b);
        seed(&mut d, &[(2, 5_800_000)], true);
        check_rollback(&b, &mut d);
    }
}
#[test]
fn unroutable_blocker_rolls_back_atomically() {
    let mut b = cage(
        2,
        &["signal", "neigh"],
        &[(2, 5_800_000)],
        (6_200_000, 6_500_000),
    );
    let w = b.bbox_nm.2;
    add_ko(
        &mut b,
        &[
            (3, 0, 5_300_000, 4_750_000, 5_700_000),
            (3, 8_250_000, 5_300_000, w, 5_700_000),
            (2, 4_750_000, 5_300_000, 8_250_000, 5_700_000),
        ],
    );
    let mut d = DrcEngine::new(&b);
    seed(&mut d, &[(2, 5_800_000)], false);
    assert!(d.check_all().is_empty());
    let rep = check_rollback(&b, &mut d);
    assert!(
        rep["signal"].starts_with("evict_failed") && rep["signal"].contains("r_"),
        "{rep:?}"
    );
}
#[test]
fn plane_split_regression_rolls_back_atomically() {
    let mut b = cage(4, &["signal", "neigh"], &[(2, 5_800_000)], (0, 0));
    let mut p = pad(3, 1_000_000, 1_000_000, 2);
    (p.id, p.pad_num) = (4, "4".into());
    b.pads.push(p);
    b.nets.push(NetIR {
        id: 3,
        name: "GND".into(),
        pad_ids: vec![4],
        ..b.nets[0].clone()
    });
    push_plane(&mut b, 3);
    let (w, h) = (b.bbox_nm.2, b.bbox_nm.3);
    add_ko(
        &mut b,
        &[
            (0b1101, 6_600_000, 0, 6_900_000, h),
            (2, 0, 5_350_000, 6_150_000, 5_650_000),
            (2, 7_350_000, 5_350_000, w, 5_650_000),
        ],
    );
    let mut d = DrcEngine::new(&b);
    seed(&mut d, &[(2, 5_800_000)], false);
    assert!(Islands::build(&b, &d, 3).len() == 1 && d.check_all().is_empty());
    let rep = check_rollback(&b, &mut d);
    assert!(
        rep["signal"].starts_with("evict_failed") && rep["signal"].contains("plane:"),
        "{rep:?}"
    );
    assert_eq!((part(&b, &d, 1), Islands::build(&b, &d, 3).len()), (2, 1));
}
#[test]
fn pair_blocker_eviction_closes_double_boxed_pad() {
    let tracks = [(2, 5_700_000), (3, 6_250_000)];
    let b = cage(2, &["signal", "n1", "n2"], &tracks, (5_600_000, 6_350_000));
    let mut d = DrcEngine::new(&b);
    seed(&mut d, &tracks, false);
    assert!(d.check_all().is_empty());
    let (rec, rep) = run(&b, &mut d);
    assert!(!rec.is_empty() && d.check_all().is_empty(), "{rep:?}");
    assert_eq!(
        (part(&b, &d, 1), part(&b, &d, 2), part(&b, &d, 3)),
        (1, 1, 1)
    );
    assert!(
        rep["signal"].contains("evicted=[")
            && rep["signal"].contains("n1")
            && rep["signal"].contains("n2"),
        "{rep:?}"
    );
}

#[test]
fn add_validated_skips_overlapping_same_net_segment() {
    let b = cage(
        2,
        &["signal", "n1"],
        &[(2, 5_800_000)],
        (5_600_000, 6_350_000),
    );
    let mut d = DrcEngine::new(&b);
    let existing = segment(1, 0, (1_000_000, 1_000_000), (4_000_000, 1_000_000));
    let overlap = segment(1, 0, (2_000_000, 1_000_000), (3_000_000, 1_000_000));
    let fresh = segment(1, 0, (1_000_000, 2_000_000), (4_000_000, 2_000_000));
    d.add_segment(existing);
    let cfg = RouterConfig::default();
    let c = CompiledConstraints::empty(&b);
    let ctx = LocalRouteCtx {
        board: &b,
        cfg: &cfg,
        constraints: &c,
        via_cost: 500,
        main: None,
    };
    let mut tx = drc_check::edit::DrcTxn::begin(&mut d);
    assert!(
        super::escape_tx::add_validated(&ctx, &mut tx, 1, vec![overlap, fresh], vec![]).is_ok()
    );
    tx.commit();
    assert_eq!(d.segs.iter().flatten().count(), 2);
}
