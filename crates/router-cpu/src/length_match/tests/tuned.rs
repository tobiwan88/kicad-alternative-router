use super::super::delay::net_delay_ps;
use super::{row_board, seg};
use crate::length_match::{apply_length_matching_ps, LengthMatchResult};
use drc_check::DrcEngine;
use grid_core::impedance::{StackupLayer, StackupLayerKind};
use grid_core::{
    BoardIR, CompiledLengthGroup, DelayTable, LayerIR, NetId, StackupIR, TuningLayerEntry,
    TuningProfile, TuningProfiles, ViaIR,
};
use std::collections::BTreeMap;

const MM: i64 = 1_000_000;
const F_CU: usize = 0;
const IN3_CU: usize = 2;
const B_CU: usize = 3;

/// 1.0 mm between outer copper centres, so a 7000 fs/mm via costs 7 ps.
fn stackup() -> StackupIR {
    let layer = |name: &str, kind, thickness_nm| StackupLayer {
        name: name.into(),
        kind,
        thickness_nm,
        epsilon_r: 4.4,
    };
    StackupIR {
        source: "test".into(),
        layers: vec![
            layer("F.Cu", StackupLayerKind::Copper, 35_000),
            layer("d1", StackupLayerKind::Dielectric, 300_000),
            layer("In1.Cu", StackupLayerKind::Copper, 15_000),
            layer("d2", StackupLayerKind::Dielectric, 335_000),
            layer("In3.Cu", StackupLayerKind::Copper, 15_000),
            layer("d3", StackupLayerKind::Dielectric, 300_000),
            layer("B.Cu", StackupLayerKind::Copper, 35_000),
        ],
    }
}

fn profiled_board(rows: &[(NetId, &str, i64, i64, i64)]) -> BoardIR {
    let mut b = row_board(rows);
    b.layers = ["F.Cu", "In1.Cu", "In3.Cu", "B.Cu"]
        .iter()
        .enumerate()
        .map(|(index, name)| LayerIR {
            index,
            name: name.to_string(),
            is_power_plane: false,
        })
        .collect();
    b.stackup = stackup();
    b.dominant_inner_plane_net = vec![None; 4];
    let entry = |layer: &str| TuningLayerEntry {
        signal_layer: layer.into(),
        delay_fs_per_mm: 6000,
        width_nm: 200_000,
        diff_pair_gap_nm: 0,
    };
    b.tuning_profiles = TuningProfiles {
        profiles: vec![TuningProfile {
            profile_name: "P".into(),
            enable_time_domain_tuning: true,
            via_prop_delay_fs_per_mm: 7000,
            layer_entries: vec![entry("F.Cu"), entry("B.Cu")],
        }],
        netclass_profiles: BTreeMap::from([("Default".into(), "P".into())]),
    };
    b
}

fn via(net: NetId, x: i64, y: i64) -> ViaIR {
    ViaIR {
        net_id: net,
        x_nm: x,
        y_nm: y,
        diameter_nm: 500_000,
        drill_nm: 300_000,
        via_def_idx: 0,
        top_layer: F_CU,
        bottom_layer: B_CU,
    }
}

/// Route a horizontal row from x = 2 mm through `stops` of (layer, x end), via at each change.
fn route_row(drc: &mut DrcEngine, net: NetId, y: i64, stops: &[(usize, i64)]) {
    let mut x = 2 * MM;
    for (i, &(layer, end)) in stops.iter().enumerate() {
        if i > 0 {
            drc.add_via(via(net, x, y));
        }
        drc.add_segment(seg(net, layer, (x, y), (end, y)));
        x = end;
    }
}

fn group(board: &BoardIR, name: &str, net_ids: &[NetId], tol_ps: f64) -> CompiledLengthGroup {
    CompiledLengthGroup {
        name: name.into(),
        net_ids: net_ids.to_vec(),
        target_nm: None,
        max_skew_nm: DelayTable::from_board(board).ps_to_nm(0, tol_ps),
    }
}

fn delay(board: &BoardIR, drc: &DrcEngine, net: NetId) -> f64 {
    net_delay_ps(board, drc, &DelayTable::for_net(board, net), net)
}

fn copper_on(drc: &DrcEngine, net: NetId, layer: usize) -> usize {
    drc.segs
        .iter()
        .flatten()
        .filter(|s| s.net_id == net && s.layer_idx == layer)
        .count()
}

fn tune(
    board: &BoardIR,
    drc: &mut DrcEngine,
    groups: &[CompiledLengthGroup],
) -> Vec<LengthMatchResult> {
    let res = apply_length_matching_ps(board, drc, groups, true, true);
    assert!(drc.check_all().is_empty(), "{:?}", drc.check_all());
    res
}

fn bumps(r: &LengthMatchResult) -> Vec<usize> {
    r.nets.iter().map(|n| n.meanders_added).collect()
}

#[test]
fn t43_zero_and_four_via_nets_match_under_kicad_model() {
    let b = profiled_board(&[
        (1, "D0", 24 * MM, 5 * MM, 0),
        (2, "D1", 24 * MM, 14 * MM, 0),
    ]);
    let g = [group(&b, "byte", &[1, 2], 12.0)];

    // Equal copper length: only the four vias separate the nets, so the via-less one grows.
    let mut drc = DrcEngine::new(&b);
    route_row(&mut drc, 1, 5 * MM, &[(F_CU, 24 * MM)]);
    let outer_hops = [
        (F_CU, 6 * MM),
        (B_CU, 10 * MM),
        (F_CU, 14 * MM),
        (B_CU, 18 * MM),
        (F_CU, 24 * MM),
    ];
    route_row(&mut drc, 2, 14 * MM, &outer_hops);
    assert!((delay(&b, &drc, 2) - delay(&b, &drc, 1) - 28.0).abs() < 1e-6);
    let res = tune(&b, &mut drc, &g);
    assert!(res[0].met && bumps(&res[0])[0] > 0 && bumps(&res[0])[1] == 0);
    assert!((delay(&b, &drc, 1) - delay(&b, &drc, 2)).abs() <= 12.0);

    // The longest stretch of net 2 is on In3.Cu, which the profile does not time.
    let mut drc = DrcEngine::new(&b);
    route_row(&mut drc, 1, 5 * MM, &[(F_CU, 24 * MM)]);
    let inner_hops = [
        (F_CU, 6 * MM),
        (IN3_CU, 15 * MM),
        (B_CU, 18 * MM),
        (IN3_CU, 20 * MM),
        (F_CU, 24 * MM),
    ];
    route_row(&mut drc, 2, 14 * MM, &inner_hops);
    assert!(delay(&b, &drc, 1) - delay(&b, &drc, 2) > 12.0);
    let res = tune(&b, &mut drc, &g);
    assert!(res[0].met && bumps(&res[0])[1] > 0, "{res:?}");
    assert!((delay(&b, &drc, 1) - delay(&b, &drc, 2)).abs() <= 12.0);
    assert_eq!(copper_on(&drc, 2, IN3_CU), 2, "meander on unprofiled layer");
}

#[test]
fn open_nets_neither_set_the_target_nor_get_meanders() {
    let b = profiled_board(&[
        (1, "D0", 22 * MM, 4 * MM, 0),
        (2, "D1", 23 * MM, 8 * MM, 0),
        (3, "UNROUTED", 28 * MM, 12 * MM, 0),
        (4, "PARTIAL", 28 * MM, 16 * MM, 0),
    ]);
    let mut drc = DrcEngine::new(&b);
    route_row(&mut drc, 1, 4 * MM, &[(F_CU, 22 * MM)]);
    route_row(&mut drc, 2, 8 * MM, &[(F_CU, 23 * MM)]);
    route_row(&mut drc, 4, 16 * MM, &[(F_CU, 27 * MM)]);
    let res = tune(&b, &mut drc, &[group(&b, "byte", &[1, 2, 3, 4], 12.0)]);
    assert_eq!(bumps(&res[0]), vec![0, 0, 0, 0]);
    assert!(res[0].target_mm < 24.0, "{res:?}");
    assert!(!res[0].met, "a group with open nets is not matched");
}

#[test]
fn overlapping_groups_keep_tight_pair_and_leave_clock_enable_loose() {
    let b = profiled_board(&[
        (1, "/SCKP", 16 * MM, 3 * MM, 0),
        (2, "/SCKN", 16 * MM, 8 * MM, 0),
        (3, "/SCKE0", 14 * MM, 13 * MM, 0),
        (4, "/SA0", 26 * MM, 17 * MM, 0),
    ]);
    let pair = group(&b, "clk", &[1, 2, 3], 1.5);
    let addr = group(&b, "addr", &[1, 2, 3, 4], 35.0);
    for groups in [[pair.clone(), addr.clone()], [addr.clone(), pair.clone()]] {
        let mut drc = DrcEngine::new(&b);
        for (net, y, end) in [(1, 3, 16), (2, 8, 16), (3, 13, 14), (4, 17, 26)] {
            route_row(&mut drc, net, y * MM, &[(F_CU, end * MM)]);
        }
        let res = tune(&b, &mut drc, &groups);
        assert!(res.iter().all(|r| r.met), "{res:?}");
        let d: Vec<f64> = (1..=4).map(|n| delay(&b, &drc, n)).collect();
        assert!((d[0] - d[1]).abs() <= 1.5, "{d:?}");
        assert!(d.iter().all(|x| d[3] - x <= 35.0 + 1e-3), "{d:?}");
        assert!(
            (d[0] - d[2]).abs() > 1.5,
            "SCKE0 must not be matched to SCK: {d:?}"
        );
    }
}

#[test]
fn governed_membership_ignores_wildcard_only_unrouted_net() {
    let b = profiled_board(&[
        (1, "/SCKP", 16 * MM, 3 * MM, 0),
        (2, "/SCKN", 16 * MM, 8 * MM, 0),
        (3, "/SCKE0", 14 * MM, 13 * MM, 0),
        (4, "/SA0", 26 * MM, 17 * MM, 0),
    ]);
    let mut drc = DrcEngine::new(&b);
    for (net, y, end) in [(1, 3, 16), (2, 8, 16), (4, 17, 26)] {
        route_row(&mut drc, net, y * MM, &[(F_CU, end * MM)]);
    }
    let pair = group(&b, "clk", &[1, 2, 3], 1.5);
    let addr = group(&b, "addr", &[1, 2, 3, 4], 35.0);
    let res = tune(&b, &mut drc, &[pair, addr]);
    assert!(res[0].met, "governed SCK pair is matched: {res:?}");
}

#[test]
fn looser_group_never_breaks_a_pair_that_cannot_follow() {
    // SCKN is hemmed in by foreign tracks, so lengthening SCKP alone would break the pair.
    let b = profiled_board(&[
        (1, "/SCKP", 16 * MM, 4 * MM, 0),
        (2, "/SCKN", 16 * MM, 10 * MM, 0),
        (3, "/SA0", 28 * MM, 17 * MM, 0),
        (4, "GUARD_A", 16 * MM, 10_700_000, 0),
        (5, "GUARD_B", 16 * MM, 9_300_000, 0),
    ]);
    let mut b = b;
    for p in &mut b.pads {
        (p.hx_nm, p.hy_nm, p.corner_r_nm, p.bound_r_nm) = (100_000, 100_000, 100_000, 100_000);
    }
    let mut drc = DrcEngine::new(&b);
    route_row(&mut drc, 1, 4 * MM, &[(F_CU, 16 * MM)]);
    route_row(&mut drc, 2, 10 * MM, &[(F_CU, 16 * MM)]);
    route_row(&mut drc, 3, 17 * MM, &[(F_CU, 28 * MM)]);
    route_row(&mut drc, 4, 10_700_000, &[(F_CU, 16 * MM)]);
    route_row(&mut drc, 5, 9_300_000, &[(F_CU, 16 * MM)]);
    let addr = group(&b, "addr", &[1, 2, 3], 35.0);
    let pair = group(&b, "clk", &[1, 2], 1.5);
    let res = tune(&b, &mut drc, &[addr, pair]);
    assert!(!res[0].met && res[1].met, "{res:?}");
    assert_eq!(delay(&b, &drc, 1), delay(&b, &drc, 2));
}

#[test]
fn leader_is_shortened_before_others_are_lengthened() {
    let b = profiled_board(&[
        (1, "D0", 22 * MM, 5 * MM, 0),
        (2, "D1", 22 * MM, 16 * MM, 0),
    ]);
    let mut drc = DrcEngine::new(&b);
    let detour = [(2, 5), (8, 5), (8, 11), (16, 11), (16, 5), (22, 5)];
    for w in detour.windows(2) {
        let at = |p: (i64, i64)| (p.0 * MM, p.1 * MM);
        drc.add_segment(seg(1, F_CU, at(w[0]), at(w[1])));
    }
    route_row(&mut drc, 2, 16 * MM, &[(F_CU, 22 * MM)]);
    let res = tune(&b, &mut drc, &[group(&b, "g", &[1, 2], 12.0)]);
    assert!(res[0].met, "{res:?}");
    assert_eq!(bumps(&res[0]), vec![0, 0], "shortening alone suffices");
    assert!(delay(&b, &drc, 1) <= 132.0);
}
