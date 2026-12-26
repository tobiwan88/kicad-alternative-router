use super::super::normalize::net_lengths_nm;
use super::{row_board, seg};
use crate::geometry::connectivity::partition::{ContactMode, NetPartition};
use crate::length_match::apply_length_matching_ps;
use drc_check::DrcEngine;
use grid_core::{BoardIR, CompiledLengthGroup, DelayTable, LayerIR, NetId, StackupIR};

fn apply(board: &BoardIR, drc: &mut DrcEngine, groups: &[CompiledLengthGroup]) {
    apply_length_matching_ps(board, drc, groups, true, false);
}

fn net_delay_ps(drc: &DrcEngine, table: &DelayTable, net: NetId) -> f64 {
    super::super::delay::net_delay_ps(drc.board, drc, table, net)
}

#[test]
fn t34_ps_skew_matched_and_leader_rerouted() {
    let mm = |d: &DrcEngine, n: NetId| net_lengths_nm(d).get(&n).copied().unwrap_or(0.0) / 1e6;
    #[rustfmt::skip]
    let g = |delay: &DelayTable| CompiledLengthGroup { name: "g".into(), net_ids: vec![1, 2], target_nm: None, max_skew_nm: delay.ps_to_nm(0, 5.0) };
    let m = 1_000_000i64;
    // Equal 20mm: F.Cu microstrip vs In2.Cu stripline (slower per mm).
    let mut b = row_board(&[(1, "A", 22 * m, 4 * m, 0), (2, "B", 22 * m, 12 * m, 0)]);
    let l0 = b.layers[0].clone();
    b.layers.clear();
    for (i, n) in ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"].iter().enumerate() {
        #[rustfmt::skip]
        b.layers.push(LayerIR { index: i, name: n.to_string(), ..l0.clone() });
    }
    b.stackup =
        StackupIR::default_fr4(&b.layers.iter().map(|l| l.name.clone()).collect::<Vec<_>>());
    b.dominant_inner_plane_net = vec![None; 4];
    b.pads[2..].iter_mut().for_each(|p| p.layer_mask = 1 << 2);
    let mut drc = DrcEngine::new(&b);
    drc.add_segment(seg(1, 0, (2_000_000, 4_000_000), (22_000_000, 4_000_000)));
    drc.add_segment(seg(2, 2, (2_000_000, 12_000_000), (22_000_000, 12_000_000)));
    let delay = DelayTable::from_board(&b);
    assert!((mm(&drc, 1) - 20.0).abs() < 1e-9);
    assert!(net_delay_ps(&drc, &delay, 2) > net_delay_ps(&drc, &delay, 1) + 5.0);
    apply(&b, &mut drc, std::slice::from_ref(&g(&delay)));
    let spread_ps = (net_delay_ps(&drc, &delay, 2) - net_delay_ps(&drc, &delay, 1)).abs();
    assert!(spread_ps <= 5.5 && drc.check_all().is_empty());
    assert!(mm(&drc, 1) > 21.0 && mm(&drc, 2) < 21.0);
    // Leader detours 32mm; the other net is a straight 18mm.
    let b = row_board(&[(1, "A", 22 * m, 10 * m, 0), (2, "B", 20 * m, 19 * m, 0)]);
    let mut drc = DrcEngine::new(&b);
    for (a, c) in [
        ((2 * m, 10 * m), (8 * m, 10 * m)),
        ((8 * m, 10 * m), (8 * m, 16 * m)),
        ((8 * m, 16 * m), (16 * m, 16 * m)),
        ((16 * m, 16 * m), (16 * m, 10 * m)),
        ((16 * m, 10 * m), (22 * m, 10 * m)),
    ] {
        drc.add_segment(seg(1, 0, a, c));
    }
    drc.add_segment(seg(2, 0, (2_000_000, 19_000_000), (20_000_000, 19_000_000)));
    let delay = DelayTable::from_board(&b);
    let before_ps = net_delay_ps(&drc, &delay, 1);
    assert!((mm(&drc, 1) - 32.0).abs() < 1e-9);
    apply(&b, &mut drc, std::slice::from_ref(&g(&delay)));
    assert!(mm(&drc, 1) < 28.0 && net_delay_ps(&drc, &delay, 1) < before_ps);
    let spread_ps = (net_delay_ps(&drc, &delay, 1) - net_delay_ps(&drc, &delay, 2)).abs();
    assert!(spread_ps <= 5.5 && drc.check_all().is_empty());
    for nid in [1, 2] {
        assert_eq!(NetPartition::of(&b, &drc, nid, ContactMode::Exact).len(), 1);
    }
}
#[test]
fn shortening_leader_makes_net1_new_leader_and_net2_meanders_to_it() {
    let m = 1_000_000i64;
    let b = row_board(&[
        (1, "A", 22 * m, 10 * m, 0),
        (2, "B", 28 * m, 4 * m, 0),
        (3, "C", 20 * m, 7 * m, 0),
    ]);
    let mut drc = DrcEngine::new(&b);
    for (a, c) in [
        ((2 * m, 10 * m), (8 * m, 10 * m)),
        ((8 * m, 10 * m), (8 * m, 16 * m)),
        ((8 * m, 16 * m), (16 * m, 16 * m)),
        ((16 * m, 16 * m), (16 * m, 10 * m)),
        ((16 * m, 10 * m), (22 * m, 10 * m)),
    ] {
        drc.add_segment(seg(1, 0, a, c));
    }
    drc.add_segment(seg(2, 0, (2 * m, 4 * m), (28 * m, 4 * m)));
    drc.add_segment(seg(3, 0, (2 * m, 7 * m), (20 * m, 7 * m)));
    let delay = DelayTable::from_board(&b);
    let g = CompiledLengthGroup {
        name: "g".into(),
        net_ids: vec![1, 2, 3],
        target_nm: None,
        max_skew_nm: delay.ps_to_nm(0, 5.0),
    };
    let d2_before = net_delay_ps(&drc, &delay, 2);
    let d3_before = net_delay_ps(&drc, &delay, 3);
    assert!(net_delay_ps(&drc, &delay, 1) > d2_before + 5.0);
    apply(&b, &mut drc, std::slice::from_ref(&g));
    let delays: Vec<f64> = [1, 2, 3]
        .iter()
        .map(|&n| net_delay_ps(&drc, &delay, n))
        .collect();
    let spread_ps = delays.iter().copied().fold(f64::MIN, f64::max)
        - delays.iter().copied().fold(f64::MAX, f64::min);
    assert!(spread_ps <= 5.5, "delays {delays:?}");
    assert!(drc.check_all().is_empty(), "{:?}", drc.check_all());
    assert!(
        delays[2] > d3_before + 20.0,
        "net3 must meander: {delays:?}"
    );
    assert!(
        (delays[2] - delays[1]).abs() <= 5.5,
        "net3 must match new leader net2: {delays:?}"
    );
    for nid in [1, 2, 3] {
        assert_eq!(NetPartition::of(&b, &drc, nid, ContactMode::Exact).len(), 1);
    }
    let _ = d2_before;
}
