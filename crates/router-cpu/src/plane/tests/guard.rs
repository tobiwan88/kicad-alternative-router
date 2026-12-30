use super::*;

fn net1_via(x_nm: i64, y_nm: i64) -> grid_core::ViaIR {
    grid_core::ViaIR {
        net_id: 1,
        x_nm,
        y_nm,
        diameter_nm: 500_000,
        drill_nm: 250_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 3,
    }
}

fn seg(width_nm: i64, a: (i64, i64), b: (i64, i64)) -> SegmentIR {
    SegmentIR {
        net_id: 2,
        layer_idx: 0,
        width_nm,
        ax_nm: a.0,
        ay_nm: a.1,
        bx_nm: b.0,
        by_nm: b.1,
    }
}

fn full_cut(x_nm: i64, height_nm: i64) -> SegmentIR {
    seg(150_000, (x_nm, 0), (x_nm, height_nm))
}

#[test]
fn rejects_signal_bisecting_foreign_outer_pour() {
    use crate::escape::tests::segment;
    let mut b = single_pour(ZoneConnection::Solid, None);
    b.layers.truncate(2);
    let x = b.bbox_nm.2 / 2;
    let mut drc = DrcEngine::new(&b);
    let guard = PlaneGuard::capture(&b, &drc);
    drc.add_segment(segment(2, 1, (x, 0), (x, b.bbox_nm.3)));
    assert!(guard.preserved(&b, &drc));
    drc.add_segment(segment(2, 0, (x, 0), (x, b.bbox_nm.3)));
    assert!(!guard.preserved(&b, &drc));
    assert!(guard.regression(&b, &drc).is_some());
}

#[test]
fn trace_distinguishes_empty_fragment_from_contacted_copper() {
    let mut b = fixture();
    b.planes.truncate(1);
    let mut d = DrcEngine::new(&b);
    d.add_segment(full_cut(11_000_000, b.bbox_nm.3));
    let parts = trial::snapshot(&b, &d);
    assert_eq!(parts.len(), 2);
    assert!(parts.iter().any(|p| p.pads.len() == 2));
    assert!(parts
        .iter()
        .any(|p| p.pads.is_empty() && p.tracks.is_empty() && p.vias.is_empty()));
    let mut track = barrier(0, 12_000_000);
    track.net_id = 1;
    d.add_segment(track);
    assert!(trial::snapshot(&b, &d)
        .iter()
        .any(|p| p.pads.is_empty() && p.tracks.contains(&1)));
}

#[test]
fn empty_fragment_allowed_only_in_contacted_copper_mode() {
    let mut b = fixture();
    b.planes.truncate(1);
    let mut d = DrcEngine::new(&b);
    let all = PlaneGuard::capture_with(&b, &d, GuardMode::AllFragments);
    let contacted = PlaneGuard::capture_with(&b, &d, GuardMode::ContactedCopper);
    d.add_segment(full_cut(11_000_000, b.bbox_nm.3));
    assert!(all
        .regression(&b, &d)
        .is_some_and(|r| r.starts_with("islands ")));
    assert_eq!(contacted.regression(&b, &d), None);
}

#[test]
fn split_pour_bridged_by_companion_pour_allowed_in_contacted_mode() {
    let mut b = fixture();
    b.planes.truncate(1);
    b.planes[0].polygon_nm = vec![
        (0, 0),
        (14_000_000, 0),
        (14_000_000, 8_000_000),
        (0, 8_000_000),
    ];
    b.planes[0].bbox_nm = (0, 0, 14_000_000, 8_000_000);
    let mut companion = b.planes[0].clone();
    companion.id = 1;
    companion.polygon_nm = vec![
        (0, 7_000_000),
        (14_000_000, 7_000_000),
        (14_000_000, 14_000_000),
        (0, 14_000_000),
    ];
    companion.bbox_nm = (0, 7_000_000, 14_000_000, 14_000_000);
    b.planes.push(companion);

    let mut d = DrcEngine::new(&b);
    let all = PlaneGuard::capture_with(&b, &d, GuardMode::AllFragments);
    let contacted = PlaneGuard::capture_with(&b, &d, GuardMode::ContactedCopper);
    d.add_segment(full_cut(11_000_000, 8_000_000));
    assert_eq!(Islands::build(&b, &d, 1).len(), 3);
    assert!(all
        .regression(&b, &d)
        .is_some_and(|r| r.starts_with("islands ")));
    assert_eq!(contacted.regression(&b, &d), None);
}

#[test]
fn separating_same_net_via_from_pads_rejected_in_both_modes() {
    let mut b = fixture();
    b.planes.truncate(1);
    let mut d = DrcEngine::new(&b);
    d.add_via(net1_via(12_000_000, 5_000_000));
    let all = PlaneGuard::capture_with(&b, &d, GuardMode::AllFragments);
    let contacted = PlaneGuard::capture_with(&b, &d, GuardMode::ContactedCopper);
    d.add_segment(full_cut(10_500_000, b.bbox_nm.3));
    assert!(all
        .regression(&b, &d)
        .is_some_and(|r| r.starts_with("islands ")));
    assert!(contacted
        .regression(&b, &d)
        .is_some_and(|r| r.starts_with("contacted ")));
}

#[test]
fn via_losing_pour_contact_rejected_in_contacted_mode() {
    let mut b = fixture();
    b.planes.truncate(1);
    let mut d = DrcEngine::new(&b);
    d.add_via(net1_via(12_000_000, 5_000_000));
    let contacted = PlaneGuard::capture_with(&b, &d, GuardMode::ContactedCopper);
    d.add_segment(seg(
        1_000_000,
        (12_000_000, 4_600_000),
        (12_000_000, 5_400_000),
    ));
    assert!(contacted
        .regression(&b, &d)
        .is_some_and(|r| r.starts_with("copper_lost ")));
}

#[test]
fn isolating_one_spoke_of_four_spoke_pad_rejected_in_contacted_mode() {
    let mut b = fixture();
    b.planes.truncate(1);
    b.planes[0].thermal_min_spokes = 2;
    let mut d = DrcEngine::new(&b);
    let contacted = PlaneGuard::capture_with(&b, &d, GuardMode::ContactedCopper);
    for (a, c) in [
        ((3_800_000, 4_500_000), (3_800_000, 5_500_000)),
        ((3_800_000, 4_500_000), (4_600_000, 4_500_000)),
        ((3_800_000, 5_500_000), (4_600_000, 5_500_000)),
    ] {
        d.add_segment(seg(150_000, a, c));
    }
    assert!(Islands::build(&b, &d, 1).starved_sites.is_empty());
    assert!(contacted
        .regression(&b, &d)
        .is_some_and(|r| r.starts_with("contacted ") && r.ends_with("1->2")));
}

#[test]
fn cluster_split_caught_when_contacted_group_count_unchanged() {
    let mut b = fixture();
    b.planes.truncate(1);
    let mut d = DrcEngine::new(&b);
    let bridge_cut = d.add_segment(full_cut(3_000_000, b.bbox_nm.3));
    d.add_via(net1_via(1_500_000, 5_000_000));
    d.add_via(net1_via(12_000_000, 5_000_000));
    let contacted_pad = PlaneGuard::capture_with(&b, &d, GuardMode::ContactedCopper);
    d.add_via(net1_via(7_000_000, 5_000_000));
    let contacted_via = PlaneGuard::capture_with(&b, &d, GuardMode::ContactedCopper);
    d.remove_segment(bridge_cut);
    d.add_segment(full_cut(10_500_000, b.bbox_nm.3));
    assert!(contacted_pad
        .regression(&b, &d)
        .is_some_and(|r| r.starts_with("copper_pad ")));
    assert!(contacted_via
        .regression(&b, &d)
        .is_some_and(|r| r.starts_with("copper_group ")));
}
