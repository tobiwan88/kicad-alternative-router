use super::*;

#[test]
fn solid_connection_contacts_without_spokes_or_carve() {
    let b = single_pour(ZoneConnection::Solid, None);
    let map = Islands::build(&b, &DrcEngine::new(&b), 1);
    assert!(map.pours[0].1.at(b.pads[0].x_nm, b.pads[0].y_nm).is_some());
    assert!(
        map.contacts.iter().any(|&(pi, _)| pi == 0),
        "{:?}",
        map.contacts
    );
    assert!(map.envelopes.is_empty());
    assert_eq!(map.starved_sites.len(), 0);
}

#[test]
fn none_connection_stays_disconnected() {
    let b = single_pour(ZoneConnection::Thermal, Some(ZoneConnection::None));
    let map = Islands::build(&b, &DrcEngine::new(&b), 1);
    assert!(map.pours[0].1.at(b.pads[0].x_nm, b.pads[0].y_nm).is_none());
    assert!(
        map.contacts.iter().all(|&(pi, _)| pi != 0),
        "{:?}",
        map.contacts
    );
    assert!(map.envelopes.is_empty());
    assert_eq!(map.starved_sites.len(), 0);
}

#[test]
fn tht_thermal_is_thermal_for_pth_and_solid_for_smd() {
    let b = single_pour(ZoneConnection::ThtThermal, None);
    assert!(b.pads[0].is_through_hole);
    let map = Islands::build(&b, &DrcEngine::new(&b), 1);
    assert!(map.contacts.iter().any(|&(pi, _)| pi == 0));
    assert!(!map.envelopes.is_empty(), "PTH must get thermal spokes");

    let mut b = single_pour(ZoneConnection::ThtThermal, None);
    b.pads[0].is_through_hole = false;
    let map = Islands::build(&b, &DrcEngine::new(&b), 1);
    assert!(map.pours[0].1.at(b.pads[0].x_nm, b.pads[0].y_nm).is_some());
    assert!(map.contacts.iter().any(|&(pi, _)| pi == 0));
    assert!(
        map.envelopes.is_empty(),
        "SMD must connect solidly, no spokes"
    );
}

#[test]
fn isolated_spokes_do_not_support_each_other_through_the_pad() {
    let b = fixture();
    let mut d = DrcEngine::new(&b);
    let mut cut = barrier(0, 7_000_000);
    cut.ay_nm = 0;
    cut.by_nm = b.bbox_nm.3;
    d.add_segment(cut);
    let map = Islands::build(&b, &d, 1);
    assert_eq!(map.starved_sites.len(), 2);
    assert_eq!(NetPartition::of_with_islands(&b, &d, 1, &map).len(), 2);

    d.add_via(grid_core::ViaIR {
        net_id: 1,
        x_nm: 10_000_000,
        y_nm: 7_000_000,
        diameter_nm: 500_000,
        drill_nm: 250_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 3,
    });
    let map = Islands::build(&b, &d, 1);
    assert_eq!(map.starved_sites.len(), 1);
    assert_eq!(NetPartition::of_with_islands(&b, &d, 1, &map).len(), 1);
}

#[test]
fn dangling_copper_cannot_anchor_isolated_spokes() {
    let b = single_pour(ZoneConnection::Thermal, None);
    let mut d = DrcEngine::new(&b);
    let mut cut = barrier(0, 7_000_000);
    cut.ay_nm = 0;
    cut.by_nm = b.bbox_nm.3;
    d.add_segment(cut);
    assert_eq!(Islands::build(&b, &d, 1).starved_sites.len(), 2);

    d.add_segment(SegmentIR {
        net_id: 1,
        layer_idx: 0,
        width_nm: 150_000,
        ax_nm: 5_000_000,
        ay_nm: 5_000_000,
        bx_nm: 5_000_000,
        by_nm: 7_000_000,
    });
    assert_eq!(Islands::build(&b, &d, 1).starved_sites.len(), 2);

    d.add_via(grid_core::ViaIR {
        net_id: 1,
        x_nm: 10_000_000,
        y_nm: 7_000_000,
        diameter_nm: 500_000,
        drill_nm: 250_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 3,
    });
    let map = Islands::build(&b, &d, 1);
    assert_eq!(map.starved_sites.len(), 2);
    assert_eq!(NetPartition::of_with_islands(&b, &d, 1, &map).len(), 2);
}

#[test]
fn single_pad_pour_without_an_alternative_anchor_is_not_penalized() {
    let b = fixture();
    let d = DrcEngine::new(&b);
    assert_eq!(Islands::build(&b, &d, 1).starved_sites.len(), 0);
}

#[test]
fn same_count_on_another_pour_does_not_preserve_thermal_sites() {
    let mut b = fixture();
    for plane in &mut b.planes {
        plane.thermal_min_spokes = 4;
    }
    let obstruct = |layer| {
        let mut drc = DrcEngine::new(&b);
        let mut s = barrier(layer, b.pads[0].x_nm + 650_000);
        s.ay_nm = b.pads[0].y_nm - 100_000;
        s.by_nm = b.pads[0].y_nm + 100_000;
        drc.add_segment(s);
        drc
    };
    let before = obstruct(0);
    let after = obstruct(1);
    let first = Islands::build(&b, &before, 1);
    let second = Islands::build(&b, &after, 1);
    assert_eq!(first.starved_sites, [(0, 0)].into());
    assert_eq!(second.starved_sites, [(1, 0)].into());
    assert_eq!(first.len(), second.len());
    let guard = PlaneGuard::capture(&b, &before);
    assert!(guard.preserved(&b, &before));
    assert!(!guard.preserved(&b, &after));
}
