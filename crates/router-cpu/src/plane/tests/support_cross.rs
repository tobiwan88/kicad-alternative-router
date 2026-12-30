use super::*;

fn seg(net_id: u32, layer_idx: usize, ax: i64, ay: i64, bx: i64, by: i64) -> SegmentIR {
    SegmentIR {
        net_id,
        layer_idx,
        width_nm: 150_000,
        ax_nm: ax,
        ay_nm: ay,
        bx_nm: bx,
        by_nm: by,
    }
}

fn via(net_id: u32, x: i64, y: i64) -> grid_core::ViaIR {
    grid_core::ViaIR {
        net_id,
        x_nm: x,
        y_nm: y,
        diameter_nm: 500_000,
        drill_nm: 250_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 3,
    }
}

// Mirrors J4.2 In2.Cu: PTH on split inner pour with remote SMD pad on F.Cu reached by via.
#[test]
fn cross_layer_remote_smd_anchor_flags_isolated_inner_pour() {
    let mut b = fixture();
    b.planes.retain(|p| p.layer_idx == 1);
    b.planes[0].pad_connection = ZoneConnection::Thermal;
    b.planes[0].thermal_min_spokes = 2;
    b.pads[1].layer_mask = 1;
    b.pads[1].is_through_hole = false;
    b.pads[1].x_nm = 10_500_000;
    b.pads[1].y_nm = 9_500_000;
    let mut d = DrcEngine::new(&b);
    let mut cut = barrier(1, 7_000_000);
    cut.ay_nm = 0;
    cut.by_nm = b.bbox_nm.3;
    d.add_segment(cut.clone());
    assert_eq!(Islands::build(&b, &d, 1).starved_sites, [].into());

    // Add remote SMD anchor via touching the eastern inner island only.
    d.add_via(via(1, 10_500_000, 11_000_000));
    d.add_segment(seg(1, 0, 10_500_000, 11_000_000, 10_500_000, 9_500_000));
    let map = Islands::build(&b, &d, 1);
    assert_eq!(map.starved_sites, [(0, 0)].into());
}

// Mirrors J4.1 F.Cu: multi-segment chain whose bend lies outside raster copper still anchors.
#[test]
fn multi_segment_chain_outside_raster_supports_thermal_island() {
    let mut b = fixture();
    b.planes.truncate(1);
    b.planes[0].pad_connection = ZoneConnection::Thermal;
    b.planes[0].thermal_min_spokes = 2;
    b.planes[0].polygon_nm = vec![
        (0, 0),
        (14_000_000, 0),
        (14_000_000, 8_000_000),
        (0, 8_000_000),
    ];
    b.planes[0].bbox_nm = (0, 0, 14_000_000, 8_000_000);
    b.pads[1].layer_mask = 1;
    b.pads[1].is_through_hole = false;
    b.pads[1].x_nm = 11_000_000;
    b.pads[1].y_nm = 12_000_000;
    let mut d = DrcEngine::new(&b);
    let mut cut = barrier(0, 7_000_000);
    cut.ay_nm = 0;
    cut.by_nm = 8_000_000;
    d.add_segment(cut.clone());

    // Bridge western island through an off-pour bend on layer 0 to the remote SMD pad.
    d.add_segment(seg(1, 0, 2_000_000, 6_000_000, 2_000_000, 12_000_000));
    d.add_segment(seg(1, 0, 2_000_000, 12_000_000, 11_000_000, 12_000_000));
    assert!(Islands::build(&b, &d, 1).starved_sites.is_empty());

    // Disconnected east-side dangling via + trace must not rescue an unanchored island.
    let mut b2 = b;
    b2.pads[1].x_nm = 11_000_000;
    b2.pads[1].y_nm = 12_000_000;
    let mut d2 = DrcEngine::new(&b2);
    d2.add_segment(cut.clone());
    d2.add_segment(seg(1, 0, 10_000_000, 6_000_000, 10_000_000, 10_000_000));
    d2.add_via(via(1, 10_000_000, 10_000_000));
    assert!(Islands::build(&b2, &d2, 1).starved_sites.is_empty());
    d2.add_segment(seg(1, 0, 2_000_000, 6_000_000, 2_000_000, 12_000_000));
    d2.add_segment(seg(1, 0, 2_000_000, 12_000_000, 11_000_000, 12_000_000));
    assert!(Islands::build(&b2, &d2, 1).starved_sites.is_empty());

    // Removing the west chain and linking only east island to remote SMD makes west isolated.
    let mut d3 = DrcEngine::new(&b2);
    d3.add_segment(cut);
    d3.add_segment(seg(1, 0, 10_000_000, 6_000_000, 10_000_000, 12_000_000));
    d3.add_via(via(1, 10_000_000, 12_000_000));
    d3.add_segment(seg(1, 2, 10_000_000, 12_000_000, 11_000_000, 12_000_000));
    d3.add_via(via(1, 11_000_000, 12_000_000));
    assert_eq!(Islands::build(&b2, &d3, 1).starved_sites, [(0, 0)].into());
}

#[test]
fn reversed_via_span_matches_between_copper_graph_and_net_partition() {
    let mut b = fixture();
    b.planes.retain(|p| p.layer_idx == 1);
    b.planes[0].pad_connection = ZoneConnection::Thermal;
    b.planes[0].thermal_min_spokes = 2;
    b.pads[1].layer_mask = 1;
    b.pads[1].is_through_hole = false;
    b.pads[1].x_nm = 10_500_000;
    b.pads[1].y_nm = 9_500_000;
    let mut d = DrcEngine::new(&b);
    let mut cut = barrier(1, 7_000_000);
    cut.ay_nm = 0;
    cut.by_nm = b.bbox_nm.3;
    d.add_segment(cut);
    let mut rev = via(1, 10_500_000, 9_500_000);
    rev.top_layer = 3;
    rev.bottom_layer = 0;
    d.add_via(rev);
    let map = Islands::build(&b, &d, 1);
    assert_eq!(map.starved_sites, [(0, 0)].into());
    assert_eq!(NetPartition::of_with_islands(&b, &d, 1, &map).len(), 2);

    // Connecting across layer 0 to the western side with the same reversed via merges both.
    let mut rev2 = via(1, 2_000_000, 9_500_000);
    rev2.top_layer = 3;
    rev2.bottom_layer = 0;
    d.add_via(rev2);
    d.add_segment(seg(1, 0, 2_000_000, 9_500_000, 10_500_000, 9_500_000));
    let map2 = Islands::build(&b, &d, 1);
    assert!(map2.starved_sites.is_empty());
    assert_eq!(NetPartition::of_with_islands(&b, &d, 1, &map2).len(), 1);
}
