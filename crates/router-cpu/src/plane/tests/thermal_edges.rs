use super::super::thermal::ThermalSite;
use super::*;
use grid_core::{geom::dist_seg_seg, KeepoutIR, PadShape, PadThermal};

#[test]
fn thermal_min_spokes_fallback_only_for_zero() {
    for (raw, expected) in [(0, 2), (1, 1), (2, 2), (4, 4)] {
        let mut b = single_pour(ZoneConnection::Thermal, None);
        b.planes[0].thermal_min_spokes = raw;
        let d = DrcEngine::new(&b);
        let r = raster::Raster::new(&b, &d, &b.planes[0]).unwrap();
        let site = ThermalSite::new(&b, &d, &b.planes[0], &b.pads[0], &r);
        assert_eq!(site.minimum, expected, "raw={raw}");
    }
}

#[test]
fn board_cutout_enforces_edge_clearance_on_spoke_ray() {
    let mut b = single_pour(ZoneConnection::Thermal, None);
    b.rules.min_copper_edge_clearance_nm = 300_000;
    let pid = b.pads[0].id;
    b.pad_thermals.insert(
        pid,
        PadThermal {
            thermal_gap_nm: Some(500_000),
            thermal_bridge_width_nm: Some(200_000),
            thermal_spoke_angle_deg: None,
        },
    );
    b.keepouts.push(KeepoutIR {
        layer_mask: 1,
        block_tracks: false,
        block_vias: false,
        polygon_nm: vec![
            (5_450_000, 5_350_000),
            (5_550_000, 5_350_000),
            (5_550_000, 5_450_000),
            (5_450_000, 5_450_000),
        ],
        holes_nm: vec![],
        circle: None,
        bbox_nm: (5_450_000, 5_350_000, 5_550_000, 5_450_000),
        is_board_cutout: true,
        clearance_nm: 0,
    });
    let d = DrcEngine::new(&b);
    let r = raster::Raster::new(&b, &d, &b.planes[0]).unwrap();
    let phys = spoke_rays(&b, &b.pads[0], &b.planes[0], 0)[0].clone();
    assert!(r.at(phys.bx_nm, phys.by_nm).is_some());
    let site = ThermalSite::new(&b, &d, &b.planes[0], &b.pads[0], &r);
    assert_eq!(site.spokes.len(), 3);
    assert!(site
        .spokes
        .iter()
        .all(|(_, s)| !(s.ay_nm == s.by_nm && s.bx_nm > s.ax_nm)));
    drop(d);
    b.keepouts[0].is_board_cutout = false;
    let d = DrcEngine::new(&b);
    let r = raster::Raster::new(&b, &d, &b.planes[0]).unwrap();
    assert_eq!(
        ThermalSite::new(&b, &d, &b.planes[0], &b.pads[0], &r)
            .spokes
            .len(),
        4
    );
}

#[test]
fn obstacle_beyond_gap_inside_probe_does_not_reject_spoke() {
    let mut b = single_pour(ZoneConnection::Thermal, None);
    b.planes[0].thermal_bridge_width_nm = 400_000;
    let mut d = DrcEngine::new(&b);
    let seg = SegmentIR {
        net_id: 2,
        layer_idx: 0,
        width_nm: 100_000,
        ax_nm: 5_860_000,
        ay_nm: 4_500_000,
        bx_nm: 5_860_000,
        by_nm: 5_500_000,
    };
    d.add_segment(seg.clone());
    let r = raster::Raster::new(&b, &d, &b.planes[0]).unwrap();
    let phys = spoke_rays(&b, &b.pads[0], &b.planes[0], 0)[0].clone();
    let probe = spoke_rays(&b, &b.pads[0], &b.planes[0], r.pitch + r.pitch / 2)[0].clone();
    let req = (100_000 + (seg.width_nm + phys.width_nm) / 2) as f64;
    let d_phys = dist_seg_seg(
        phys.ax_nm, phys.ay_nm, phys.bx_nm, phys.by_nm, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm,
    );
    let d_probe = dist_seg_seg(
        probe.ax_nm,
        probe.ay_nm,
        probe.bx_nm,
        probe.by_nm,
        seg.ax_nm,
        seg.ay_nm,
        seg.bx_nm,
        seg.by_nm,
    );
    assert!(
        d_phys >= req && d_probe < req,
        "d_phys={d_phys} d_probe={d_probe}"
    );
    let site = ThermalSite::new(&b, &d, &b.planes[0], &b.pads[0], &r);
    assert_eq!(site.spokes.len(), 4);
    assert!(site
        .spokes
        .iter()
        .any(|(_, s)| s.bx_nm == phys.bx_nm && s.ay_nm == s.by_nm));
}

#[test]
fn rotated_rounded_rect_pad_spokes_match_physical_gap() {
    let mut b = single_pour(ZoneConnection::Thermal, None);
    let gap_nm = 500_000;
    let pad = &mut b.pads[0];
    pad.shape = PadShape::Obb;
    pad.hx_nm = 800_000;
    pad.hy_nm = 400_000;
    pad.corner_r_nm = 200_000;
    pad.angle_deg = 30.0;
    pad.bound_r_nm = (pad.hx_nm as f64).hypot(pad.hy_nm as f64).ceil() as i64;
    let pid = pad.id;
    b.pad_thermals.insert(
        pid,
        PadThermal {
            thermal_gap_nm: Some(gap_nm),
            thermal_bridge_width_nm: Some(250_000),
            thermal_spoke_angle_deg: Some(45.0),
        },
    );
    let d = DrcEngine::new(&b);
    let p = &b.planes[0];
    let r = raster::Raster::new(&b, &d, p).unwrap();
    let site = ThermalSite::new(&b, &d, p, &b.pads[0], &r);
    assert_eq!(site.spokes.len(), 4);
    for (_, s) in site.spokes {
        let start = grid_core::pad_to_point_dist(&b.pads[0], s.ax_nm, s.ay_nm);
        let end = grid_core::pad_to_point_dist(&b.pads[0], s.bx_nm, s.by_nm);
        assert!(start <= 2.0, "start={start}");
        assert!((end - gap_nm as f64).abs() <= 2.0, "end={end}");
    }
}

#[test]
fn probe_fallback_rejects_separating_obstacle_across_eroded_endpoint() {
    let mut b = single_pour(ZoneConnection::Thermal, None);
    let pid = b.pads[0].id;
    b.pad_thermals.insert(
        pid,
        PadThermal {
            thermal_gap_nm: Some(520_000),
            thermal_bridge_width_nm: Some(200_000),
            thermal_spoke_angle_deg: None,
        },
    );
    // Concave pour slit strictly between phys.bx (5.75mm) and probe.bx (5.825mm).
    let p = &mut b.planes[0];
    p.polygon_nm = vec![
        (0, 0),
        (5_780_000, 0),
        (5_780_000, 6_000_000),
        (5_790_000, 6_000_000),
        (5_790_000, 0),
        (14_000_000, 0),
        (14_000_000, 14_000_000),
        (0, 14_000_000),
    ];
    let d = DrcEngine::new(&b);
    let r = raster::Raster::new(&b, &d, &b.planes[0]).unwrap();
    let phys = spoke_rays(&b, &b.pads[0], &b.planes[0], 0)[0].clone();
    let probe = spoke_rays(&b, &b.pads[0], &b.planes[0], r.pitch + r.pitch / 2)[0].clone();
    assert_eq!(r.at(phys.bx_nm, phys.by_nm), None);
    assert!(r.at(probe.bx_nm, probe.by_nm).is_some());
    let site = ThermalSite::new(&b, &d, &b.planes[0], &b.pads[0], &r);
    assert_eq!(site.spokes.len(), 3);
    assert!(site
        .spokes
        .iter()
        .all(|(_, s)| !(s.ay_nm == s.by_nm && s.bx_nm > s.ax_nm)));
}
