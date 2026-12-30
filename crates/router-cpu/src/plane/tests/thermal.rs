use super::super::thermal::ThermalSite;
use super::*;

#[test]
fn t45_inner_spoke_envelopes() {
    let mut b = fixture();
    b.pads[2].layer_mask = 2;
    b.pads[2].x_nm = 5_000_000;
    b.pads[2].y_nm = 5_650_000;
    let mut d = DrcEngine::new(&b);
    d.add_segment(barrier(1, 5_650_000));
    let check = |d: &DrcEngine, expected| {
        let map = Islands::build(&b, d, 1);
        let site = ThermalSite::new(&b, d, &b.planes[1], &b.pads[0], &map.pours[1].1);
        assert_eq!(site.spokes.len(), expected);
        assert_eq!(site.starved(), expected < 2);
        assert_eq!(map.starved_sites.len(), usize::from(expected < 2));
    };
    check(&d, 2);
    d.add_segment(barrier(1, 4_350_000));
    check(&d, 1);
}

#[test]
fn connector_starvation_reported_on_all_four_layers() {
    let mut b = fixture();
    b.pads[0].layer_mask = 15;
    b.pads[2].layer_mask = 15;
    b.pads[2].x_nm = 5_000_000;
    b.pads[2].y_nm = 5_650_000;
    b.pads[2].is_through_hole = true;
    b.pads[2].drill_nm = 200_000;
    for layer in 2..4 {
        let mut p = b.planes[0].clone();
        p.layer_idx = layer;
        p.id = layer;
        p.is_inner = layer == 2;
        b.planes.push(p);
    }
    for p in &mut b.planes {
        p.thermal_min_spokes = 4
    }
    let cfg = crate::RouterConfig {
        backend: crate::BackendMode::Cpu,
        threads: 1,
        portfolio_size: 1,
        phase6: crate::Phase6Config {
            plane_islands: true,
            trace_thermals: true,
            ..crate::Phase6Config::off()
        },
        ..Default::default()
    };
    let result = crate::route_board(&b, &cfg);
    assert_eq!(result.metrics.estimated_thermal_risk, 4);
    let observations = result.metrics.phase6.thermal_trace.as_ref().unwrap();
    assert_eq!(
        observations
            .iter()
            .filter(|o| o.after.available < o.minimum || o.after.isolated)
            .count(),
        4
    );
    assert!(observations.iter().all(|o| o.minimum == 4));
    assert!(result.metrics.phase6.finalize_ms > 0.0);
    assert!(result
        .constraint_report
        .warnings
        .iter()
        .any(|w| w == "4 starved thermal sites"));
}

#[test]
fn concave_pour_gap_rejects_crossing_spoke() {
    let mut b = fixture();
    b.planes.truncate(1);
    let p = &mut b.planes[0];
    p.polygon_nm = vec![
        (0, 0),
        (5_300_000, 0),
        (5_300_000, 6_000_000),
        (5_500_000, 6_000_000),
        (5_500_000, 0),
        (8_000_000, 0),
        (8_000_000, 14_000_000),
        (0, 14_000_000),
    ];
    p.bbox_nm = (0, 0, 8_000_000, 14_000_000);
    let d = DrcEngine::new(&b);
    let r = raster::Raster::new(&b, &d, &b.planes[0]).unwrap();
    assert!(r.at(5_600_000, 5_000_000).is_some());
    let site = ThermalSite::new(&b, &d, &b.planes[0], &b.pads[0], &r);
    assert_eq!(
        site.spokes.len(),
        3,
        "{:?}",
        site.spokes
            .iter()
            .map(|(_, s)| (s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm))
            .collect::<Vec<_>>()
    );
    assert!(site
        .spokes
        .iter()
        .all(|(_, s)| !(s.ay_nm == s.by_nm && s.bx_nm > s.ax_nm)));
}

#[test]
fn pad_thermal_overrides_change_carve_and_rotate_spokes() {
    let mut b = single_pour(ZoneConnection::Thermal, None);
    let pad = &b.pads[0];
    b.pad_thermals.insert(
        pad.id,
        grid_core::PadThermal {
            thermal_gap_nm: Some(500_000),
            thermal_bridge_width_nm: Some(400_000),
            thermal_spoke_angle_deg: Some(45.0),
        },
    );
    let d = DrcEngine::new(&b);
    let p = &b.planes[0];
    let r = raster::Raster::new(&b, &d, p).unwrap();
    assert!(r.at(pad.x_nm + pad.hx_nm + 350_000, pad.y_nm).is_none());
    let site = ThermalSite::new(&b, &d, p, pad, &r);
    assert_eq!(site.spokes.len(), 4);
    for (_, s) in site.spokes {
        assert_eq!(s.width_nm, 400_000);
        assert_eq!((s.bx_nm - s.ax_nm).abs(), (s.by_nm - s.ay_nm).abs());
        assert!(grid_core::pad_to_point_dist(pad, s.ax_nm, s.ay_nm) <= 1.0);
        let dist = grid_core::pad_to_point_dist(pad, s.bx_nm, s.by_nm);
        assert!((dist - 500_000.0).abs() <= 2.0, "dist={dist}");
    }
}

#[test]
fn raster_spokes_extend_by_exact_margin_without_wide_spoke_overshoot() {
    let mut b = fixture();
    let mut pad = b.pads[0].clone();
    pad.angle_deg = 0.0;
    b.pad_thermals.insert(
        pad.id,
        grid_core::PadThermal {
            thermal_bridge_width_nm: Some(1_000_000),
            ..Default::default()
        },
    );
    let plane = &b.planes[0];
    let ray = |ext| spoke_rays(&b, &pad, plane, ext)[0].clone();
    let physical = ray(0);
    assert_eq!(physical.ax_nm, pad.x_nm + pad.hx_nm);
    assert_eq!(physical.bx_nm - physical.ax_nm, 250_000);
    for ext in [50_000, 175_000] {
        assert_eq!(ray(ext).bx_nm, physical.bx_nm + ext);
    }
}

#[test]
fn wide_diagonal_spokes_survive_minor_polygon_corner_clip_when_core_fits() {
    let mut b = single_pour(ZoneConnection::Thermal, None);
    let pad = &mut b.pads[0];
    pad.hx_nm = 1_500_000;
    pad.hy_nm = 1_500_000;
    pad.bound_r_nm = 1_500_000;
    pad.corner_r_nm = 1_500_000;
    pad.angle_deg = 0.0;
    let (cx, cy, pid) = (pad.x_nm, pad.y_nm, pad.id);
    b.pad_thermals.insert(
        pid,
        grid_core::PadThermal {
            thermal_gap_nm: Some(500_000),
            thermal_bridge_width_nm: Some(1_000_000),
            thermal_spoke_angle_deg: Some(45.0),
        },
    );
    let set_zone = |b: &mut BoardIR, y0: i64| {
        let p = &mut b.planes[0];
        p.min_thickness_nm = 250_000;
        p.clearance_nm = 220_000;
        p.bbox_nm = (cx - 1_900_000, y0, cx + 1_700_000, cy + 4_800_000);
        p.polygon_nm = vec![
            (p.bbox_nm.0, p.bbox_nm.1),
            (p.bbox_nm.2, p.bbox_nm.1),
            (p.bbox_nm.2, p.bbox_nm.3),
            (p.bbox_nm.0, p.bbox_nm.3),
        ];
    };
    set_zone(&mut b, cy - 1_700_000);
    let d = DrcEngine::new(&b);
    let r = raster::Raster::new(&b, &d, &b.planes[0]).unwrap();
    let site = ThermalSite::new(&b, &d, &b.planes[0], &b.pads[0], &r);
    assert_eq!(site.spokes.len(), 4);
    assert!(!site.starved());
    drop(d);

    set_zone(&mut b, cy - 1_550_000);
    let d = DrcEngine::new(&b);
    let r = raster::Raster::new(&b, &d, &b.planes[0]).unwrap();
    let clipped = ThermalSite::new(&b, &d, &b.planes[0], &b.pads[0], &r);
    assert_eq!(clipped.spokes.len(), 2);
}
