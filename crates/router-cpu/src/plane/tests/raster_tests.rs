use super::super::thermal::ThermalSite;
use super::*;
use grid_core::PadThermal;

#[test]
fn choose_grid_is_monotone_and_exact_across_thresholds() {
    let thresholds = [
        50_000, 60_000, 75_000, 150_000, 150_001, 200_000, 200_001, 225_000, 225_001, 250_000,
        300_000, 500_000,
    ];
    let mut prev_eff = 0;
    for t in thresholds {
        let (pitch, _, len, size) = raster::choose_grid(20_000_000, 20_000_000, t).unwrap();
        let eff = size as i64 * pitch;
        assert!(eff >= t, "t={t} eff={eff}");
        assert!(eff - t < size as i64, "t={t} eff={eff} size={size}");
        assert!((25_000..=75_000).contains(&pitch), "t={t} pitch={pitch}");
        assert!(len <= 1_048_576, "t={t} len={len}");
        assert!(eff >= prev_eff, "t={t} eff={eff} prev_eff={prev_eff}");
        prev_eff = eff;
    }
}

#[test]
fn choose_grid_coarsens_by_stepping_kernel_before_doubling() {
    let (pitch, _, len, size) = raster::choose_grid(100_000_000, 80_000_000, 250_000).unwrap();
    assert!(len <= 1_048_576);
    assert_eq!(size, 2);
    assert_eq!(pitch, 125_000);
    assert_eq!(size as i64 * pitch, 250_000);

    let (_, _, max_len, _) = raster::choose_grid(i64::MAX, i64::MAX, 250_000).unwrap();
    assert!(max_len <= 1_048_576);
    let (_, _, all_max_len, _) = raster::choose_grid(i64::MAX, i64::MAX, i64::MAX).unwrap();
    assert!(all_max_len <= 1_048_576);
    for (w, h, t) in [
        (0, 10, 150_000),
        (10, -1, 150_000),
        (10, 10, 0),
        (i64::MIN, 10, 150_000),
        (10, 10, i64::MIN),
    ] {
        assert_eq!(raster::choose_grid(w, h, t), None, "w={w} h={h} t={t}");
    }
}

#[test]
fn narrow_neck_opens_below_threshold_and_survives_above_at_250um() {
    let mut b = single_pour(ZoneConnection::Thermal, None);
    b.planes[0].min_thickness_nm = 250_000;
    // Align neck center to a 62.5 um row center so 220 um spans 3 rows (< size=4).
    let neck = |half: i64| {
        let y = 7_031_250;
        vec![
            (0, 0),
            (6_000_000, 0),
            (6_000_000, y - half),
            (8_000_000, y - half),
            (8_000_000, 0),
            (14_000_000, 0),
            (14_000_000, 14_000_000),
            (8_000_000, 14_000_000),
            (8_000_000, y + half),
            (6_000_000, y + half),
            (6_000_000, 14_000_000),
            (0, 14_000_000),
        ]
    };
    b.planes[0].polygon_nm = neck(110_000);
    assert_eq!(Islands::build(&b, &DrcEngine::new(&b), 1).len(), 2);
    b.planes[0].polygon_nm = neck(160_000);
    assert_eq!(Islands::build(&b, &DrcEngine::new(&b), 1).len(), 1);
}

#[test]
fn diagonal_250um_corner_survives_across_raster_translations() {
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
        PadThermal {
            thermal_gap_nm: Some(500_000),
            thermal_bridge_width_nm: Some(1_000_000),
            thermal_spoke_angle_deg: Some(45.0),
        },
    );
    let poly_box = (
        cx - 1_900_000,
        cy - 1_700_000,
        cx + 1_700_000,
        cy + 4_800_000,
    );
    let p = &mut b.planes[0];
    p.min_thickness_nm = 250_000;
    p.clearance_nm = 220_000;
    p.polygon_nm = vec![
        (poly_box.0, poly_box.1),
        (poly_box.2, poly_box.1),
        (poly_box.2, poly_box.3),
        (poly_box.0, poly_box.3),
    ];
    let d = DrcEngine::new(&b);
    let offsets = [0, 12_500, 25_000, 37_500, 50_000];
    for dx in offsets {
        for dy in offsets {
            let mut p = b.planes[0].clone();
            p.bbox_nm = (poly_box.0 - dx, poly_box.1 - dy, poly_box.2, poly_box.3);
            let r = raster::Raster::new(&b, &d, &p).unwrap();
            let site = ThermalSite::new(&b, &d, &p, &b.pads[0], &r);
            assert_eq!(site.spokes.len(), 4, "dx={dx} dy={dy}");
        }
    }
}

#[test]
fn small_pour_above_min_thickness_survives() {
    let mut b = single_pour(ZoneConnection::Thermal, None);
    for (i, pad) in b.pads.iter_mut().enumerate() {
        pad.x_nm = 12_000_000;
        pad.y_nm = 10_000_000 + i as i64 * 1_000_000;
    }
    let p = &mut b.planes[0];
    p.min_thickness_nm = 250_000;
    p.bbox_nm = (1_000_000, 1_000_000, 1_400_000, 1_400_000);
    p.polygon_nm = vec![
        (1_000_000, 1_000_000),
        (1_400_000, 1_000_000),
        (1_400_000, 1_400_000),
        (1_000_000, 1_400_000),
    ];
    assert_eq!(Islands::build(&b, &DrcEngine::new(&b), 1).len(), 1);
}

fn assert_islands_eq(a: &Islands, b: &Islands) {
    assert_eq!(a.pours.len(), b.pours.len());
    for ((la, ra), (lb, rb)) in a.pours.iter().zip(&b.pours) {
        assert_eq!((la, ra.width, ra.pitch), (lb, rb.width, rb.pitch));
        assert_eq!(ra.cells, rb.cells);
    }
    assert_eq!(a.parts.len(), b.parts.len());
    for (pa, pb) in a.parts.iter().zip(&b.parts) {
        assert_eq!(pa.area.to_bits(), pb.area.to_bits());
    }
    assert_eq!(a.contacts, b.contacts);
    assert_eq!(a.overlaps, b.overlaps);
    assert_eq!(a.envelopes.len(), b.envelopes.len());
    assert_eq!(a.starved_sites, b.starved_sites);
}

#[test]
fn static_raster_cache_and_spatial_queries_match_full_build() {
    use super::super::islands::RasterCache;
    let mut b = single_pour(ZoneConnection::Thermal, None);
    // Put net 2 in class 1 with a 3 mm class-pair clearance to exercise max_plane_clearance.
    b.nets[1].class_id = 1;
    b.rules.class_pair_clearances.insert((0, 1), 3_000_000);
    b.keepouts.push(grid_core::KeepoutIR {
        layer_mask: 1,
        block_tracks: true,
        block_vias: true,
        polygon_nm: vec![
            (9_000_000, 1_000_000),
            (10_000_000, 1_000_000),
            (10_000_000, 2_000_000),
            (9_000_000, 2_000_000),
        ],
        holes_nm: Vec::new(),
        circle: None,
        bbox_nm: (9_000_000, 1_000_000, 10_000_000, 2_000_000),
        is_board_cutout: true,
        clearance_nm: 250_000,
    });
    let mut hi_pour = b.planes[0].clone();
    hi_pour.id = 1;
    hi_pour.net_id = 2;
    hi_pour.priority = 1;
    hi_pour.bbox_nm = (11_000_000, 11_000_000, 13_000_000, 13_000_000);
    hi_pour.polygon_nm = vec![
        (11_000_000, 11_000_000),
        (13_000_000, 11_000_000),
        (13_000_000, 13_000_000),
        (11_000_000, 13_000_000),
    ];
    b.planes.push(hi_pour);

    let mut d = DrcEngine::new(&b);
    let mut cache = RasterCache::default();
    let pg = PlaneGuard::capture_with(&b, &d, GuardMode::ContactedCopper);
    assert_islands_eq(
        &Islands::build(&b, &d, 1),
        &Islands::build_cached(&b, &d, 1, &mut cache),
    );
    // Add a wide-clearance foreign segment and a via with drill_nm > diameter_nm.
    let seg_id = d.add_segment(SegmentIR {
        net_id: 2,
        layer_idx: 0,
        width_nm: 201_000,
        ax_nm: 6_500_000,
        ay_nm: 0,
        bx_nm: 6_500_000,
        by_nm: 14_000_000,
    });
    let via_id = d.add_via(grid_core::ViaIR {
        net_id: 2,
        x_nm: 2_500_000,
        y_nm: 2_500_000,
        diameter_nm: 300_000,
        drill_nm: 700_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 3,
    });
    assert_islands_eq(
        &Islands::build(&b, &d, 1),
        &Islands::build_cached(&b, &d, 1, &mut cache),
    );
    // Add a segment crossing a thermal spoke to exercise ThermalSite::new_indexed spatial lookup.
    let spoke_cut = d.add_segment(SegmentIR {
        net_id: 2,
        layer_idx: 0,
        width_nm: 151_000,
        ax_nm: b.pads[0].x_nm + 400_000,
        ay_nm: b.pads[0].y_nm - 1_000_000,
        bx_nm: b.pads[0].x_nm + 400_000,
        by_nm: b.pads[0].y_nm + 1_000_000,
    });
    assert_islands_eq(
        &Islands::build(&b, &d, 1),
        &Islands::build_cached(&b, &d, 1, &mut cache),
    );
    assert!(pg.regression(&b, &d).is_some());
    // Remove dynamic items and verify the reused cache reverts cleanly to the base build.
    d.remove_segment(spoke_cut);
    d.remove_segment(seg_id);
    d.remove_via(via_id);
    assert_eq!(pg.regression(&b, &d), None);
    assert_islands_eq(
        &Islands::build(&b, &d, 1),
        &Islands::build_cached(&b, &d, 1, &mut cache),
    );
}

fn full_scan_dynamic_raster(b: &BoardIR, d: &DrcEngine, p: &grid_core::PlaneIR) -> Vec<usize> {
    use super::super::raster::COPPER;
    use super::super::raster_static::StaticRaster;
    use grid_core::geom::dist_pt_seg;

    let base = StaticRaster::new(b, p).unwrap();
    let mut cells: Vec<usize> = base
        .mask
        .iter()
        .map(|&m| if m != 0 { COPPER } else { 0 })
        .collect();
    let l = p.layer_idx;
    let clr = |n| b.pair_clearance_nm(p.net_id, n).max(p.clearance_nm);
    for s in d
        .segs
        .iter()
        .flatten()
        .filter(|s| s.layer_idx == l && s.net_id != p.net_id)
    {
        let (a, c, e, f) = (s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm);
        let m = clr(s.net_id)
            .saturating_add(s.width_nm / 2)
            .saturating_add(base.spec.pitch / 2);
        for (i, cell) in cells.iter_mut().enumerate() {
            let (x, y) = base.spec.point(i);
            if *cell != 0 && dist_pt_seg(x, y, a, c, e, f) <= m as f64 {
                *cell = 0;
            }
        }
    }
    for v in d.vias.iter().flatten().filter(|v| {
        v.net_id != p.net_id
            && (v.top_layer.min(v.bottom_layer)..=v.top_layer.max(v.bottom_layer)).contains(&l)
    }) {
        let m = clr(v.net_id)
            .saturating_add(v.diameter_nm / 2)
            .max(b.rules.min_hole_clearance_nm.saturating_add(v.drill_nm / 2))
            .saturating_add(base.spec.pitch / 2);
        for (i, cell) in cells.iter_mut().enumerate() {
            let (x, y) = base.spec.point(i);
            if *cell != 0 && (x as f64 - v.x_nm as f64).hypot(y as f64 - v.y_nm as f64) <= m as f64
            {
                *cell = 0;
            }
        }
    }
    cells
}

fn full_scan_spokes_clear(
    b: &BoardIR,
    d: &DrcEngine,
    p: &grid_core::PlaneIR,
    pad: &grid_core::PadIR,
) -> usize {
    use grid_core::geom::{dist_pt_seg, dist_seg_seg};

    let l = p.layer_idx;
    let clr = |n| b.pair_clearance_nm(p.net_id, n).max(p.clearance_nm);
    super::super::thermal::spoke_rays(b, pad, p, 0)
        .into_iter()
        .filter(|s| {
            let (a, c, e, f) = (s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm);
            !d.segs.iter().flatten().any(|t| {
                t.net_id != p.net_id
                    && t.layer_idx == l
                    && dist_seg_seg(a, c, e, f, t.ax_nm, t.ay_nm, t.bx_nm, t.by_nm)
                        < clr(t.net_id).saturating_add(t.width_nm.saturating_add(s.width_nm) / 2)
                            as f64
            }) && !d.vias.iter().flatten().any(|v| {
                v.net_id != p.net_id
                    && (v.top_layer.min(v.bottom_layer)..=v.top_layer.max(v.bottom_layer))
                        .contains(&l)
                    && dist_pt_seg(v.x_nm, v.y_nm, a, c, e, f)
                        < clr(v.net_id).saturating_add(v.diameter_nm.saturating_add(s.width_nm) / 2)
                            as f64
            })
        })
        .count()
}

#[test]
fn full_scan_parity_odd_widths_oversized_drills_and_extreme_bounds() {
    let mut b = single_pour(ZoneConnection::Thermal, None);
    b.planes[0].min_thickness_nm = 1; // size=1 so Raster::new skips morphological opening for raw parity.
    b.rules.min_hole_clearance_nm = 1_500_000;
    b.nets[1].class_id = 1;
    b.rules.class_pair_clearances.insert((0, 1), 3_000_000);
    let mut d = DrcEngine::new(&b);
    d.add_segment(SegmentIR {
        net_id: 2,
        layer_idx: 0,
        width_nm: 200_001,
        ax_nm: 8_500_000,
        ay_nm: 0,
        bx_nm: 8_500_000,
        by_nm: 14_000_000,
    });
    d.add_segment(SegmentIR {
        net_id: 2,
        layer_idx: 0,
        width_nm: 151_001,
        ax_nm: b.pads[0].x_nm + 350_000,
        ay_nm: b.pads[0].y_nm - 1_000_000,
        bx_nm: b.pads[0].x_nm + 350_000,
        by_nm: b.pads[0].y_nm + 1_000_000,
    });
    d.add_via(grid_core::ViaIR {
        net_id: 2,
        x_nm: 2_000_000,
        y_nm: 12_000_000,
        diameter_nm: 300_001,
        drill_nm: 700_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 3,
    });
    let r = raster::Raster::new(&b, &d, &b.planes[0]).unwrap();
    assert_eq!(r.cells, full_scan_dynamic_raster(&b, &d, &b.planes[0]));
    // Verify spoke count matches an independent full-scan clearance check (no grid calls).
    let site = ThermalSite::new(&b, &d, &b.planes[0], &b.pads[0], &r);
    assert!(site.spokes.len() <= full_scan_spokes_clear(&b, &d, &b.planes[0], &b.pads[0]));
    let mut b_spoke = single_pour(ZoneConnection::Thermal, None);
    b_spoke.planes[0].clearance_nm = 50_000;
    let mut d_spoke = DrcEngine::new(&b_spoke);
    d_spoke.add_segment(SegmentIR {
        net_id: 2,
        layer_idx: 0,
        width_nm: 151_001,
        ax_nm: b_spoke.pads[0].x_nm + 500_000,
        ay_nm: b_spoke.pads[0].y_nm - 600_000,
        bx_nm: b_spoke.pads[0].x_nm + 500_000,
        by_nm: b_spoke.pads[0].y_nm + 600_000,
    });
    d_spoke.add_via(grid_core::ViaIR {
        net_id: 2,
        x_nm: b_spoke.pads[0].x_nm - 600_000,
        y_nm: b_spoke.pads[0].y_nm,
        diameter_nm: 300_001,
        drill_nm: 700_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 3,
    });
    let r_spoke = raster::Raster::new(&b_spoke, &d_spoke, &b_spoke.planes[0]).unwrap();
    assert_eq!(
        ThermalSite::new(
            &b_spoke,
            &d_spoke,
            &b_spoke.planes[0],
            &b_spoke.pads[0],
            &r_spoke
        )
        .spokes
        .len(),
        full_scan_spokes_clear(&b_spoke, &d_spoke, &b_spoke.planes[0], &b_spoke.pads[0])
    );

    // Extreme clearance and bbox must saturate without panic or wrap.
    let mut b_ext = single_pour(ZoneConnection::Thermal, None);
    b_ext.planes[0].min_thickness_nm = 1;
    b_ext.rules.min_hole_clearance_nm = i64::MAX / 2;
    b_ext.planes[0].clearance_nm = i64::MAX / 2;
    b_ext.planes[0].bbox_nm = (0, 0, i64::MAX, i64::MAX);
    let mut d_ext = DrcEngine::new(&b_ext);
    d_ext.add_segment(SegmentIR {
        net_id: 2,
        layer_idx: 0,
        width_nm: 200_001,
        ax_nm: 1_000_000,
        ay_nm: 1_000_000,
        bx_nm: 9_000_000,
        by_nm: 9_000_000,
    });
    d_ext.add_via(grid_core::ViaIR {
        net_id: 2,
        x_nm: 5_000_000,
        y_nm: 5_000_000,
        diameter_nm: 300_001,
        drill_nm: 700_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 3,
    });
    let r_ext = raster::Raster::new(&b_ext, &d_ext, &b_ext.planes[0]).unwrap();
    assert!(r_ext.cells.len() <= 1_048_576);
    assert_eq!(
        r_ext.cells,
        full_scan_dynamic_raster(&b_ext, &d_ext, &b_ext.planes[0])
    );
}
