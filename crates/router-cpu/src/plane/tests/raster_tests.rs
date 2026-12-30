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
