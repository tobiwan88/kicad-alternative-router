use super::*;
use crate::{
    escape::tests::{ball_grid, board},
    geometry::connectivity::NetPartition,
};
use drc_check::DrcEngine;
use grid_core::{BoardIR, CompiledConstraints, PlaneIR, SegmentIR};

fn fixture() -> BoardIR {
    let mut pads = ball_grid(2, 4_000_000, 250_000);
    pads.truncate(3);
    pads[0].layer_mask = 3;
    pads[0].is_through_hole = true;
    pads[0].drill_nm = 200_000;
    pads[1].net_id = 1;
    pads[2].net_id = 2;
    let mut b = board(4, (500_000, 250_000), pads);
    for l in 0..2 {
        b.planes.push(PlaneIR {
            id: l,
            net_id: 1,
            layer_idx: l,
            polygon_nm: b.outline_nm.clone(),
            bbox_nm: b.bbox_nm,
            area_nm2: 196e12,
            clearance_nm: 100_000,
            is_inner: l == 1,
            thermal_gap_nm: 250_000,
            thermal_bridge_width_nm: 200_000,
            min_thickness_nm: 150_000,
            priority: 0,
            thermal_min_spokes: 2,
        });
    }
    b
}
fn barrier(layer_idx: usize, x: i64) -> SegmentIR {
    SegmentIR {
        net_id: 2,
        layer_idx,
        width_nm: 150_000,
        ax_nm: x,
        bx_nm: x,
        ay_nm: 500_000,
        by_nm: 13_500_000,
    }
}
#[test]
fn t44_bisected_pour_stitches_once() {
    let b = fixture();
    let mut d = DrcEngine::new(&b);
    let mut s = barrier(0, 7_000_000);
    s.ay_nm = 0;
    s.by_nm = b.bbox_nm.3;
    d.add_segment(s);
    let map = Islands::build(&b, &d, 1);
    assert_eq!(
        map.pours[0]
            .1
            .cells
            .iter()
            .copied()
            .filter(|&id| id != 0)
            .collect::<std::collections::BTreeSet<_>>()
            .len(),
        2
    );
    assert_eq!(NetPartition::of_with_islands(&b, &d, 1, &map).len(), 2);
    let mut c = CompiledConstraints::empty(&b);
    c.via_forbidden = vec![true, false];
    assert_eq!(stitch_orphan_islands(&b, &mut d, &c, 1, false), 0);
    c.via_forbidden[0] = false;
    assert_eq!(stitch_orphan_islands(&b, &mut d, &c, 1, false), 1);
    let v = d.vias[0].clone().unwrap();
    assert!(d.is_via_legal(&v, Some(0)));
    assert_eq!(NetPartition::of_with_islands(&b, &d, 1, &map).len(), 1);
    assert_eq!(stitch_orphan_islands(&b, &mut d, &c, 1, false), 0);
}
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
        let site = thermal::ThermalSite::new(&b, d, &b.planes[1], &b.pads[0], &map.pours[1].1);
        assert_eq!(site.spokes.len(), expected);
        assert_eq!(site.starved(), expected < 2);
        assert_eq!(map.starved, usize::from(expected < 2));
    };
    check(&d, 2);
    d.add_segment(barrier(1, 4_350_000));
    check(&d, 1);
}

#[test]
fn minimum_thickness_opens_narrow_neck() {
    let mut b = fixture();
    b.planes.truncate(1);
    let p = &mut b.planes[0];
    p.polygon_nm = vec![
        (0, 0),
        (6_000_000, 0),
        (6_000_000, 6_950_000),
        (8_000_000, 6_950_000),
        (8_000_000, 0),
        (14_000_000, 0),
        (14_000_000, 14_000_000),
        (8_000_000, 14_000_000),
        (8_000_000, 7_050_000),
        (6_000_000, 7_050_000),
        (6_000_000, 14_000_000),
        (0, 14_000_000),
    ];
    assert_eq!(Islands::build(&b, &DrcEngine::new(&b), 1).len(), 2);
    b.planes[0].min_thickness_nm = 50_000;
    assert_eq!(Islands::build(&b, &DrcEngine::new(&b), 1).len(), 1);
}

#[test]
fn oversized_bounds_coarsen_without_overflow() {
    let b = fixture();
    let mut p = b.planes[0].clone();
    p.bbox_nm = (0, 0, i64::MAX, i64::MAX);
    let r = raster::Raster::new(&b, &DrcEngine::new(&b), &p).unwrap();
    assert!(r.cells.len() <= 1_048_576);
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
            ..Default::default()
        },
        ..Default::default()
    };
    let result = crate::route_board(&b, &cfg);
    assert_eq!(result.metrics.estimated_thermal_risk, 4);
    assert!(result.metrics.phase6.finalize_ms > 0.0);
    assert!(result
        .constraint_report
        .warnings
        .iter()
        .any(|w| w == "4 starved thermal sites"));
}
