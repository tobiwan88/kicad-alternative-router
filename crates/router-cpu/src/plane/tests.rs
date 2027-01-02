use super::*;
use crate::{
    escape::tests::{ball_grid, board},
    geometry::connectivity::NetPartition,
};
use drc_check::DrcEngine;
use grid_core::{BoardIR, CompiledConstraints, PlaneIR, SegmentIR, ZoneConnection};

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
            pad_connection: Default::default(),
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

fn single_pour(mode: ZoneConnection, pad_override: Option<ZoneConnection>) -> BoardIR {
    let mut b = fixture();
    b.planes.truncate(1);
    b.planes[0].pad_connection = mode;
    b.pad_zone_connections = vec![pad_override.unwrap_or_default(); b.pads.len()];
    b
}

fn full_cut(layer_idx: usize, x: i64, height: i64) -> SegmentIR {
    let mut s = barrier(layer_idx, x);
    s.ay_nm = 0;
    s.by_nm = height;
    s
}

#[test]
fn contacted_qfn_finalization_stitches_a_split_pour_once_unless_disabled() {
    let mut b = fixture();
    b.pads[1].x_nm = 6_000_000;
    b.fixed_segments.push(full_cut(0, 7_000_000, b.bbox_nm.3));
    for (skip_island_stitching, expected) in [(false, 1), (true, 0)] {
        let cfg = crate::RouterConfig {
            threads: 1,
            backend: crate::BackendMode::Cpu,
            enable_return_vias: false,
            enable_window_opt: false,
            phase6: crate::Phase6Config {
                plane_islands: true,
                plane_contacted_only: true,
                qfn_repair: true,
                skip_island_stitching,
                ..crate::Phase6Config::off()
            },
            ..Default::default()
        };
        let result = crate::route_board(&b, &cfg);
        assert_eq!(result.metrics.stitch_vias_added, expected);
        assert_eq!(result.metrics.phase6.plane_islands_stitched, expected);
        assert_eq!(result.metrics.plane_drop_tasks, 1);
        assert_eq!(result.vias.len(), 1 + expected);
    }
}

#[test]
fn t44_bisected_pour_stitches_once() {
    let b = fixture();
    let mut d = DrcEngine::new(&b);
    d.add_segment(full_cut(0, 7_000_000, b.bbox_nm.3));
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
    let mut drc = DrcEngine::new(&b);
    assert_eq!(Islands::build(&b, &drc, 1).len(), 1);
    let guard = PlaneGuard::capture(&b, &drc);
    drc.add_via(grid_core::ViaIR {
        net_id: 2,
        x_nm: 7_000_000,
        y_nm: 7_000_000,
        diameter_nm: 500_000,
        drill_nm: 250_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 3,
    });
    assert!(!guard.preserved(&b, &drc));
}

#[test]
fn oversized_bounds_coarsen_without_overflow() {
    let b = fixture();
    let mut p = b.planes[0].clone();
    p.bbox_nm = (0, 0, i64::MAX, i64::MAX);
    let r = raster::Raster::new(&b, &DrcEngine::new(&b), &p).unwrap();
    assert!(r.cells.len() <= 1_048_576);
}

mod anchor;
mod bridge;
mod guard;
mod joint;
mod raster_tests;
mod reconnect;
mod reconnect_guards;
mod relief;
mod reserve;
mod stitch_guard;
mod support;
mod support_cross;
mod thermal;
mod thermal_edges;
