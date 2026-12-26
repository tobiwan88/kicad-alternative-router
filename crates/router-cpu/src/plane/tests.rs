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
            ..crate::Phase6Config::off()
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
    let site = thermal::ThermalSite::new(&b, &d, &b.planes[0], &b.pads[0], &r);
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

fn single_pour(mode: ZoneConnection, pad_override: Option<ZoneConnection>) -> BoardIR {
    let mut b = fixture();
    b.planes.truncate(1);
    b.planes[0].pad_connection = mode;
    b.pad_zone_connections = vec![pad_override.unwrap_or_default(); b.pads.len()];
    b
}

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
    assert_eq!(map.starved, 0);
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
    assert_eq!(map.starved, 0);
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
    assert_eq!(map.starved, 2);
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
    assert_eq!(map.starved, 1);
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
    assert_eq!(Islands::build(&b, &d, 1).starved, 2);

    d.add_segment(SegmentIR {
        net_id: 1,
        layer_idx: 0,
        width_nm: 150_000,
        ax_nm: 5_000_000,
        ay_nm: 5_000_000,
        bx_nm: 5_000_000,
        by_nm: 7_000_000,
    });
    assert_eq!(Islands::build(&b, &d, 1).starved, 2);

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
    assert_eq!(map.starved, 2);
    assert_eq!(NetPartition::of_with_islands(&b, &d, 1, &map).len(), 2);
}

#[test]
fn single_pad_pour_without_an_alternative_anchor_is_not_penalized() {
    let b = fixture();
    let d = DrcEngine::new(&b);
    assert_eq!(Islands::build(&b, &d, 1).starved, 0);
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
    let site = thermal::ThermalSite::new(&b, &d, p, pad, &r);
    assert_eq!(site.spokes.len(), 4);
    for (_, s) in site.spokes {
        assert_eq!(s.width_nm, 400_000);
        assert_eq!((s.bx_nm - s.ax_nm).abs(), (s.by_nm - s.ay_nm).abs());
        assert!(grid_core::pad_to_point_dist(pad, s.ax_nm, s.ay_nm) <= 1.0);
        assert!(grid_core::pad_to_point_dist(pad, s.bx_nm, s.by_nm) > 500_000.0);
    }
}

#[test]
fn exit_cost_only_protects_locally_constrained_thermal_pads() {
    let mut b = single_pour(ZoneConnection::Thermal, None);
    let mut grid = grid_core::RoutingGrid::build(&b, 100_000);
    let initial = grid.pad_proximity_penalty.clone();
    reserve_thermal_exits(&b, &mut grid, 120, &[]);
    assert_eq!(initial, grid.pad_proximity_penalty);
    b.pad_thermals.insert(
        b.pads[0].id,
        grid_core::PadThermal {
            thermal_gap_nm: Some(300_000),
            ..Default::default()
        },
    );
    reserve_thermal_exits(&b, &mut grid, 0, &[]);
    assert_eq!(initial, grid.pad_proximity_penalty);
    reserve_thermal_exits(&b, &mut grid, 120, &[]);
    let changed: Vec<_> = initial
        .iter()
        .zip(&grid.pad_proximity_penalty)
        .enumerate()
        .filter(|(_, (a, b))| a != b)
        .collect();
    assert!(!changed.is_empty());
    for (idx, (_, value)) in changed {
        assert!(idx < grid.width * grid.height);
        assert_eq!(*value, 120);
        assert_eq!(grid.plane_net[idx], 1);
    }
}

#[test]
fn feedback_targets_inherited_thermal_without_local_metadata() {
    let board = single_pour(ZoneConnection::Thermal, None);
    let mut grid = grid_core::RoutingGrid::build(&board, 100_000);
    let initial = grid.pad_proximity_penalty.clone();
    let mut focus = [crate::FocusWindow {
        kind: "starved_thermal".into(),
        net_id: 2,
        bbox_nm: board.bbox_nm,
    }];
    reserve_thermal_exits(&board, &mut grid, 120, &focus);
    assert_eq!(initial, grid.pad_proximity_penalty);
    focus[0].net_id = 1;
    reserve_thermal_exits(&board, &mut grid, 120, &focus);
    assert_ne!(initial, grid.pad_proximity_penalty);
}
