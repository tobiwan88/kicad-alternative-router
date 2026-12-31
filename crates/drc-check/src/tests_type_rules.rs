use super::*;
use dsn_ses_io::dsn::DsnViaDef;
use grid_core::{DesignRules, LayerIR, NetClassIR, NetIR, TypeRules};

pub(super) fn base_board(layers: usize) -> BoardIR {
    let layer_names: Vec<&str> = match layers {
        2 => vec!["F.Cu", "B.Cu"],
        _ => vec!["F.Cu", "In1.Cu", "B.Cu"],
    };
    BoardIR {
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
        name: "type_rules".into(),
        layers: layer_names
            .iter()
            .enumerate()
            .map(|(i, n)| LayerIR {
                index: i,
                name: (*n).into(),
                is_power_plane: false,
            })
            .collect(),
        outline_nm: vec![
            (0, 0),
            (10_000_000, 0),
            (10_000_000, 10_000_000),
            (0, 10_000_000),
        ],
        bbox_nm: (0, 0, 10_000_000, 10_000_000),
        rules: DesignRules {
            default_track_width_nm: 127_000,
            min_track_width_nm: 127_000,
            min_clearance_nm: 127_000,
            min_copper_edge_clearance_nm: 100_000,
            min_hole_clearance_nm: 200_000,
            inner_pth_hole_clearance_nm: 200_000,
            min_hole_to_hole_nm: 200_000,
            min_via_diameter_nm: 500_000,
            min_via_drill_nm: 300_000,
            ..Default::default()
        },
        netclasses: vec![NetClassIR {
            id: 0,
            name: "Default".into(),
            width_nm: 127_000,
            clearance_nm: 127_000,
            via_def_idx: 0,
        }],
        nets: vec![
            NetIR {
                id: 1,
                name: "A".into(),
                class_id: 0,
                width_nm: 127_000,
                clearance_nm: 127_000,
                via_def_idx: 0,
                pad_ids: vec![],
            },
            NetIR {
                id: 2,
                name: "B".into(),
                class_id: 0,
                width_nm: 127_000,
                clearance_nm: 127_000,
                via_def_idx: 0,
                pad_ids: vec![],
            },
        ],
        pads: vec![],
        keepouts: vec![],
        planes: vec![],
        via_defs: vec![DsnViaDef {
            name: "V".into(),
            diameter_nm: 500_000,
            drill_nm: 300_000,
            layers: layer_names.into_iter().map(Into::into).collect(),
        }],
        dominant_inner_plane_net: vec![None; layers],
        ref_pad_pair_clearance_nm: Default::default(),
        stackup: grid_core::StackupIR::default_fr4(&["F.Cu".into(), "B.Cu".into()]),
        fixed_segments: vec![],
        fixed_vias: vec![],
        tuning_profiles: Default::default(),
    }
}

pub(super) fn seg_on(net_id: u32, layer_idx: usize, y_nm: i64) -> SegmentIR {
    SegmentIR {
        net_id,
        layer_idx,
        width_nm: 127_000,
        ax_nm: 1_000_000,
        ay_nm: y_nm,
        bx_nm: 4_000_000,
        by_nm: y_nm,
    }
}

pub(super) fn via_at(net_id: u32, x_nm: i64, y_nm: i64, layers: usize) -> ViaIR {
    ViaIR {
        net_id,
        x_nm,
        y_nm,
        diameter_nm: 500_000,
        drill_nm: 300_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: layers - 1,
    }
}

#[test]
fn pad_to_track_and_track_to_track_are_distinct_across_all_drc_apis() {
    let mut b = base_board(2);
    b.rules.type_rules = TypeRules {
        pad_to_track_clearance_nm: 200_000,
        track_to_track_clearance_nm: 140_000,
        ..Default::default()
    };
    b.pads.push(PadIR {
        id: 0,
        reference: "U1".into(),
        pad_num: "1".into(),
        net_id: 2,
        x_nm: 2_500_000,
        y_nm: 5_000_000,
        layer_mask: 1,
        shape: PadShape::Circle,
        hx_nm: 200_000,
        hy_nm: 200_000,
        corner_r_nm: 200_000,
        angle_deg: 0.0,
        is_through_hole: false,
        is_npth: false,
        drill_nm: 0,
        local_clearance_nm: 0,
        bound_r_nm: 200_000,
    });
    let mut drc = DrcEngine::new(&b);
    let pad_seg = seg_on(1, 0, 5_000_000 + 200_000 + 63_500 + 190_000);
    assert!(matches!(
        drc.find_segment_conflict(&pad_seg, None),
        Some((_, _, ViolationKind::SegmentPadClearance))
    ));
    assert!(drc
        .find_all_segment_conflicts(&pad_seg, None)
        .iter()
        .any(|c| c.2 == ViolationKind::SegmentPadClearance));
    let sid = drc.add_segment(pad_seg);
    assert!(drc
        .check_all()
        .iter()
        .any(|v| v.kind == ViolationKind::SegmentPadClearance && v.required_nm == 200_000));
    drc.remove_segment(sid);

    let ref_seg = seg_on(2, 0, 2_000_000);
    drc.add_segment(ref_seg);
    let close_track = seg_on(1, 0, 2_000_000 + 127_000 + 135_000);
    let ok_track = seg_on(1, 0, 2_000_000 + 127_000 + 145_000);
    assert!(matches!(
        drc.find_segment_conflict(&close_track, None),
        Some((_, _, ViolationKind::SegmentSegmentClearance))
    ));
    assert!(drc.find_segment_conflict(&ok_track, None).is_none());
}

#[test]
fn via_hole_to_track_and_hole_to_hole_same_vs_diff_net() {
    let mut b = base_board(2);
    b.rules.type_rules = TypeRules {
        via_track_outer_nm: 300_000,
        via_same_net_hole_to_hole_nm: 254_000,
        via_diff_net_hole_to_hole_nm: 500_000,
        ..Default::default()
    };
    let mut drc = DrcEngine::new(&b);
    drc.add_via(via_at(2, 2_500_000, 5_000_000, 2));
    // Track clears copper (127 um) but violates via drill hole clearance (300 um).
    let seg = seg_on(1, 0, 5_000_000 + 150_000 + 63_500 + 280_000);
    assert!(matches!(
        drc.find_segment_conflict(&seg, None),
        Some((_, _, ViolationKind::SegmentHoleClearance))
    ));
    assert!(drc
        .find_all_segment_conflicts(&seg, None)
        .iter()
        .any(|c| c.2 == ViolationKind::SegmentHoleClearance));
    let sid = drc.add_segment(seg);
    assert!(drc
        .check_all()
        .iter()
        .any(|v| v.kind == ViolationKind::SegmentHoleClearance && v.required_nm == 300_000));
    drc.remove_segment(sid);

    // Same-net via pair at 600 um center spacing passes 254 um rule; diff-net fails 500 um rule.
    let same = via_at(2, 3_100_000, 5_000_000, 2);
    let diff = via_at(1, 3_250_000, 5_000_000, 2);
    assert!(drc.find_via_conflict(&same, None).is_none());
    assert!(matches!(
        drc.find_via_conflict(&diff, None),
        Some((_, _, ViolationKind::ViaHoleToHole))
    ));
    assert!(drc
        .find_all_via_conflicts(&diff, None)
        .iter()
        .any(|c| c.2 == ViolationKind::ViaHoleToHole));
    drc.add_via(diff);
    assert!(drc
        .check_all()
        .iter()
        .any(|v| v.kind == ViolationKind::ViaHoleToHole && v.required_nm == 500_000));
}

#[test]
fn track_vs_via_edge_and_outer_pth_and_npth_hole_rules() {
    let mut b = base_board(2);
    b.rules.type_rules = TypeRules {
        track_edge_clearance_nm: 200_000,
        via_edge_clearance_nm: 350_000,
        pth_track_outer_nm: 330_000,
        npth_via_outer_nm: 400_000,
        ..Default::default()
    };
    b.pads.push(PadIR {
        id: 0,
        reference: "J1".into(),
        pad_num: "1".into(),
        net_id: 2,
        x_nm: 3_000_000,
        y_nm: 3_000_000,
        layer_mask: 0b11,
        shape: PadShape::Circle,
        hx_nm: 400_000,
        hy_nm: 400_000,
        corner_r_nm: 400_000,
        angle_deg: 0.0,
        is_through_hole: true,
        is_npth: false,
        drill_nm: 500_000,
        local_clearance_nm: 0,
        bound_r_nm: 400_000,
    });
    b.pads.push(PadIR {
        id: 1,
        reference: "H1".into(),
        pad_num: "".into(),
        net_id: 0,
        x_nm: 7_000_000,
        y_nm: 7_000_000,
        layer_mask: 0b11,
        shape: PadShape::Circle,
        hx_nm: 500_000,
        hy_nm: 500_000,
        corner_r_nm: 500_000,
        angle_deg: 0.0,
        is_through_hole: true,
        is_npth: true,
        drill_nm: 1_000_000,
        local_clearance_nm: 0,
        bound_r_nm: 500_000,
    });
    let mut drc = DrcEngine::new(&b);
    let edge_seg = seg_on(1, 0, 200_000);
    assert!(matches!(
        drc.find_segment_conflict(&edge_seg, None),
        Some((_, _, ViolationKind::CopperEdgeClearance))
    ));
    let edge_via = via_at(1, 5_000_000, 500_000, 2);
    assert!(matches!(
        drc.find_via_conflict(&edge_via, None),
        Some((_, _, ViolationKind::CopperEdgeClearance))
    ));
    // Outer PTH: pad copper edge = 3_400_000, drill edge = 3_250_000.
    // Track edge at 3_560_000 clears copper by 160 um (> 127 um) but violates 330 um drill hole rule (310 um).
    let pth_seg = seg_on(1, 0, 3_560_000 + 63_500);
    assert!(matches!(
        drc.find_segment_conflict(&pth_seg, None),
        Some((_, _, ViolationKind::SegmentHoleClearance))
    ));
    // NPTH: drill edge = 7_500_000. Via at 8_100_000 has copper edge at 7_850_000 (gap 350 um < 400 um).
    let npth_via = via_at(1, 7_000_000, 8_100_000, 2);
    assert!(matches!(
        drc.find_via_conflict(&npth_via, None),
        Some((_, _, ViolationKind::ViaHoleClearance))
    ));
}

#[test]
fn inner_pth_track_via_specificity_and_explicit_npth_oversized_pad() {
    let mut b = base_board(3);
    b.rules.inner_pth_hole_clearance_nm = 380_000;
    b.rules.type_rules = TypeRules {
        pth_track_inner_nm: 420_000,
        pth_via_inner_nm: 260_000,
        ..Default::default()
    };
    b.pads.push(PadIR {
        id: 0,
        reference: "J1".into(),
        pad_num: "1".into(),
        net_id: 2,
        x_nm: 2_500_000,
        y_nm: 3_000_000,
        layer_mask: 0b111,
        shape: PadShape::Circle,
        hx_nm: 400_000,
        hy_nm: 400_000,
        corner_r_nm: 400_000,
        angle_deg: 0.0,
        is_through_hole: true,
        is_npth: false,
        drill_nm: 500_000,
        local_clearance_nm: 0,
        bound_r_nm: 400_000,
    });
    // Explicit NPTH pad whose copper/body radius (800 um) exceeds drill radius (250 um).
    b.pads.push(PadIR {
        id: 1,
        reference: "H1".into(),
        pad_num: "".into(),
        net_id: 0,
        x_nm: 2_500_000,
        y_nm: 7_500_000,
        layer_mask: 0,
        shape: PadShape::Circle,
        hx_nm: 800_000,
        hy_nm: 800_000,
        corner_r_nm: 800_000,
        angle_deg: 0.0,
        is_through_hole: true,
        is_npth: true,
        drill_nm: 500_000,
        local_clearance_nm: 0,
        bound_r_nm: 800_000,
    });
    assert!(grid_core::is_npth_pad(&b.pads[1]));
    let mut drc = DrcEngine::new(&b);
    // Inner track at gap 400 um from PTH drill fails 420 um inner_pth_hole_to_track rule.
    let inner_bad = seg_on(1, 1, 3_000_000 + 250_000 + 63_500 + 400_000);
    assert!(matches!(
        drc.find_segment_conflict(&inner_bad, None),
        Some((_, _, ViolationKind::SegmentHoleClearance))
    ));
    // Outer track at the same gap passes because outer min_hole_clearance_nm is 200 um.
    let outer_ok = seg_on(1, 0, 3_000_000 + 250_000 + 63_500 + 400_000);
    assert!(drc.find_segment_conflict(&outer_ok, None).is_none());
    // Inner track at gap 250 um from explicit NPTH drill passes (inner PTH rule must not apply!).
    let npth_ok = seg_on(1, 1, 7_500_000 + 250_000 + 63_500 + 250_000);
    assert!(drc.find_segment_conflict(&npth_ok, None).is_none());
}
