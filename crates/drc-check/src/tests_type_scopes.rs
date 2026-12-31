use super::*;
use crate::tests_type_rules::{base_board, seg_on, via_at};
use grid_core::BoardIR;

#[test]
fn cross_scope_override_inner_global_via_drill_and_mixed_size_vias() {
    let dsn = dsn_ses_io::parse_dsn(
        r#"
        (pcb scope_3l (resolution um 1)
          (structure
            (layer F.Cu (type signal)) (layer In1.Cu (type signal)) (layer B.Cu (type signal))
            (boundary (path pcb 0 0 0 10000 0 10000 -10000 0 -10000 0 0))
            (via "Via[0-2]_500:300_um")
            (rule (width 127) (clearance 127)))
          (library
            (image J (pin P1 1 0 0))
            (padstack P1 (shape (circle F.Cu 800)) (shape (circle B.Cu 800)) (hole 500))
            (padstack "Via[0-2]_500:300_um" (shape (circle F.Cu 500)) (hole 300)))
          (placement (component J (place J1 5000 -5000 front 0)))
          (network (net B (pins J1-1)) (net A (pins))))
        "#,
    )
    .unwrap();
    let dru = dsn_ses_io::parse_dru(
        r#"
        (version 1)
        (rule "all_pth" (constraint hole_clearance (min 0.60mm))
            (condition "A.Pad_Type == 'Through-hole'"))
        (rule "inner_trk" (layer inner) (constraint hole_clearance (min 0.30mm))
            (condition "A.Pad_Type == 'Through-hole' && B.Type == 'Track'"))
        "#,
    )
    .unwrap();
    let mut b = BoardIR::from_dsn(&dsn, None, Some(&dru));
    b.rules.min_hole_clearance_nm = 200_000;
    b.rules.inner_pth_hole_clearance_nm = 200_000;
    let pad = b.pads[0].clone();
    let mut drc = DrcEngine::new(&b);
    let y_gap_450 = pad.y_nm + 250_000 + 63_500 + 450_000;
    let seg_in = SegmentIR {
        net_id: 2,
        layer_idx: 1,
        width_nm: 127_000,
        ax_nm: 2_000_000,
        ay_nm: y_gap_450,
        bx_nm: 8_000_000,
        by_nm: y_gap_450,
    };
    let seg_out = SegmentIR {
        layer_idx: 0,
        ..seg_in.clone()
    };
    assert!(
        drc.find_segment_conflict(&seg_in, None).is_none(),
        "inner 0.30mm override must win over earlier 0.60mm all-layer PTH rule"
    );
    assert!(matches!(
        drc.find_segment_conflict(&seg_out, None),
        Some((_, _, ViolationKind::SegmentHoleClearance))
    ));
    let via_450 = ViaIR {
        net_id: 2,
        x_nm: pad.x_nm,
        y_nm: pad.y_nm + 250_000 + 250_000 + 450_000,
        diameter_nm: 500_000,
        drill_nm: 300_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 2,
    };
    assert!(matches!(
        drc.find_via_conflict(&via_450, None),
        Some((_, _, ViolationKind::ViaHoleClearance))
    ));

    let mut b2 = base_board(3);
    let dru2 = dsn_ses_io::parse_dru(
        r#"(version 1) (rule "inner_all" (layer inner) (constraint hole_clearance (min 0.40mm)))"#,
    )
    .unwrap();
    b2.rules.type_rules.merge_from_dru(&dru2.type_rules);
    b2.pads.push(PadIR {
        id: 0,
        reference: "U1".into(),
        pad_num: "1".into(),
        net_id: 2,
        x_nm: 5_000_000,
        y_nm: 5_000_000,
        layer_mask: 0b010,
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
    let mut drc2 = DrcEngine::new(&b2);
    // Drill edge = 5_700_000 - 150_000 = 5_550_000 vs pad edge 5_200_000 (gap 350 um < 400 um; copper 250 um > 127 um).
    let vp_bad = via_at(1, 5_000_000, 5_700_000, 3);
    assert!(matches!(
        drc2.find_via_conflict(&vp_bad, None),
        Some((_, _, ViolationKind::ViaHoleClearance))
    ));
    let mut drc2 = DrcEngine::new(&b2);
    drc2.add_via(via_at(2, 2_500_000, 5_000_000, 3));
    let inner_seg = seg_on(1, 1, 5_000_000 + 150_000 + 63_500 + 350_000);
    let outer_seg = seg_on(1, 0, 5_000_000 + 150_000 + 63_500 + 350_000);
    assert!(matches!(
        drc2.find_segment_conflict(&inner_seg, None),
        Some((_, _, ViolationKind::SegmentHoleClearance))
    ));
    assert!(drc2.find_segment_conflict(&outer_seg, None).is_none());
    let vv_bad = via_at(1, 3_250_000, 5_000_000, 3);
    assert!(matches!(
        drc2.find_via_conflict(&vv_bad, None),
        Some((_, _, ViolationKind::ViaHoleClearance))
    ));

    let mut b3 = base_board(2);
    b3.rules.min_hole_clearance_nm = 200_000;
    let mut drc3 = DrcEngine::new(&b3);
    drc3.add_via(ViaIR {
        net_id: 2,
        x_nm: 3_000_000,
        y_nm: 5_000_000,
        diameter_nm: 1_000_000,
        drill_nm: 600_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 1,
    });
    let small_ok = ViaIR {
        net_id: 1,
        x_nm: 3_900_000,
        y_nm: 5_000_000,
        diameter_nm: 500_000,
        drill_nm: 300_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 1,
    };
    assert!(drc3.find_via_conflict(&small_ok, None).is_none());
    assert!(drc3.find_all_via_conflicts(&small_ok, None).is_empty());
    drc3.add_via(small_ok);
    assert!(drc3
        .check_all()
        .iter()
        .all(|v| v.kind != ViolationKind::ViaHoleClearance));
}

#[test]
fn via_pad_hole_to_hole_distinguishes_pth_same_diff_and_npth() {
    let dru = dsn_ses_io::parse_dru(
        r#"
        (version 1)
        (rule "pth_same" (constraint hole_to_hole (min 0.30mm))
            (condition "A.Type == 'Via' && B.Pad_Type == 'Through-hole' && A.Net == B.Net"))
        (rule "pth_diff" (constraint hole_to_hole (min 0.60mm))
            (condition "A.Type == 'Via' && B.Pad_Type == 'Through-hole' && A.Net != B.Net"))
        (rule "npth" (constraint hole_to_hole (min 0.45mm))
            (condition "A.Type == 'Via' && B.Pad_Type == 'NPTH, mechanical'"))
        "#,
    )
    .unwrap();
    let mut b = base_board(2);
    b.rules.min_hole_to_hole_nm = 200_000;
    b.rules.type_rules.merge_from_dru(&dru.type_rules);
    b.pads.push(PadIR {
        id: 0,
        reference: "J1".into(),
        pad_num: "1".into(),
        net_id: 1,
        x_nm: 3_000_000,
        y_nm: 5_000_000,
        layer_mask: 0b11,
        shape: PadShape::Circle,
        hx_nm: 300_000,
        hy_nm: 300_000,
        corner_r_nm: 300_000,
        angle_deg: 0.0,
        is_through_hole: true,
        is_npth: false,
        drill_nm: 400_000,
        local_clearance_nm: 0,
        bound_r_nm: 300_000,
    });
    b.pads.push(PadIR {
        id: 1,
        reference: "H1".into(),
        pad_num: "1".into(),
        net_id: 0,
        x_nm: 7_000_000,
        y_nm: 5_000_000,
        layer_mask: 0,
        shape: PadShape::Circle,
        hx_nm: 400_000,
        hy_nm: 400_000,
        corner_r_nm: 400_000,
        angle_deg: 0.0,
        is_through_hole: true,
        is_npth: true,
        drill_nm: 400_000,
        local_clearance_nm: 0,
        bound_r_nm: 400_000,
    });
    // Drill radii: via 150 um + pad 200 um = 350 um center offset baseline.
    // PTH same-net (min 300 um): dc=850 um => gap 500 um (ok); dc=600 um => gap 250 um (bad).
    let same_ok = via_at(1, 3_850_000, 5_000_000, 2);
    let same_bad = via_at(1, 3_600_000, 5_000_000, 2);
    // PTH diff-net (min 600 um): dc=850 um => gap 500 um (bad); dc=1_000 um => gap 650 um (ok).
    let diff_bad = via_at(2, 3_850_000, 5_000_000, 2);
    // NPTH (min 450 um): dc=750 um => gap 400 um (bad); dc=850 um => gap 500 um (ok).
    let npth_bad = via_at(1, 7_750_000, 5_000_000, 2);
    let npth_ok = via_at(1, 7_850_000, 5_000_000, 2);

    let mut drc = DrcEngine::new(&b);
    assert!(drc.find_via_conflict(&same_ok, None).is_none());
    assert!(drc.find_all_via_conflicts(&same_ok, None).is_empty());
    assert!(matches!(
        drc.find_via_conflict(&same_bad, None),
        Some((_, _, ViolationKind::ViaHoleToHole))
    ));
    assert!(matches!(
        drc.find_via_conflict(&diff_bad, None),
        Some((_, _, ViolationKind::ViaHoleToHole))
    ));
    assert!(matches!(
        drc.find_via_conflict(&npth_bad, None),
        Some((_, _, ViolationKind::ViaHoleToHole))
    ));
    assert!(drc.find_via_conflict(&npth_ok, None).is_none());
    assert!(drc
        .find_all_via_conflicts(&diff_bad, None)
        .iter()
        .any(|(_, _, k)| *k == ViolationKind::ViaHoleToHole));
    assert!(drc
        .find_all_via_conflicts(&npth_bad, None)
        .iter()
        .any(|(_, _, k)| *k == ViolationKind::ViaHoleToHole));

    let mut drc_all = DrcEngine::new(&b);
    drc_all.add_via(same_ok);
    drc_all.add_via(npth_ok);
    assert!(drc_all
        .check_all()
        .iter()
        .all(|v| v.kind != ViolationKind::ViaHoleToHole));
    let mut drc_bad = DrcEngine::new(&b);
    drc_bad.add_via(diff_bad);
    drc_bad.add_via(npth_bad);
    let hh_count = drc_bad
        .check_all()
        .iter()
        .filter(|v| v.kind == ViolationKind::ViaHoleToHole)
        .count();
    assert_eq!(hh_count, 2);
}
