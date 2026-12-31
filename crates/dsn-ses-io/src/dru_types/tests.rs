use crate::dru::{parse_dru, parse_length_nm};
use crate::dru_types::DruTypeRules;

#[test]
fn parses_jlcpcb_rp_micro_template_faithfully() {
    let dru = r#"
(version 1)
(rule "Track to Track Clearance"
    (constraint clearance (min 0.127mm))
    (condition "A.Type =='Track' && B.Type =='Track'"))
(rule "Min Track width"
    (constraint track_width (min 0.127mm))
    (condition "A.Type =='Track'"))
(rule "Hole to Hole Clearance Different Nets"
    (constraint hole_to_hole (min 0.5mm))
    (condition "A.Type == 'Through-hole' && B.Type == 'Through-hole' && A.Net != B.Net"))
(rule "Pad to Pad Clearance Different Nets"
    (constraint clearance (min 0.127mm))
    (condition "A.Type =='Pad' && B.Type =='Pad' && A.Net != B.Net"))
(rule "Via to Via Clearance Same Nets"
    (constraint hole_to_hole (min 0.254mm))
    (condition "A.Type =='Via' && B.Type =='Via' && A.Net == B.Net"))
(rule "Via Hole to Track Clearance"
    (constraint hole_clearance (min 0.254mm))
    (condition "A.Type == 'Via' && B.Type == 'Track'"))
(rule "PTH Hole to Track Clearance"
    (constraint hole_clearance (min 0.33mm))
    (condition "A.Type == 'Through-hole' && B.Type == 'Track'"))
(rule "NPTH Hole to Track Clearance"
    (constraint hole_clearance (min 0.33mm))
    (condition "A.Type == 'NPTH, mechanical' && B.Type == 'Track'"))
(rule "Pad to Track Clearance"
    (constraint clearance (min 0.2mm))
    (condition "A.Type =='Pad' && B.Type =='Track'"))
(rule "Min Drill Hole Size PTH"
    (constraint hole_size (min 0.2mm))
    (condition "A.Pad_Type == 'Through-hole'"))
(rule "Min Drill Hole Size Via"
    (constraint hole_size (min 0.3mm))
    (condition "A.Type =='Via'"))
(rule "Min Via diameter"
    (constraint via_diameter (min 0.5mm))
    (condition "A.Type =='Via'"))
(rule "Min Trace to Outline"
    (constraint edge_clearance (min 0.2mm))
    (condition "A.Type =='Track'"))
"#;
    let p = parse_dru(dru).unwrap();
    let tr = &p.type_rules;
    assert_eq!(tr.track_to_track_clearance_nm, Some(127_000));
    assert_eq!(tr.pad_to_track_clearance_nm, Some(200_000));
    assert_eq!(tr.via_track_inner_nm, Some(254_000));
    assert_eq!(tr.via_track_outer_nm, Some(254_000));
    assert_eq!(tr.via_same_net_hole_to_hole_nm, Some(254_000));
    assert_eq!(tr.via_diff_net_hole_to_hole_nm, None);
    assert_eq!(tr.min_track_width_nm, Some(127_000));
    assert_eq!(tr.min_via_drill_nm, Some(300_000));
    assert_eq!(tr.min_via_diameter_nm, Some(500_000));
    assert_eq!(tr.track_edge_clearance_nm, Some(200_000));
    assert_eq!(tr.pth_track_inner_nm, None);
    assert_eq!(tr.pth_track_outer_nm, None);
    assert_eq!(tr.npth_track_inner_nm, None);
    assert_eq!(tr.npth_track_outer_nm, None);
    assert_eq!(p.inner_pth_hole_clearance_nm, None);
    assert_eq!(p.global_min_clearance_nm, None);
}

#[test]
fn parses_swapped_sides_pad_type_and_distinct_inner_scopes() {
    let dru = r#"
(version 1)
(rule "r1" (constraint clearance (min 0.22mm))
    (condition "(B.Type == \"Track\" && A.Type == 'Pad' && B.Net != A.Net)"))
(rule "r2" (constraint hole_clearance (min 0.35mm))
    (condition "A.Type == 'Pad' && A.Pad_Type == 'Through-hole' && B.Type == 'Track'"))
(rule "r3" (layer outer) (constraint hole_clearance (min 0.31mm))
    (condition "A.Pad_Type == 'Through-hole' && B.Type == 'Track'"))
(rule "r4" (constraint hole_clearance (min 0.40mm))
    (condition "A.Pad_Type == 'NPTH, mechanical'"))
(rule "r5" (constraint hole_to_hole (min 0.45mm))
    (condition "A.Type == 'Via' && B.Type == 'Via' && A.NetCode != B.NetCode"))
(rule "r6" (layer inner) (constraint hole_clearance (min 0.30mm))
    (condition "A.Pad_Type == 'Through-hole' && B.Type == 'Track'"))
(rule "r7" (layer inner) (constraint hole_clearance (min 0.38mm))
    (condition "A.Pad_Type == 'Through-hole' && B.Type == 'Via'"))
(rule "r8" (layer outer) (constraint hole_clearance (min 0.29mm))
    (condition "A.Pad_Type == 'Through-hole' && B.Type == 'Via'"))
(rule "r9" (constraint hole_clearance (min 0.33mm))
    (condition "A.Pad_Type == 'NPTH, mechanical' && B.Type == 'Via'"))
"#;
    let p = parse_dru(dru).unwrap();
    let tr = &p.type_rules;
    assert_eq!(tr.pad_to_track_clearance_nm, Some(220_000));
    assert_eq!(tr.pth_track_inner_nm, Some(300_000));
    assert_eq!(tr.pth_track_outer_nm, Some(310_000));
    assert_eq!(tr.pth_via_inner_nm, Some(380_000));
    assert_eq!(tr.pth_via_outer_nm, Some(290_000));
    assert_eq!(tr.npth_track_inner_nm, Some(400_000));
    assert_eq!(tr.npth_track_outer_nm, Some(400_000));
    assert_eq!(tr.npth_via_inner_nm, Some(330_000));
    assert_eq!(tr.npth_via_outer_nm, Some(330_000));
    assert_eq!(tr.via_diff_net_hole_to_hole_nm, Some(450_000));
    assert_eq!(p.inner_pth_hole_clearance_nm, None);
}

#[test]
fn cross_scope_reverse_declaration_and_priority_precedence() {
    let dru = r#"
(version 1)
(rule "all_pth" (constraint hole_clearance (min 0.60mm))
    (condition "A.Pad_Type == 'Through-hole'"))
(rule "inner_pth_trk" (layer inner) (constraint hole_clearance (min 0.30mm))
    (condition "A.Pad_Type == 'Through-hole' && B.Type == 'Track'"))
(rule "base_edge" (constraint edge_clearance (min 0.50mm)))
(rule "track_edge" (constraint edge_clearance (min 0.20mm))
    (condition "A.Type == 'Track'"))
(rule "base_hh" (constraint hole_to_hole (min 0.50mm)))
(rule "same_via_hh" (constraint hole_to_hole (min 0.254mm))
    (condition "A.Type == 'Via' && B.Type == 'Via' && A.Net == B.Net"))
(rule "high_prio" (priority 10) (constraint clearance (min 0.25mm))
    (condition "A.Type == 'Track' && B.Type == 'Track'"))
(rule "low_prio_later" (constraint clearance (min 0.12mm))
    (condition "A.Type == 'Track' && B.Type == 'Track'"))
(rule "inner_all" (layer inner) (constraint hole_clearance (min 0.40mm)))
"#;
    let p = parse_dru(dru).unwrap();
    let tr = &p.type_rules;
    assert_eq!(tr.pth_track_inner_nm, Some(400_000));
    assert_eq!(tr.pth_track_outer_nm, Some(600_000));
    assert_eq!(tr.pth_via_inner_nm, Some(400_000));
    assert_eq!(tr.via_track_inner_nm, Some(400_000));
    assert_eq!(tr.via_pad_inner_nm, Some(400_000));
    assert_eq!(tr.via_via_inner_nm, Some(400_000));
    assert_eq!(tr.via_track_outer_nm, None);
    assert_eq!(tr.track_edge_clearance_nm, Some(200_000));
    assert_eq!(tr.via_edge_clearance_nm, Some(500_000));
    assert_eq!(tr.zone_edge_clearance_nm, Some(500_000));
    assert_eq!(tr.via_same_net_hole_to_hole_nm, Some(254_000));
    assert_eq!(tr.via_diff_net_hole_to_hole_nm, Some(500_000));
    assert_eq!(tr.via_pth_same_net_hole_to_hole_nm, Some(500_000));
    assert_eq!(tr.via_pth_diff_net_hole_to_hole_nm, Some(500_000));
    assert_eq!(tr.via_npth_hole_to_hole_nm, Some(500_000));
    assert_eq!(tr.track_to_track_clearance_nm, Some(250_000));
}

#[test]
fn via_pad_hole_to_hole_preserves_pth_npth_and_net_specificity() {
    let dru = r#"
(version 1)
(rule "pth_all" (constraint hole_to_hole (min 0.50mm))
    (condition "A.Type == 'Via' && B.Pad_Type == 'Through-hole'"))
(rule "npth_relaxed" (constraint hole_to_hole (min 0.25mm))
    (condition "A.Type == 'Via' && B.Pad_Type == 'NPTH, mechanical'"))
"#;
    let p = parse_dru(dru).unwrap();
    let tr = &p.type_rules;
    assert_eq!(tr.via_pth_same_net_hole_to_hole_nm, Some(500_000));
    assert_eq!(tr.via_pth_diff_net_hole_to_hole_nm, Some(500_000));
    assert_eq!(tr.via_npth_hole_to_hole_nm, Some(250_000));

    let dru2 = r#"
(version 1)
(rule "generic_pad" (constraint hole_to_hole (min 0.50mm))
    (condition "A.Type == 'Via' && B.Type == 'Pad'"))
(rule "npth_override" (constraint hole_to_hole (min 0.25mm))
    (condition "A.Type == 'Via' && B.Pad_Type == 'NPTH'"))
(rule "pth_diff" (constraint hole_to_hole (min 0.60mm))
    (condition "A.Type == 'Via' && B.Pad_Type == 'Through-hole' && A.Net != B.Net"))
(rule "pth_same" (constraint hole_to_hole (min 0.30mm))
    (condition "A.Type == 'Via' && B.Pad_Type == 'Through-hole' && A.Net == B.Net"))
(rule "npth_same_ignored" (constraint hole_to_hole (min 0.90mm))
    (condition "A.Type == 'Via' && B.Pad_Type == 'NPTH' && A.Net == B.Net"))
"#;
    let p2 = parse_dru(dru2).unwrap();
    let tr2 = &p2.type_rules;
    assert_eq!(tr2.via_pth_same_net_hole_to_hole_nm, Some(300_000));
    assert_eq!(tr2.via_pth_diff_net_hole_to_hole_nm, Some(600_000));
    assert_eq!(tr2.via_npth_hole_to_hole_nm, Some(250_000));
}

#[test]
fn rejects_extra_predicates_extreme_lengths_and_legacy_broadening() {
    assert_eq!(parse_length_nm("1e20mm"), None);
    assert_eq!(parse_length_nm("NaNmm"), None);
    assert_eq!(parse_length_nm("infmm"), None);
    assert_eq!(parse_length_nm("0.2mm"), Some(200_000));

    let dru = r#"
(version 1)
(rule "hdmi" (constraint clearance (min 0.2mm))
    (condition "A.NetClass == '100Ohm-diff_HDMI' && !AB.isCoupledDiffPair() && A.Type == 'Track' && B.Type == 'Track'"))
(rule "or_rule" (constraint clearance (min 0.3mm))
    (condition "A.Type == 'Pad' || B.Type == 'Track'"))
(rule "same_net" (constraint clearance (min 0.3mm))
    (condition "A.Type == 'Pad' && B.Type == 'Track' && A.Net == B.Net"))
(rule "zone_via" (constraint clearance (min 0.4mm))
    (condition "A.Type == 'Zone' && B.Type == 'Via'"))
(rule "contradict" (constraint clearance (min 0.4mm))
    (condition "A.Type == 'Track' && A.Pad_Type == 'Through-hole' && B.Type == 'Via'"))
(rule "silk" (constraint silk_clearance (min 0.07mm))
    (condition "A.Type == '*Text' && B.Type == 'Via'"))
(rule "gnd_zone_hole" (constraint hole_clearance (min 0.5mm))
    (condition "A.NetName == 'GND' && A.Type == 'Zone'"))
(rule "poe_zone_clr" (constraint clearance (min 0.8mm))
    (condition "A.NetClass == 'Default' && B.NetClass == 'PoE' && A.Type == 'Zone'"))
(rule "same_ref_area" (constraint clearance (min 0.15mm))
    (condition "A.Type == 'Pad' && B.Type == 'Pad' && A.Reference == 'U3' && B.Reference == 'U3' && A.insideArea('X')"))
(rule "same_ref_pth" (constraint clearance (min 0.15mm))
    (condition "A.Type == 'Pad' && B.Type == 'Pad' && A.Reference == 'U3' && B.Reference == 'U3' && A.Pad_Type == 'Through-hole'"))
(rule "inner_uncond_clr" (layer inner) (constraint clearance (min 0.4mm)))
(rule "gnd_jetson_ok" (constraint hole_clearance (min 0.25mm))
    (condition "A.NetName == 'GND' && !(A.Type == 'Zone' && B.Type == 'Zone')"))
"#;
    let p = parse_dru(dru).unwrap();
    assert_eq!(p.type_rules, DruTypeRules::default());
    assert_eq!(p.inner_pth_hole_clearance_nm, None);
    assert_eq!(p.global_min_clearance_nm, None);
    assert!(p.pad_pair_overrides.is_empty());
    assert!(p.class_pair_clearances.is_empty());
    assert_eq!(p.net_hole_clearances.len(), 1);
    assert_eq!(p.net_hole_clearances[0].rule_name, "gnd_jetson_ok");

    let valid_ref = parse_dru(
        r#"(version 1) (rule "u3" (constraint clearance (min 0.15mm)) (condition "A.Type == 'Pad' && B.Type == 'Pad' && A.Reference == 'U3' && B.Reference == 'U3'"))"#,
    )
    .unwrap();
    assert_eq!(valid_ref.pad_pair_overrides.len(), 1);
    assert_eq!(valid_ref.pad_pair_overrides[0].reference, "U3");
}
