use super::meander::build_meander_chain;
use super::*;
use dsn_ses_io::dsn::DsnViaDef;
use grid_core::{DesignRules, LayerIR, NetClassIR, NetIR, PadIR, PadShape, StackupIR};

mod ps;
mod tuned;

fn seg(net: NetId, layer: usize, a: (i64, i64), b: (i64, i64)) -> SegmentIR {
    SegmentIR {
        net_id: net,
        layer_idx: layer,
        width_nm: 200_000,
        ax_nm: a.0,
        ay_nm: a.1,
        bx_nm: b.0,
        by_nm: b.1,
    }
}

#[test]
fn meander_matches_two_net_group_within_tolerance() {
    let board = BoardIR {
        name: "lm_test".into(),
        layers: vec![LayerIR {
            index: 0,
            name: "F.Cu".into(),
            is_power_plane: false,
        }],
        outline_nm: vec![
            (0, 0),
            (30_000_000, 0),
            (30_000_000, 20_000_000),
            (0, 20_000_000),
        ],
        bbox_nm: (0, 0, 30_000_000, 20_000_000),
        rules: DesignRules {
            default_track_width_nm: 200_000,
            min_track_width_nm: 150_000,
            min_clearance_nm: 150_000,
            min_copper_edge_clearance_nm: 300_000,
            ..Default::default()
        },
        netclasses: vec![NetClassIR {
            id: 0,
            name: "Default".into(),
            width_nm: 200_000,
            clearance_nm: 150_000,
            via_def_idx: 0,
        }],
        nets: vec![
            NetIR {
                id: 1,
                name: "D0".into(),
                class_id: 0,
                width_nm: 200_000,
                clearance_nm: 150_000,
                via_def_idx: 0,
                pad_ids: vec![0, 1],
            },
            NetIR {
                id: 2,
                name: "D1".into(),
                class_id: 0,
                width_nm: 200_000,
                clearance_nm: 150_000,
                via_def_idx: 0,
                pad_ids: vec![2, 3],
            },
        ],
        pads: vec![
            PadIR {
                id: 0,
                reference: "J1".into(),
                pad_num: "1".into(),
                net_id: 1,
                x_nm: 2_000_000,
                y_nm: 10_000_000,
                layer_mask: 1,
                shape: PadShape::Circle,
                hx_nm: 300_000,
                hy_nm: 300_000,
                corner_r_nm: 300_000,
                angle_deg: 0.0,
                is_through_hole: false,
                is_npth: false,
                drill_nm: 0,
                bound_r_nm: 300_000,
                local_clearance_nm: 0,
            },
            PadIR {
                id: 1,
                reference: "J2".into(),
                pad_num: "1".into(),
                net_id: 1,
                x_nm: 22_000_000,
                y_nm: 10_000_000,
                layer_mask: 1,
                shape: PadShape::Circle,
                hx_nm: 300_000,
                hy_nm: 300_000,
                corner_r_nm: 300_000,
                angle_deg: 0.0,
                is_through_hole: false,
                is_npth: false,
                drill_nm: 0,
                bound_r_nm: 300_000,
                local_clearance_nm: 0,
            },
            PadIR {
                id: 2,
                reference: "J1".into(),
                pad_num: "2".into(),
                net_id: 2,
                x_nm: 2_000_000,
                y_nm: 14_000_000,
                layer_mask: 1,
                shape: PadShape::Circle,
                hx_nm: 300_000,
                hy_nm: 300_000,
                corner_r_nm: 300_000,
                angle_deg: 0.0,
                is_through_hole: false,
                is_npth: false,
                drill_nm: 0,
                bound_r_nm: 300_000,
                local_clearance_nm: 0,
            },
            PadIR {
                id: 3,
                reference: "J2".into(),
                pad_num: "2".into(),
                net_id: 2,
                x_nm: 25_000_000,
                y_nm: 14_000_000,
                layer_mask: 1,
                shape: PadShape::Circle,
                hx_nm: 300_000,
                hy_nm: 300_000,
                corner_r_nm: 300_000,
                angle_deg: 0.0,
                is_through_hole: false,
                is_npth: false,
                drill_nm: 0,
                bound_r_nm: 300_000,
                local_clearance_nm: 0,
            },
        ],
        keepouts: vec![],
        planes: vec![],
        via_defs: vec![DsnViaDef {
            name: "V".into(),
            diameter_nm: 500_000,
            drill_nm: 300_000,
            layers: vec!["F.Cu".into()],
        }],
        dominant_inner_plane_net: vec![None],
        ref_pad_pair_clearance_nm: HashMap::new(),
        stackup: StackupIR::default_fr4(&["F.Cu".into(), "B.Cu".into()]),
        fixed_segments: vec![],
        fixed_vias: vec![],
        tuning_profiles: Default::default(),
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
    };
    let mut drc = DrcEngine::new(&board);
    drc.add_segment(SegmentIR {
        net_id: 1,
        layer_idx: 0,
        width_nm: 200_000,
        ax_nm: 2_000_000,
        ay_nm: 10_000_000,
        bx_nm: 22_000_000,
        by_nm: 10_000_000,
    });
    drc.add_segment(SegmentIR {
        net_id: 2,
        layer_idx: 0,
        width_nm: 200_000,
        ax_nm: 2_000_000,
        ay_nm: 14_000_000,
        bx_nm: 25_000_000,
        by_nm: 14_000_000,
    });
    let res = apply_length_matching(
        &board,
        &mut drc,
        &[CompiledLengthGroup {
            name: "bus".into(),
            net_ids: vec![1, 2],
            target_nm: None,
            max_skew_nm: 250_000,
        }],
    );
    assert_eq!(res.len(), 1);
    assert!(res[0].met, "expected skew <= 0.25mm, got {:?}", res[0]);
    assert!(drc.check_all().is_empty(), "meander must stay DRC clean");
}

fn row_board(rows: &[(NetId, &str, i64, i64, i64)]) -> BoardIR {
    // rows: (net_id, name, x_end_nm, y_nm, _) -- pads at x=2mm and x_end.
    let mut nets = Vec::new();
    let mut pads = Vec::new();
    for (idx, &(nid, name, x_end, y, _)) in rows.iter().enumerate() {
        let base = (idx * 2) as i64;
        nets.push(NetIR {
            id: nid,
            name: name.into(),
            class_id: 0,
            width_nm: 200_000,
            clearance_nm: 150_000,
            via_def_idx: 0,
            pad_ids: vec![base as usize, (base + 1) as usize],
        });
        for (k, x) in [2_000_000i64, x_end].iter().enumerate() {
            let id = base + k as i64;
            pads.push(PadIR {
                id: id as usize,
                reference: "J1".into(),
                pad_num: format!("{}", id),
                net_id: nid,
                x_nm: *x,
                y_nm: y,
                layer_mask: 1,
                shape: PadShape::Circle,
                hx_nm: 300_000,
                hy_nm: 300_000,
                corner_r_nm: 300_000,
                angle_deg: 0.0,
                is_through_hole: false,
                is_npth: false,
                drill_nm: 0,
                bound_r_nm: 300_000,
                local_clearance_nm: 0,
            });
        }
    }
    BoardIR {
        name: "lm_rows".into(),
        layers: vec![LayerIR {
            index: 0,
            name: "F.Cu".into(),
            is_power_plane: false,
        }],
        outline_nm: vec![
            (0, 0),
            (30_000_000, 0),
            (30_000_000, 20_000_000),
            (0, 20_000_000),
        ],
        bbox_nm: (0, 0, 30_000_000, 20_000_000),
        rules: DesignRules {
            default_track_width_nm: 200_000,
            min_track_width_nm: 150_000,
            min_clearance_nm: 150_000,
            min_copper_edge_clearance_nm: 300_000,
            ..Default::default()
        },
        netclasses: vec![NetClassIR {
            id: 0,
            name: "Default".into(),
            width_nm: 200_000,
            clearance_nm: 150_000,
            via_def_idx: 0,
        }],
        nets,
        pads,
        keepouts: vec![],
        planes: vec![],
        via_defs: vec![DsnViaDef {
            name: "V".into(),
            diameter_nm: 500_000,
            drill_nm: 300_000,
            layers: vec!["F.Cu".into()],
        }],
        dominant_inner_plane_net: vec![None],
        ref_pad_pair_clearance_nm: HashMap::new(),
        stackup: StackupIR::default_fr4(&["F.Cu".into(), "B.Cu".into()]),
        fixed_segments: vec![],
        fixed_vias: vec![],
        tuning_profiles: Default::default(),
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
    }
}

#[test]
fn meander_bases_are_45_chamfered_no_90_bends() {
    let seg = SegmentIR {
        net_id: 1,
        layer_idx: 0,
        width_nm: 200_000,
        ax_nm: 2_000_000,
        ay_nm: 10_000_000,
        bx_nm: 22_000_000,
        by_nm: 10_000_000,
    };
    let chain = build_meander_chain(&seg, 3, 800_000, 1.0, 600_000).expect("meander chain");
    // Reassemble the vertex polyline from the chain segments.
    let mut verts: Vec<(i64, i64)> = vec![(chain[0].ax_nm, chain[0].ay_nm)];
    for s in &chain {
        assert_eq!(
            (s.ax_nm, s.ay_nm),
            *verts.last().unwrap(),
            "chain must be continuous"
        );
        verts.push((s.bx_nm, s.by_nm));
    }
    assert!(
        verts.len() > 10,
        "expected chamfered vertices, got {:?}",
        verts
    );
    let mut min_angle = 180.0f64;
    for w in verts.windows(3) {
        let v1 = ((w[0].0 - w[1].0) as f64, (w[0].1 - w[1].1) as f64);
        let v2 = ((w[2].0 - w[1].0) as f64, (w[2].1 - w[1].1) as f64);
        let n1 = v1.0.hypot(v1.1);
        let n2 = v2.0.hypot(v2.1);
        assert!(n1 > 0.0 && n2 > 0.0, "degenerate vertex {:?}", w);
        let cos = ((v1.0 * v2.0 + v1.1 * v2.1) / (n1 * n2)).clamp(-1.0, 1.0);
        let ang = cos.acos().to_degrees();
        min_angle = min_angle.min(ang);
        assert!(
            ang >= 125.0,
            "interior angle {:.1} deg at {:?} (< 125 deg)",
            ang,
            w[1]
        );
    }
    assert!(min_angle < 180.0, "expected at least one chamfered bend");
}

#[test]
fn overlapping_groups_recompute_final_skew() {
    // A=20mm, B=20mm, C=25mm. Group1 [A,B] starts met; group2 [B,C]
    // lengthens B to ~25mm, which must invalidate group1's report.
    let board = row_board(&[
        (1, "A", 22_000_000, 4_000_000, 0),
        (2, "B", 22_000_000, 10_000_000, 0),
        (3, "C", 27_000_000, 16_000_000, 0),
    ]);
    let mut drc = DrcEngine::new(&board);
    for (nid, x_end, y) in [
        (1, 22_000_000i64, 4_000_000i64),
        (2, 22_000_000, 10_000_000),
        (3, 27_000_000, 16_000_000),
    ] {
        drc.add_segment(SegmentIR {
            net_id: nid,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: 2_000_000,
            ay_nm: y,
            bx_nm: x_end,
            by_nm: y,
        });
    }
    let res = apply_length_matching(
        &board,
        &mut drc,
        &[
            CompiledLengthGroup {
                name: "g1".into(),
                net_ids: vec![1, 2],
                target_nm: None,
                max_skew_nm: 250_000,
            },
            CompiledLengthGroup {
                name: "g2".into(),
                net_ids: vec![2, 3],
                target_nm: None,
                max_skew_nm: 250_000,
            },
        ],
    );
    assert_eq!(res.len(), 2);
    let g2 = &res[1];
    assert!(g2.met, "g2 should be matched, got {:?}", g2);
    assert!(g2.achieved_skew_mm <= 0.25, "g2 skew {:?}", g2);
    // Group1 must reflect B's post-g2 length (~25mm), not its 20mm start.
    let g1 = &res[0];
    let a_fin = g1.nets.iter().find(|e| e.net_name == "A").unwrap().final_mm;
    let b_fin = g1.nets.iter().find(|e| e.net_name == "B").unwrap().final_mm;
    assert!((a_fin - 20.0).abs() < 0.01, "A final {}", a_fin);
    assert!(
        (b_fin - 25.0).abs() < 0.3,
        "B final should be ~25mm after g2, got {}",
        b_fin
    );
    assert!(
        (g1.achieved_skew_mm - (b_fin - a_fin).abs()).abs() < 0.01,
        "g1 skew {} vs finals A={} B={}",
        g1.achieved_skew_mm,
        a_fin,
        b_fin
    );
    assert!(
        !g1.met,
        "g1 must no longer report met after g2 lengthened B: {:?}",
        g1
    );
    assert!(drc.check_all().is_empty(), "meanders must stay DRC clean");
}

#[test]
fn adjacent_meander_bumps_have_non_overlapping_baseline() {
    let seg = SegmentIR {
        net_id: 1,
        layer_idx: 0,
        width_nm: 200_000,
        ax_nm: 2_000_000,
        ay_nm: 10_000_000,
        bx_nm: 4_600_000,
        by_nm: 10_000_000,
    };
    let chain = build_meander_chain(&seg, 2, 800_000, 1.0, 900_000).expect("tight chain");
    let mut verts: Vec<(i64, i64)> = vec![(chain[0].ax_nm, chain[0].ay_nm)];
    for s in &chain {
        verts.push((s.bx_nm, s.by_nm));
    }
    let baseline_xs: Vec<i64> = verts
        .iter()
        .filter(|v| v.1 == seg.ay_nm)
        .map(|v| v.0)
        .collect();
    assert!(baseline_xs.len() >= 6, "baseline {baseline_xs:?}");
    assert!(
        baseline_xs.windows(2).all(|w| w[0] < w[1]),
        "adjacent chamfers must not cross: {baseline_xs:?}"
    );
}

#[test]
fn tuned_fine_pitch_h616_ddr3_adds_meanders() {
    let mut board = row_board(&[
        (1, "DQ0", 14_000_000, 4_000_000, 0),
        (2, "DQ1", 20_000_000, 10_000_000, 0),
    ]);
    board.rules.min_track_width_nm = 90_200;
    board.rules.min_clearance_nm = 90_000;
    for n in &mut board.nets {
        n.width_nm = 90_200;
        n.clearance_nm = 90_000;
    }
    let mut drc = DrcEngine::new(&board);
    for (nid, x_end, y) in [
        (1, 14_000_000i64, 4_000_000i64),
        (2, 20_000_000, 10_000_000),
    ] {
        drc.add_segment(SegmentIR {
            net_id: nid,
            layer_idx: 0,
            width_nm: 90_200,
            ax_nm: 2_000_000,
            ay_nm: y,
            bx_nm: x_end,
            by_nm: y,
        });
    }
    let res = apply_length_matching_ps(
        &board,
        &mut drc,
        &[CompiledLengthGroup {
            name: "ddr3".into(),
            net_ids: vec![1, 2],
            target_nm: None,
            max_skew_nm: 250_000,
        }],
        false,
        true,
    );
    let g = &res[0];
    let added: usize = g.nets.iter().map(|e| e.meanders_added).sum();
    assert!(added > 0, "expected meanders added, got {g:?}");
    assert!(
        g.met && g.achieved_skew_mm <= g.max_skew_mm,
        "missed delay target: {g:?}"
    );
    assert!(drc.check_all().is_empty(), "meanders must stay DRC clean");
}
