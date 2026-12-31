use super::{detect_arrays, ArrayKind};
use crate::ir::{BoardIR, LayerIR, PadIR, PadShape};
use std::collections::HashMap;

fn rect_pad(id: usize, x: i64, y: i64, w: i64, h: i64, net_id: u32) -> PadIR {
    PadIR {
        id,
        reference: "U1".into(),
        pad_num: id.to_string(),
        net_id,
        x_nm: x,
        y_nm: y,
        layer_mask: 1,
        shape: PadShape::Obb,
        hx_nm: w / 2,
        hy_nm: h / 2,
        corner_r_nm: 0,
        angle_deg: 0.0,
        is_through_hole: false,
        is_npth: false,
        drill_nm: 0,
        local_clearance_nm: 0,
        bound_r_nm: (w.max(h)) / 2,
    }
}

fn board(pads: Vec<PadIR>) -> BoardIR {
    let layer_names = vec!["F.Cu".to_string(), "B.Cu".to_string()];
    BoardIR {
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
        name: "test".into(),
        layers: layer_names
            .iter()
            .enumerate()
            .map(|(i, n)| LayerIR {
                index: i,
                name: n.clone(),
                is_power_plane: false,
            })
            .collect(),
        outline_nm: vec![
            (0, 0),
            (100_000_000, 0),
            (100_000_000, 100_000_000),
            (0, 100_000_000),
        ],
        bbox_nm: (0, 0, 100_000_000, 100_000_000),
        rules: Default::default(),
        netclasses: Vec::new(),
        nets: Vec::new(),
        pads,
        keepouts: Vec::new(),
        planes: Vec::new(),
        via_defs: Vec::new(),
        dominant_inner_plane_net: vec![None, None],
        ref_pad_pair_clearance_nm: HashMap::new(),
        stackup: crate::impedance::StackupIR::default_fr4(&layer_names),
        fixed_segments: Vec::new(),
        fixed_vias: Vec::new(),
        tuning_profiles: Default::default(),
    }
}

fn qfn_pads(n_per_side: i64, pitch: i64, corner_gap: i64, w: i64, l: i64) -> Vec<PadIR> {
    let span = 2 * corner_gap + (n_per_side - 1) * pitch;
    let ox = 20_000_000i64;
    let oy = 20_000_000i64;
    let mut pads = Vec::new();
    let mut id = 0usize;
    for i in 0..n_per_side {
        let t = corner_gap + i * pitch;
        pads.push(rect_pad(id, ox + t, oy, w, l, (id + 1) as u32));
        id += 1;
        pads.push(rect_pad(id, ox + t, oy + span, w, l, (id + 1) as u32));
        id += 1;
        pads.push(rect_pad(id, ox, oy + t, l, w, (id + 1) as u32));
        id += 1;
        pads.push(rect_pad(id, ox + span, oy + t, l, w, (id + 1) as u32));
        id += 1;
    }
    pads
}

#[test]
fn real_qfn56_phase_offset_04mm() {
    let mut pads = qfn_pads(14, 400_000, 850_000, 200_000, 800_000);
    let center = 20_000_000 + 850_000 + 13 * 200_000;
    pads.push(rect_pad(56, center, center, 4_000_000, 4_000_000, 57));
    let arrs = detect_arrays(&board(pads.clone()));
    assert_eq!(arrs.len(), 1);
    let a = &arrs[0];
    assert_eq!(a.kind, ArrayKind::Perimeter);
    assert_eq!(a.pad_ids.len(), 56);
    assert_eq!(a.pitch_nm, (400_000, 400_000));
    assert_eq!(a.populated_sides(), 4);
    assert!(!a.pad_ids.contains(&56));
    let mut rev = pads;
    rev.reverse();
    assert_eq!(arrs, detect_arrays(&board(rev)));
}

#[test]
fn real_qfn56_half_pitch_offset_05mm() {
    let mut pads = qfn_pads(14, 500_000, 750_000, 280_000, 1_000_000);
    let center = 20_000_000 + 750_000 + 13 * 250_000;
    pads.push(rect_pad(56, center, center, 6_100_000, 6_100_000, 57));
    pads.push(rect_pad(57, center, center, 6_220_000, 6_220_000, 57));
    let arrs = detect_arrays(&board(pads));
    assert_eq!(arrs.len(), 1);
    assert_eq!(arrs[0].kind, ArrayKind::Perimeter);
    assert_eq!(arrs[0].pad_ids.len(), 56);
    assert_eq!(arrs[0].pitch_nm, (500_000, 500_000));
}

#[test]
fn qfn24_with_multi_island_copper_thermal_pads() {
    let mut pads = qfn_pads(6, 500_000, 740_000, 250_000, 775_000);
    let c = 20_000_000 + 740_000 + 5 * 250_000;
    let mut id = 24;
    for dx in [-450_000, 450_000] {
        for dy in [-450_000, 450_000] {
            pads.push(rect_pad(id, c + dx, c + dy, 660_000, 660_000, 25));
            id += 1;
        }
    }
    pads.push(rect_pad(id, c, c, 2_450_000, 2_450_000, 25));
    let arrs = detect_arrays(&board(pads));
    assert_eq!(arrs.len(), 1);
    let a = &arrs[0];
    assert_eq!(a.kind, ArrayKind::Perimeter);
    assert_eq!(a.pad_ids.len(), 24);
    assert!(a.pad_ids.iter().all(|&pid| pid < 24));
}

#[test]
fn asymmetric_qfn12_4_4_2_2_with_ep() {
    let (ox, oy, p, gap) = (20_000_000i64, 20_000_000i64, 450_000i64, 250_000i64);
    let span = 2 * gap + 3 * p;
    let mut pads = Vec::new();
    let mut id = 0usize;
    for j in 0..4 {
        let y = oy + gap + j * p;
        pads.push(rect_pad(id, ox, y, 450_000, 300_000, (id + 1) as u32));
        id += 1;
        pads.push(rect_pad(
            id,
            ox + span,
            y,
            450_000,
            300_000,
            (id + 1) as u32,
        ));
        id += 1;
    }
    for i in 0..2 {
        let x = ox + gap + p + i * p;
        pads.push(rect_pad(id, x, oy, 300_000, 450_000, (id + 1) as u32));
        id += 1;
        pads.push(rect_pad(
            id,
            x,
            oy + span,
            300_000,
            450_000,
            (id + 1) as u32,
        ));
        id += 1;
    }
    pads.push(rect_pad(
        id,
        ox + span / 2,
        oy + span / 2,
        1_000_000,
        1_000_000,
        99,
    ));
    let arrs = detect_arrays(&board(pads));
    assert_eq!(arrs.len(), 1);
    assert_eq!(arrs[0].kind, ArrayKind::Perimeter);
    assert_eq!(arrs[0].pad_ids.len(), 12);
    assert_eq!(arrs[0].populated_sides(), 4);
    assert!(!arrs[0].pad_ids.contains(&12));
}

#[test]
fn three_sided_castellation_perimeter() {
    let (ox, oy, p, gap) = (20_000_000i64, 20_000_000i64, 500_000i64, 700_000i64);
    let span = 2 * gap + 7 * p;
    let mut pads = Vec::new();
    let mut id = 0usize;
    for k in 0..8 {
        let t = gap + k * p;
        pads.push(rect_pad(id, ox, oy + t, 800_000, 300_000, (id + 1) as u32));
        id += 1;
        pads.push(rect_pad(
            id,
            ox + span,
            oy + t,
            800_000,
            300_000,
            (id + 1) as u32,
        ));
        id += 1;
        pads.push(rect_pad(
            id,
            ox + t,
            oy + span,
            300_000,
            800_000,
            (id + 1) as u32,
        ));
        id += 1;
    }
    let arrs = detect_arrays(&board(pads));
    assert_eq!(arrs.len(), 1);
    assert_eq!(arrs[0].kind, ArrayKind::Perimeter);
    assert_eq!(arrs[0].pad_ids.len(), 24);
    assert_eq!(arrs[0].populated_sides(), 3);
}

#[test]
fn negative_controls_bga_interior_usbc_and_mismatched_pitch() {
    // Depopulated BGA with same-size interior balls (<90% boundary, <50% area).
    let mut bga = Vec::new();
    let mut id = 0usize;
    for i in 0..8i64 {
        for &(x, y) in &[(i, 0), (i, 7), (0, i), (7, i)] {
            if (x == 0 || x == 7) && (y == 0 || y == 7) {
                continue;
            }
            if (x, y) == (0, 1) || (x, y) == (7, 1) {
                continue;
            }
            bga.push(rect_pad(
                id,
                20_000_000 + x * 800_000,
                20_000_000 + y * 800_000,
                400_000,
                400_000,
                (id + 1) as u32,
            ));
            id += 1;
        }
    }
    for &(x, y) in &[(2, 2), (3, 3), (4, 4), (5, 5), (2, 5), (5, 2)] {
        bga.push(rect_pad(
            id,
            20_000_000 + x * 800_000,
            20_000_000 + y * 800_000,
            400_000,
            400_000,
            (id + 1) as u32,
        ));
        id += 1;
    }
    assert!(detect_arrays(&board(bga))
        .iter()
        .all(|a| a.kind != ArrayKind::Perimeter));

    // 16-pad single-row USB-C connector.
    let usbc: Vec<PadIR> = (0..16i64)
        .map(|i| {
            let w = if i % 2 == 0 { 300_000 } else { 600_000 };
            rect_pad(
                i as usize,
                20_000_000 + i * 500_000,
                20_000_000,
                w,
                1_450_000,
                (i + 1) as u32,
            )
        })
        .collect();
    assert!(detect_arrays(&board(usbc))
        .iter()
        .all(|a| a.kind != ArrayKind::Perimeter));

    // Opposite sides with mismatched pitch (0.40 mm top vs 0.50 mm bottom).
    let mut mismatch = Vec::new();
    for i in 0..8i64 {
        mismatch.push(rect_pad(
            i as usize,
            20_000_000 + i * 400_000,
            20_000_000,
            200_000,
            800_000,
            (i + 1) as u32,
        ));
        mismatch.push(rect_pad(
            (i + 8) as usize,
            20_000_000 + i * 500_000,
            24_000_000,
            200_000,
            800_000,
            (i + 9) as u32,
        ));
    }
    assert!(detect_arrays(&board(mismatch))
        .iter()
        .all(|a| a.kind != ArrayKind::Perimeter));
}

#[test]
fn rejects_displaced_opposite_rows_on_shared_axis() {
    let mut pads = Vec::new();
    for i in 0..6i64 {
        pads.push(rect_pad(
            i as usize,
            20_000_000 + i * 500_000,
            20_000_000,
            250_000,
            800_000,
            (i + 1) as u32,
        ));
        pads.push(rect_pad(
            (i + 6) as usize,
            20_000_000 + (i + 20) * 500_000,
            24_000_000,
            250_000,
            800_000,
            (i + 7) as u32,
        ));
    }
    assert!(detect_arrays(&board(pads))
        .iter()
        .all(|a| a.kind != ArrayKind::Perimeter));
}

#[test]
fn rejects_depopulated_bga_with_two_same_size_interior_balls_above_90_pct() {
    let mut bga = Vec::new();
    let mut id = 0usize;
    for i in 1..=6i64 {
        for &(x, y) in &[(i, 0), (i, 7), (0, i), (7, i)] {
            bga.push(rect_pad(
                id,
                20_000_000 + x * 800_000,
                20_000_000 + y * 800_000,
                400_000,
                400_000,
                (id + 1) as u32,
            ));
            id += 1;
        }
    }
    for &(x, y) in &[(2, 2), (5, 5)] {
        bga.push(rect_pad(
            id,
            20_000_000 + x * 800_000,
            20_000_000 + y * 800_000,
            400_000,
            400_000,
            (id + 1) as u32,
        ));
        id += 1;
    }
    assert_eq!(bga.len(), 26);
    assert!(detect_arrays(&board(bga))
        .iter()
        .all(|a| a.kind != ArrayKind::Perimeter));
}

#[test]
fn two_sided_soic_reports_two_populated_sides() {
    let mut soic = Vec::new();
    let mut id = 0usize;
    for j in 0..8i64 {
        for x in [20_000_000i64, 24_000_000i64] {
            soic.push(rect_pad(
                id,
                x,
                20_000_000 + j * 650_000,
                1_480_000,
                400_000,
                (id + 1) as u32,
            ));
            id += 1;
        }
    }
    let arrs = detect_arrays(&board(soic));
    assert_eq!(arrs.len(), 1);
    assert_eq!(arrs[0].kind, ArrayKind::Perimeter);
    assert_eq!(arrs[0].populated_sides(), 2);
}
