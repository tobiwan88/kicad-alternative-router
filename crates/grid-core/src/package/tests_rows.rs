use super::{detect_arrays, ArrayKind};
use crate::ir::{BoardIR, LayerIR, PadIR, PadShape};
use std::collections::HashMap;

fn pad(id: usize, x: i64, y: i64, hx: i64) -> PadIR {
    PadIR {
        id,
        reference: "J15".into(),
        pad_num: id.to_string(),
        net_id: (id + 1) as u32,
        x_nm: x,
        y_nm: y,
        layer_mask: 1,
        shape: PadShape::Obb,
        hx_nm: hx,
        hy_nm: 150_000,
        corner_r_nm: 0,
        angle_deg: 0.0,
        is_through_hole: false,
        is_npth: false,
        drill_nm: 0,
        local_clearance_nm: 0,
        bound_r_nm: hx.max(150_000),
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

#[test]
fn staggered_rows_with_oversized_tabs() {
    let mut pads = Vec::new();
    let mut id = 0usize;
    for row in 0..2i64 {
        for i in 0..130i64 {
            let x = 10_000_000 + i * 500_000 + row * 250_000;
            let y = 20_000_000 + row * 4_000_000;
            pads.push(pad(id, x, y, 200_000));
            id += 1;
        }
    }
    // Oversized hold-down tabs: 1.0 mm half-width vs the modal 0.4 mm size.
    pads.push(pad(id, 80_000_000, 20_000_000, 1_000_000));
    id += 1;
    pads.push(pad(id, 80_000_000, 24_000_000, 1_000_000));
    let arrs = detect_arrays(&board(pads));
    assert_eq!(arrs.len(), 1, "expected one Rows array, got {arrs:?}");
    let a = &arrs[0];
    assert_eq!(a.kind, ArrayKind::Rows);
    assert_eq!(a.pad_ids.len(), 260);
    assert_eq!(a.axis_deg, 0.0);
    assert!(
        (a.pitch_nm.0 - 500_000).abs() <= 2_000,
        "pitch_x={}",
        a.pitch_nm.0
    );
    assert!(
        (a.pitch_nm.1 - 4_000_000).abs() <= 2_000,
        "pitch_y={}",
        a.pitch_nm.1
    );
    let rows: std::collections::HashSet<i32> = a.cells.iter().map(|c| c.1).collect();
    assert_eq!(rows.len(), 2, "two rows expected: {rows:?}");
    assert!(a.cells.contains(&(0, 0)) && a.cells.contains(&(129, 1)));
    assert!(!a.pad_ids.contains(&260) && !a.pad_ids.contains(&261));
}

#[test]
fn qfn48_with_thermal_pad_is_rows_or_perimeter() {
    // 48 pins (13 positions per side incl. corners) at 0.5 mm pitch on a
    // 6 mm square, plus a large centred thermal pad.
    let mut pads = Vec::new();
    let mut id = 0usize;
    let side = 6_000_000i64;
    for i in 0..13i64 {
        let t = 10_000_000 + i * 500_000;
        for (x, y) in [(t, 10_000_000), (t, 10_000_000 + side)] {
            pads.push(pad(id, x, y, 200_000));
            id += 1;
        }
    }
    for j in 1..12i64 {
        let t = 10_000_000 + j * 500_000;
        for (x, y) in [(10_000_000, t), (10_000_000 + side, t)] {
            pads.push(pad(id, x, y, 200_000));
            id += 1;
        }
    }
    pads.push(pad(
        id,
        10_000_000 + side / 2,
        10_000_000 + side / 2,
        1_500_000,
    ));
    let arrs = detect_arrays(&board(pads));
    assert_eq!(arrs.len(), 1, "expected one array, got {arrs:?}");
    let a = &arrs[0];
    assert!(
        matches!(a.kind, ArrayKind::Rows | ArrayKind::Perimeter),
        "kind={:?}",
        a.kind
    );
    assert_eq!(a.pad_ids.len(), 48);
}
