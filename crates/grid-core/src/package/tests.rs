use super::{detect_arrays, ArrayKind};
use crate::ir::{BoardIR, LayerIR, PadIR, PadShape};
use std::collections::HashMap;

fn pad(id: usize, x: i64, y: i64, reference: &str, angle: f64) -> PadIR {
    PadIR {
        id,
        reference: reference.into(),
        pad_num: id.to_string(),
        net_id: (id + 1) as u32,
        x_nm: x,
        y_nm: y,
        layer_mask: 1,
        shape: PadShape::Circle,
        hx_nm: 150_000,
        hy_nm: 150_000,
        corner_r_nm: 150_000,
        angle_deg: angle,
        is_through_hole: false,
        is_npth: false,
        drill_nm: 0,
        local_clearance_nm: 0,
        bound_r_nm: 150_000,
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

fn jitter(i: usize, j: usize, phase: i64) -> i64 {
    (((i * 37 + j * 17).wrapping_add(phase as usize * 11) % 2001) as i64) - 1000
}

fn grid_pads(
    nx: i32,
    ny: i32,
    px: i64,
    py: i64,
    angle: f64,
    skip: &dyn Fn(i32, i32) -> bool,
) -> Vec<PadIR> {
    let mut pads = Vec::new();
    let mut id = 0usize;
    for j in 0..ny {
        for i in 0..nx {
            if skip(i, j) {
                id += 1;
                continue;
            }
            let (x, y) = if angle == 180.0 {
                (
                    10_000_000 + (nx - 1 - i) as i64 * px,
                    20_000_000 + (ny - 1 - j) as i64 * py,
                )
            } else {
                (10_000_000 + i as i64 * px, 20_000_000 + j as i64 * py)
            };
            pads.push(pad(
                id,
                x + jitter(i as usize, j as usize, 0),
                y + jitter(j as usize, i as usize, 1),
                "U1",
                angle,
            ));
            id += 1;
        }
    }
    pads
}

#[test]
fn sodimm_like_area_1mm() {
    let pads = grid_pads(26, 26, 1_000_000, 1_000_000, 180.0, &|_, _| false);
    let arrs = detect_arrays(&board(pads.clone()));
    assert_eq!(arrs.len(), 1, "expected one Area, got {arrs:?}");
    let a = &arrs[0];
    assert_eq!(a.kind, ArrayKind::Area);
    assert!(
        (a.pitch_nm.0 - 1_000_000).abs() <= 2_000,
        "pitch_x={}",
        a.pitch_nm.0
    );
    assert!(
        (a.pitch_nm.1 - 1_000_000).abs() <= 2_000,
        "pitch_y={}",
        a.pitch_nm.1
    );
    assert_eq!(a.cells.len(), 26 * 26);
    assert!(a.cells.contains(&(0, 0)) && a.cells.contains(&(25, 25)));
    let mut shuffled = pads;
    shuffled.reverse();
    let arrs2 = detect_arrays(&board(shuffled));
    assert_eq!(arrs, arrs2, "result must be pad-list order independent");
}

#[test]
fn polar_like_08x065_depop() {
    let pads = grid_pads(12, 10, 800_000, 650_000, 0.0, &|i, j| {
        (5..=7).contains(&i) && (4..=6).contains(&j) || j == 2 || j == 7
    });
    let arrs = detect_arrays(&board(pads));
    assert_eq!(arrs.len(), 1, "expected one Area, got {arrs:?}");
    let a = &arrs[0];
    assert_eq!(a.kind, ArrayKind::Area);
    assert!(
        (a.pitch_nm.0 - 800_000).abs() <= 2_000,
        "pitch_x={}",
        a.pitch_nm.0
    );
    assert!(
        (a.pitch_nm.1 - 650_000).abs() <= 2_000,
        "pitch_y={}",
        a.pitch_nm.1
    );
    // Ids follow generation order id = j*12+i (skipped ids still consumed).
    let cell_of = |want: (i32, i32)| {
        let id = (want.1 * 12 + want.0) as usize;
        a.pad_ids.iter().position(|&p| p == id).map(|k| a.cells[k])
    };
    assert_eq!(cell_of((0, 3)), Some((0, 3)));
    assert_eq!(
        cell_of((0, 8)),
        Some((0, 8)),
        "row gap must preserve indices"
    );
    assert_eq!(cell_of((11, 9)), Some((11, 9)));
    assert_eq!(cell_of((6, 5)), None, "depopulated centre");
    assert!(a.cells.contains(&(0, 8)) && !a.cells.contains(&(0, 2)));
}

#[test]
fn qfn_04_no_inter_lead() {
    let n = 8i32;
    let mut pads = Vec::new();
    let mut id = 0usize;
    for j in 0..n {
        for i in 0..n {
            if i == 0 || j == 0 || i == n - 1 || j == n - 1 {
                pads.push(pad(
                    id,
                    10_000_000 + i as i64 * 400_000,
                    20_000_000 + j as i64 * 400_000,
                    "U2",
                    0.0,
                ));
                id += 1;
            }
        }
    }
    let arrs = detect_arrays(&board(pads));
    assert_eq!(arrs.len(), 1, "expected one Perimeter, got {arrs:?}");
    let a = &arrs[0];
    assert_eq!(a.kind, ArrayKind::Perimeter);
    assert!((a.pitch_nm.0 - 400_000).abs() <= 2_000 && (a.pitch_nm.1 - 400_000).abs() <= 2_000);
    assert_eq!(a.cells.len(), 28);
    assert!(!a.cells.contains(&(3, 3)), "hollow interior");
}

#[test]
fn qfn_even_pins_with_centered_exposed_pad_is_perimeter() {
    let n = 8i32;
    let mut pads = Vec::new();
    let mut id = 0usize;
    for j in 0..n {
        for i in 0..n {
            if i == 0 || j == 0 || i == n - 1 || j == n - 1 {
                pads.push(pad(
                    id,
                    10_000_000 + i as i64 * 400_000,
                    20_000_000 + j as i64 * 400_000,
                    "U2",
                    0.0,
                ));
                id += 1;
            }
        }
    }
    // Centered exposed pad: splits the middle x/y gaps in half.
    pads.push(pad(
        id,
        10_000_000 + 3 * 400_000 + 200_000,
        20_000_000 + 3 * 400_000 + 200_000,
        "U2",
        0.0,
    ));
    let arrs = detect_arrays(&board(pads));
    assert_eq!(arrs.len(), 1, "expected one Perimeter, got {arrs:?}");
    let a = &arrs[0];
    assert_eq!(a.kind, ArrayKind::Perimeter);
    assert_eq!(a.axis_deg, 0.0);
    assert!(
        (a.pitch_nm.0 - 400_000).abs() <= 2_000 && (a.pitch_nm.1 - 400_000).abs() <= 2_000,
        "pitch={:?}",
        a.pitch_nm
    );
}

#[test]
fn rotated_rect_bga_reports_board_axis_pitch() {
    // 0.8 x 0.65 mm BGA placed at 90deg: board x pitch 0.65, board y pitch 0.8.
    let pads = grid_pads(10, 12, 650_000, 800_000, 90.0, &|_, _| false);
    let arrs = detect_arrays(&board(pads));
    assert_eq!(arrs.len(), 1, "expected one Area, got {arrs:?}");
    let a = &arrs[0];
    assert_eq!(a.kind, ArrayKind::Area);
    assert_eq!(a.axis_deg, 0.0);
    assert!(
        (a.pitch_nm.0 - 650_000).abs() <= 2_000 && (a.pitch_nm.1 - 800_000).abs() <= 2_000,
        "pitch={:?}",
        a.pitch_nm
    );
}

#[test]
fn ref_star_merge_is_safe() {
    let mut pads = Vec::new();
    let mut id = 0usize;
    for part in 0..2i64 {
        for j in 0..6i64 {
            for i in 0..6i64 {
                pads.push(pad(
                    id,
                    10_000_000 + part * 6_300_000 + i * 1_000_000,
                    20_000_000 + (part * 300_000) + j * 1_000_000,
                    "REF**",
                    0.0,
                ));
                id += 1;
            }
        }
    }
    assert!(
        detect_arrays(&board(pads)).is_empty(),
        "merged REF** parts must emit no array"
    );
}
