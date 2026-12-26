//! BGA channel grid snapping: pick a grid pitch/phase whose lines fall in
//! the interstitial channels between adjacent BGA vias on every channel.
use crate::grid::max_cells;
use crate::ir::BoardIR;
use crate::package::{ArrayKind, PadArray};
use std::collections::BTreeSet;
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GridSpec {
    pub pitch_nm: i64,
    pub origin_nm: (i64, i64),
}
fn centers(mut vals: Vec<i64>) -> Vec<i64> {
    vals.sort_unstable();
    let mut out: Vec<i64> = Vec::new();
    let mut cluster: Vec<i64> = Vec::new();
    for v in vals {
        if cluster.last().is_some_and(|&l| v - l > 30_000) {
            out.push(cluster[cluster.len() / 2]);
            cluster.clear();
        }
        cluster.push(v);
    }
    if !cluster.is_empty() {
        out.push(cluster[cluster.len() / 2]);
    }
    out
}
fn array_centers(board: &BoardIR, arr: &PadArray) -> (Vec<i64>, Vec<i64>) {
    let mut xs = Vec::new();
    let mut ys = Vec::new();
    for (i, &id) in arr.pad_ids.iter().enumerate() {
        match board.pads.get(id) {
            Some(p) => {
                xs.push(p.x_nm);
                ys.push(p.y_nm);
            }
            None => {
                let (cx, cy) = arr.cells.get(i).copied().unwrap_or((0, 0));
                xs.push(arr.origin_nm.0 + cx as i64 * arr.pitch_nm.0);
                ys.push(arr.origin_nm.1 + cy as i64 * arr.pitch_nm.1);
            }
        }
    }
    (centers(xs), centers(ys))
}
fn anchored(lo: i64, mid: i64, pitch: i64) -> i64 {
    lo + (mid - lo).rem_euclid(pitch) - pitch
}

fn first_mid(centers: &[i64], fallback: i64) -> i64 {
    centers
        .windows(2)
        .next()
        .map_or(fallback, |w| (w[0] + w[1]) / 2)
}

fn lanes_between(a: i64, b: i64, origin: i64, pitch: i64, need: i64) -> i64 {
    let mut n = (a - origin).div_euclid(pitch) + 1;
    let mut count = 0i64;
    loop {
        let line = origin + n * pitch;
        if line >= b {
            return count;
        }
        if line - a >= need && b - line >= need {
            count += 1;
        }
        n += 1;
    }
}

fn usable_lanes(board: &BoardIR, arr: &PadArray, spec: GridSpec) -> i64 {
    let via_d = board
        .via_defs
        .iter()
        .map(|v| v.diameter_nm)
        .min()
        .unwrap_or(board.rules.min_via_diameter_nm);
    let need = via_d / 2 + board.rules.min_track_width_nm / 2 + board.rules.min_clearance_nm;
    let (xs, ys) = array_centers(board, arr);
    let origins = [spec.origin_nm.0, spec.origin_nm.1];
    let mut worst: Option<i64> = None;
    for (cs, axis) in [(&xs, 0), (&ys, 1)] {
        for w in cs.windows(2) {
            let n = lanes_between(w[0], w[1], origins[axis], spec.pitch_nm, need);
            worst = Some(worst.map_or(n, |m: i64| m.min(n)));
        }
    }
    worst.unwrap_or(0)
}

fn score(board: &BoardIR, areas: &[&PadArray], spec: GridSpec) -> i64 {
    areas
        .iter()
        .map(|a| a.pad_ids.len() as i64 * usable_lanes(board, a, spec))
        .sum()
}

pub(crate) fn checked_grid_dims(board: &BoardIR, spec: GridSpec) -> Option<(usize, usize, usize)> {
    let pitch = spec.pitch_nm;
    let layers = board.num_layers();
    if pitch <= 0
        || layers == 0
        || spec.origin_nm.0 > board.bbox_nm.2
        || spec.origin_nm.1 > board.bbox_nm.3
    {
        return None;
    }
    let dim = |hi: i64, lo: i64| -> Option<usize> {
        let d = hi.checked_sub(lo)?;
        if d < 0 {
            return None;
        }
        let v = d.checked_add(pitch - 1)? / pitch;
        usize::try_from(v.checked_add(1)?).ok()
    };
    let width = dim(board.bbox_nm.2, spec.origin_nm.0)?;
    let height = dim(board.bbox_nm.3, spec.origin_nm.1)?;
    let plane = width.checked_mul(height)?;
    let total = plane.checked_mul(layers)?;
    Some((width, height, total))
}

fn within_cell_budget(board: &BoardIR, spec: GridSpec) -> bool {
    checked_grid_dims(board, spec)
        .is_some_and(|(_, _, total)| total <= max_cells(board.num_layers()) as usize)
}

pub fn snap_grid_tracks(board: &BoardIR, base_nm: i64, arrays: &[PadArray]) -> GridSpec {
    snap_grid(board, base_nm, arrays)
}

pub fn snap_grid(board: &BoardIR, base_nm: i64, arrays: &[PadArray]) -> GridSpec {
    let default_origin = (board.bbox_nm.0, board.bbox_nm.1);
    let fallback = GridSpec {
        pitch_nm: base_nm,
        origin_nm: default_origin,
    };
    let areas: Vec<&PadArray> = arrays
        .iter()
        .filter(|a| a.kind == ArrayKind::Area)
        .collect();
    if areas.is_empty() || base_nm <= 0 {
        return fallback;
    }
    let dominant = *areas
        .iter()
        .max_by_key(|a| a.pad_ids.len())
        .unwrap_or(&areas[0]);
    let (dxs, dys) = array_centers(board, dominant);
    let mid_x = first_mid(&dxs, dominant.origin_nm.0);
    let mid_y = first_mid(&dys, dominant.origin_nm.1);

    let hi = (base_nm as f64 * 1.2) as i64;
    let mut candidates: BTreeSet<i64> = BTreeSet::new();
    candidates.insert(base_nm);
    for arr in &areas {
        for p in [arr.pitch_nm.0, arr.pitch_nm.1] {
            if p <= 0 {
                continue;
            }
            for k in 1..=(p / 100_000 + 1) {
                let cand = (p as f64 / k as f64 / 100.0).round() as i64 * 100;
                if (100_000..=hi).contains(&cand) {
                    candidates.insert(cand);
                }
            }
        }
    }

    let baseline = score(board, &areas, fallback);
    let mut best: Option<(i64, GridSpec)> = None;
    for pitch in candidates {
        let spec = GridSpec {
            pitch_nm: pitch,
            origin_nm: (
                anchored(board.bbox_nm.0, mid_x, pitch),
                anchored(board.bbox_nm.1, mid_y, pitch),
            ),
        };
        if !within_cell_budget(board, spec) {
            continue;
        }
        let s = score(board, &areas, spec);
        let better = match &best {
            None => true,
            Some((bs, bspec)) => s > *bs || (s == *bs && pitch > bspec.pitch_nm),
        };
        if better {
            best = Some((s, spec));
        }
    }
    match best {
        Some((s, spec)) if s > baseline => spec,
        _ => fallback,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::choose_grid_pitch_nm;
    use crate::ir::{DesignRules, LayerIR, PadIR, PadShape};
    use crate::package::detect_arrays;
    use dsn_ses_io::dsn::DsnViaDef;
    use std::collections::HashMap;

    fn test_board() -> BoardIR {
        let mut pads = Vec::new();
        let mut id = 0usize;
        for j in 0..16i64 {
            for i in 0..16i64 {
                pads.push(PadIR {
                    id,
                    reference: "U1".into(),
                    pad_num: id.to_string(),
                    net_id: (id + 1) as u32,
                    x_nm: 2_050_000 + i * 800_000,
                    y_nm: 2_050_000 + j * 800_000,
                    layer_mask: 1,
                    shape: PadShape::Circle,
                    hx_nm: 225_000,
                    hy_nm: 225_000,
                    corner_r_nm: 225_000,
                    angle_deg: 0.0,
                    is_through_hole: false,
                    drill_nm: 0,
                    local_clearance_nm: 0,
                    bound_r_nm: 225_000,
                });
                id += 1;
            }
        }
        let layer_names = vec!["F.Cu".to_string(), "B.Cu".to_string()];
        let rules = DesignRules {
            min_track_width_nm: 90_000,
            min_clearance_nm: 90_000,
            ..Default::default()
        };
        BoardIR {
            name: "t26".into(),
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
                (30_000_000, 0),
                (30_000_000, 30_000_000),
                (0, 30_000_000),
            ],
            bbox_nm: (0, 0, 30_000_000, 30_000_000),
            rules,
            netclasses: Vec::new(),
            nets: Vec::new(),
            pads,
            keepouts: Vec::new(),
            planes: Vec::new(),
            via_defs: vec![DsnViaDef {
                name: "Via450".into(),
                diameter_nm: 450_000,
                drill_nm: 300_000,
                layers: layer_names.clone(),
            }],
            dominant_inner_plane_net: vec![None, None],
            ref_pad_pair_clearance_nm: HashMap::new(),
            stackup: crate::impedance::StackupIR::default_fr4(&layer_names),
            fixed_segments: Vec::new(),
            fixed_vias: Vec::new(),
            tuning_profiles: Default::default(),
        }
    }

    #[test]
    fn snapped_grid_has_lane_in_every_bga_channel() {
        let board = test_board();
        let arrays = detect_arrays(&board);
        assert_eq!(arrays.len(), 1, "expected one Area, got {arrays:?}");
        assert_eq!(arrays[0].kind, ArrayKind::Area);
        let base = choose_grid_pitch_nm(&board, None);
        let spec = snap_grid(&board, base, &arrays);
        assert!(
            within_cell_budget(&board, spec),
            "snapped pitch {} over cell budget (base {base})",
            spec.pitch_nm
        );
        let need = 450_000 / 2 + 90_000 / 2 + 90_000;
        for pair in 0..15 {
            let a = 2_050_000 + pair * 800_000;
            let lanes_x = lanes_between(a, a + 800_000, spec.origin_nm.0, spec.pitch_nm, need);
            let lanes_y = lanes_between(a, a + 800_000, spec.origin_nm.1, spec.pitch_nm, need);
            assert!(
                lanes_x >= 1,
                "x channel {pair} lanes {lanes_x} spec {spec:?}"
            );
            assert!(
                lanes_y >= 1,
                "y channel {pair} lanes {lanes_y} spec {spec:?}"
            );
        }
    }

    #[test]
    fn shifted_origin_over_budget_is_rejected() {
        let mut board = test_board();
        board.bbox_nm = (0, 0, 83_500_000, 83_500_000);
        let unshifted = GridSpec {
            pitch_nm: 100_000,
            origin_nm: (0, 0),
        };
        assert_eq!(
            checked_grid_dims(&board, unshifted),
            Some((836, 836, 836 * 836 * 2))
        );
        assert!(within_cell_budget(&board, unshifted));
        let shifted = GridSpec {
            pitch_nm: 100_000,
            origin_nm: (-99_999, -99_999),
        };
        assert_eq!(
            checked_grid_dims(&board, shifted),
            Some((837, 837, 837 * 837 * 2))
        );
        assert!(!within_cell_budget(&board, shifted));
        let arrays = detect_arrays(&board);
        let base = choose_grid_pitch_nm(&board, None);
        let spec = snap_grid(&board, base, &arrays);
        assert!(within_cell_budget(&board, spec), "{spec:?}");
    }
}
