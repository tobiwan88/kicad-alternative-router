//! Staggered linear-row fitting: 1-4 rows, each with its own phase and
//! 1D pitch, so offset connector rows (rejected by area/perimeter) fit.

use super::lattice::{build, clusters, estimate_pitch, median};
use super::{ArrayKind, PadArray, PadPt};
use std::collections::{BTreeMap, HashSet};

const SIZE_ROUND_NM: i64 = 10_000;
const SIZE_TOL_NM: f64 = 100_000.0;
const CROSS_TOL_NM: f64 = 30_000.0;
const MAX_RESID_NM: f64 = 15_000.0;
const MIN_PITCH_NM: f64 = 200_000.0;
const MAX_PITCH_NM: f64 = 1_300_000.0;

struct RowFit {
    center: f64,
    pitch: f64,
    intercept: f64,
    min_col: i32,
    pads: Vec<(PadPt, i32)>,
}

fn along(p: &PadPt, horizontal: bool) -> f64 {
    if horizontal {
        p.x
    } else {
        p.y
    }
}

fn across(p: &PadPt, horizontal: bool) -> f64 {
    if horizontal {
        p.y
    } else {
        p.x
    }
}

fn modal_pads(pts: &[PadPt]) -> Vec<PadPt> {
    let key = |p: &PadPt| {
        (
            (p.size_nm.0 + SIZE_ROUND_NM / 2).div_euclid(SIZE_ROUND_NM),
            (p.size_nm.1 + SIZE_ROUND_NM / 2).div_euclid(SIZE_ROUND_NM),
        )
    };
    let mut counts: BTreeMap<(i64, i64), usize> = BTreeMap::new();
    for p in pts {
        *counts.entry(key(p)).or_default() += 1;
    }
    let Some((best, _)) = counts.iter().max_by_key(|(_, n)| *n) else {
        return Vec::new();
    };
    let bucket: Vec<&PadPt> = pts.iter().filter(|p| key(p) == *best).collect();
    let modal = (
        median(
            &bucket
                .iter()
                .map(|p| p.size_nm.0 as f64)
                .collect::<Vec<_>>(),
        ),
        median(
            &bucket
                .iter()
                .map(|p| p.size_nm.1 as f64)
                .collect::<Vec<_>>(),
        ),
    );
    pts.iter()
        .filter(|p| {
            (p.size_nm.0 as f64 - modal.0).abs() <= SIZE_TOL_NM
                && (p.size_nm.1 as f64 - modal.1).abs() <= SIZE_TOL_NM
        })
        .copied()
        .collect()
}

fn modal_pitch(values: &[f64]) -> i64 {
    let mut counts: BTreeMap<i64, usize> = BTreeMap::new();
    for v in values {
        let rounded = (v / SIZE_ROUND_NM as f64).round() as i64 * SIZE_ROUND_NM;
        *counts.entry(rounded).or_default() += 1;
    }
    counts
        .iter()
        .max_by(|(a, na), (b, nb)| na.cmp(nb).then(b.cmp(a)))
        .map_or(0, |(p, _)| *p)
}

fn fit_row(group: &[PadPt], horizontal: bool) -> Option<RowFit> {
    if group.len() < 4 {
        return None;
    }
    let center = median(
        &group
            .iter()
            .map(|p| across(p, horizontal))
            .collect::<Vec<_>>(),
    );
    let centers = clusters(
        &group
            .iter()
            .map(|p| along(p, horizontal))
            .collect::<Vec<_>>(),
    );
    let (pitch, intercept) = estimate_pitch(&centers)?;
    if !(MIN_PITCH_NM..=MAX_PITCH_NM).contains(&pitch) {
        return None;
    }
    let mut pads: Vec<(PadPt, i32)> = Vec::new();
    let mut seen: HashSet<i32> = HashSet::new();
    for p in group {
        let col = ((along(p, horizontal) - intercept) / pitch).round() as i32;
        let resid = (along(p, horizontal) - (intercept + col as f64 * pitch)).abs();
        let cross = (across(p, horizontal) - center).abs();
        if resid <= MAX_RESID_NM && cross <= MAX_RESID_NM {
            if !seen.insert(col) {
                return None;
            }
            pads.push((*p, col));
        }
    }
    if pads.len() < 4 || pads.len() * 100 < 90 * group.len() {
        return None;
    }
    let min_col = pads.iter().map(|(_, c)| *c).min()?;
    let max_col = pads.iter().map(|(_, c)| *c).max()?;
    let slots = (max_col - min_col + 1) as usize;
    if pads.len() * 100 < 60 * slots {
        return None;
    }
    Some(RowFit {
        center,
        pitch,
        intercept,
        min_col,
        pads,
    })
}

fn cross_groups(pts: &[PadPt], horizontal: bool) -> Vec<Vec<PadPt>> {
    let mut sorted: Vec<PadPt> = pts.to_vec();
    sorted.sort_by(|a, b| {
        across(a, horizontal)
            .partial_cmp(&across(b, horizontal))
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(
                along(a, horizontal)
                    .partial_cmp(&along(b, horizontal))
                    .unwrap_or(std::cmp::Ordering::Equal),
            )
            .then(a.id.cmp(&b.id))
    });
    let mut out: Vec<Vec<PadPt>> = Vec::new();
    for p in sorted {
        let split = out.last().is_some_and(|g: &Vec<PadPt>| {
            across(&p, horizontal) - across(g.last().unwrap(), horizontal) > CROSS_TOL_NM
        });
        if split {
            out.push(Vec::new());
        }
        match out.last_mut() {
            Some(g) => g.push(p),
            None => out.push(vec![p]),
        }
    }
    out
}

fn try_orientation(kept: &[PadPt], horizontal: bool) -> Option<(usize, PadArray)> {
    let fits: Vec<RowFit> = cross_groups(kept, horizontal)
        .iter()
        .filter_map(|g| fit_row(g, horizontal))
        .collect();
    if fits.is_empty() || fits.len() > 4 {
        return None;
    }
    let covered: usize = fits.iter().map(|f| f.pads.len()).sum();
    if covered * 100 < 90 * kept.len() {
        return None;
    }
    let mut cells_pts: Vec<(PadPt, (i32, i32))> = Vec::new();
    for (row, fit) in fits.iter().enumerate() {
        for (p, col) in &fit.pads {
            let rel = col - fit.min_col;
            let cell = if horizontal {
                (rel, row as i32)
            } else {
                (row as i32, rel)
            };
            cells_pts.push((*p, cell));
        }
    }
    let along_pitch = modal_pitch(&fits.iter().map(|f| f.pitch).collect::<Vec<_>>());
    let gaps: Vec<f64> = fits.windows(2).map(|w| w[1].center - w[0].center).collect();
    let cross_pitch = modal_pitch(&gaps);
    let first_along = fits
        .iter()
        .map(|f| f.intercept + f.min_col as f64 * f.pitch)
        .fold(f64::INFINITY, f64::min);
    let origin = if horizontal {
        (first_along, fits[0].center)
    } else {
        (fits[0].center, first_along)
    };
    let pitch = if horizontal {
        (along_pitch, cross_pitch)
    } else {
        (cross_pitch, along_pitch)
    };
    Some((
        covered,
        build(
            cells_pts,
            origin,
            (pitch.0 as f64, pitch.1 as f64),
            ArrayKind::Rows,
        ),
    ))
}

pub(crate) fn fit_rows(pts: &[PadPt]) -> Option<PadArray> {
    let kept = modal_pads(pts);
    if kept.len() < 12 {
        return None;
    }
    let horizontal = try_orientation(&kept, true);
    let vertical = try_orientation(&kept, false);
    match (horizontal, vertical) {
        (Some((h, a)), Some((v, b))) => Some(if v > h { b } else { a }),
        (Some((_, a)), None) => Some(a),
        (None, Some((_, b))) => Some(b),
        (None, None) => None,
    }
}
