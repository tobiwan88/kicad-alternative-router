//! Side-independent perimeter fitting for QFN/QFP/LGA packages whose
//! orthogonal rows do not share a corner-column phase (e.g. IPC-7351 QFNs).

use super::lattice::{
    build, clusters, estimate_pitch, median, sorted, CLUSTER_TOL, MAX_RESID, MED_RESID,
};
use super::{ArrayKind, PadArray, PadPt};
use std::collections::{BTreeMap, HashMap, HashSet};

const MIN_PITCH_NM: f64 = 200_000.0;
const MAX_PITCH_NM: f64 = 1_010_000.0;
const MAX_SIDE_SPAN: i64 = 512;
const SIZE_ROUND_NM: i64 = 10_000;
const SIZE_TOL_NM: f64 = 100_000.0;

struct SideFit {
    pads: Vec<(PadPt, i32)>,
    pitch: f64,
    min_along: f64,
    max_along: f64,
    min_idx: i32,
    max_idx: i32,
}

struct AxisSpan {
    pitch: f64,
    min_along: f64,
    max_along: f64,
    max_rel: i32,
}

#[inline]
fn along(p: &PadPt, horizontal: bool) -> f64 {
    if horizontal {
        p.x
    } else {
        p.y
    }
}

#[inline]
fn across(p: &PadPt, horizontal: bool) -> f64 {
    if horizontal {
        p.y
    } else {
        p.x
    }
}

fn fit_side(raw: &[PadPt], horizontal: bool) -> Option<SideFit> {
    if raw.len() < 3 {
        return None;
    }
    let line = median(
        &raw.iter()
            .map(|p| across(p, horizontal))
            .collect::<Vec<_>>(),
    );
    let centers = clusters(&raw.iter().map(|p| along(p, horizontal)).collect::<Vec<_>>());
    let (pitch, intercept) = estimate_pitch(&centers)?;
    if !pitch.is_finite() || !(MIN_PITCH_NM..=MAX_PITCH_NM).contains(&pitch) {
        return None;
    }
    let mut pads = Vec::new();
    let mut resids = Vec::new();
    let mut seen = HashSet::new();
    for p in raw {
        let a = along(p, horizontal);
        let idx = ((a - intercept) / pitch).round() as i32;
        let resid = (a - (intercept + idx as f64 * pitch)).hypot(across(p, horizontal) - line);
        if resid <= MAX_RESID {
            if !seen.insert(idx) {
                return None;
            }
            pads.push((*p, idx));
            resids.push(resid);
        }
    }
    if pads.len() < 3 || pads.len() * 100 < 90 * raw.len() || median(&resids) > MED_RESID {
        return None;
    }
    let min_idx = pads.iter().map(|(_, i)| *i).min()?;
    let max_idx = pads.iter().map(|(_, i)| *i).max()?;
    let span = max_idx as i64 - min_idx as i64 + 1;
    if !(1..=MAX_SIDE_SPAN).contains(&span) || (pads.len() as i64) * 100 < 70 * span {
        return None;
    }
    let min_along = pads
        .iter()
        .map(|(p, _)| along(p, horizontal))
        .fold(f64::INFINITY, f64::min);
    let max_along = pads
        .iter()
        .map(|(p, _)| along(p, horizontal))
        .fold(f64::NEG_INFINITY, f64::max);
    Some(SideFit {
        pads,
        pitch,
        min_along,
        max_along,
        min_idx,
        max_idx,
    })
}

/// Recover a 2-pad minor side (e.g. asymmetric 4/4/2/2 QFN-12) strictly inside
/// the perpendicular bounds at one `ref_pitch` spacing.
fn fit_minor_pair(
    raw: &[PadPt],
    horizontal: bool,
    lo_perp: f64,
    hi_perp: f64,
    ref_pitch: f64,
) -> Option<SideFit> {
    let mut inner: Vec<PadPt> = raw
        .iter()
        .filter(|p| {
            let a = along(p, horizontal);
            a > lo_perp + CLUSTER_TOL && a < hi_perp - CLUSTER_TOL
        })
        .copied()
        .collect();
    if inner.len() != 2 {
        return None;
    }
    inner.sort_by(|a, b| {
        along(a, horizontal)
            .partial_cmp(&along(b, horizontal))
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(a.id.cmp(&b.id))
    });
    let line = (across(&inner[0], horizontal) + across(&inner[1], horizontal)) / 2.0;
    if (across(&inner[0], horizontal) - line).abs() > MAX_RESID
        || (across(&inner[1], horizontal) - line).abs() > MAX_RESID
    {
        return None;
    }
    let a0 = along(&inner[0], horizontal);
    let a1 = along(&inner[1], horizontal);
    if ((a1 - a0) - ref_pitch).abs() > MAX_RESID {
        return None;
    }
    Some(SideFit {
        pads: vec![(inner[0], 0), (inner[1], 1)],
        pitch: ref_pitch,
        min_along: a0,
        max_along: a1,
        min_idx: 0,
        max_idx: 1,
    })
}

/// Reconcile opposite sides on one axis. Returns `None` on pitch/phase mismatch
/// (e.g. half-pitch staggered dual rows) and `Some(None)` when neither side exists.
fn align_axis(
    a: &mut Option<SideFit>,
    b: &mut Option<SideFit>,
    horizontal: bool,
) -> Option<Option<AxisSpan>> {
    match (a.as_mut(), b.as_mut()) {
        (None, None) => Some(None),
        (Some(s), None) | (None, Some(s)) => {
            let min_i = s.min_idx;
            for (_, i) in &mut s.pads {
                *i -= min_i;
            }
            Some(Some(AxisSpan {
                pitch: s.pitch,
                min_along: s.min_along,
                max_along: s.max_along,
                max_rel: s.max_idx - min_i,
            }))
        }
        (Some(sa), Some(sb)) => {
            if (sa.pitch - sb.pitch).abs() > MAX_RESID {
                return None;
            }
            let pitch = (sa.pitch + sb.pitch) / 2.0;
            let origin = sa.min_along.min(sb.min_along);
            let max_along = sa.max_along.max(sb.max_along);
            let mut max_rel = 0i32;
            for side in [&mut *sa, &mut *sb] {
                let mut seen = HashSet::new();
                for (p, i) in &mut side.pads {
                    let al = along(p, horizontal);
                    let idx = ((al - origin) / pitch).round() as i32;
                    if idx < 0
                        || (al - (origin + idx as f64 * pitch)).abs() > MAX_RESID
                        || !seen.insert(idx)
                    {
                        return None;
                    }
                    *i = idx;
                    max_rel = max_rel.max(idx);
                }
            }
            if max_rel as i64 + 1 > MAX_SIDE_SPAN {
                return None;
            }
            let combined_span = max_rel as i64 + 1;
            if (sa.pads.len() as i64) * 100 < 70 * combined_span
                || (sb.pads.len() as i64) * 100 < 70 * combined_span
            {
                return None;
            }
            Some(Some(AxisSpan {
                pitch,
                min_along: origin,
                max_along,
                max_rel,
            }))
        }
    }
}

fn modal_rot_inv_size(mapped: &[(PadPt, (i32, i32))]) -> Option<(f64, f64)> {
    let norm = |p: &PadPt| (p.size_nm.0.min(p.size_nm.1), p.size_nm.0.max(p.size_nm.1));
    let bucket = |p: &PadPt| {
        let (lo, hi) = norm(p);
        (
            (lo + SIZE_ROUND_NM / 2).div_euclid(SIZE_ROUND_NM),
            (hi + SIZE_ROUND_NM / 2).div_euclid(SIZE_ROUND_NM),
        )
    };
    let mut counts: BTreeMap<(i64, i64), usize> = BTreeMap::new();
    for (p, _) in mapped {
        *counts.entry(bucket(p)).or_default() += 1;
    }
    let best = counts.into_iter().max_by_key(|(_, n)| *n)?.0;
    let mut los = Vec::new();
    let mut his = Vec::new();
    for (p, _) in mapped {
        if bucket(p) == best {
            let (lo, hi) = norm(p);
            los.push(lo as f64);
            his.push(hi as f64);
        }
    }
    Some((median(&los), median(&his)))
}

fn interior_thermal_only(
    pts: &[PadPt],
    mapped: &[(PadPt, (i32, i32))],
    bounds: (f64, f64, f64, f64),
) -> bool {
    let (xmin, xmax, ymin, ymax) = bounds;
    let Some((mw, mh)) = modal_rot_inv_size(mapped) else {
        return false;
    };
    let ids: HashSet<usize> = mapped.iter().map(|(p, _)| p.id).collect();
    pts.iter().filter(|p| !ids.contains(&p.id)).all(|p| {
        let inside = p.x > xmin + CLUSTER_TOL
            && p.x < xmax - CLUSTER_TOL
            && p.y > ymin + CLUSTER_TOL
            && p.y < ymax - CLUSTER_TOL;
        let lo = p.size_nm.0.min(p.size_nm.1) as f64;
        let hi = p.size_nm.0.max(p.size_nm.1) as f64;
        let diff_size = (lo - mw).abs() > SIZE_TOL_NM || (hi - mh).abs() > SIZE_TOL_NM;
        inside && diff_size
    })
}

fn single_centered_interior(
    pts: &[PadPt],
    mapped: &[(PadPt, (i32, i32))],
    bounds: (f64, f64, f64, f64),
) -> bool {
    let (xmin, xmax, ymin, ymax) = bounds;
    let (cx, cy) = ((xmin + xmax) / 2.0, (ymin + ymax) / 2.0);
    let ids: HashSet<usize> = mapped.iter().map(|(p, _)| p.id).collect();
    let mut extra = pts.iter().filter(|p| !ids.contains(&p.id));
    let Some(p) = extra.next() else {
        return false;
    };
    extra.next().is_none()
        && p.x > xmin + CLUSTER_TOL
        && p.x < xmax - CLUSTER_TOL
        && p.y > ymin + CLUSTER_TOL
        && p.y < ymax - CLUSTER_TOL
        && (p.x - cx).abs() <= CLUSTER_TOL
        && (p.y - cy).abs() <= CLUSTER_TOL
}

pub(crate) fn fit_perimeter(pts_in: &[PadPt]) -> Option<PadArray> {
    let pts = sorted(pts_in);
    if pts.len() < 12 {
        return None;
    }
    let xc = clusters(&pts.iter().map(|p| p.x).collect::<Vec<_>>());
    let yc = clusters(&pts.iter().map(|p| p.y).collect::<Vec<_>>());
    if xc.len() < 2 || yc.len() < 2 {
        return None;
    }
    let (xmin, xmax) = (xc[0], *xc.last()?);
    let (ymin, ymax) = (yc[0], *yc.last()?);
    if xmax - xmin <= 2.0 * CLUSTER_TOL || ymax - ymin <= 2.0 * CLUSTER_TOL {
        return None;
    }
    let top_raw: Vec<PadPt> = pts
        .iter()
        .filter(|p| (p.y - ymin).abs() <= CLUSTER_TOL)
        .copied()
        .collect();
    let bot_raw: Vec<PadPt> = pts
        .iter()
        .filter(|p| (p.y - ymax).abs() <= CLUSTER_TOL)
        .copied()
        .collect();
    let left_raw: Vec<PadPt> = pts
        .iter()
        .filter(|p| (p.x - xmin).abs() <= CLUSTER_TOL)
        .copied()
        .collect();
    let right_raw: Vec<PadPt> = pts
        .iter()
        .filter(|p| (p.x - xmax).abs() <= CLUSTER_TOL)
        .copied()
        .collect();

    let mut top = fit_side(&top_raw, true);
    let mut bot = fit_side(&bot_raw, true);
    let mut left = fit_side(&left_raw, false);
    let mut right = fit_side(&right_raw, false);

    let major_pitches: Vec<f64> = [&top, &bot, &left, &right]
        .into_iter()
        .filter_map(|s| s.as_ref().map(|f| f.pitch))
        .collect();
    if major_pitches.len() < 2 {
        return None;
    }
    let ref_pitch = median(&major_pitches);
    if top.is_none() {
        top = fit_minor_pair(&top_raw, true, xmin, xmax, ref_pitch);
    }
    if bot.is_none() {
        bot = fit_minor_pair(&bot_raw, true, xmin, xmax, ref_pitch);
    }
    if left.is_none() {
        left = fit_minor_pair(&left_raw, false, ymin, ymax, ref_pitch);
    }
    if right.is_none() {
        right = fit_minor_pair(&right_raw, false, ymin, ymax, ref_pitch);
    }

    let tb = align_axis(&mut top, &mut bot, true)?;
    let lr = align_axis(&mut left, &mut right, false)?;
    let (x_shift, max_ix, pitch_x) = match tb {
        Some(span) => {
            let hl = left.is_some() && span.min_along - xmin > CLUSTER_TOL;
            let hr = right.is_some() && xmax - span.max_along > CLUSTER_TOL;
            let xs = i32::from(hl);
            (xs, span.max_rel + xs + i32::from(hr), span.pitch)
        }
        None => (0, 1, xmax - xmin),
    };
    let (y_shift, max_iy, pitch_y) = match lr {
        Some(span) => {
            let ht = top.is_some() && span.min_along - ymin > CLUSTER_TOL;
            let hb = bot.is_some() && ymax - span.max_along > CLUSTER_TOL;
            let ys = i32::from(ht);
            (ys, span.max_rel + ys + i32::from(hb), span.pitch)
        }
        None => (0, 1, ymax - ymin),
    };

    let mut mapped = Vec::new();
    let mut by_id: HashMap<usize, (i32, i32)> = HashMap::new();
    let mut seen: HashSet<(i32, i32)> = HashSet::new();
    let sides = [
        (top.as_ref(), true, 0),
        (bot.as_ref(), true, max_iy),
        (left.as_ref(), false, 0),
        (right.as_ref(), false, max_ix),
    ];
    for (side, horizontal, fixed) in sides {
        let Some(side) = side else { continue };
        for &(p, rel) in &side.pads {
            let cell = if horizontal {
                (rel + x_shift, fixed)
            } else {
                (fixed, rel + y_shift)
            };
            if cell.0 != 0 && cell.0 != max_ix && cell.1 != 0 && cell.1 != max_iy {
                return None;
            }
            if let Some(&prev) = by_id.get(&p.id) {
                if prev != cell {
                    return None;
                }
                continue;
            }
            if !seen.insert(cell) {
                return None;
            }
            by_id.insert(p.id, cell);
            mapped.push((p, cell));
        }
    }
    if mapped.len() < 12 {
        return None;
    }
    let unmapped = pts.len() - mapped.len();
    let ratio_pct = mapped.len() * 100;
    let bounds = (xmin, xmax, ymin, ymax);
    let coverage_ok = unmapped == 0
        || (ratio_pct >= 75 * pts.len() && interior_thermal_only(&pts, &mapped, bounds))
        || (ratio_pct >= 90 * pts.len()
            && unmapped == 1
            && single_centered_interior(&pts, &mapped, bounds));
    if !coverage_ok {
        return None;
    }
    Some(build(
        mapped,
        (xmin, ymin),
        (pitch_x, pitch_y),
        ArrayKind::Perimeter,
    ))
}
