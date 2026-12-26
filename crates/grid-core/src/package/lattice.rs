//! Lattice fitting: cluster coordinates, estimate pitches (gaps skipped via
//! index assignment), then validate inliers/duplicates before emitting.

use super::{ArrayKind, PadArray, PadPt};
use std::collections::HashSet;

const CLUSTER_TOL: f64 = 30_000.0;
const MAX_RESID: f64 = 15_000.0;
const MED_RESID: f64 = 5_000.0;

fn sorted(pts: &[PadPt]) -> Vec<PadPt> {
    let mut v = pts.to_vec();
    v.sort_by(|a, b| {
        a.x.partial_cmp(&b.x)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(a.y.partial_cmp(&b.y).unwrap_or(std::cmp::Ordering::Equal))
            .then(
                a.angle
                    .partial_cmp(&b.angle)
                    .unwrap_or(std::cmp::Ordering::Equal),
            )
            .then(a.id.cmp(&b.id))
    });
    v
}

pub(crate) fn clusters(vals: &[f64]) -> Vec<f64> {
    let mut s: Vec<f64> = vals.to_vec();
    s.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let mut out = Vec::new();
    let mut cur: Vec<f64> = Vec::new();
    for v in s {
        if cur.last().is_some_and(|&l| v - l > CLUSTER_TOL) {
            out.push(median(&cur));
            cur.clear();
        }
        cur.push(v);
    }
    if !cur.is_empty() {
        out.push(median(&cur));
    }
    out
}

pub(crate) fn median(s: &[f64]) -> f64 {
    let mut v = s.to_vec();
    v.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let n = v.len();
    if n % 2 == 1 {
        v[n / 2]
    } else {
        (v[n / 2 - 1] + v[n / 2]) / 2.0
    }
}

fn linfit(idx: &[f64], val: &[f64]) -> (f64, f64) {
    let n = idx.len() as f64;
    let (mi, mv) = (idx.iter().sum::<f64>() / n, val.iter().sum::<f64>() / n);
    let den: f64 = idx.iter().map(|i| (i - mi) * (i - mi)).sum();
    if den <= 0.0 {
        return (0.0, mv);
    }
    let slope = idx
        .iter()
        .zip(val)
        .map(|(i, v)| (i - mi) * (v - mv))
        .sum::<f64>()
        / den;
    (slope, mv - slope * mi)
}

/// (pitch, intercept) fitting cluster centers on integer indices; the
/// dominant clustered gap seeds indices so depopulated rows/columns keep
/// their true indices (a centered exposed pad must not halve the seed).
pub(crate) fn estimate_pitch(centers: &[f64]) -> Option<(f64, f64)> {
    if centers.len() < 2 {
        return None;
    }
    let mut gaps: Vec<f64> = centers
        .windows(2)
        .map(|w| w[1] - w[0])
        .filter(|d| *d > 0.0)
        .collect();
    if gaps.is_empty() {
        return None;
    }
    gaps.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let mut clusters: Vec<Vec<f64>> = Vec::new();
    for g in gaps {
        match clusters.last_mut() {
            Some(last) if last.last().is_some_and(|&l| g - l <= CLUSTER_TOL) => last.push(g),
            _ => clusters.push(vec![g]),
        }
    }
    let max_count = clusters.iter().map(|c| c.len()).max()?;
    let base = clusters
        .iter()
        .filter(|c| c.len() == max_count)
        .map(|c| median(c))
        .fold(f64::INFINITY, f64::min);
    if !base.is_finite() || base <= 0.0 {
        return None;
    }
    let mut fit = (base, centers[0]);
    for _ in 0..2 {
        // A centered exposed pad rounds onto a pin index at the true pitch:
        // per duplicated index keep the centre closest to its prediction.
        let mut idx: Vec<f64> = Vec::new();
        let mut vals: Vec<f64> = Vec::new();
        for &c in centers {
            let ix = ((c - fit.1) / fit.0).round();
            let pred = fit.1 + ix * fit.0;
            match idx.last() {
                Some(&last) if last == ix => {
                    let kept = *vals.last().unwrap();
                    if (c - pred).abs() < (kept - pred).abs() {
                        *vals.last_mut().unwrap() = c;
                    }
                }
                _ => {
                    idx.push(ix);
                    vals.push(c);
                }
            }
        }
        if vals.len() < 2 || idx.windows(2).any(|w| w[1] <= w[0]) {
            return None;
        }
        fit = linfit(&idx, &vals);
        if fit.0 <= 0.0 {
            return None;
        }
    }
    Some(fit)
}

pub(crate) fn build(
    kind_pts: Vec<(PadPt, (i32, i32))>,
    origin: (f64, f64),
    pitch: (f64, f64),
    kind: ArrayKind,
) -> PadArray {
    let mut pairs = kind_pts;
    pairs.sort_by_key(|(p, c)| (c.1, c.0, p.id));
    PadArray {
        kind,
        pad_ids: pairs.iter().map(|(p, _)| p.id).collect(),
        origin_nm: (origin.0.round() as i64, origin.1.round() as i64),
        // Board-axis array: pitch/cells are already in board coordinates.
        axis_deg: 0.0,
        pitch_nm: (pitch.0.round() as i64, pitch.1.round() as i64),
        cells: pairs.iter().map(|(_, c)| *c).collect(),
    }
}

pub(crate) fn fit_area(pts_in: &[PadPt]) -> Option<PadArray> {
    let pts = sorted(pts_in);
    if pts.len() < 16 {
        return None;
    }
    let (xc, yc) = (
        clusters(&pts.iter().map(|p| p.x).collect::<Vec<_>>()),
        clusters(&pts.iter().map(|p| p.y).collect::<Vec<_>>()),
    );
    if xc.len() < 3 || yc.len() < 3 {
        return None;
    }
    let (px, ox) = estimate_pitch(&xc)?;
    let (py, oy) = estimate_pitch(&yc)?;
    if !(345_000.0..=1_505_000.0).contains(&px) || !(345_000.0..=1_505_000.0).contains(&py) {
        return None;
    }
    let mut mapped: Vec<(PadPt, (i32, i32), f64)> = Vec::new();
    for p in &pts {
        let cell = (
            ((p.x - ox) / px).round() as i32,
            ((p.y - oy) / py).round() as i32,
        );
        let resid = (p.x - (ox + cell.0 as f64 * px)).hypot(p.y - (oy + cell.1 as f64 * py));
        mapped.push((*p, cell, resid));
    }
    let inl: Vec<_> = mapped.iter().filter(|(_, _, r)| *r <= MAX_RESID).collect();
    if inl.len() * 100 < 90 * mapped.len() {
        return None;
    }
    if median(&inl.iter().map(|m| m.2).collect::<Vec<_>>()) > MED_RESID {
        return None;
    }
    let mut seen: HashSet<(i32, i32)> = HashSet::new();
    for (_, c, _) in &inl {
        if !seen.insert(*c) {
            return None; // duplicate site: merged parts cannot fit safely
        }
    }
    let (minx, maxx) = (
        inl.iter().map(|m| m.1 .0).min()?,
        inl.iter().map(|m| m.1 .0).max()?,
    );
    let (miny, maxy) = (
        inl.iter().map(|m| m.1 .1).min()?,
        inl.iter().map(|m| m.1 .1).max()?,
    );
    let (nx, ny) = ((maxx - minx + 1) as usize, (maxy - miny + 1) as usize);
    if nx < 3 || ny < 3 || seen.len() * 100 < 50 * nx * ny {
        return None;
    }
    // Interior must be populated (distinguishes rings from area arrays).
    let interior: HashSet<(i32, i32)> = seen
        .iter()
        .filter(|&&(x, y)| x > minx && x < maxx && y > miny && y < maxy)
        .copied()
        .collect();
    if interior.len() * 100 < 40 * (nx - 2) * (ny - 2) {
        return None;
    }
    let cells: Vec<(PadPt, (i32, i32))> = inl
        .iter()
        .map(|(p, c, _)| (*p, (c.0 - minx, c.1 - miny)))
        .collect();
    let origin = (ox + minx as f64 * px, oy + miny as f64 * py);
    Some(build(cells, origin, (px, py), ArrayKind::Area))
}

pub(crate) fn fit_perimeter(pts_in: &[PadPt]) -> Option<PadArray> {
    let pts = sorted(pts_in);
    if pts.len() < 12 {
        return None;
    }
    let (xc, yc) = (
        clusters(&pts.iter().map(|p| p.x).collect::<Vec<_>>()),
        clusters(&pts.iter().map(|p| p.y).collect::<Vec<_>>()),
    );
    if xc.len() < 2 || yc.len() < 2 {
        return None;
    }
    let fx = if xc.len() >= 3 {
        estimate_pitch(&xc)
    } else {
        None
    };
    let fy = if yc.len() >= 3 {
        estimate_pitch(&yc)
    } else {
        None
    };
    if fx.is_none() && fy.is_none() {
        return None;
    }
    if let Some((px, _)) = fx {
        if !(200_000.0..=1_010_000.0).contains(&px) {
            return None;
        }
    }
    if let Some((py, _)) = fy {
        if !(200_000.0..=1_010_000.0).contains(&py) {
            return None;
        }
    }
    let (xmin, xmax, ymin, ymax) = (xc[0], xc[xc.len() - 1], yc[0], yc[yc.len() - 1]);
    let maxix: i32 = fx.map_or((xc.len() - 1) as i32, |(px, _)| {
        ((xmax - xmin) / px).round() as i32
    });
    let maxiy: i32 = fy.map_or((yc.len() - 1) as i32, |(py, _)| {
        ((ymax - ymin) / py).round() as i32
    });
    if maxix < 1 || maxiy < 1 {
        return None;
    }
    let mut mapped: Vec<(PadPt, (i32, i32))> = Vec::new();
    for p in &pts {
        let ix = match fx {
            Some((px, _)) => ((p.x - xmin) / px).round() as i32,
            None if (p.x - xmin).abs() <= (p.x - xmax).abs() => 0,
            None => maxix,
        };
        let iy = match fy {
            Some((py, _)) => ((p.y - ymin) / py).round() as i32,
            None if (p.y - ymin).abs() <= (p.y - ymax).abs() => 0,
            None => maxiy,
        };
        let predx = match fx {
            Some((px, _)) => xmin + ix as f64 * px,
            None if ix == 0 => xmin,
            None => xmax,
        };
        let predy = predy_from(fy, iy, ymin, ymax);
        let resid = (p.x - predx).hypot(p.y - predy);
        let on_boundary = ix == 0 || ix == maxix || iy == 0 || iy == maxiy;
        if on_boundary && resid <= MAX_RESID && ix >= 0 && ix <= maxix && iy >= 0 && iy <= maxiy {
            mapped.push((*p, (ix, iy)));
        }
    }
    if mapped.len() < 12 || mapped.len() * 100 < 90 * pts.len() {
        return None;
    }
    let mut seen: HashSet<(i32, i32)> = HashSet::new();
    for (_, c) in &mapped {
        if !seen.insert(*c) {
            return None;
        }
    }
    // At least two populated sides, each >=3 pads at >=70% side occupancy.
    let counts = [
        seen.iter().filter(|c| c.1 == 0).count(),
        seen.iter().filter(|c| c.1 == maxiy).count(),
        seen.iter().filter(|c| c.0 == 0).count(),
        seen.iter().filter(|c| c.0 == maxix).count(),
    ];
    let spans = [
        maxix as usize + 1,
        maxix as usize + 1,
        maxiy as usize + 1,
        maxiy as usize + 1,
    ];
    let valid = counts
        .iter()
        .zip(&spans)
        .filter(|(n, span)| **n >= 3 && **n * 100 >= 70 * **span)
        .count();
    if valid < 2 {
        return None;
    }
    let pitchx = fx.map_or(xmax - xmin, |(px, _)| px);
    let pitchy = fy.map_or(ymax - ymin, |(py, _)| py);
    Some(build(
        mapped,
        (xmin, ymin),
        (pitchx, pitchy),
        ArrayKind::Perimeter,
    ))
}

fn predy_from(fy: Option<(f64, f64)>, iy: i32, ymin: f64, ymax: f64) -> f64 {
    match fy {
        Some((py, _)) => ymin + iy as f64 * py,
        None => {
            if iy == 0 {
                ymin
            } else {
                ymax
            }
        }
    }
}
