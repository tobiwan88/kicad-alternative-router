use super::seg_len_nm;
use drc_check::DrcEngine;
use grid_core::{NetId, SegmentIR};
use std::collections::{BTreeMap, HashMap};

/// Merge duplicate and overlapping collinear segments on the same `(net_id, layer_idx)`.
pub(crate) fn normalize_and_dedup_segments(segs: Vec<SegmentIR>) -> Vec<SegmentIR> {
    let mut by_key: BTreeMap<(NetId, usize, i64), Vec<SegmentIR>> = BTreeMap::new();
    for s in segs {
        if s.ax_nm == s.bx_nm && s.ay_nm == s.by_nm {
            continue;
        }
        by_key
            .entry((s.net_id, s.layer_idx, s.width_nm))
            .or_default()
            .push(s);
    }
    let mut out = Vec::new();
    for ((net_id, layer_idx, width_nm), group) in by_key {
        let mut used = vec![false; group.len()];
        for i in 0..group.len() {
            if used[i] {
                continue;
            }
            used[i] = true;
            let a = &group[i];
            let dx = (a.bx_nm - a.ax_nm) as f64;
            let dy = (a.by_nm - a.ay_nm) as f64;
            let len = dx.hypot(dy);
            if len < 1.0 {
                continue;
            }
            let ux = dx / len;
            let uy = dy / len;
            let mut intervals: Vec<(f64, f64)> = vec![(0.0, len)];
            for j in (i + 1)..group.len() {
                if used[j] {
                    continue;
                }
                let b = &group[j];
                let bdx = (b.bx_nm - b.ax_nm) as f64;
                let bdy = (b.by_nm - b.ay_nm) as f64;
                let blen = bdx.hypot(bdy);
                if blen < 1.0 {
                    used[j] = true;
                    continue;
                }
                // Check parallel within ~0.2 deg and perpendicular distance <= 1 um.
                let cross = (ux * (bdy / blen) - uy * (bdx / blen)).abs();
                if cross > 0.003 {
                    continue;
                }
                let perp_a =
                    ((b.ax_nm - a.ax_nm) as f64) * (-uy) + ((b.ay_nm - a.ay_nm) as f64) * ux;
                let perp_b =
                    ((b.bx_nm - a.ax_nm) as f64) * (-uy) + ((b.by_nm - a.ay_nm) as f64) * ux;
                if perp_a.abs() > 1_000.0 || perp_b.abs() > 1_000.0 {
                    continue;
                }
                let t0 = ((b.ax_nm - a.ax_nm) as f64) * ux + ((b.ay_nm - a.ay_nm) as f64) * uy;
                let t1 = ((b.bx_nm - a.ax_nm) as f64) * ux + ((b.by_nm - a.ay_nm) as f64) * uy;
                let (lo, hi) = if t0 <= t1 { (t0, t1) } else { (t1, t0) };
                // Only absorb if overlapping or directly touching an existing interval.
                if intervals
                    .iter()
                    .any(|&(x0, x1)| lo <= x1 + 1_000.0 && hi >= x0 - 1_000.0)
                {
                    intervals.push((lo, hi));
                    used[j] = true;
                }
            }
            intervals.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap_or(std::cmp::Ordering::Equal));
            let mut merged: Vec<(f64, f64)> = Vec::new();
            for (lo, hi) in intervals {
                if let Some(last) = merged.last_mut() {
                    if lo <= last.1 + 1_000.0 {
                        last.1 = last.1.max(hi);
                        continue;
                    }
                }
                merged.push((lo, hi));
            }
            for (lo, hi) in merged {
                let ax = (a.ax_nm as f64 + ux * lo).round() as i64;
                let ay = (a.ay_nm as f64 + uy * lo).round() as i64;
                let bx = (a.ax_nm as f64 + ux * hi).round() as i64;
                let by = (a.ay_nm as f64 + uy * hi).round() as i64;
                if ax != bx || ay != by {
                    out.push(SegmentIR {
                        net_id,
                        layer_idx,
                        width_nm,
                        ax_nm: ax,
                        ay_nm: ay,
                        bx_nm: bx,
                        by_nm: by,
                    });
                }
            }
        }
    }
    out
}

pub(super) fn net_lengths_nm(drc: &DrcEngine) -> HashMap<NetId, f64> {
    let segs: Vec<SegmentIR> = drc.segs.iter().flatten().cloned().collect();
    let dedup = normalize_and_dedup_segments(segs);
    let mut map: HashMap<NetId, f64> = HashMap::new();
    for s in &dedup {
        if s.net_id > 0 {
            *map.entry(s.net_id).or_insert(0.0) += seg_len_nm(s);
        }
    }
    map
}
