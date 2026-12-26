//! Deterministic DRC-clean serpentine length-matching pass (Phase D).

use drc_check::DrcEngine;
use grid_core::geom::{dist_pt_seg, dist_seg_seg};
use grid_core::{pad_to_point_dist, BoardIR, CompiledLengthGroup, NetId, SegmentIR};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap};

#[path = "length_match_ps.rs"]
mod ps;

/// Phase D entry point: picosecond matching when `dru_hs || tuning_delay`, else the mm path.
pub fn apply_length_matching_ps(
    board: &BoardIR,
    drc: &mut DrcEngine,
    groups: &[CompiledLengthGroup],
    dru_hs: bool,
    _tuning_delay: bool,
) -> Vec<LengthMatchResult> {
    if dru_hs || _tuning_delay {
        ps::apply(board, drc, groups)
    } else {
        apply_length_matching(board, drc, groups)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NetLengthEntry {
    pub net_name: String,
    pub initial_mm: f64,
    pub final_mm: f64,
    pub meanders_added: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LengthMatchResult {
    pub group_name: String,
    pub target_mm: f64,
    pub max_skew_mm: f64,
    pub achieved_skew_mm: f64,
    pub met: bool,
    pub nets: Vec<NetLengthEntry>,
}

#[inline]
fn seg_len_nm(s: &SegmentIR) -> f64 {
    ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64)
}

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

fn net_lengths_nm(drc: &DrcEngine) -> HashMap<NetId, f64> {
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

/// True if any same-net segment endpoint, via, or pad touches the open interior of `seg`.
fn segment_has_interior_branch(
    board: &BoardIR,
    drc: &DrcEngine,
    sid: usize,
    seg: &SegmentIR,
) -> bool {
    let tol = seg.width_nm / 2 + 2_000;
    let at_end = |x: i64, y: i64| -> bool {
        ((x - seg.ax_nm) as f64).hypot((y - seg.ay_nm) as f64) <= tol as f64
            || ((x - seg.bx_nm) as f64).hypot((y - seg.by_nm) as f64) <= tol as f64
    };
    let on_interior = |x: i64, y: i64| -> bool {
        !at_end(x, y) && dist_pt_seg(x, y, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm) <= tol as f64
    };
    for (oid, o_opt) in drc.segs.iter().enumerate() {
        if oid == sid {
            continue;
        }
        let Some(o) = o_opt else { continue };
        if o.net_id == seg.net_id
            && o.layer_idx == seg.layer_idx
            && (on_interior(o.ax_nm, o.ay_nm) || on_interior(o.bx_nm, o.by_nm))
        {
            return true;
        }
    }
    for v_opt in &drc.vias {
        let Some(v) = v_opt else { continue };
        if v.net_id == seg.net_id
            && seg.layer_idx >= v.top_layer
            && seg.layer_idx <= v.bottom_layer
            && on_interior(v.x_nm, v.y_nm)
        {
            return true;
        }
    }
    for &pid in &board.net(seg.net_id).pad_ids {
        let p = &board.pads[pid];
        if (p.layer_mask & (1u64 << seg.layer_idx)) == 0 {
            continue;
        }
        // Exact physical pad-copper contact, not pad-center proximity: sample
        // `pad_to_point_dist` at both segment endpoints and at the closest
        // point on the segment to the pad center. A pad contacting either
        // endpoint is this segment's terminating pad (elongated SMD pads
        // grazed along the opening stretch must not block meandering); only
        // a pad whose copper touches the open interior counts as a branch.
        let at_a = pad_to_point_dist(p, seg.ax_nm, seg.ay_nm) <= tol as f64;
        let at_b = pad_to_point_dist(p, seg.bx_nm, seg.by_nm) <= tol as f64;
        if at_a || at_b {
            continue;
        }
        let dx = (seg.bx_nm - seg.ax_nm) as f64;
        let dy = (seg.by_nm - seg.ay_nm) as f64;
        let len2 = dx * dx + dy * dy;
        if len2 <= 0.0 {
            continue;
        }
        let t = (((p.x_nm - seg.ax_nm) as f64 * dx + (p.y_nm - seg.ay_nm) as f64 * dy) / len2)
            .clamp(0.0, 1.0);
        let seg_len = len2.sqrt();
        let along = t * seg_len;
        if along <= tol as f64 || along >= seg_len - tol as f64 {
            continue; // closest point is an endpoint region, not the interior
        }
        let cx = (seg.ax_nm as f64 + dx * t).round() as i64;
        let cy = (seg.ay_nm as f64 + dy * t).round() as i64;
        if pad_to_point_dist(p, cx, cy) <= tol as f64 {
            return true;
        }
    }
    false
}

/// Enforce same-net self-clearance inside the proposed meander chain and against existing same-net copper.
fn chain_same_net_clear(drc: &DrcEngine, chain: &[SegmentIR], clr_nm: i64) -> bool {
    let ep_tol = 2_000.0f64;
    let shares_ep = |a: &SegmentIR, b: &SegmentIR| -> bool {
        let d = |x1: i64, y1: i64, x2: i64, y2: i64| ((x1 - x2) as f64).hypot((y1 - y2) as f64);
        d(a.ax_nm, a.ay_nm, b.ax_nm, b.ay_nm) <= ep_tol
            || d(a.ax_nm, a.ay_nm, b.bx_nm, b.by_nm) <= ep_tol
            || d(a.bx_nm, a.by_nm, b.ax_nm, b.ay_nm) <= ep_tol
            || d(a.bx_nm, a.by_nm, b.bx_nm, b.by_nm) <= ep_tol
    };
    // Internal chain self-clearance (skip chamfer-connected corners where the bridging chamfer
    // segment is strictly shorter than `width + clr`, while catching all real bump/wall collisions).
    for i in 0..chain.len() {
        for j in (i + 2)..chain.len() {
            if shares_ep(&chain[i], &chain[j]) {
                continue;
            }
            if j == i + 2 {
                let mid_len = seg_len_nm(&chain[i + 1]);
                let req = (chain[i].width_nm / 2 + chain[j].width_nm / 2 + clr_nm) as f64;
                if mid_len <= req * 1.4 {
                    continue;
                }
            }
            let d = dist_seg_seg(
                chain[i].ax_nm,
                chain[i].ay_nm,
                chain[i].bx_nm,
                chain[i].by_nm,
                chain[j].ax_nm,
                chain[j].ay_nm,
                chain[j].bx_nm,
                chain[j].by_nm,
            );
            if d < (chain[i].width_nm / 2 + chain[j].width_nm / 2 + clr_nm) as f64 - 0.5 {
                return false;
            }
        }
    }
    // Against existing same-net segments on the same layer
    for s in chain {
        for o in drc.segs.iter().flatten() {
            if o.net_id != s.net_id || o.layer_idx != s.layer_idx || shares_ep(s, o) {
                continue;
            }
            let d = dist_seg_seg(
                s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm, o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm,
            );
            if d < (s.width_nm / 2 + o.width_nm / 2 + clr_nm) as f64 - 0.5 {
                return false;
            }
        }
    }
    true
}

/// Generate `k` 45-degree chamfered U-shaped serpentine meanders along `seg`.
fn build_meander_chain(
    seg: &SegmentIR,
    k: usize,
    amp_nm: i64,
    side: f64,
    bump_w_nm: i64,
) -> Option<Vec<SegmentIR>> {
    let dx = (seg.bx_nm - seg.ax_nm) as f64;
    let dy = (seg.by_nm - seg.ay_nm) as f64;
    let len = dx.hypot(dy);
    if k == 0 || amp_nm < 100_000 || len < 1.0 {
        return None;
    }
    let ux = dx / len;
    let uy = dy / len;
    let nx = -uy * side;
    let ny = ux * side;

    let span = len / (k as f64);
    let bw = bump_w_nm as f64;
    if span < bw + (seg.width_nm as f64) * 1.5 {
        return None;
    }
    let ch = (amp_nm as f64 * 0.25).min(bw * 0.25).max(0.0);
    let amp = amp_nm as f64;

    let pt = |t: f64, h: f64| -> (i64, i64) {
        (
            (seg.ax_nm as f64 + ux * t + nx * h).round() as i64,
            (seg.ay_nm as f64 + uy * t + ny * h).round() as i64,
        )
    };

    let mut verts = Vec::with_capacity(k * 8 + 2);
    verts.push((seg.ax_nm, seg.ay_nm));
    let margin = seg.width_nm as f64;
    for i in 0..k {
        let center = (i as f64 + 0.5) * span;
        let t0 = center - bw * 0.5;
        let t1 = center + bw * 0.5;
        if t0 <= (seg.width_nm as f64) * 0.5 || t1 >= len - (seg.width_nm as f64) * 0.5 {
            return None;
        }
        // 45-degree chamfer at the bump base (instead of a sharp 90-degree
        // bend): `(t0-ch_b,0) -> (t0,ch_b) -> (t0,amp-ch) ...`. Clamp `ch_b`
        // so the diagonal clears the neighbouring bump and the vertical legs
        // keep `amp >= 2*ch_b + 50_000`.
        let mut ch_b = ch.max(0.0);
        if amp < 2.0 * ch_b + 50_000.0 {
            ch_b = ((amp - 50_000.0) / 2.0).max(0.0);
        }
        let prev_limit = if i == 0 {
            (seg.width_nm as f64) * 0.5
        } else {
            (i as f64 - 0.5) * span + bw * 0.5 + margin // prev bump's t1 + margin
        };
        let next_limit = if i + 1 >= k {
            len - (seg.width_nm as f64) * 0.5
        } else {
            ((i + 1) as f64 + 0.5) * span - bw * 0.5 - margin // next bump's t0 - margin
        };
        ch_b = ch_b
            .min((t0 - prev_limit) * 0.5)
            .min((next_limit - t1) * 0.5);
        if ch_b < 10_000.0 {
            return None;
        }
        verts.push(pt(t0 - ch_b, 0.0));
        verts.push(pt(t0, ch_b));
        verts.push(pt(t0, amp - ch));
        verts.push(pt(t0 + ch, amp));
        verts.push(pt(t1 - ch, amp));
        verts.push(pt(t1, amp - ch));
        verts.push(pt(t1, ch_b));
        verts.push(pt(t1 + ch_b, 0.0));
    }
    verts.push((seg.bx_nm, seg.by_nm));

    let mut out = Vec::with_capacity(verts.len());
    for w in verts.windows(2) {
        if w[0] != w[1] {
            out.push(SegmentIR {
                net_id: seg.net_id,
                layer_idx: seg.layer_idx,
                width_nm: seg.width_nm,
                ax_nm: w[0].0,
                ay_nm: w[0].1,
                bx_nm: w[1].0,
                by_nm: w[1].1,
            });
        }
    }
    if out.len() < 3 {
        None
    } else {
        Some(out)
    }
}

/// Phase D: match trace lengths within each `CompiledLengthGroup` via DRC-checked meanders.
/// Only mutable segments (`sid >= drc.fixed_seg_count`) are ever modified; every edit rolls back
/// atomically if any segment violates DRC or board bounds.
pub fn apply_length_matching(
    board: &BoardIR,
    drc: &mut DrcEngine,
    groups: &[CompiledLengthGroup],
) -> Vec<LengthMatchResult> {
    let mut results = Vec::new();
    if groups.is_empty() {
        return results;
    }

    let mut lengths = net_lengths_nm(drc);

    for grp in groups {
        let initial_lens: HashMap<NetId, f64> = grp
            .net_ids
            .iter()
            .map(|&nid| (nid, *lengths.get(&nid).unwrap_or(&0.0)))
            .collect();
        let max_len = grp
            .net_ids
            .iter()
            .map(|&nid| *lengths.get(&nid).unwrap_or(&0.0))
            .fold(0.0f64, f64::max);
        let target_nm = grp
            .target_nm
            .map(|t| (t as f64).max(max_len))
            .unwrap_or(max_len);
        let mut meander_counts: HashMap<NetId, usize> = HashMap::new();

        for &nid in &grp.net_ids {
            let mut cur_len = *lengths.get(&nid).unwrap_or(&0.0);
            let mut deficit = target_nm - cur_len;
            if deficit <= grp.max_skew_nm as f64 {
                continue;
            }
            let clr_nm = board.pair_clearance_nm(nid, nid).max(150_000);

            // Candidate mutable segments sorted longest-first (skip fixed copper).
            let mut cands: Vec<(usize, f64)> = (drc.fixed_seg_count..drc.segs.len())
                .filter_map(|sid| {
                    let s = drc.segs[sid].as_ref()?;
                    if s.net_id != nid {
                        return None;
                    }
                    let l = seg_len_nm(s);
                    let pitch_min = (3 * s.width_nm).max(s.width_nm + clr_nm + 80_000) as f64;
                    if l >= pitch_min * 2.5 {
                        Some((sid, l))
                    } else {
                        None
                    }
                })
                .collect();
            cands.sort_by(|a, b| {
                b.1.partial_cmp(&a.1)
                    .unwrap_or(std::cmp::Ordering::Equal)
                    .then(a.0.cmp(&b.0))
            });

            for (sid, old_len) in cands {
                if deficit <= grp.max_skew_nm as f64 {
                    break;
                }
                let Some(seg) = drc.segs[sid].clone() else {
                    continue;
                };
                if segment_has_interior_branch(board, drc, sid, &seg) {
                    continue;
                }
                let bump_w = (3 * seg.width_nm).max(seg.width_nm + clr_nm + 120_000);
                let max_k = ((old_len / (bump_w as f64 + (seg.width_nm as f64) * 2.0)).floor()
                    as usize)
                    .clamp(1, 10);

                // Temporarily remove segment `sid` while testing meander legality.
                drc.remove_segment(sid);
                let mut best_gain = 0.0f64;
                let mut best_chain: Option<Vec<SegmentIR>> = None;
                let mut best_k = 0usize;
                let mut fb_gain = 0.0f64;
                let mut fb_chain: Option<Vec<SegmentIR>> = None;
                let mut fb_k = 0usize;
                let preferred_clr_nm = clr_nm.max(2 * seg.width_nm);

                let max_amp = (2_500_000.0f64)
                    .min(deficit * 0.75 + 400_000.0)
                    .max(200_000.0) as i64;
                for k in (1..=max_k).rev() {
                    // Binary-search exact amplitude so chamfered meanders hit `deficit` tightly.
                    let mut lo = 150_000i64;
                    let mut hi = max_amp;
                    for _ in 0..14 {
                        let mid = (lo + hi) / 2;
                        let g = build_meander_chain(&seg, k, mid, 1.0, bump_w)
                            .map(|ch| ch.iter().map(seg_len_nm).sum::<f64>() - old_len)
                            .unwrap_or(0.0);
                        if g < deficit {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    let exact_amp = ((lo + hi) / 2).clamp(150_000, max_amp);
                    let amp_steps = [
                        exact_amp,
                        (exact_amp * 3 / 4).max(150_000),
                        (exact_amp / 2).max(150_000),
                        (exact_amp / 3).max(150_000),
                        200_000,
                    ];
                    for amp in amp_steps {
                        for side in [1.0f64, -1.0f64] {
                            let Some(chain) = build_meander_chain(&seg, k, amp, side, bump_w)
                            else {
                                continue;
                            };
                            let new_len: f64 = chain.iter().map(seg_len_nm).sum();
                            let gain = new_len - old_len;
                            if gain <= 50_000.0 || gain > deficit + (grp.max_skew_nm as f64) * 0.9 {
                                continue;
                            }
                            if gain <= best_gain && gain <= fb_gain {
                                continue;
                            }
                            if !chain.iter().all(|s| drc.is_segment_legal(s, None)) {
                                continue;
                            }
                            if chain_same_net_clear(drc, &chain, preferred_clr_nm) {
                                if gain > best_gain {
                                    best_gain = gain;
                                    best_chain = Some(chain);
                                    best_k = k;
                                }
                            } else if gain > fb_gain && chain_same_net_clear(drc, &chain, clr_nm) {
                                fb_gain = gain;
                                fb_chain = Some(chain);
                                fb_k = k;
                            }
                        }
                    }
                    if best_chain.is_some() {
                        break;
                    }
                }
                if best_chain.is_none() && fb_chain.is_some() {
                    best_gain = fb_gain;
                    best_chain = fb_chain;
                    best_k = fb_k;
                }

                if let Some(chain) = best_chain {
                    for s in chain {
                        drc.add_segment(s);
                    }
                    cur_len += best_gain;
                    deficit = target_nm - cur_len;
                    *meander_counts.entry(nid).or_insert(0) += best_k;
                } else {
                    drc.add_segment(seg);
                }
            }
            lengths.insert(nid, cur_len);
        }

        let mut entries = Vec::new();
        let mut final_lens = Vec::new();
        for &nid in &grp.net_ids {
            let ini = *initial_lens.get(&nid).unwrap_or(&0.0) / 1e6;
            let fin = *lengths.get(&nid).unwrap_or(&0.0) / 1e6;
            final_lens.push(fin);
            entries.push(NetLengthEntry {
                net_name: board.net(nid).name.clone(),
                initial_mm: (ini * 1000.0).round() / 1000.0,
                final_mm: (fin * 1000.0).round() / 1000.0,
                meanders_added: *meander_counts.get(&nid).unwrap_or(&0),
            });
        }
        let mn = final_lens.iter().copied().fold(f64::INFINITY, f64::min);
        let mx = final_lens.iter().copied().fold(0.0f64, f64::max);
        let skew_mm = if grp.net_ids.len() >= 2 {
            (mx - mn).max(0.0)
        } else {
            (target_nm / 1e6 - mn).abs()
        };
        let max_skew_mm = grp.max_skew_nm as f64 / 1e6;
        let target_ok = match grp.target_nm {
            Some(t_nm) => {
                let t_mm = t_nm as f64 / 1e6;
                final_lens
                    .iter()
                    .all(|&fl| (fl - t_mm).abs() <= max_skew_mm + 0.001)
            }
            None => true,
        };
        let all_routed = final_lens.iter().all(|&fl| fl > 0.0);
        results.push(LengthMatchResult {
            group_name: grp.name.clone(),
            target_mm: ((target_nm / 1e6) * 1000.0).round() / 1000.0,
            max_skew_mm: (max_skew_mm * 1000.0).round() / 1000.0,
            achieved_skew_mm: (skew_mm * 1000.0).round() / 1000.0,
            met: all_routed && skew_mm <= max_skew_mm + 0.001 && target_ok,
            nets: entries,
        });
    }

    // Final recomputation across ALL groups: later (overlapping) groups may
    // have added length to nets of earlier groups, invalidating their
    // reported finals. Refresh `final_mm`/`achieved_skew_mm`/`met` for every
    // result from the live DRC copper, preserving `initial_mm`/`meanders_added`.
    let final_lengths = net_lengths_nm(drc);
    for (res, grp) in results.iter_mut().zip(groups.iter()) {
        let mut final_lens = Vec::with_capacity(grp.net_ids.len());
        for (entry, &nid) in res.nets.iter_mut().zip(grp.net_ids.iter()) {
            let fin = *final_lengths.get(&nid).unwrap_or(&0.0) / 1e6;
            entry.final_mm = (fin * 1000.0).round() / 1000.0;
            final_lens.push(fin);
        }
        if final_lens.is_empty() {
            continue;
        }
        let mn = final_lens.iter().copied().fold(f64::INFINITY, f64::min);
        let mx = final_lens.iter().copied().fold(0.0f64, f64::max);
        let skew_mm = if grp.net_ids.len() >= 2 {
            (mx - mn).max(0.0)
        } else {
            (res.target_mm - mn).abs()
        };
        let max_skew_mm = grp.max_skew_nm as f64 / 1e6;
        let target_ok = match grp.target_nm {
            Some(t_nm) => {
                let t_mm = t_nm as f64 / 1e6;
                final_lens
                    .iter()
                    .all(|&fl| (fl - t_mm).abs() <= max_skew_mm + 0.001)
            }
            None => true,
        };
        let all_routed = final_lens.iter().all(|&fl| fl > 0.0);
        res.achieved_skew_mm = (skew_mm * 1000.0).round() / 1000.0;
        res.met = all_routed && skew_mm <= max_skew_mm + 0.001 && target_ok;
    }

    results
}

#[cfg(test)]
mod tests {
    use super::*;
    use dsn_ses_io::dsn::DsnViaDef;
    use grid_core::{DesignRules, LayerIR, NetClassIR, NetIR, PadIR, PadShape, StackupIR};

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

    pub(super) fn row_board(rows: &[(NetId, &str, i64, i64, i64)]) -> BoardIR {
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
}
