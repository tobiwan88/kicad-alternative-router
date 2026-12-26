use super::meander::{
    amp_for_gain, build_meander_chain, chain_same_net_clear, segment_has_interior_branch,
};
use super::normalize::net_lengths_nm;
use super::{seg_len_nm, LengthMatchResult, NetLengthEntry};
use drc_check::DrcEngine;
use grid_core::{BoardIR, CompiledLengthGroup, NetId, SegmentIR};
use std::collections::HashMap;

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
                    let exact_amp = amp_for_gain(&seg, k, bump_w, deficit, max_amp);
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
