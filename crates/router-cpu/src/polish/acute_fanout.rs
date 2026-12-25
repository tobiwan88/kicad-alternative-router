type FanoutCandidate = (Vec<grid_core::SegmentIR>, Vec<usize>, Option<(i64, i64)>);

use super::geom::{
    angle_between_deg, count_acute_pairs_at_points, has_acute_pair_involving,
    interior_touch_blocked, make_seg, other_end_within, pt_len, quant_um_1,
};
use drc_check::DrcEngine;
use grid_core::BoardIR;
use grid_core::NetId;
use std::collections::HashSet;
pub(crate) fn eliminate_pad_fanout(
    board: &BoardIR,
    drc: &mut DrcEngine,
    exempt_nets: &HashSet<NetId>,
    fixed: usize,
) -> usize {
    let mut total = 0usize;
    use grid_core::pad_to_point_dist;
    use grid_core::NetId;
    use grid_core::SegmentIR;
    use std::collections::HashMap;
    use std::collections::HashSet;
    // Phase 2: pad-fanout acute eliminator. ~90% of acute angles occur at pad
    // centres where >= 2 MST tasks start at the same pad and exit to adjacent
    // tap ports at 6-78 deg; Phase 1 cannot touch those (pad at the vertex,
    // degree != 2). Restricted to pad-centre vertices with degree >= 2 so
    // genuine non-pad T-junctions stay untouched. Per pair: keep the short
    // leg, re-route the long leg via a perpendicular T-split on the short
    // leg (Candidate 1) or a direct obtuse bridge from the short leg's far
    // end (Candidate 2), only on a strict acute-pair decrease with no new
    // acute at M / A, an unbranched interior on the long leg, and clean DRC.
    for _pass in 0..3 {
        let mut vertex_map: HashMap<(NetId, usize, i64, i64), Vec<usize>> = HashMap::new();
        for (sid, opt) in drc.segs.iter().enumerate() {
            let Some(seg) = opt else { continue };
            if seg.ax_nm == seg.bx_nm && seg.ay_nm == seg.by_nm {
                continue;
            }
            for &(ex, ey) in &[(seg.ax_nm, seg.ay_nm), (seg.bx_nm, seg.by_nm)] {
                let e = vertex_map
                    .entry((seg.net_id, seg.layer_idx, quant_um_1(ex), quant_um_1(ey)))
                    .or_default();
                if !e.contains(&sid) {
                    e.push(sid);
                }
            }
        }
        let mut vertices: Vec<(NetId, usize, i64, i64)> = vertex_map.keys().copied().collect();
        vertices.sort_unstable();
        let mut touched: HashSet<usize> = HashSet::new();
        let mut pass_count = 0usize;

        for key in vertices {
            let ids = vertex_map[&key].clone();
            if ids.len() < 2 {
                continue;
            }
            let (net_id, layer_idx, qx, qy) = key;
            if exempt_nets.contains(&net_id) {
                continue;
            }
            // Canonical vertex + pad-centre gate: a same-net pad on this
            // layer must cover (within 2 um) an endpoint in this bucket.
            let mut v_rep: Option<(i64, i64)> = None;
            let mut at_pad = false;
            for &sid in &ids {
                let Some(seg) = &drc.segs[sid] else { continue };
                for &(ex, ey) in &[(seg.ax_nm, seg.ay_nm), (seg.bx_nm, seg.by_nm)] {
                    if quant_um_1(ex) != qx || quant_um_1(ey) != qy {
                        continue;
                    }
                    if v_rep.is_none() {
                        v_rep = Some((ex, ey));
                    }
                    if !at_pad
                        && board.pads.iter().any(|pad| {
                            pad.net_id == net_id
                                && (pad.layer_mask & (1u64 << layer_idx)) != 0
                                && pad_to_point_dist(pad, ex, ey) <= 2_000.0
                        })
                    {
                        at_pad = true;
                    }
                }
            }
            let Some(v) = v_rep else { continue };
            if !at_pad {
                continue;
            }

            let mut fixed_at_vertex = false;
            for ii in 0..ids.len() {
                if fixed_at_vertex {
                    break;
                }
                for jj in (ii + 1)..ids.len() {
                    let (sid_1, sid_2) = (ids[ii], ids[jj]);
                    if sid_1 == sid_2 || touched.contains(&sid_1) || touched.contains(&sid_2) {
                        continue;
                    }
                    if sid_1 < fixed || sid_2 < fixed {
                        continue; // both legs must be mutable
                    }
                    let (Some(seg_1), Some(seg_2)) =
                        (drc.segs[sid_1].clone(), drc.segs[sid_2].clone())
                    else {
                        continue;
                    };
                    if seg_1.width_nm != seg_2.width_nm || seg_1.width_nm <= 0 {
                        continue;
                    }
                    let (Some(end_1), Some(end_2)) = (
                        other_end_within(&seg_1, v, 2_000.0),
                        other_end_within(&seg_2, v, 2_000.0),
                    ) else {
                        continue;
                    };
                    let len_1 = pt_len(v.0, v.1, end_1.0, end_1.1);
                    let len_2 = pt_len(v.0, v.1, end_2.0, end_2.1);
                    if len_1 <= 0.0 || len_2 <= 0.0 {
                        continue;
                    }
                    // Short leg = sid_s (v -> A), long leg = sid_l (v -> B).
                    let (sid_s, seg_s, a_pt, len_s, sid_l, seg_l, b_pt, _len_l) = if len_1 <= len_2
                    {
                        (
                            sid_1,
                            seg_1.clone(),
                            end_1,
                            len_1,
                            sid_2,
                            seg_2.clone(),
                            end_2,
                            len_2,
                        )
                    } else {
                        (
                            sid_2,
                            seg_2.clone(),
                            end_2,
                            len_2,
                            sid_1,
                            seg_1.clone(),
                            end_1,
                            len_1,
                        )
                    };
                    let width_nm = seg_s.width_nm;
                    if len_s < 20_000.0 {
                        continue;
                    }
                    let va = ((a_pt.0 - v.0) as f64, (a_pt.1 - v.1) as f64);
                    let vb = ((b_pt.0 - v.0) as f64, (b_pt.1 - v.1) as f64);
                    let angle = angle_between_deg(va.0, va.1, vb.0, vb.1);
                    if !(angle > 0.5 && angle < 85.0) {
                        continue;
                    }
                    // No other same-net branch may tap the open interior of
                    // the long leg being removed. (Splitting the short leg
                    // keeps its exact copper, so branches on it stay intact.)
                    if interior_touch_blocked(
                        board,
                        drc,
                        net_id,
                        layer_idx,
                        v,
                        b_pt,
                        width_nm,
                        [sid_s, sid_l],
                    ) {
                        continue;
                    }
                    let u_s = (va.0 / len_s, va.1 / len_s);
                    let t = (vb.0 * va.0 + vb.1 * va.1) / len_s;

                    // Candidate list: (replacements, remove_ids, m_if_tsplit)
                    let mut candidates: Vec<FanoutCandidate> = Vec::new();
                    if t >= 0.18 * len_s && t <= 0.88 * len_s {
                        let m = (
                            (v.0 as f64 + u_s.0 * t).round() as i64,
                            (v.1 as f64 + u_s.1 * t).round() as i64,
                        );
                        if m != v && m != a_pt {
                            let mut repl = Vec::new();
                            for &(p, q) in &[(v, m), (m, a_pt), (m, b_pt)] {
                                if p != q {
                                    repl.push(make_seg(net_id, layer_idx, width_nm, p, q));
                                }
                            }
                            if !repl.is_empty() {
                                candidates.push((repl, vec![sid_s, sid_l], Some(m)));
                            }
                        }
                    }
                    candidates.push((
                        vec![make_seg(net_id, layer_idx, width_nm, a_pt, b_pt)],
                        vec![sid_l],
                        None,
                    ));

                    let base_segs: Vec<SegmentIR> = drc
                        .segs
                        .iter()
                        .filter_map(|o| o.clone())
                        .filter(|s| s.net_id == net_id && s.layer_idx == layer_idx)
                        .collect();

                    let orig_sid_s = sid_s;
                    let orig_sid_l = sid_l;
                    let mut live_sid_s = sid_s;
                    let mut live_sid_l = sid_l;
                    for (new_segs, remove_ids, m_pt) in candidates {
                        // Refresh stale ids: a Candidate-1 rollback re-inserts
                        // originals under NEW segment ids.
                        let eff_remove_ids: Vec<usize> = remove_ids
                            .iter()
                            .map(|&rid| {
                                if rid == orig_sid_s {
                                    live_sid_s
                                } else if rid == orig_sid_l {
                                    live_sid_l
                                } else {
                                    rid
                                }
                            })
                            .collect();
                        let mut points: Vec<(i64, i64)> = vec![v, a_pt, b_pt];
                        if let Some(m) = m_pt {
                            points.push(m);
                        }
                        let before_acutes = count_acute_pairs_at_points(&base_segs, &points);
                        let mut after_segs: Vec<SegmentIR> = base_segs.clone();
                        // Remove originals from the virtual list by matching
                        // the exact original geometries.
                        let orig_to_remove: Vec<SegmentIR> = eff_remove_ids
                            .iter()
                            .map(|&rid| {
                                if rid == live_sid_s {
                                    seg_s.clone()
                                } else {
                                    seg_l.clone()
                                }
                            })
                            .collect();
                        for orig in &orig_to_remove {
                            if let Some(pos) = after_segs.iter().position(|s| {
                                s.ax_nm == orig.ax_nm
                                    && s.ay_nm == orig.ay_nm
                                    && s.bx_nm == orig.bx_nm
                                    && s.by_nm == orig.by_nm
                            }) {
                                after_segs.remove(pos);
                            }
                        }
                        let new_start = after_segs.len();
                        after_segs.extend(new_segs.iter().cloned());
                        let new_idx: HashSet<usize> = (new_start..after_segs.len()).collect();
                        let after_acutes = count_acute_pairs_at_points(&after_segs, &points);
                        if !(after_acutes < before_acutes) {
                            continue;
                        }
                        // No NEW acute pair involving a new segment at M
                        // (T-split) or at A (direct bridge).
                        if let Some(m) = m_pt {
                            if has_acute_pair_involving(&after_segs, &new_idx, m) {
                                continue;
                            }
                        } else if has_acute_pair_involving(&after_segs, &new_idx, a_pt) {
                            continue;
                        }

                        // Atomic commit with DRC rollback.
                        touched.insert(live_sid_s);
                        touched.insert(live_sid_l);
                        for &rid in &eff_remove_ids {
                            drc.remove_segment(rid);
                        }
                        let mut ok = true;
                        for ns in &new_segs {
                            if !drc.is_segment_legal(ns, None) {
                                ok = false;
                                break;
                            }
                        }
                        if ok {
                            for ns in new_segs {
                                drc.add_segment(ns);
                            }
                            pass_count += 1;
                            fixed_at_vertex = true;
                            break; // next vertex; remaining pairs next pass
                        }
                        for (rid, orig) in eff_remove_ids.iter().zip(orig_to_remove.iter()) {
                            let new_id = drc.add_segment(orig.clone());
                            if *rid == live_sid_s {
                                live_sid_s = new_id;
                            } else if *rid == live_sid_l {
                                live_sid_l = new_id;
                            }
                        }
                    }
                }
            }
        }
        total += pass_count;
        if pass_count == 0 {
            break;
        }
    }
    total
}
