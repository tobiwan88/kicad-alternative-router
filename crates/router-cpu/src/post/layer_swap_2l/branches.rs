use drc_check::DrcEngine;
use grid_core::geom::{dist_pt_seg, dist_seg_seg};
use grid_core::{pad_to_point_dist, BoardIR, NetId};
use std::collections::{HashMap, HashSet};

const CROSS_MARGIN_NM: i64 = 600_000;

#[derive(Clone)]
pub(super) struct LayerBranch {
    pub net_id: NetId,
    pub layer: usize,
    pub seg_ids: Vec<usize>,
    pub via_ids: Vec<usize>,
}

pub(super) fn extract_layer_branches(drc: &DrcEngine) -> Vec<LayerBranch> {
    let (fsc, fvc) = (drc.fixed_seg_count, drc.fixed_via_count);
    let mut by_key: HashMap<(NetId, usize), Vec<usize>> = HashMap::new();
    for (sid, slot) in drc.segs.iter().enumerate().skip(fsc) {
        if let Some(s) = slot.as_ref().filter(|s| s.layer_idx < 2) {
            by_key.entry((s.net_id, s.layer_idx)).or_default().push(sid);
        }
    }
    let mut keys: Vec<(NetId, usize)> = by_key.keys().copied().collect();
    keys.sort_unstable();
    let mut out = Vec::new();
    for key in keys {
        let sids = &by_key[&key];
        let mut used = vec![false; sids.len()];
        for i in 0..sids.len() {
            if used[i] {
                continue;
            }
            used[i] = true;
            let mut comp = vec![sids[i]];
            let mut q = 0usize;
            while q < comp.len() {
                let sa = drc.segs[comp[q]].as_ref().expect("present");
                q += 1;
                for j in 0..sids.len() {
                    if used[j] {
                        continue;
                    }
                    let sb = drc.segs[sids[j]].as_ref().expect("present");
                    let tol = ((sa.width_nm + sb.width_nm) / 2 + 2_000) as f64;
                    if dist_seg_seg(
                        sa.ax_nm, sa.ay_nm, sa.bx_nm, sa.by_nm, sb.ax_nm, sb.ay_nm, sb.bx_nm,
                        sb.by_nm,
                    ) <= tol
                    {
                        used[j] = true;
                        comp.push(sids[j]);
                    }
                }
            }
            let via_ids = (fvc..drc.vias.len())
                .filter(|&vid| {
                    drc.vias[vid].as_ref().is_some_and(|v| {
                        v.net_id == key.0
                            && comp.iter().any(|&sid| {
                                let s = drc.segs[sid].as_ref().expect("present");
                                dist_pt_seg(v.x_nm, v.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
                                    <= (v.diameter_nm / 2 + s.width_nm / 2 + 2_000) as f64
                            })
                    })
                })
                .collect();
            out.push(LayerBranch {
                net_id: key.0,
                layer: key.1,
                seg_ids: comp,
                via_ids,
            });
        }
    }
    out
}

/// Include unbranched opposite-layer lead-in stems leading exclusively into removed vias
/// so replacing a 2-via jumper never leaves dangling dead-end trace stubs.
pub(super) fn expand_unbranched_stems(
    board: &BoardIR,
    drc: &DrcEngine,
    branch: &LayerBranch,
) -> (Vec<usize>, Vec<usize>) {
    let mut sids: HashSet<usize> = branch.seg_ids.iter().copied().collect();
    let vids = branch.via_ids.clone();
    if vids.is_empty() {
        return (branch.seg_ids.clone(), vids);
    }
    let opp = 1 - branch.layer;
    let fsc = drc.fixed_seg_count;
    let mut vertex_map: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (sid, opt) in drc.segs.iter().enumerate() {
        let Some(s) = opt.as_ref() else { continue };
        if s.net_id == branch.net_id && s.layer_idx == opp {
            vertex_map.entry((s.ax_nm, s.ay_nm)).or_default().push(sid);
            vertex_map.entry((s.bx_nm, s.by_nm)).or_default().push(sid);
        }
    }
    for &vid in &vids {
        let Some(v) = drc.vias[vid].as_ref() else {
            continue;
        };
        let mut cur = (v.x_nm, v.y_nm);
        for _ in 0..24 {
            let at_pad = board.pads.iter().any(|p| {
                p.net_id == branch.net_id
                    && (p.layer_mask & (1u64 << opp)) != 0
                    && pad_to_point_dist(p, cur.0, cur.1) <= 2_500.0
            });
            let other_via = drc.vias.iter().enumerate().any(|(ovid, o)| {
                ovid != vid
                    && o.as_ref().is_some_and(|ov| {
                        ov.net_id == branch.net_id
                            && ((ov.x_nm - cur.0) as f64).hypot((ov.y_nm - cur.1) as f64) <= 2_000.0
                    })
            });
            if at_pad || other_via {
                break;
            }
            let Some(inc) = vertex_map.get(&cur) else {
                break;
            };
            let rem: Vec<usize> = inc
                .iter()
                .copied()
                .filter(|sid| !sids.contains(sid))
                .collect();
            if rem.len() != 1 || inc.len() > 2 || rem[0] < fsc {
                break;
            }
            let next_sid = rem[0];
            sids.insert(next_sid);
            let s = drc.segs[next_sid].as_ref().expect("present");
            cur = if (s.ax_nm, s.ay_nm) == cur {
                (s.bx_nm, s.by_nm)
            } else {
                (s.ax_nm, s.ay_nm)
            };
        }
    }
    let mut out_sids: Vec<usize> = sids.into_iter().collect();
    out_sids.sort_unstable();
    (out_sids, vids)
}

pub(super) fn branches_cross_xy(
    board: &BoardIR,
    drc: &DrcEngine,
    a: &LayerBranch,
    b: &LayerBranch,
) -> bool {
    if a.net_id == b.net_id || a.layer == b.layer {
        return false;
    }
    let clr = board.pair_clearance_nm(a.net_id, b.net_id) + CROSS_MARGIN_NM;
    for &sa_id in &a.seg_ids {
        let Some(sa) = drc.segs[sa_id].as_ref() else {
            continue;
        };
        for &sb_id in &b.seg_ids {
            let Some(sb) = drc.segs[sb_id].as_ref() else {
                continue;
            };
            let req = ((sa.width_nm + sb.width_nm) / 2 + clr) as f64;
            if dist_seg_seg(
                sa.ax_nm, sa.ay_nm, sa.bx_nm, sa.by_nm, sb.ax_nm, sb.ay_nm, sb.bx_nm, sb.by_nm,
            ) <= req
            {
                return true;
            }
        }
    }
    false
}
