mod budget;
use budget::Budget;
mod reconnect;
#[cfg(test)]
mod tests;

pub(crate) use reconnect::Swap2lCtx;
use reconnect::{group_preserved, group_stats, net_stats, reconnect_net_min_vias, snapshot_group};

use crate::types::AStarScratch;
use drc_check::edit::DrcTxn;
use drc_check::DrcEngine;
use grid_core::geom::{dist_pt_seg, dist_seg_seg};
use grid_core::{pad_to_point_dist, BoardIR, NetId};
use std::cmp::Reverse;
use std::collections::BTreeSet;
use std::collections::{HashMap, HashSet};

const CROSS_MARGIN_NM: i64 = 600_000;
#[derive(Clone)]
struct LayerBranch {
    net_id: NetId,
    layer: usize,
    seg_ids: Vec<usize>,
    via_ids: Vec<usize>,
}

fn extract_layer_branches(drc: &DrcEngine) -> Vec<LayerBranch> {
    let fsc = drc.fixed_seg_count;
    let fvc = drc.fixed_via_count;
    let mut by_key: HashMap<(NetId, usize), Vec<usize>> = HashMap::new();
    for (sid, slot) in drc.segs.iter().enumerate().skip(fsc) {
        if let Some(s) = slot.as_ref() {
            if s.layer_idx < 2 {
                by_key.entry((s.net_id, s.layer_idx)).or_default().push(sid);
            }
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
            let mut via_ids = Vec::new();
            for vid in fvc..drc.vias.len() {
                let Some(v) = drc.vias[vid].as_ref() else {
                    continue;
                };
                if v.net_id != key.0 {
                    continue;
                }
                let hit = comp.iter().any(|&sid| {
                    let s = drc.segs[sid].as_ref().expect("present");
                    dist_pt_seg(v.x_nm, v.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
                        <= (v.diameter_nm / 2 + s.width_nm / 2 + 2_000) as f64
                });
                if hit {
                    via_ids.push(vid);
                }
            }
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
fn expand_unbranched_stems(
    board: &BoardIR,
    drc: &DrcEngine,
    branch: &LayerBranch,
) -> (Vec<usize>, Vec<usize>) {
    let mut sids: HashSet<usize> = branch.seg_ids.iter().copied().collect();
    let vids: Vec<usize> = branch.via_ids.clone();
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
            if at_pad {
                break;
            }
            let other_via = drc.vias.iter().enumerate().any(|(ovid, o)| {
                ovid != vid
                    && o.as_ref().is_some_and(|ov| {
                        ov.net_id == branch.net_id
                            && ((ov.x_nm - cur.0) as f64).hypot((ov.y_nm - cur.1) as f64) <= 2_000.0
                    })
            });
            if other_via {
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
            let total_deg = inc.len();
            if rem.len() != 1 || total_deg > 2 || rem[0] < fsc {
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

fn branches_cross_xy(board: &BoardIR, drc: &DrcEngine, a: &LayerBranch, b: &LayerBranch) -> bool {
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

fn resynthesize_multi_via_nets(
    ctx: &Swap2lCtx<'_>,
    drc: &mut DrcEngine,
    scratch: &mut AStarScratch,
    budget: &mut Budget,
) -> usize {
    let mut order: Vec<(Reverse<usize>, NetId)> = ctx
        .board
        .nets
        .iter()
        .filter(|n| n.pad_ids.len() >= 2 && !ctx.exempt_nets.contains(&n.id))
        .filter_map(|n| {
            let (vc, _) = net_stats(drc, n.id);
            (vc > 0).then_some((Reverse(vc), n.id))
        })
        .collect();
    order.sort_unstable();

    let mut saved = 0usize;
    for (_, net_id) in order {
        if budget.attempts == 0 {
            break;
        }
        let (old_vc, old_wl) = net_stats(drc, net_id);
        if old_vc == 0 {
            continue;
        }
        budget.attempts -= 1;
        let snap = snapshot_group(ctx.board, drc, &[net_id]);
        let fsc = drc.fixed_seg_count;
        let fvc = drc.fixed_via_count;
        let rm_sids: Vec<usize> = (fsc..drc.segs.len())
            .filter(|&sid| drc.segs[sid].as_ref().is_some_and(|s| s.net_id == net_id))
            .collect();
        let rm_vids: Vec<usize> = (fvc..drc.vias.len())
            .filter(|&vid| drc.vias[vid].as_ref().is_some_and(|v| v.net_id == net_id))
            .collect();

        let mut txn = DrcTxn::begin(drc);
        for sid in rm_sids {
            txn.remove_segment(sid);
        }
        for vid in rm_vids {
            txn.remove_via(vid);
        }
        if !reconnect_net_min_vias(ctx, &mut txn, scratch, net_id, None) {
            continue;
        }
        let (new_vc, new_wl) = net_stats(txn.query(), net_id);
        if new_vc < old_vc
            && group_preserved(ctx.board, txn.query(), &snap)
            && budget.accepts(txn.query(), &[net_id], new_wl - old_wl, old_vc - new_vc)
        {
            saved += old_vc - new_vc;
            txn.commit();
        }
    }
    saved
}

fn try_branch_swap_group(
    ctx: &Swap2lCtx<'_>,
    drc: &mut DrcEngine,
    scratch: &mut AStarScratch,
    branches: &[LayerBranch],
    hop_indices: &[usize],
    blocker_indices: &[usize],
    budget: &mut Budget,
) -> usize {
    budget.attempts -= 1;
    let mut touched_nets: Vec<NetId> = Vec::new();
    for &idx in hop_indices.iter().chain(blocker_indices.iter()) {
        let n = branches[idx].net_id;
        if ctx.exempt_nets.contains(&n) {
            return 0;
        }
        if !touched_nets.contains(&n) {
            touched_nets.push(n);
        }
    }
    let (old_vc, old_wl) = group_stats(drc, &touched_nets);
    if old_vc == 0 {
        return 0;
    }
    let snap = snapshot_group(ctx.board, drc, &touched_nets);

    let mut rm_sids = BTreeSet::new();
    let mut rm_vids = BTreeSet::new();
    for &idx in hop_indices.iter().chain(blocker_indices.iter()) {
        let (s, v) = expand_unbranched_stems(ctx.board, drc, &branches[idx]);
        rm_sids.extend(s);
        rm_vids.extend(v);
    }

    let mut txn = DrcTxn::begin(drc);
    for sid in rm_sids {
        txn.remove_segment(sid);
    }
    for vid in rm_vids {
        txn.remove_via(vid);
    }

    let mut done_nets = HashSet::new();
    for &hi in hop_indices {
        let net_id = branches[hi].net_id;
        if done_nets.insert(net_id)
            && !reconnect_net_min_vias(ctx, &mut txn, scratch, net_id, Some(1 - branches[hi].layer))
        {
            return 0;
        }
    }
    for &bi in blocker_indices {
        let net_id = branches[bi].net_id;
        if done_nets.insert(net_id)
            && !reconnect_net_min_vias(ctx, &mut txn, scratch, net_id, Some(1 - branches[bi].layer))
        {
            return 0;
        }
    }

    let (new_vc, new_wl) = group_stats(txn.query(), &touched_nets);
    if new_vc >= old_vc {
        return 0;
    }
    let saved = old_vc - new_vc;
    if group_preserved(ctx.board, txn.query(), &snap)
        && budget.accepts(txn.query(), &touched_nets, new_wl - old_wl, saved)
    {
        txn.commit();
        saved
    } else {
        0
    }
}

/// Wave 8.4: Board-agnostic 2-layer Steiner re-synthesis and multi-net crossing layer-swap polish.
pub(crate) fn polish_2l_layer_swaps(
    ctx: &Swap2lCtx<'_>,
    drc: &mut DrcEngine,
    scratch: &mut AStarScratch,
) -> usize {
    if ctx.board.num_layers() != 2 {
        return 0;
    }
    let mut budget = Budget::new(drc);
    let mut total_saved = resynthesize_multi_via_nets(ctx, drc, scratch, &mut budget);

    for _sweep in 0..2 {
        if budget.attempts == 0 {
            break;
        }
        let branches = extract_layer_branches(drc);
        let hop_ids: Vec<usize> = (0..branches.len())
            .filter(|&i| {
                !branches[i].via_ids.is_empty() && !ctx.exempt_nets.contains(&branches[i].net_id)
            })
            .collect();
        if hop_ids.is_empty() {
            break;
        }

        let mut blocker_to_hops: HashMap<usize, Vec<usize>> = HashMap::new();
        let mut hop_to_blockers: HashMap<usize, Vec<usize>> = HashMap::new();
        for &hi in &hop_ids {
            for (bi, b) in branches.iter().enumerate() {
                if bi == hi || ctx.exempt_nets.contains(&b.net_id) {
                    continue;
                }
                if branches_cross_xy(ctx.board, drc, &branches[hi], b) {
                    hop_to_blockers.entry(hi).or_default().push(bi);
                    if b.via_ids.len() <= 1 {
                        blocker_to_hops.entry(bi).or_default().push(hi);
                    }
                }
            }
        }

        let mut blocker_trials: Vec<(Reverse<usize>, usize)> = blocker_to_hops
            .iter()
            .filter_map(|(&bi, hs)| {
                let mut distinct_nets = HashSet::new();
                let mut via_sum = 0usize;
                for &hi in hs {
                    if distinct_nets.insert(branches[hi].net_id) {
                        via_sum += branches[hi].via_ids.len();
                    }
                }
                ((1..=5).contains(&distinct_nets.len())).then_some((Reverse(via_sum), bi))
            })
            .collect();
        blocker_trials.sort_unstable();

        let mut sweep_saved = 0usize;
        for (_, bi) in blocker_trials {
            if budget.attempts == 0 {
                break;
            }
            let mut chosen_hops = Vec::new();
            let mut seen_nets = HashSet::from([branches[bi].net_id]);
            for &hi in &blocker_to_hops[&bi] {
                if seen_nets.insert(branches[hi].net_id) {
                    chosen_hops.push(hi);
                }
            }
            let s = try_branch_swap_group(
                ctx,
                drc,
                scratch,
                &branches,
                &chosen_hops,
                &[bi],
                &mut budget,
            );
            if s > 0 {
                sweep_saved += s;
                break;
            }
        }

        if sweep_saved == 0 {
            for &hi in &hop_ids {
                if budget.attempts == 0 {
                    break;
                }
                let Some(bs) = hop_to_blockers.get(&hi) else {
                    continue;
                };
                if bs.len() == 2 && branches[bs[0]].net_id != branches[bs[1]].net_id {
                    let s =
                        try_branch_swap_group(ctx, drc, scratch, &branches, &[hi], bs, &mut budget);
                    if s > 0 {
                        sweep_saved += s;
                        break;
                    }
                }
            }
        }

        if sweep_saved == 0 {
            break;
        }
        total_saved += sweep_saved;
        total_saved += resynthesize_multi_via_nets(ctx, drc, scratch, &mut budget);
    }
    total_saved
}
