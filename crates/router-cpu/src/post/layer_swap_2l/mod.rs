mod branches;
mod budget;
mod goals;
mod reconnect;
mod resynth;
mod stats;
#[cfg(test)]
mod test_fixtures;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_guard;

use branches::{branches_cross_xy, expand_unbranched_stems, extract_layer_branches, LayerBranch};
use budget::Budget;
use reconnect::reconnect_net_min_vias;
use resynth::resynthesize_multi_via_nets;
pub(crate) use stats::Swap2lCtx;
use stats::{group_preserved, group_stats, snapshot_group};

use crate::types::AStarScratch;
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::NetId;
use std::cmp::Reverse;
use std::collections::{BTreeSet, HashMap, HashSet};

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
    let (mut rm_sids, mut rm_vids) = (BTreeSet::new(), BTreeSet::new());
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
    for &idx in hop_indices.iter().chain(blocker_indices.iter()) {
        let net_id = branches[idx].net_id;
        if done_nets.insert(net_id)
            && !reconnect_net_min_vias(
                ctx,
                &mut txn,
                scratch,
                net_id,
                Some(1 - branches[idx].layer),
            )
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

/// Board-agnostic 2-layer Steiner re-synthesis and multi-net crossing layer-swap polish.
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
    for _ in 0..2 {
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
                let mut distinct = HashSet::new();
                let mut via_sum = 0usize;
                for &hi in hs {
                    if distinct.insert(branches[hi].net_id) {
                        via_sum += branches[hi].via_ids.len();
                    }
                }
                ((1..=5).contains(&distinct.len())).then_some((Reverse(via_sum), bi))
            })
            .collect();
        blocker_trials.sort_unstable();
        let mut sweep_saved = 0usize;
        for (_, bi) in blocker_trials {
            if budget.attempts == 0 {
                break;
            }
            let mut seen = HashSet::from([branches[bi].net_id]);
            let chosen: Vec<usize> = blocker_to_hops[&bi]
                .iter()
                .copied()
                .filter(|&hi| seen.insert(branches[hi].net_id))
                .collect();
            let s =
                try_branch_swap_group(ctx, drc, scratch, &branches, &chosen, &[bi], &mut budget);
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
        total_saved += sweep_saved + resynthesize_multi_via_nets(ctx, drc, scratch, &mut budget);
    }
    total_saved
}
