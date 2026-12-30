use super::budget::Budget;
use super::reconnect::reconnect_net_min_vias;
use super::stats::{group_preserved, net_stats, snapshot_group, Swap2lCtx};
use crate::types::AStarScratch;
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::NetId;
use std::cmp::Reverse;

pub(super) fn resynthesize_multi_via_nets(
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
        let (fsc, fvc) = (drc.fixed_seg_count, drc.fixed_via_count);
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
