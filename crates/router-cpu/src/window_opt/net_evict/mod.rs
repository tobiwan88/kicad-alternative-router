mod branch;
mod reconnect;

use self::branch::{connected_mutable_branch, MAX_BRANCH_SEGS, MAX_BRANCH_VIAS};
use self::reconnect::{add_unique_vias, reconnect_blocker};
use super::{
    candidates::HotWindow,
    foreign::GuardCtx,
    open_ripup::deadline_passed,
    oracle::{evaluate_board_oracle, OracleScore},
    WindowCtx, WindowOptStats,
};
use crate::{
    geometry::{
        connectivity::{ContactMode, NetPartition},
        try_commit_geometry,
    },
    plane::{GuardMode, PlaneGuard},
    types::AStarScratch,
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{NetId, SegmentIR, ViaIR};
use std::collections::{HashMap, HashSet};

fn diag_inc(stats: &mut WindowOptStats, key: &str) {
    *stats.shove_diagnostics.entry(key.into()).or_default() += 1;
}

fn accept_txn(
    ctx: WindowCtx<'_>,
    hot_net: NetId,
    blocker_net: NetId,
    mut txn: DrcTxn<'_, '_>,
    stats: &mut WindowOptStats,
    best_score: &mut OracleScore,
) -> bool {
    let accepted = if let Some(cache) = ctx.window_v2 {
        let touched = HashSet::from([hot_net, blocker_net]);
        cache.accept(ctx.board, txn.query(), touched, Some(hot_net), best_score)
    } else {
        let cand = evaluate_board_oracle(ctx.board, txn.query(), ctx.constraints);
        if cand.is_strictly_better(best_score) {
            *best_score = cand;
            true
        } else {
            false
        }
    };
    if !accepted {
        return false;
    }
    diag_inc(stats, "net_evict_accepted");
    diag_inc(stats, "crossing_accepted_nets");
    txn.commit();
    true
}

pub(super) struct NetEvict<'a> {
    pub ctx: WindowCtx<'a>,
    pub hot: &'a HotWindow,
    pub blocker_net: NetId,
    pub seed_sids: &'a [usize],
    pub seed_vids: &'a HashSet<usize>,
    pub stats: &'a mut WindowOptStats,
    pub scratch: &'a mut AStarScratch,
    pub best_score: &'a mut OracleScore,
}

impl NetEvict<'_> {
    pub fn reroute(self, drc: &mut DrcEngine, segs: &[SegmentIR], vias: &[ViaIR]) -> bool {
        let Self {
            ctx,
            hot,
            blocker_net,
            seed_sids,
            seed_vids,
            stats,
            scratch,
            best_score,
        } = self;
        let board = ctx.board;
        if !ctx.window_net_evict
            || deadline_passed(ctx.t0, ctx.max_elapsed_ms)
            || board.via_defs.is_empty()
            || ctx.tap_ports.is_empty()
            || blocker_net == 0
            || blocker_net == hot.net_id
            || ctx
                .constraints
                .diff_pairs
                .iter()
                .any(|dp| dp.pos_net == blocker_net || dp.neg_net == blocker_net)
        {
            return false;
        }
        let Some(net) = board.nets.iter().find(|n| n.id == blocker_net) else {
            return false;
        };
        if net.pad_ids.len() < 2 {
            return false;
        }
        let (evict_sids, evict_vids) =
            connected_mutable_branch(drc, blocker_net, seed_sids, seed_vids);
        if evict_sids.is_empty() && evict_vids.is_empty() {
            return false;
        }
        if evict_sids.len() > MAX_BRANCH_SEGS || evict_vids.len() > MAX_BRANCH_VIAS {
            diag_inc(stats, "net_evict_branch_cap");
            return false;
        }
        diag_inc(stats, "net_evict_attempted");

        let hot_before = NetPartition::of(board, drc, hot.net_id, ContactMode::Exact);
        let blocker_before = NetPartition::of(board, drc, blocker_net, ContactMode::Exact);
        let mut target_group = HashMap::new();
        for (gi, g) in blocker_before.groups().iter().enumerate() {
            for &pid in g {
                target_group.insert(pid, gi);
            }
        }

        let (b_segs, b_vias) = {
            let mut txn = DrcTxn::begin(drc);
            for &sid in &evict_sids {
                txn.remove_segment(sid);
            }
            for &vid in &evict_vids {
                txn.remove_via(vid);
            }
            if !GuardCtx::from_ctx(&ctx, txn.query(), hot.net_id).ok(segs, vias) {
                diag_inc(stats, "net_evict_hot_drc");
                return false;
            }
            for s in segs {
                txn.add_segment(s.clone());
            }
            add_unique_vias(&mut txn, vias);

            let Some((b_segs, b_vias)) = reconnect_blocker(
                ctx,
                &mut txn,
                blocker_net,
                &blocker_before,
                &target_group,
                stats,
                scratch,
            ) else {
                return false;
            };
            let hot_after = NetPartition::of(board, txn.query(), hot.net_id, ContactMode::Exact);
            let blocker_after =
                NetPartition::of(board, txn.query(), blocker_net, ContactMode::Exact);
            if !hot_after.preserves(&hot_before)
                || hot_after.len() >= hot_before.len()
                || blocker_after != blocker_before
            {
                return false;
            }
            if board.planes.is_empty() {
                return accept_txn(ctx, hot.net_id, blocker_net, txn, stats, best_score);
            }
            (b_segs, b_vias)
        };

        // A via can split a pour even when no segment ends on that layer.
        let guard_mode = if ctx.plane_contacted_only {
            GuardMode::ContactedCopper
        } else {
            GuardMode::AllFragments
        };
        let before_planes = PlaneGuard::capture_with(board, drc, guard_mode);
        let mut txn = DrcTxn::begin(drc);
        for &sid in &evict_sids {
            txn.remove_segment(sid);
        }
        for &vid in &evict_vids {
            txn.remove_via(vid);
        }
        if !try_commit_geometry(txn.query(), segs, vias) {
            return false;
        }
        for s in segs {
            txn.add_segment(s.clone());
        }
        add_unique_vias(&mut txn, vias);
        if !try_commit_geometry(txn.query(), &b_segs, &b_vias) {
            return false;
        }
        for s in &b_segs {
            txn.add_segment(s.clone());
        }
        add_unique_vias(&mut txn, &b_vias);

        if !before_planes.preserved(board, txn.query()) {
            diag_inc(stats, "net_evict_plane_split");
            return false;
        }
        accept_txn(ctx, hot.net_id, blocker_net, txn, stats, best_score)
    }
}
