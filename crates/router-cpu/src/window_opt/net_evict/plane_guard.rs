use super::{accept_txn, diag_inc, WindowCtx, WindowOptStats};
use crate::{
    geometry::{connectivity::NetPartition, try_commit_geometry},
    plane::{GuardMode, Islands, PlaneGuard},
    post::via_guard::add_unique_vias,
    window_opt::{candidates::HotWindow, oracle::OracleScore},
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{NetId, SegmentIR, ViaIR};

pub(super) struct ReplayArgs<'a> {
    pub ctx: WindowCtx<'a>,
    pub hot: &'a HotWindow,
    pub blocker_net: NetId,
    pub evict_sids: &'a [usize],
    pub evict_vids: &'a [usize],
    pub segs: &'a [SegmentIR],
    pub vias: &'a [ViaIR],
    pub b_segs: &'a [SegmentIR],
    pub b_vias: &'a [ViaIR],
}

pub(super) fn accept_with_plane_guard(
    args: ReplayArgs<'_>,
    drc: &mut DrcEngine,
    stats: &mut WindowOptStats,
    best_score: &mut OracleScore,
) -> bool {
    let ReplayArgs {
        ctx,
        hot,
        blocker_net,
        evict_sids,
        evict_vids,
        segs,
        vias,
        b_segs,
        b_vias,
    } = args;
    let board = ctx.board;
    let guard_mode = if ctx.plane_contacted_only {
        GuardMode::ContactedCopper
    } else {
        GuardMode::AllFragments
    };
    let hot_before_isl = board
        .planes
        .iter()
        .any(|p| p.net_id == hot.net_id)
        .then(|| {
            let map = Islands::build(board, drc, hot.net_id);
            NetPartition::of_with_islands(board, drc, hot.net_id, &map)
        });
    let before_planes = PlaneGuard::capture_with(board, drc, guard_mode);
    let mut txn = DrcTxn::begin(drc);
    for &sid in evict_sids {
        txn.remove_segment(sid);
    }
    for &vid in evict_vids {
        txn.remove_via(vid);
    }
    if !try_commit_geometry(txn.query(), segs, vias) {
        return false;
    }
    for s in segs {
        txn.add_segment(s.clone());
    }
    add_unique_vias(&mut txn, vias);
    if !try_commit_geometry(txn.query(), b_segs, b_vias) {
        return false;
    }
    for s in b_segs {
        txn.add_segment(s.clone());
    }
    add_unique_vias(&mut txn, b_vias);
    if let Some(before_isl) = hot_before_isl {
        let d = txn.query();
        let after_map = Islands::build(board, d, hot.net_id);
        let after_isl = NetPartition::of_with_islands(board, d, hot.net_id, &after_map);
        if !after_isl.preserves(&before_isl) || after_isl.len() >= before_isl.len() {
            diag_inc(stats, "net_evict_plane_open");
            return false;
        }
    }
    if !before_planes.preserved(board, txn.query()) {
        diag_inc(stats, "net_evict_plane_split");
        return false;
    }
    accept_txn(ctx, hot.net_id, blocker_net, txn, stats, best_score)
}
