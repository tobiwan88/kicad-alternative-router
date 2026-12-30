use super::{
    candidates::HotWindow,
    metal_dispatch::within_via_budget,
    open_ripup::{deadline_passed, reroute_blocker},
    oracle::{evaluate_board_oracle, OracleScore},
    WindowCtx, WindowOptStats,
};
use crate::{
    geometry::{
        connectivity::{snapshot_partitions, ContactMode, NetPartition},
        try_commit_geometry,
    },
    post::is_via_in_smd_pad,
    types::AStarScratch,
};
use drc_check::edit::DrcTxn;
use drc_check::DrcEngine;
use grid_core::{NetId, SegmentIR, ViaIR};
use router_metal::MetalBackend;
use std::collections::HashSet;
pub(super) struct Crossing<'a> {
    pub ctx: WindowCtx<'a>,
    pub hot: &'a HotWindow,
    pub protected: &'a HashSet<NetId>,
    pub stats: &'a mut WindowOptStats,
    pub scratch: &'a mut AStarScratch,
    pub best_score: &'a mut OracleScore,
}
impl Crossing<'_> {
    pub fn reroute(
        self,
        drc: &mut DrcEngine,
        mut metal_backend: Option<&mut MetalBackend>,
        segs: &[SegmentIR],
        vias: &[ViaIR],
    ) -> bool {
        let Self {
            ctx,
            hot,
            protected,
            stats,
            scratch,
            best_score,
        } = self;
        let WindowCtx {
            board,
            constraints,
            allow_via_in_pad,
            t0,
            max_elapsed_ms,
            ..
        } = ctx;
        if segs
            .iter()
            .any(|s| !constraints.is_layer_allowed(s.net_id, s.layer_idx))
            || (!allow_via_in_pad
                && vias
                    .iter()
                    .any(|v| is_via_in_smd_pad(board, v.x_nm, v.y_nm, v.diameter_nm)))
            || !within_via_budget(drc, constraints, hot.net_id, vias)
        {
            stats.rejects.drc_conflict += 1;
            return false;
        }
        let (mut drc_conflict, mut via_conflict) = (false, false);
        let mut sids: Vec<usize> = Vec::new();
        let mut via_ids = HashSet::new();
        let mut probe = |bs: Option<usize>,
                         bv: Option<usize>,
                         dc: &mut bool,
                         vc: &mut bool,
                         sids: &mut Vec<usize>,
                         drc: &DrcEngine| {
            match (bs, bv) {
                (None, None) => *dc = true,
                (_, Some(id)) => {
                    *vc = true;
                    via_ids.insert(id);
                    if let Some(Some(via)) = drc.vias.get(id) {
                        stats.blocking_sites.insert(via.into());
                    }
                }
                (Some(sid), None)
                    if sid >= drc.fixed_seg_count
                        && matches!(drc.segs.get(sid).and_then(|o| o.as_ref()), Some(s) if s.net_id != 0 && s.net_id != hot.net_id && !protected.contains(&s.net_id)) =>
                {
                    sids.push(sid)
                }
                (Some(_), None) => *dc = true,
            }
        };
        for s in segs {
            for (bs, bv, _) in drc.find_all_segment_conflicts(s, None) {
                probe(bs, bv, &mut drc_conflict, &mut via_conflict, &mut sids, drc);
            }
        }
        for v in vias {
            for (bs, bv, _) in drc.find_all_via_conflicts(v, None) {
                probe(bs, bv, &mut drc_conflict, &mut via_conflict, &mut sids, drc);
            }
        }
        if drc_conflict {
            stats.rejects.drc_conflict += 1;
        }
        if via_conflict {
            let all_vias_movable = via_ids.iter().all(|&id| {
                id >= drc.fixed_via_count
                    && drc.vias.get(id).and_then(Option::as_ref).is_some_and(|v| {
                        v.net_id != 0 && v.net_id != hot.net_id && !protected.contains(&v.net_id)
                    })
            });
            let key = if via_ids.len() > 1 {
                "multiple_vias"
            } else if all_vias_movable && !drc_conflict {
                if sids.is_empty() {
                    "single_via_only"
                } else {
                    "single_via_and_tracks"
                }
            } else {
                "single_via_excluded"
            };
            *stats.shove_diagnostics.entry(key.into()).or_default() += 1;
            if !drc_conflict && ctx.window_net_evict && all_vias_movable {
                let mut nets: std::collections::BTreeSet<NetId> = via_ids
                    .iter()
                    .filter_map(|&id| drc.vias.get(id).and_then(Option::as_ref).map(|v| v.net_id))
                    .collect();
                nets.extend(sids.iter().filter_map(|&sid| {
                    drc.segs.get(sid).and_then(Option::as_ref).map(|s| s.net_id)
                }));
                if nets.len() == 1 {
                    let blocker_net = *nets.iter().next().expect("one net");
                    let evict = super::net_evict::NetEvict {
                        ctx,
                        hot,
                        blocker_net,
                        seed_sids: &sids,
                        seed_vids: &via_ids,
                        stats,
                        scratch,
                        best_score,
                    };
                    if evict.reroute(drc, segs, vias) {
                        return true;
                    }
                }
            }
            stats.rejects.via_blocker += 1;
        }
        if drc_conflict || via_conflict {
            return false;
        }
        sids.sort_unstable();
        sids.dedup();
        if sids.is_empty() {
            *stats
                .shove_diagnostics
                .entry("crossing_zero_blockers".into())
                .or_default() += 1;
            stats.rejects.blocker_limit += 1;
            return false;
        }
        let mut displaced_nets: Vec<NetId> = sids
            .iter()
            .filter_map(|&sid| drc.segs.get(sid).and_then(|o| o.as_ref()).map(|s| s.net_id))
            .collect();
        displaced_nets.sort_unstable();
        displaced_nets.dedup();
        let displaced_net_count = displaced_nets.len();
        if sids.len() > 4 {
            *stats
                .shove_diagnostics
                .entry("crossing_over_budget".into())
                .or_default() += 1;
            *stats
                .shove_diagnostics
                .entry("crossing_over_budget_segs".into())
                .or_default() += sids.len();
            *stats
                .shove_diagnostics
                .entry("crossing_over_budget_nets".into())
                .or_default() += displaced_net_count;
            if ctx.window_net_evict
                && displaced_net_count == 1
                && (super::net_evict::NetEvict {
                    ctx,
                    hot,
                    blocker_net: displaced_nets[0],
                    seed_sids: &sids,
                    seed_vids: &via_ids,
                    stats,
                    scratch,
                    best_score,
                }
                .reroute(drc, segs, vias))
            {
                return true;
            }
            stats.rejects.blocker_limit += 1;
            return false;
        }
        *stats
            .shove_diagnostics
            .entry("crossing_attempted".into())
            .or_default() += 1;
        *stats
            .shove_diagnostics
            .entry("crossing_attempted_nets".into())
            .or_default() += displaced_net_count;
        let single_blocker = (displaced_net_count == 1).then(|| displaced_nets[0]);
        let hot_before = NetPartition::of(board, drc, hot.net_id, ContactMode::Exact);
        let displaced_before = snapshot_partitions(board, drc, &displaced_nets);
        let span_failed = {
            let mut removed: Vec<SegmentIR> = Vec::new();
            let mut txn = DrcTxn::begin(drc);
            for &sid in &sids {
                if let Some(seg) = txn.query().segs.get(sid).and_then(|o| o.clone()) {
                    removed.push(seg);
                    txn.remove_segment(sid);
                }
            }
            if !try_commit_geometry(txn.query(), segs, vias) {
                stats.rejects.drc_conflict += 1;
                return false;
            }
            for s in segs {
                txn.add_segment(s.clone());
            }
            for v in vias {
                let existing = txn.query().vias.iter().position(|o| {
                    o.as_ref().is_some_and(|o| {
                        o.net_id == v.net_id
                            && ((o.x_nm - v.x_nm) as f64).hypot((o.y_nm - v.y_nm) as f64) <= 1_000.
                    })
                });
                if existing.is_none() {
                    txn.add_via(v.clone());
                }
            }
            super::chain::record_shared_vertex_diag(&removed, stats);
            let spans = if ctx.window_merge_chains {
                let (merged_spans, merged_count) =
                    super::chain::coalesce_removed_chains(board, txn.query(), &removed);
                if merged_count > 0 {
                    *stats
                        .shove_diagnostics
                        .entry("ripup_chains_merged".into())
                        .or_default() += merged_count;
                }
                merged_spans
            } else {
                removed
            };
            let mut ok = true;
            for (i, orig) in spans.iter().enumerate() {
                if deadline_passed(t0, max_elapsed_ms) {
                    stats.rejects.deadline += 1;
                    ok = false;
                    break;
                }
                let wb = hot.window_id * 64 + 16 + i * 4;
                if !reroute_blocker(
                    ctx,
                    &mut txn,
                    orig,
                    metal_backend.as_deref_mut(),
                    stats,
                    scratch,
                    wb,
                ) {
                    stats.rejects.ripup_failed += 1;
                    ok = false;
                    break;
                }
            }
            if ok && !deadline_passed(t0, max_elapsed_ms) {
                let hot_improved =
                    NetPartition::of(board, txn.query(), hot.net_id, ContactMode::Exact).len()
                        < hot_before.len();
                let displaced_ok = displaced_before.iter().all(|&(n, ref b)| {
                    NetPartition::of(board, txn.query(), n, ContactMode::Exact) == *b
                });
                if hot_improved && displaced_ok {
                    if let Some(cache) = ctx.window_v2 {
                        let mut touched: HashSet<_> = displaced_nets.into_iter().collect();
                        touched.insert(hot.net_id);
                        if cache.accept(board, txn.query(), touched, Some(hot.net_id), best_score) {
                            *stats
                                .shove_diagnostics
                                .entry("crossing_accepted_nets".into())
                                .or_default() += displaced_net_count;
                            txn.commit();
                            return true;
                        }
                    } else {
                        let cand = evaluate_board_oracle(board, txn.query(), constraints);
                        if cand.accepts(best_score, ctx.forbid_new_smd_vip) {
                            *best_score = cand;
                            *stats
                                .shove_diagnostics
                                .entry("crossing_accepted_nets".into())
                                .or_default() += displaced_net_count;
                            txn.commit();
                            return true;
                        }
                    }
                }
                stats.rejects.oracle_rejected += 1;
            }
            !ok
        };
        span_failed
            && ctx.window_net_evict
            && !deadline_passed(t0, max_elapsed_ms)
            && single_blocker.is_some_and(|blocker_net| {
                super::net_evict::NetEvict {
                    ctx,
                    hot,
                    blocker_net,
                    seed_sids: &sids,
                    seed_vids: &via_ids,
                    stats,
                    scratch,
                    best_score,
                }
                .reroute(drc, segs, vias)
            })
    }
}
