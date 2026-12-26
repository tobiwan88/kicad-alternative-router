use super::{
    candidates::HotWindow,
    metal_dispatch::within_via_budget,
    open_ripup::{deadline_passed, reroute_blocker},
    oracle::{evaluate_board_oracle, OracleScore},
    WindowCtx, WindowOptStats,
};
use crate::{
    geometry::{
        commit_geometry,
        connectivity::{displaced_nets_preserved, snapshot_partitions, ContactMode, NetPartition},
        try_commit_geometry,
    },
    post::is_via_in_smd_pad,
    types::AStarScratch,
};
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
        let probe = |bs: Option<usize>,
                     bv: Option<usize>,
                     dc: &mut bool,
                     vc: &mut bool,
                     sids: &mut Vec<usize>,
                     drc: &DrcEngine| {
            match (bs, bv) {
                (None, None) => *dc = true,
                (None, Some(_)) | (Some(_), Some(_)) => *vc = true,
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
            stats.rejects.via_blocker += 1;
        }
        if drc_conflict || via_conflict {
            return false;
        }
        sids.sort_unstable();
        sids.dedup();
        if sids.is_empty() || sids.len() > 4 {
            stats.rejects.blocker_limit += 1;
            return false;
        }
        let hot_before = NetPartition::of(board, drc, hot.net_id, ContactMode::Exact);
        let mut displaced_nets: Vec<NetId> = sids
            .iter()
            .filter_map(|&sid| drc.segs.get(sid).and_then(|o| o.as_ref()).map(|s| s.net_id))
            .collect();
        displaced_nets.sort_unstable();
        displaced_nets.dedup();
        let displaced_before = snapshot_partitions(board, drc, &displaced_nets);
        let (pre_segs, pre_vias) = (drc.segs.len(), drc.vias.len());
        let mut removed: Vec<SegmentIR> = Vec::new();
        for &sid in &sids {
            if let Some(seg) = drc.segs.get(sid).and_then(|o| o.clone()) {
                removed.push(seg);
                drc.remove_segment(sid);
            }
        }
        if !try_commit_geometry(drc, segs, vias) {
            stats.rejects.drc_conflict += 1;
            for orig in &removed {
                drc.add_segment(orig.clone());
            }
            return false;
        }
        commit_geometry(drc, segs, vias);
        let mut ok = true;
        for (i, orig) in removed.iter().enumerate() {
            if deadline_passed(t0, max_elapsed_ms) {
                stats.rejects.deadline += 1;
                ok = false;
                break;
            }
            let wb = hot.window_id * 64 + 16 + i * 4;
            if !reroute_blocker(
                ctx,
                drc,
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
            let hot_improved = NetPartition::of(board, drc, hot.net_id, ContactMode::Exact).len()
                < hot_before.len();
            let displaced_ok = displaced_nets_preserved(board, drc, &displaced_before);
            if hot_improved && displaced_ok {
                if let Some(cache) = ctx.window_v2 {
                    let mut touched: HashSet<_> = displaced_nets.into_iter().collect();
                    touched.insert(hot.net_id);
                    if cache.accept(board, drc, touched, Some(hot.net_id), best_score) {
                        return true;
                    }
                } else {
                    let cand = evaluate_board_oracle(board, drc, constraints);
                    if cand.is_strictly_better(best_score) {
                        *best_score = cand;
                        return true;
                    }
                }
            }
            stats.rejects.oracle_rejected += 1;
        }
        for sid in pre_segs..drc.segs.len() {
            if drc.segs[sid].is_some() {
                drc.remove_segment(sid);
            }
        }
        for vid in pre_vias..drc.vias.len() {
            if drc.vias[vid].is_some() {
                drc.remove_via(vid);
            }
        }
        for orig in &removed {
            drc.add_segment(orig.clone());
        }
        false
    }
}
