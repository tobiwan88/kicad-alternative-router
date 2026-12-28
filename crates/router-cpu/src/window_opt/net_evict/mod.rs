mod branch;

use self::branch::{
    connected_mutable_branch, touched_inner_plane_nets, MAX_BRANCH_SEGS, MAX_BRANCH_VIAS,
};
use super::{
    candidates::HotWindow,
    foreign::GuardCtx,
    metal_dispatch::synth_task_for_pads,
    open_ripup::deadline_passed,
    oracle::{evaluate_board_oracle, OracleScore},
    plane_drop::detect_plane_drop_task,
    WindowCtx, WindowOptStats,
};
use crate::{
    geometry::{
        connectivity::{ContactMode, NetPartition},
        try_commit_geometry,
    },
    pipeline::ripup::{route_task_drc_clean, stamp_committed_into_dyn},
    plane::Islands,
    types::{AStarScratch, RouteTask},
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{NetId, SegmentIR, ViaIR};
use std::collections::{HashMap, HashSet};

const DETOUR_MARGIN_NM: i64 = 3_500_000;
const MAX_RECONNECT_STEPS: usize = 6;

fn add_unique_vias(txn: &mut DrcTxn<'_, '_>, vias: &[ViaIR]) {
    for v in vias {
        let dup = txn.query().vias.iter().flatten().any(|o| {
            o.net_id == v.net_id
                && ((o.x_nm - v.x_nm) as f64).hypot((o.y_nm - v.y_nm) as f64) <= 1_000.0
        });
        if !dup {
            txn.add_via(v.clone());
        }
    }
}

fn next_reconnect_task(
    ctx: WindowCtx<'_>,
    drc: &DrcEngine,
    blocker_net: NetId,
    cur: &NetPartition,
    before: &NetPartition,
    target_group: &HashMap<usize, usize>,
) -> Option<RouteTask> {
    let board = ctx.board;
    for g in cur.groups() {
        if g.len() == 1 {
            let pid = g[0];
            if target_group
                .get(&pid)
                .is_some_and(|&gi| before.groups()[gi].len() > 1)
                && ctx.tap_ports.get(pid).is_some_and(|p| !p.is_empty())
            {
                if let Some((task, _)) =
                    detect_plane_drop_task(board, drc, ctx.constraints, blocker_net, &[pid])
                {
                    return Some(task);
                }
            }
        }
    }
    let groups = cur.groups();
    let mut best: Option<(f64, usize, usize)> = None;
    for gi in 0..groups.len() {
        for gj in (gi + 1)..groups.len() {
            for &pa in &groups[gi] {
                let Some(&ta) = target_group.get(&pa) else {
                    continue;
                };
                if ctx.tap_ports.get(pa).is_none_or(Vec::is_empty) {
                    continue;
                }
                let Some(a) = board.pads.get(pa) else {
                    continue;
                };
                for &pb in &groups[gj] {
                    if target_group.get(&pb) != Some(&ta)
                        || ctx.tap_ports.get(pb).is_none_or(Vec::is_empty)
                    {
                        continue;
                    }
                    let Some(b) = board.pads.get(pb) else {
                        continue;
                    };
                    let d = ((b.x_nm - a.x_nm) as f64).hypot((b.y_nm - a.y_nm) as f64);
                    if best.is_none_or(|(bd, ..)| d < bd) {
                        best = Some((d, pa, pb));
                    }
                }
            }
        }
    }
    let (_, pa, pb) = best?;
    let mut task = synth_task_for_pads(board, blocker_net, pa, pb)?;
    task.bbox_nm = (
        task.bbox_nm.0 - DETOUR_MARGIN_NM,
        task.bbox_nm.1 - DETOUR_MARGIN_NM,
        task.bbox_nm.2 + DETOUR_MARGIN_NM,
        task.bbox_nm.3 + DETOUR_MARGIN_NM,
    );
    Some(task)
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
    *stats
        .shove_diagnostics
        .entry("net_evict_accepted".into())
        .or_default() += 1;
    *stats
        .shove_diagnostics
        .entry("crossing_accepted_nets".into())
        .or_default() += 1;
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
            *stats
                .shove_diagnostics
                .entry("net_evict_branch_cap".into())
                .or_default() += 1;
            return false;
        }
        *stats
            .shove_diagnostics
            .entry("net_evict_attempted".into())
            .or_default() += 1;

        let hot_before = NetPartition::of(board, drc, hot.net_id, ContactMode::Exact);
        let blocker_before = NetPartition::of(board, drc, blocker_net, ContactMode::Exact);
        let mut target_group = HashMap::new();
        for (gi, g) in blocker_before.groups().iter().enumerate() {
            for &pid in g {
                target_group.insert(pid, gi);
            }
        }

        let mut b_segs: Vec<SegmentIR> = Vec::new();
        let mut b_vias: Vec<ViaIR> = Vec::new();
        let touched_planes = {
            let mut txn = DrcTxn::begin(drc);
            for &sid in &evict_sids {
                txn.remove_segment(sid);
            }
            for &vid in &evict_vids {
                txn.remove_via(vid);
            }
            if !GuardCtx::from_ctx(&ctx, txn.query(), hot.net_id).ok(segs, vias) {
                *stats
                    .shove_diagnostics
                    .entry("net_evict_hot_drc".into())
                    .or_default() += 1;
                return false;
            }
            for s in segs {
                txn.add_segment(s.clone());
            }
            add_unique_vias(&mut txn, vias);

            let smd_pen = if ctx.allow_via_in_pad { 0 } else { 750 };
            for _ in 0..MAX_RECONNECT_STEPS {
                let cur = NetPartition::of(board, txn.query(), blocker_net, ContactMode::Exact);
                if cur == blocker_before {
                    break;
                }
                let Some(task) = next_reconnect_task(
                    ctx,
                    txn.query(),
                    blocker_net,
                    &cur,
                    &blocker_before,
                    &target_group,
                ) else {
                    *stats
                        .shove_diagnostics
                        .entry("net_evict_no_task".into())
                        .or_default() += 1;
                    return false;
                };
                if deadline_passed(ctx.t0, ctx.max_elapsed_ms) {
                    return false;
                }
                stamp_committed_into_dyn(ctx.grid, board, txn.query(), &task, scratch, 0);
                let mut routed = None;
                for (vc, plm) in [(65u32, 4u32), (95, 6), (45, 2)] {
                    if deadline_passed(ctx.t0, ctx.max_elapsed_ms) {
                        return false;
                    }
                    let Some((rs, rv, _)) = route_task_drc_clean(
                        board,
                        ctx.grid,
                        txn.query(),
                        &task,
                        ctx.tap_ports,
                        scratch,
                        ctx.constraints,
                        vc,
                        plm,
                        4,
                        0,
                        None,
                        smd_pen,
                        false,
                        true,
                    ) else {
                        continue;
                    };
                    if GuardCtx::from_ctx(&ctx, txn.query(), blocker_net).ok(&rs, &rv) {
                        routed = Some((rs, rv));
                        break;
                    }
                }
                let Some((rs, rv)) = routed else {
                    *stats
                        .shove_diagnostics
                        .entry("net_evict_no_path".into())
                        .or_default() += 1;
                    return false;
                };
                for s in &rs {
                    txn.add_segment(s.clone());
                }
                add_unique_vias(&mut txn, &rv);
                b_segs.extend(rs);
                b_vias.extend(rv);
                if NetPartition::of(board, txn.query(), blocker_net, ContactMode::Exact).len()
                    >= cur.len()
                {
                    return false;
                }
            }

            let hot_after = NetPartition::of(board, txn.query(), hot.net_id, ContactMode::Exact);
            let blocker_after =
                NetPartition::of(board, txn.query(), blocker_net, ContactMode::Exact);
            if !hot_after.preserves(&hot_before)
                || hot_after.len() >= hot_before.len()
                || blocker_after != blocker_before
            {
                return false;
            }
            let planes = touched_inner_plane_nets(board, segs, &b_segs);
            if planes.is_empty() {
                return accept_txn(ctx, hot.net_id, blocker_net, txn, stats, best_score);
            }
            planes
        };

        let before_planes: Vec<_> = touched_planes
            .into_iter()
            .map(|pnet| {
                let map = Islands::build(board, drc, pnet);
                let part = NetPartition::of_with_islands(board, drc, pnet, &map);
                (pnet, map.len(), map.starved, part)
            })
            .collect();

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

        for (pnet, prev_islands, prev_starved, prev_part) in before_planes {
            let after_map = Islands::build(board, txn.query(), pnet);
            let after_part = NetPartition::of_with_islands(board, txn.query(), pnet, &after_map);
            if after_map.starved > prev_starved
                || after_map.len() > prev_islands
                || !after_part.preserves(&prev_part)
            {
                *stats
                    .shove_diagnostics
                    .entry("net_evict_plane_split".into())
                    .or_default() += 1;
                return false;
            }
        }
        accept_txn(ctx, hot.net_id, blocker_net, txn, stats, best_score)
    }
}
