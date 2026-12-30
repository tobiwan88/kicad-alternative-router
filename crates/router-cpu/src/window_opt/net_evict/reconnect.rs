use super::super::{
    foreign::GuardCtx, metal_dispatch::synth_task_for_pads, open_ripup::deadline_passed,
    plane_drop::detect_plane_drop_task, WindowCtx, WindowOptStats,
};
use crate::{
    geometry::connectivity::{ContactMode, NetPartition},
    pipeline::ripup::{route_task_drc_clean, stamp_committed_into_dyn},
    types::{AStarScratch, RouteTask},
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{NetId, SegmentIR, ViaIR};
use std::collections::HashMap;

const DETOUR_MARGIN_NM: i64 = 3_500_000;
const MAX_RECONNECT_STEPS: usize = 6;

pub(super) fn add_unique_vias(txn: &mut DrcTxn<'_, '_>, vias: &[ViaIR]) {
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

pub(super) fn reconnect_blocker(
    ctx: WindowCtx<'_>,
    txn: &mut DrcTxn<'_, '_>,
    blocker_net: NetId,
    blocker_before: &NetPartition,
    target_group: &HashMap<usize, usize>,
    stats: &mut WindowOptStats,
    scratch: &mut AStarScratch,
) -> Option<(Vec<SegmentIR>, Vec<ViaIR>)> {
    let board = ctx.board;
    let smd_pen = if ctx.allow_via_in_pad { 0 } else { 750 };
    let mut b_segs: Vec<SegmentIR> = Vec::new();
    let mut b_vias: Vec<ViaIR> = Vec::new();
    for _ in 0..MAX_RECONNECT_STEPS {
        let cur = NetPartition::of(board, txn.query(), blocker_net, ContactMode::Exact);
        if &cur == blocker_before {
            return Some((b_segs, b_vias));
        }
        let Some(task) = next_reconnect_task(
            ctx,
            txn.query(),
            blocker_net,
            &cur,
            blocker_before,
            target_group,
        ) else {
            *stats
                .shove_diagnostics
                .entry("net_evict_no_task".into())
                .or_default() += 1;
            return None;
        };
        if deadline_passed(ctx.t0, ctx.max_elapsed_ms) {
            return None;
        }
        stamp_committed_into_dyn(ctx.grid, board, txn.query(), &task, scratch, 0);
        let mut routed = None;
        for (vc, plm) in [(65u32, 4u32), (95, 6), (45, 2)] {
            if deadline_passed(ctx.t0, ctx.max_elapsed_ms) {
                return None;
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
            return None;
        };
        for s in &rs {
            txn.add_segment(s.clone());
        }
        add_unique_vias(txn, &rv);
        b_segs.extend(rs);
        b_vias.extend(rv);
        if NetPartition::of(board, txn.query(), blocker_net, ContactMode::Exact).len() >= cur.len()
        {
            return None;
        }
    }
    Some((b_segs, b_vias))
}
