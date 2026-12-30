use super::goals::{build_pair_task, closest_pairs, component_goal_cells, seg_wl};
use super::stats::{add_swap_copper, count_new_unique_vias, validate_swap_copper, Swap2lCtx};
use crate::geometry::connectivity::net_pad_components;
use crate::pipeline::ripup::{route_task_drc_clean, stamp_committed_into_dyn};
use crate::types::{AStarScratch, RouteTask};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{NetId, SegmentIR, ViaIR};

struct Bridge {
    rank: (usize, f64, u8),
    segments: Vec<SegmentIR>,
    vias: Vec<ViaIR>,
}

fn try_route(
    ctx: &Swap2lCtx<'_>,
    drc: &mut DrcEngine,
    scratch: &mut AStarScratch,
    task: &RouteTask,
    dst_comp: &[usize],
    force_layer: Option<usize>,
    via_cost: u32,
) -> Option<(Vec<SegmentIR>, Vec<ViaIR>)> {
    scratch.steiner_goals = component_goal_cells(ctx, drc, task.net_id, dst_comp, force_layer);
    scratch.steiner_goal_pads = dst_comp.to_vec();
    let routed = route_task_drc_clean(
        ctx.board,
        ctx.grid,
        drc,
        task,
        ctx.tap_ports,
        scratch,
        ctx.constraints,
        via_cost,
        0,
        4,
        0,
        force_layer,
        ctx.smd_via_pen,
        force_layer.is_some(),
        true,
    );
    scratch.steiner_goals.clear();
    scratch.steiner_goal_pads.clear();
    routed.map(|(s, v, _)| (s, v))
}

pub(super) fn reconnect_net_min_vias(
    ctx: &Swap2lCtx<'_>,
    txn: &mut DrcTxn<'_, '_>,
    scratch: &mut AStarScratch,
    net_id: NetId,
    preferred_layer: Option<usize>,
) -> bool {
    if ctx.board.via_defs.is_empty() {
        return false;
    }
    let layer_order = if preferred_layer == Some(1) {
        [1usize, 0]
    } else {
        [0usize, 1]
    };
    for _step in 0..32 {
        let comps = net_pad_components(ctx.board, txn.query(), net_id);
        if comps.len() < 2 {
            return true;
        }
        let Some((dst_comp, pairs)) = closest_pairs(ctx.board, &comps) else {
            return false;
        };
        let mut best: Option<Bridge> = None;
        for &(_, pa, pb) in pairs.iter().take(3) {
            let task = build_pair_task(ctx.board, net_id, pa, pb);
            stamp_committed_into_dyn(ctx.grid, ctx.board, txn.query(), &task, scratch, 0);
            for (rank, fl) in layer_order.into_iter().enumerate() {
                if !ctx.constraints.is_layer_allowed(net_id, fl) {
                    continue;
                }
                if let Some((segs, vias)) =
                    try_route(ctx, txn.query(), scratch, &task, dst_comp, Some(fl), 1_000)
                {
                    if !vias.is_empty()
                        || !validate_swap_copper(ctx, txn.query(), net_id, &segs, &vias)
                    {
                        continue;
                    }
                    let pref = if preferred_layer.is_some() {
                        rank as u8
                    } else {
                        0
                    };
                    let key = (0usize, seg_wl(&segs), pref);
                    if best.as_ref().is_none_or(|b| key < b.rank) {
                        best = Some(Bridge {
                            rank: key,
                            segments: segs,
                            vias,
                        });
                    }
                }
            }
        }
        if best.is_none() {
            for &(_, pa, pb) in pairs.iter().take(2) {
                let task = build_pair_task(ctx.board, net_id, pa, pb);
                stamp_committed_into_dyn(ctx.grid, ctx.board, txn.query(), &task, scratch, 0);
                if let Some((segs, vias)) =
                    try_route(ctx, txn.query(), scratch, &task, dst_comp, None, 900)
                {
                    if !validate_swap_copper(ctx, txn.query(), net_id, &segs, &vias) {
                        continue;
                    }
                    let key = (
                        count_new_unique_vias(txn.query(), net_id, &vias),
                        seg_wl(&segs),
                        0,
                    );
                    if best.as_ref().is_none_or(|b| key < b.rank) {
                        best = Some(Bridge {
                            rank: key,
                            segments: segs,
                            vias,
                        });
                    }
                }
            }
        }
        let Some(b) = best else { return false };
        if !add_swap_copper(ctx, txn, net_id, &b.segments, &b.vias) {
            return false;
        }
        if net_pad_components(ctx.board, txn.query(), net_id).len() >= comps.len() {
            return false;
        }
    }
    net_pad_components(ctx.board, txn.query(), net_id).len() <= 1
}
