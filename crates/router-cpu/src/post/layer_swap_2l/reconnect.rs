use crate::geometry::connectivity::{net_pad_components, ContactMode, NetPartition};
use crate::geometry::{steiner_goal_cells, try_commit_geometry};
use crate::pipeline::ripup::{route_task_drc_clean, stamp_committed_into_dyn};
use crate::types::{AStarScratch, RouteTask, TapPort, TaskGoal};
use drc_check::edit::DrcTxn;
use drc_check::DrcEngine;
use grid_core::{BoardIR, CompiledConstraints, NetId, RoutingGrid, SegmentIR, ViaIR};
use std::collections::HashSet;

struct Bridge {
    rank: (usize, f64, u8),
    segments: Vec<SegmentIR>,
    vias: Vec<ViaIR>,
}

const DETOUR_SLACK_NM: i64 = 6_000_000;

pub(crate) struct Swap2lCtx<'a> {
    pub(crate) board: &'a BoardIR,
    pub(crate) grid: &'a RoutingGrid,
    pub(crate) tap_ports: &'a [Vec<TapPort>],
    pub(crate) constraints: &'a CompiledConstraints,
    pub(crate) exempt_nets: &'a HashSet<NetId>,
    pub(crate) smd_via_pen: u32,
}

pub(super) fn net_stats(drc: &DrcEngine, net_id: NetId) -> (usize, f64) {
    let mut uniq_vias: HashSet<(i64, i64)> = HashSet::new();
    for v in drc.vias[drc.fixed_via_count..].iter().flatten() {
        if v.net_id == net_id {
            uniq_vias.insert(((v.x_nm + 500) / 1_000, (v.y_nm + 500) / 1_000));
        }
    }
    let wl: f64 = drc.segs[drc.fixed_seg_count..]
        .iter()
        .flatten()
        .filter(|s| s.net_id == net_id)
        .map(|s| ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64))
        .sum();
    (uniq_vias.len(), wl)
}

pub(super) fn group_stats(drc: &DrcEngine, nets: &[NetId]) -> (usize, f64) {
    let mut vias = 0usize;
    let mut wl = 0.0f64;
    for &n in nets {
        let (v, w) = net_stats(drc, n);
        vias += v;
        wl += w;
    }
    (vias, wl)
}

pub(super) struct Snapshot {
    nets: Vec<(NetId, NetPartition)>,
    planes: crate::plane::PlaneGuard,
}

pub(super) fn snapshot_group(board: &BoardIR, drc: &DrcEngine, nets: &[NetId]) -> Snapshot {
    Snapshot {
        planes: crate::plane::PlaneGuard::capture(board, drc),
        nets: nets
            .iter()
            .map(|&n| (n, NetPartition::of(board, drc, n, ContactMode::Exact)))
            .collect(),
    }
}

pub(super) fn group_preserved(board: &BoardIR, drc: &DrcEngine, snap: &Snapshot) -> bool {
    snap.nets
        .iter()
        .all(|(n, before)| NetPartition::of(board, drc, *n, ContactMode::Exact).preserves(before))
        && snap.planes.preserved(board, drc)
}

fn add_unique_geometry(txn: &mut DrcTxn<'_, '_>, segs: &[SegmentIR], vias: &[ViaIR]) -> bool {
    if !try_commit_geometry(txn.query(), segs, vias) {
        return false;
    }
    for s in segs {
        txn.add_segment(s.clone());
    }
    for v in vias {
        let dup = txn.query().vias.iter().flatten().any(|o| {
            o.net_id == v.net_id
                && ((o.x_nm - v.x_nm) as f64).hypot((o.y_nm - v.y_nm) as f64) <= 1_000.0
        });
        if !dup {
            txn.add_via(v.clone());
        }
    }
    true
}

fn count_new_unique_vias(drc: &DrcEngine, net_id: NetId, vias: &[ViaIR]) -> usize {
    let mut added: HashSet<(i64, i64)> = HashSet::new();
    for v in vias {
        let exists = drc.vias.iter().flatten().any(|o| {
            o.net_id == net_id
                && ((o.x_nm - v.x_nm) as f64).hypot((o.y_nm - v.y_nm) as f64) <= 1_000.0
        });
        if !exists {
            added.insert(((v.x_nm + 500) / 1_000, (v.y_nm + 500) / 1_000));
        }
    }
    added.len()
}

fn component_goal_cells(
    ctx: &Swap2lCtx<'_>,
    drc: &DrcEngine,
    net_id: NetId,
    comp: &[usize],
    force_layer: Option<usize>,
) -> Vec<usize> {
    let net = ctx.board.net(net_id);
    let vd_idx = net.via_def_idx.min(ctx.board.via_defs.len() - 1);
    let vd = &ctx.board.via_defs[vd_idx];
    let plane_sz = ctx.grid.width * ctx.grid.height;
    let mut cells = Vec::new();
    for &pb in comp {
        if let Some(ports) = ctx.tap_ports.get(pb) {
            for tp in ports {
                if tp.access.is_none() && force_layer.is_none_or(|fl| tp.layer == fl) {
                    cells.push(ctx.grid.cell_idx(tp.gx, tp.gy, tp.layer));
                }
            }
        }
        let synth = RouteTask {
            id: 0,
            net_id,
            class_id: net.class_id,
            width_nm: net.width_nm,
            via_dia_nm: vd.diameter_nm,
            via_drill_nm: vd.drill_nm,
            via_def_idx: vd_idx,
            src_pad_id: pb,
            goal: TaskGoal::Pad(pb),
            est_dist_nm: 0,
            bbox_nm: ctx.board.bbox_nm,
        };
        for c in steiner_goal_cells(ctx.grid, ctx.board, drc, &synth) {
            if force_layer.is_none_or(|fl| c / plane_sz == fl) {
                cells.push(c);
            }
        }
    }
    cells.sort_unstable();
    cells.dedup();
    cells
}

fn build_pair_task(board: &BoardIR, net_id: NetId, pa: usize, pb: usize) -> RouteTask {
    let net = board.net(net_id);
    let vd_idx = net.via_def_idx.min(board.via_defs.len() - 1);
    let vd = &board.via_defs[vd_idx];
    let a = &board.pads[pa];
    let b = &board.pads[pb];
    let dist = (((b.x_nm - a.x_nm) as f64).hypot((b.y_nm - a.y_nm) as f64)) as i64;
    RouteTask {
        id: 0,
        net_id,
        class_id: net.class_id,
        width_nm: net.width_nm,
        via_dia_nm: vd.diameter_nm,
        via_drill_nm: vd.drill_nm,
        via_def_idx: vd_idx,
        src_pad_id: pa,
        goal: TaskGoal::Pad(pb),
        est_dist_nm: dist,
        bbox_nm: (
            a.x_nm.min(b.x_nm) - DETOUR_SLACK_NM,
            a.y_nm.min(b.y_nm) - DETOUR_SLACK_NM,
            a.x_nm.max(b.x_nm) + DETOUR_SLACK_NM,
            a.y_nm.max(b.y_nm) + DETOUR_SLACK_NM,
        ),
    }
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
        let mut best_comp_pair: Option<(i64, usize, usize)> = None;
        for i in 0..comps.len() {
            for j in (i + 1)..comps.len() {
                for &pa in &comps[i] {
                    let a = &ctx.board.pads[pa];
                    for &pb in &comps[j] {
                        let b = &ctx.board.pads[pb];
                        let d = (((b.x_nm - a.x_nm) as f64).hypot((b.y_nm - a.y_nm) as f64)) as i64;
                        if best_comp_pair.is_none_or(|(bd, ..)| d < bd) {
                            best_comp_pair = Some((d, i, j));
                        }
                    }
                }
            }
        }
        let Some((_, ci, cj)) = best_comp_pair else {
            return false;
        };
        let (src_comp, dst_comp) = if comps[ci].len() <= comps[cj].len() {
            (&comps[ci], &comps[cj])
        } else {
            (&comps[cj], &comps[ci])
        };
        let mut pairs: Vec<(i64, usize, usize)> = Vec::new();
        for &pa in src_comp {
            let a = &ctx.board.pads[pa];
            for &pb in dst_comp {
                let b = &ctx.board.pads[pb];
                let d = (((b.x_nm - a.x_nm) as f64).hypot((b.y_nm - a.y_nm) as f64)) as i64;
                pairs.push((d, pa, pb));
            }
        }
        pairs.sort_unstable();

        let mut best_bridge: Option<Bridge> = None;
        for &(_, pa, pb) in pairs.iter().take(3) {
            let task = build_pair_task(ctx.board, net_id, pa, pb);
            stamp_committed_into_dyn(ctx.grid, ctx.board, txn.query(), &task, scratch, 0);
            for (rank, fl) in layer_order.into_iter().enumerate() {
                if !ctx.constraints.is_layer_allowed(net_id, fl) {
                    continue;
                }
                scratch.steiner_goals =
                    component_goal_cells(ctx, txn.query(), net_id, dst_comp, Some(fl));
                scratch.steiner_goal_pads = dst_comp.clone();
                let routed = route_task_drc_clean(
                    ctx.board,
                    ctx.grid,
                    txn.query(),
                    &task,
                    ctx.tap_ports,
                    scratch,
                    ctx.constraints,
                    1_000,
                    0,
                    4,
                    0,
                    Some(fl),
                    ctx.smd_via_pen,
                    true,
                    true,
                );
                scratch.steiner_goals.clear();
                scratch.steiner_goal_pads.clear();
                if let Some((segs, vias, _)) = routed {
                    if !vias.is_empty() || !try_commit_geometry(txn.query(), &segs, &vias) {
                        continue;
                    }
                    let wl: f64 = segs
                        .iter()
                        .map(|s| ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64))
                        .sum();
                    let pref_pen = if preferred_layer.is_some() {
                        rank as u8
                    } else {
                        0
                    };
                    let key = (0usize, wl, pref_pen);
                    if best_bridge.as_ref().is_none_or(|b| key < b.rank) {
                        best_bridge = Some(Bridge {
                            rank: key,
                            segments: segs,
                            vias,
                        });
                    }
                }
            }
        }

        if best_bridge.is_none() {
            for &(_, pa, pb) in pairs.iter().take(2) {
                let task = build_pair_task(ctx.board, net_id, pa, pb);
                stamp_committed_into_dyn(ctx.grid, ctx.board, txn.query(), &task, scratch, 0);
                scratch.steiner_goals =
                    component_goal_cells(ctx, txn.query(), net_id, dst_comp, None);
                scratch.steiner_goal_pads = dst_comp.clone();
                let routed = route_task_drc_clean(
                    ctx.board,
                    ctx.grid,
                    txn.query(),
                    &task,
                    ctx.tap_ports,
                    scratch,
                    ctx.constraints,
                    900,
                    0,
                    4,
                    0,
                    None,
                    ctx.smd_via_pen,
                    false,
                    true,
                );
                scratch.steiner_goals.clear();
                scratch.steiner_goal_pads.clear();
                if let Some((segs, vias, _)) = routed {
                    if !try_commit_geometry(txn.query(), &segs, &vias) {
                        continue;
                    }
                    let vc = count_new_unique_vias(txn.query(), net_id, &vias);
                    let wl: f64 = segs
                        .iter()
                        .map(|s| ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64))
                        .sum();
                    if best_bridge.as_ref().is_none_or(|b| (vc, wl, 0) < b.rank) {
                        best_bridge = Some(Bridge {
                            rank: (vc, wl, 0),
                            segments: segs,
                            vias,
                        });
                    }
                }
            }
        }

        let Some(Bridge {
            segments: segs,
            vias,
            ..
        }) = best_bridge
        else {
            return false;
        };
        if !add_unique_geometry(txn, &segs, &vias) {
            return false;
        }
        if net_pad_components(ctx.board, txn.query(), net_id).len() >= comps.len() {
            return false;
        }
    }
    net_pad_components(ctx.board, txn.query(), net_id).len() <= 1
}
