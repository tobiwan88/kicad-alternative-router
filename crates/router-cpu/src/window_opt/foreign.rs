use super::candidates::HotWindow;
use super::metal_dispatch::within_via_budget;
use super::open_ripup::bridge_geometry;
use super::oracle::{evaluate_board_oracle, OracleScore};
use super::{WindowCtx, WindowOptStats};
use crate::geometry::connectivity::{displaced_nets_preserved, snapshot_partitions};
use crate::geometry::{commit_geometry, try_commit_geometry};
use crate::pipeline::ripup::{route_task_drc_clean, stamp_committed_into_dyn};
use crate::post::is_via_in_smd_pad;
use crate::search::astar_drc::astar_hard_blocked_exact;
use crate::search::{remaining_via_budget, HardBlockedOpts};
use crate::types::{AStarScratch, RouteTask, TapPort, TaskGoal};
use drc_check::DrcEngine;
use grid_core::geom::point_in_polygon;
use grid_core::{BoardIR, CompiledConstraints, NetId, RoutingGrid, SegmentIR, ViaIR};
use std::collections::HashSet;
#[cfg(test)]
use std::time::Instant;
pub(crate) fn goal_cell_idxs(
    grid: &RoutingGrid,
    tap_ports: &[Vec<TapPort>],
    dst: &[usize],
) -> Vec<usize> {
    super::metal_dispatch::tap_cells(tap_ports, dst)
        .iter()
        .map(|&(a, b, l)| grid.cell_idx(a, b, l))
        .collect()
}
pub(crate) struct GuardCtx<'a, 'b, 'c> {
    pub board: &'a BoardIR,
    pub drc: &'b mut DrcEngine<'c>,
    pub constraints: &'a CompiledConstraints,
    pub net_id: NetId,
    pub allow_via_in_pad: bool,
}
impl<'a, 'b, 'c> GuardCtx<'a, 'b, 'c> {
    pub fn from_ctx(ctx: &WindowCtx<'a>, drc: &'b mut DrcEngine<'c>, net_id: NetId) -> Self {
        Self {
            board: ctx.board,
            drc,
            constraints: ctx.constraints,
            net_id,
            allow_via_in_pad: ctx.allow_via_in_pad,
        }
    }
    pub fn ok(&mut self, segs: &[SegmentIR], vias: &[ViaIR]) -> bool {
        !segs
            .iter()
            .any(|s| !self.constraints.is_layer_allowed(s.net_id, s.layer_idx))
            && (self.allow_via_in_pad
                || !vias
                    .iter()
                    .any(|v| is_via_in_smd_pad(self.board, v.x_nm, v.y_nm, v.diameter_nm)))
            && within_via_budget(self.drc, self.constraints, self.net_id, vias)
            && try_commit_geometry(self.drc, segs, vias)
    }
}
pub(crate) fn tentative_accept(
    board: &BoardIR,
    drc: &mut DrcEngine,
    constraints: &CompiledConstraints,
    segs: &[SegmentIR],
    vias: &[ViaIR],
    best_score: &mut OracleScore,
) -> bool {
    let pre_segs = drc.segs.len();
    let pre_vias = drc.vias.len();
    let (seg_ids, via_ids) = commit_geometry(drc, segs, vias);
    let cand = evaluate_board_oracle(board, drc, constraints);
    if cand.is_strictly_better(best_score) {
        *best_score = cand;
        return true;
    }
    for &sid in &seg_ids {
        if sid >= pre_segs {
            drc.remove_segment(sid);
        }
    }
    for &vid in &via_ids {
        if vid >= pre_vias {
            drc.remove_via(vid);
        }
    }
    false
}
fn roi_bounds(grid: &RoutingGrid, hot: &HotWindow) -> (i64, i64, i64, i64) {
    let (x0, y0) = grid.cell_to_nm(hot.roi_cells.0, hot.roi_cells.1);
    let (x1, y1) = grid.cell_to_nm(hot.roi_cells.2, hot.roi_cells.3);
    (x0.min(x1), y0.min(y1), x0.max(x1), y0.max(y1))
}
fn intersects_roi(seg: &SegmentIR, roi: (i64, i64, i64, i64)) -> bool {
    seg.ax_nm.min(seg.bx_nm) <= roi.2
        && seg.ax_nm.max(seg.bx_nm) >= roi.0
        && seg.ay_nm.min(seg.by_nm) <= roi.3
        && seg.ay_nm.max(seg.by_nm) >= roi.1
}
fn seg_len(seg: &SegmentIR) -> f64 {
    ((seg.bx_nm - seg.ax_nm) as f64).hypot((seg.by_nm - seg.ay_nm) as f64)
}
fn on_inner_plane(board: &BoardIR, seg: &SegmentIR) -> bool {
    let (mx, my) = ((seg.ax_nm + seg.bx_nm) / 2, (seg.ay_nm + seg.by_nm) / 2);
    board.planes.iter().any(|p| {
        p.is_inner
            && p.layer_idx == seg.layer_idx
            && p.net_id != seg.net_id
            && mx >= p.bbox_nm.0
            && mx <= p.bbox_nm.2
            && my >= p.bbox_nm.1
            && my <= p.bbox_nm.3
            && point_in_polygon(mx, my, &p.polygon_nm)
    })
}
pub(crate) fn protected_nets(constraints: &CompiledConstraints) -> HashSet<NetId> {
    let mut out: HashSet<NetId> = HashSet::new();
    for dp in &constraints.diff_pairs {
        out.insert(dp.pos_net);
        out.insert(dp.neg_net);
    }
    for group in &constraints.length_groups {
        out.extend(group.net_ids.iter().copied());
    }
    out
}
pub(crate) fn candidates(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &DrcEngine,
    hot: &HotWindow,
    constraints: &CompiledConstraints,
) -> Vec<SegmentIR> {
    let protected = protected_nets(constraints);
    let roi = roi_bounds(grid, hot);
    let pad_xy = hot
        .src_pad_ids
        .first()
        .and_then(|&pid| board.pads.get(pid))
        .map(|p| (p.x_nm, p.y_nm));
    // Layers where a same-net pour (outer or inner) covers the starved pad.
    let pour_layers: HashSet<usize> = hot
        .src_pad_ids
        .first()
        .and_then(|&pid| board.pads.get(pid))
        .map(|pad| {
            board
                .planes
                .iter()
                .filter(|p| {
                    p.net_id == hot.net_id && point_in_polygon(pad.x_nm, pad.y_nm, &p.polygon_nm)
                })
                .map(|p| p.layer_idx)
                .collect()
        })
        .unwrap_or_default();
    let mut scored: Vec<(f64, SegmentIR)> = Vec::new();
    for seg in drc.segs[drc.fixed_seg_count..].iter().flatten() {
        if seg.net_id == 0 || protected.contains(&seg.net_id) || !intersects_roi(seg, roi) {
            continue;
        }
        let (mx, my) = ((seg.ax_nm + seg.bx_nm) / 2, (seg.ay_nm + seg.by_nm) / 2);
        let dist_key = match pad_xy {
            Some((px, py)) => ((mx - px) as f64).hypot((my - py) as f64),
            None => seg_len(seg),
        };
        let key = if hot.kind == "plane_cut" {
            // The offender IS hot.net_id: its own copper cuts the inner plane.
            if seg.net_id != hot.net_id || !on_inner_plane(board, seg) {
                continue;
            }
            -seg_len(seg)
        } else if hot.kind == "starved_thermal" {
            if seg.net_id == hot.net_id {
                continue;
            }
            if !pour_layers.is_empty() && !pour_layers.contains(&seg.layer_idx) {
                continue;
            }
            dist_key
        } else {
            if seg.net_id == hot.net_id {
                continue;
            }
            dist_key
        };
        scored.push((key, seg.clone()));
    }
    scored.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    scored.into_iter().take(2).map(|(_, s)| s).collect()
}
fn nearest_pad(board: &BoardIR, net_id: grid_core::NetId, x: i64, y: i64) -> Option<usize> {
    let net = board.nets.iter().find(|n| n.id == net_id)?;
    net.pad_ids
        .iter()
        .copied()
        .filter_map(|pid| board.pads.get(pid).map(|p| (pid, p)))
        .min_by_key(|(_, p)| (((p.x_nm - x) as f64).hypot((p.y_nm - y) as f64) * 1000.0) as i64)
        .map(|(pid, _)| pid)
}
fn replacement_task(board: &BoardIR, seg: &SegmentIR) -> Option<RouteTask> {
    let net = board.nets.iter().find(|n| n.id == seg.net_id)?;
    let src = nearest_pad(board, seg.net_id, seg.ax_nm, seg.ay_nm)?;
    let dst = nearest_pad(board, seg.net_id, seg.bx_nm, seg.by_nm)?;
    if src == dst || board.via_defs.is_empty() {
        return None;
    }
    let via_def_idx = net.via_def_idx.min(board.via_defs.len() - 1);
    let vd = &board.via_defs[via_def_idx];
    let (a, b) = (&board.pads[src], &board.pads[dst]);
    Some(RouteTask {
        id: 0,
        net_id: seg.net_id,
        class_id: net.class_id,
        width_nm: net.width_nm,
        via_dia_nm: vd.diameter_nm,
        via_drill_nm: vd.drill_nm,
        via_def_idx,
        src_pad_id: src,
        goal: TaskGoal::Pad(dst),
        est_dist_nm: ((b.x_nm - a.x_nm) as f64).hypot((b.y_nm - a.y_nm) as f64) as i64,
        bbox_nm: (
            a.x_nm.min(b.x_nm),
            a.y_nm.min(b.y_nm),
            a.x_nm.max(b.x_nm),
            a.y_nm.max(b.y_nm),
        ),
    })
}
/// Direct endpoint-to-endpoint local reroute of `orig` (used when both
/// endpoints map to the same pad, so no pad-to-pad task exists). The caller
/// must have already removed `orig` from `drc`; guards/commit are caller's.
#[allow(clippy::too_many_arguments)]
pub(crate) fn local_endpoint_reroute(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &DrcEngine,
    orig: &SegmentIR,
    tap_ports: &[Vec<TapPort>],
    constraints: &CompiledConstraints,
    scratch: &mut AStarScratch,
    allow_via_in_pad: bool,
) -> Option<(Vec<SegmentIR>, Vec<ViaIR>)> {
    let net = board.nets.iter().find(|n| n.id == orig.net_id)?;
    let src = nearest_pad(board, orig.net_id, orig.ax_nm, orig.ay_nm)?;
    let dst = nearest_pad(board, orig.net_id, orig.bx_nm, orig.by_nm)?;
    if board.via_defs.is_empty() || tap_ports.get(src).is_none() || tap_ports.get(dst).is_none() {
        return None;
    }
    let via_def_idx = net.via_def_idx.min(board.via_defs.len() - 1);
    let vd = &board.via_defs[via_def_idx];
    let task = RouteTask {
        id: 0,
        net_id: orig.net_id,
        class_id: net.class_id,
        width_nm: net.width_nm,
        via_dia_nm: vd.diameter_nm,
        via_drill_nm: vd.drill_nm,
        via_def_idx,
        src_pad_id: src,
        goal: TaskGoal::Pad(dst),
        est_dist_nm: seg_len(orig) as i64,
        bbox_nm: (
            orig.ax_nm.min(orig.bx_nm) - 2_500_000,
            orig.ay_nm.min(orig.by_nm) - 2_500_000,
            orig.ax_nm.max(orig.bx_nm) + 2_500_000,
            orig.ay_nm.max(orig.by_nm) + 2_500_000,
        ),
    };
    stamp_committed_into_dyn(grid, board, drc, &task, scratch, 0);
    let dgen = scratch.dyn_gen;
    let bgen = scratch.next_ban_gen();
    let (gx_a, gy_a) = grid.nm_to_cell_clamped(orig.ax_nm, orig.ay_nm);
    let (gx_b, gy_b) = grid.nm_to_cell_clamped(orig.bx_nm, orig.by_nm);
    let saved_goals = std::mem::take(&mut scratch.steiner_goals);
    scratch.steiner_goals = vec![grid.cell_idx(gx_b, gy_b, orig.layer_idx)];
    let extra = TapPort::plain(gx_a, gy_a, orig.layer_idx, 0);
    let smd_via_pen = if allow_via_in_pad { 0 } else { 750 };
    let path = astar_hard_blocked_exact(
        board,
        grid,
        &task,
        tap_ports,
        scratch,
        constraints,
        dgen,
        bgen,
        65,
        3,
        0,
        0,
        None,
        smd_via_pen,
        Some(60_000),
        HardBlockedOpts {
            enable_crosstalk_halo: true,
            extra_starts: std::slice::from_ref(&extra),
            remaining_vias: remaining_via_budget(drc, constraints, orig.net_id),
        },
    );
    scratch.steiner_goals = saved_goals;
    let path = path?;
    bridge_geometry(board, grid, orig, &path)
}
fn remove_geometry(drc: &mut DrcEngine, seg: &SegmentIR) -> bool {
    let Some(sid) = drc.segs[drc.fixed_seg_count..]
        .iter()
        .position(|o| {
            o.as_ref().is_some_and(|s| {
                s.net_id == seg.net_id
                    && s.layer_idx == seg.layer_idx
                    && s.width_nm == seg.width_nm
                    && s.ax_nm == seg.ax_nm
                    && s.ay_nm == seg.ay_nm
                    && s.bx_nm == seg.bx_nm
                    && s.by_nm == seg.by_nm
            })
        })
        .map(|i| i + drc.fixed_seg_count)
    else {
        return false;
    };
    drc.remove_segment(sid);
    true
}
#[cfg(test)]
#[allow(clippy::too_many_arguments)]
pub(crate) fn try_foreign_reroute(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    tap_ports: &[Vec<TapPort>],
    constraints: &CompiledConstraints,
    hot: &HotWindow,
    scratch: &mut AStarScratch,
    allow_via_in_pad: bool,
    best_score: &mut OracleScore,
    t0: Instant,
    max_elapsed_ms: u64,
) -> bool {
    let mut stats = WindowOptStats::default();
    let ctx = WindowCtx {
        board,
        grid,
        tap_ports,
        constraints,
        allow_via_in_pad,
        t0,
        max_elapsed_ms,
        alternate_bend: false,
        window_pin_vias: false,
        window_v2: None,
    };
    try_foreign_reroute_stats(ctx, drc, hot, scratch, best_score, &mut stats)
}
pub(crate) fn try_foreign_reroute_stats(
    ctx: WindowCtx<'_>,
    drc: &mut DrcEngine,
    hot: &HotWindow,
    scratch: &mut AStarScratch,
    best_score: &mut OracleScore,
    stats: &mut WindowOptStats,
) -> bool {
    let WindowCtx {
        board,
        grid,
        tap_ports,
        constraints,
        allow_via_in_pad,
        t0,
        max_elapsed_ms,
        ..
    } = ctx;
    let cands = candidates(board, grid, drc, hot, constraints);
    if cands.is_empty() {
        stats.rejects.no_path += 1;
        return false;
    }
    let sizes: Vec<usize> = if cands.len() > 1 { vec![1, 2] } else { vec![1] };
    for &n in &sizes {
        if t0.elapsed().as_millis() >= max_elapsed_ms as u128 {
            stats.rejects.deadline += 1;
            break;
        }
        let originals: Vec<SegmentIR> = cands[..n].to_vec();
        let pre_segs = drc.segs.len();
        let pre_vias = drc.vias.len();
        let mut committed: Vec<(Vec<usize>, Vec<usize>)> = Vec::new();
        let mut removed: Vec<SegmentIR> = Vec::new();
        let mut ok = true;
        for orig in &originals {
            if t0.elapsed().as_millis() >= max_elapsed_ms as u128 {
                stats.rejects.deadline += 1;
                ok = false;
                break;
            }
            let parts_before = snapshot_partitions(board, drc, &[orig.net_id]);
            if !remove_geometry(drc, orig) {
                stats.rejects.no_path += 1;
                ok = false;
                break;
            }
            removed.push(orig.clone());
            let routed = match replacement_task(board, orig) {
                Some(task) => {
                    stamp_committed_into_dyn(grid, board, drc, &task, scratch, 0);
                    let smd_pen = if allow_via_in_pad { 0 } else { 750 };
                    route_task_drc_clean(
                        board,
                        grid,
                        drc,
                        &task,
                        tap_ports,
                        scratch,
                        constraints,
                        65,
                        3,
                        4,
                        0,
                        None,
                        smd_pen,
                        false,
                        true,
                    )
                    .map(|(s, v, _)| (s, v))
                }
                // Both endpoints map to one pad: reroute endpoint-to-endpoint.
                None => local_endpoint_reroute(
                    board,
                    grid,
                    drc,
                    orig,
                    tap_ports,
                    constraints,
                    scratch,
                    allow_via_in_pad,
                ),
            };
            let Some((segs, vias)) = routed else {
                stats.rejects.no_path += 1;
                ok = false;
                break;
            };
            let mut guards = GuardCtx {
                board,
                drc,
                constraints,
                net_id: orig.net_id,
                allow_via_in_pad,
            };
            if !guards.ok(&segs, &vias) {
                stats.rejects.drc_conflict += 1;
                ok = false;
                break;
            }
            committed.push(commit_geometry(drc, &segs, &vias));
            if !displaced_nets_preserved(board, drc, &parts_before) {
                stats.rejects.drc_conflict += 1;
                ok = false;
                break;
            }
        }
        if ok {
            let accepted = if let Some(cache) = ctx.window_v2 {
                cache.accept(
                    board,
                    drc,
                    originals.iter().map(|s| s.net_id).collect(),
                    None,
                    best_score,
                )
            } else {
                let cand = evaluate_board_oracle(board, drc, constraints);
                if cand.is_strictly_better(best_score) {
                    *best_score = cand;
                    true
                } else {
                    false
                }
            };
            if accepted {
                return true;
            }
            stats.rejects.oracle_rejected += 1;
        }
        for (seg_ids, via_ids) in committed {
            for &sid in &seg_ids {
                if sid >= pre_segs {
                    drc.remove_segment(sid);
                }
            }
            for &vid in &via_ids {
                if vid >= pre_vias {
                    drc.remove_via(vid);
                }
            }
        }
        for orig in &removed {
            drc.add_segment(orig.clone());
        }
    }
    false
}
