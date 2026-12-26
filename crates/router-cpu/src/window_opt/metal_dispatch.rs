use super::candidates::HotWindow;
use super::oracle::{evaluate_board_oracle, OracleScore};
use super::WindowOptStats;
use crate::geometry::{commit_geometry, path_to_geometry_ex, try_commit_geometry};
use crate::pipeline::ripup::{route_task_drc_clean, stamp_committed_into_dyn};
use crate::post::is_via_in_smd_pad;
use crate::types::{AStarScratch, RouteTask, TapPort, TaskGoal};
use drc_check::DrcEngine;
use grid_core::{BoardIR, CompiledConstraints, NetId, RoutingGrid, ViaIR};
use router_metal::{LocalWindowTask, MetalBackend};
use std::collections::HashSet;
use std::time::Instant;
pub(crate) fn tap_cells(
    tap_ports: &[Vec<TapPort>],
    ids: &[usize],
) -> Vec<(usize, usize, usize)> {
    ids.iter()
        .flat_map(|&pid| tap_ports.get(pid).cloned().unwrap_or_default())
        .map(|p| (p.gx, p.gy, p.layer))
        .collect()
}

pub(crate) fn is_high_speed_net(board: &BoardIR, net_id: NetId) -> bool {
    board
        .nets
        .iter()
        .find(|n| n.id == net_id)
        .is_some_and(|n| matches!(grid_core::net_tag(&n.name), "clock" | "diff_pair"))
}

/// Rasterize live copper blocking `own_net` inside `roi`. Frozen mode blocks
/// every foreign segment; soft mode blocks only disallowed layers, fixed and
/// protected foreign segments (mutable foreign copper stays traversable).
#[allow(clippy::too_many_arguments)]
pub(crate) fn collect_live_blocks(
    grid: &RoutingGrid,
    drc: &DrcEngine,
    roi: (usize, usize, usize, usize),
    own_net: NetId,
    constraints: &CompiledConstraints,
    soft: bool,
) -> (Vec<(usize, usize, usize)>, Vec<(usize, usize)>) {
    let protected = if soft {
        super::foreign::protected_nets(constraints)
    } else {
        HashSet::new()
    };
    let (x0, y0, x1, y1) = roi;
    let mut blocked_cells: Vec<(usize, usize, usize)> = Vec::new();
    let mut blocked_vias: Vec<(usize, usize)> = Vec::new();
    for (sid, seg_opt) in drc.segs.iter().enumerate() {
        let Some(seg) = seg_opt else { continue };
        if seg.net_id == own_net || seg.layer_idx >= grid.layers {
            continue;
        }
        if soft && sid >= drc.fixed_seg_count && !protected.contains(&seg.net_id) {
            continue;
        }
        let len = ((seg.bx_nm - seg.ax_nm) as f64).hypot((seg.by_nm - seg.ay_nm) as f64);
        let steps = ((len / grid.pitch_nm as f64).ceil() as usize).clamp(1, 512);
        for i in 0..=steps {
            let t = i as f64 / steps as f64;
            let px = (seg.ax_nm as f64 + (seg.bx_nm - seg.ax_nm) as f64 * t).round() as i64;
            let py = (seg.ay_nm as f64 + (seg.by_nm - seg.ay_nm) as f64 * t).round() as i64;
            let (cx, cy) = grid.nm_to_cell_clamped(px, py);
            if (x0..=x1).contains(&cx) && (y0..=y1).contains(&cy) {
                blocked_cells.push((cx, cy, seg.layer_idx));
            }
        }
    }
    for via in drc.vias.iter().flatten() {
        if via.net_id == own_net {
            continue;
        }
        let (cx, cy) = grid.nm_to_cell_clamped(via.x_nm, via.y_nm);
        if (x0..=x1).contains(&cx) && (y0..=y1).contains(&cy) {
            blocked_vias.push((cx, cy));
            for l in 0..grid.layers {
                blocked_cells.push((cx, cy, l));
            }
        }
    }
    for l in 0..grid.layers {
        if !constraints.is_layer_allowed(own_net, l) {
            for y in y0..=y1 {
                for x in x0..=x1 {
                    blocked_cells.push((x, y, l));
                }
            }
        }
    }
    blocked_cells.sort_unstable();
    blocked_cells.dedup();
    blocked_vias.sort_unstable();
    blocked_vias.dedup();
    (blocked_cells, blocked_vias)
}

pub(crate) fn within_via_budget(
    drc: &DrcEngine,
    constraints: &CompiledConstraints,
    net_id: NetId,
    vias: &[ViaIR],
) -> bool {
    let Some(max_vias) = constraints.for_net(net_id).and_then(|nc| nc.max_vias) else {
        return true;
    };
    let used = drc.vias[drc.fixed_via_count..]
        .iter()
        .flatten()
        .filter(|v| v.net_id == net_id)
        .count();
    let mut fresh: HashSet<(i64, i64)> = HashSet::new();
    for v in vias {
        let coincident = drc.vias.iter().flatten().any(|o| {
            o.net_id == v.net_id
                && ((o.x_nm - v.x_nm) as f64).hypot((o.y_nm - v.y_nm) as f64) <= 1_000.0
        });
        if !coincident {
            fresh.insert((v.x_nm, v.y_nm));
        }
    }
    used + fresh.len() <= max_vias
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn build_window_batch(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &DrcEngine,
    hot: &HotWindow,
    tap_ports: &[Vec<TapPort>],
    constraints: &CompiledConstraints,
    allow_via_in_pad: bool,
) -> Vec<LocalWindowTask> {
    let starts = tap_cells(tap_ports, &hot.src_pad_ids);
    let goals = tap_cells(tap_ports, &hot.dst_pad_ids);
    if starts.is_empty() || goals.is_empty() {
        return Vec::new();
    }
    let (blocked_cells, blocked_vias) = collect_live_blocks(
        grid,
        drc,
        hot.roi_cells,
        hot.net_id,
        constraints,
        false,
    );
    let high_speed = is_high_speed_net(board, hot.net_id);
    let mut out = Vec::new();
    let mut idx = 0usize;
    for &plane_floor in &[60u32, 35] {
        for &via_cost in &[55u32, 85] {
            for bias_kind in 0..2 {
                let (layer_bias_mult, plane_layer_mult) = if bias_kind == 0 {
                    (Vec::new(), 3)
                } else {
                    (vec![6; grid.layers], 1)
                };
                out.push(LocalWindowTask {
                    window_id: hot.window_id * 16 + idx,
                    net_id: hot.net_id,
                    roi: hot.roi_cells,
                    starts: starts.clone(),
                    goals: goals.clone(),
                    is_plane_drop: false,
                    drop_layer: 0,
                    layer_bias_mult,
                    blocked_cells: blocked_cells.clone(),
                    blocked_vias: blocked_vias.clone(),
                    via_cost,
                    plane_layer_mult,
                    smd_via_pen: if allow_via_in_pad { 0 } else { 750 },
                    plane_floor,
                    high_speed_ref_pen: high_speed,
                });
                idx += 1;
            }
        }
    }
    out
}
pub(crate) fn synth_task(board: &BoardIR, hot: &HotWindow) -> Option<RouteTask> {
    let net = board.nets.iter().find(|n| n.id == hot.net_id)?;
    let src = *hot.src_pad_ids.first()?;
    let dst = *hot.dst_pad_ids.first()?;
    if board.via_defs.is_empty() {
        return None;
    }
    let via_def_idx = net.via_def_idx.min(board.via_defs.len() - 1);
    let vd = &board.via_defs[via_def_idx];
    let (a, b) = (&board.pads[src], &board.pads[dst]);
    Some(RouteTask {
        id: 0,
        net_id: hot.net_id,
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
#[allow(clippy::too_many_arguments)]
pub(crate) fn optimize_hot_window(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    tap_ports: &[Vec<TapPort>],
    constraints: &CompiledConstraints,
    hot: &HotWindow,
    mut metal_backend: Option<&mut MetalBackend>,
    stats: &mut WindowOptStats,
    scratch: &mut AStarScratch,
    allow_via_in_pad: bool,
    best_score: &mut OracleScore,
    t0: Instant,
    max_elapsed_ms: u64,
) -> bool {
    if hot.kind == "starved_thermal" || hot.kind == "plane_cut" {
        let foreign_ok = super::foreign::try_foreign_reroute(
            board,
            grid,
            drc,
            tap_ports,
            constraints,
            hot,
            scratch,
            allow_via_in_pad,
            best_score,
            t0,
            max_elapsed_ms,
        );
        if foreign_ok || hot.kind == "starved_thermal" || hot.kind == "plane_cut" {
            return foreign_ok;
        }
    }
    let Some(task) = synth_task(board, hot) else {
        return false;
    };
    let batch = build_window_batch(
        board,
        grid,
        drc,
        hot,
        tap_ports,
        constraints,
        allow_via_in_pad,
    );
    if batch.is_empty() {
        return false;
    }
    let mut paths: Vec<Option<Vec<(usize, usize, usize)>>> = vec![None; batch.len()];
    if let Some(metal) = metal_backend.as_deref_mut() {
        stats.metal_batches += 1;
        let t0 = Instant::now();
        let res = metal.solve_local_window_batch(board, grid, &batch, 48);
        stats.metal_ms += t0.elapsed().as_secs_f64() * 1_000.0;
        if let Ok(results) = res {
            for (slot, r) in paths.iter_mut().zip(results.iter()) {
                if r.path.is_some() {
                    *slot = r.path.clone();
                }
            }
        }
    }
    for i in 0..batch.len() {
        if t0.elapsed().as_millis() >= max_elapsed_ms as u128 {
            break;
        }
        if paths[i].is_none() {
            stamp_committed_into_dyn(grid, board, drc, &task, scratch, 0);
            let v = &batch[i];
            paths[i] = route_task_drc_clean(
                board,
                grid,
                drc,
                &task,
                tap_ports,
                scratch,
                constraints,
                v.via_cost,
                v.plane_layer_mult,
                4,
                0,
                None,
                v.smd_via_pen,
                false,
                true,
            )
            .map(|(_, _, g)| g);
        }
    }
    let via_budget = constraints.for_net(hot.net_id).and_then(|nc| nc.max_vias);
    for path in paths.iter().flatten() {
        if t0.elapsed().as_millis() >= max_elapsed_ms as u128 {
            break;
        }
        let Some((segs, vias)) =
            path_to_geometry_ex(board, grid, &task, path, tap_ports, Some(&*drc), &[], &[])
        else {
            continue;
        };
        if segs
            .iter()
            .any(|s| !constraints.is_layer_allowed(s.net_id, s.layer_idx))
        {
            continue;
        }
        if !allow_via_in_pad
            && vias
                .iter()
                .any(|v| is_via_in_smd_pad(board, v.x_nm, v.y_nm, v.diameter_nm))
        {
            continue;
        }
        if let Some(max_vias) = via_budget {
            let used = drc.vias[drc.fixed_via_count..]
                .iter()
                .flatten()
                .filter(|v| v.net_id == hot.net_id)
                .count();
            let mut fresh: HashSet<(i64, i64)> = HashSet::new();
            for v in &vias {
                let coincident = drc.vias.iter().flatten().any(|o| {
                    o.net_id == v.net_id
                        && ((o.x_nm - v.x_nm) as f64).hypot((o.y_nm - v.y_nm) as f64) <= 1_000.0
                });
                if !coincident {
                    fresh.insert((v.x_nm, v.y_nm));
                }
            }
            if used + fresh.len() > max_vias {
                continue;
            }
        }
        if !try_commit_geometry(drc, &segs, &vias) {
            continue;
        }
        let pre_segs = drc.segs.len();
        let pre_vias = drc.vias.len();
        let (seg_ids, via_ids) = commit_geometry(drc, &segs, &vias);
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
    }
    false
}
