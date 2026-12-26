use super::candidates::HotWindow;
use super::open_ripup::try_open_window_ripup;
use super::oracle::OracleScore;
use super::{WindowCtx, WindowOptStats};
use crate::geometry::path_to_geometry_ex;
use crate::pipeline::ripup::{route_task_drc_clean, stamp_committed_into_dyn};
use crate::types::{AStarScratch, RouteTask, TapPort, TaskGoal};
use drc_check::DrcEngine;
use grid_core::{BoardIR, CompiledConstraints, NetId, RoutingGrid, ViaIR};
use router_metal::{LocalWindowTask, MetalBackend};
use std::collections::HashSet;
use std::time::Instant;
pub(crate) type BlockedCells = Vec<(usize, usize, usize)>;
pub(crate) type BlockedVias = Vec<(usize, usize)>;
pub(crate) type Roi = (usize, usize, usize, usize);

pub(crate) fn tap_cells(tap_ports: &[Vec<TapPort>], ids: &[usize]) -> Vec<(usize, usize, usize)> {
    ids.iter()
        .flat_map(|&pid| tap_ports.get(pid).cloned().unwrap_or_default())
        .filter(|p| p.access.is_none())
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

fn own_net_dims(board: &BoardIR, own_net: NetId) -> (i64, i64, i64) {
    let net = board.nets.iter().find(|n| n.id == own_net);
    let hw = net.map_or(board.rules.default_track_width_nm, |n| n.width_nm) / 2;
    let vdi = net
        .map_or(0, |n| n.via_def_idx)
        .min(board.via_defs.len().saturating_sub(1));
    let (vr, dr) = board.via_defs.get(vdi).map_or(
        (
            board.rules.min_via_diameter_nm / 2,
            board.rules.min_via_drill_nm / 2,
        ),
        |vd| (vd.diameter_nm / 2, vd.drill_nm / 2),
    );
    (hw, vr, dr)
}

#[allow(clippy::too_many_arguments)]
fn stamp_disc(
    out: &mut BlockedCells,
    grid: &RoutingGrid,
    roi: Roi,
    c: (usize, usize),
    layer: usize,
    r_nm: i64,
) {
    let (cx, cy) = c;
    let pitch = grid.pitch_nm.max(1);
    let r_cells = ((r_nm.max(0) + pitch - 1) / pitch).clamp(0, 8);
    let r_f = r_nm as f64;
    for dy in -r_cells..=r_cells {
        for dx in -r_cells..=r_cells {
            let (fx, fy) = ((dx * pitch) as f64, (dy * pitch) as f64);
            // Negative offsets wrap to huge usize and fail the ROI test.
            let (ux, uy) = ((cx as i64 + dx) as usize, (cy as i64 + dy) as usize);
            if fx * fx + fy * fy <= r_f * r_f
                && (roi.0..=roi.2).contains(&ux)
                && (roi.1..=roi.3).contains(&uy)
            {
                out.push((ux, uy, layer));
            }
        }
    }
}

/// Rasterize live copper blocking `own_net` inside `roi`, inflated by wire
/// half-width + clearance. Frozen mode blocks every foreign segment; soft
/// mode blocks only disallowed layers, fixed and protected foreign segments.
#[allow(clippy::too_many_arguments)]
pub(crate) fn collect_live_blocks(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &DrcEngine,
    roi: Roi,
    own_net: NetId,
    constraints: &CompiledConstraints,
    soft: bool,
) -> (BlockedCells, BlockedVias) {
    let protected = if soft {
        super::foreign::protected_nets(constraints)
    } else {
        HashSet::new()
    };
    let (x0, y0, x1, y1) = roi;
    let (own_hw, own_vr, own_dr) = own_net_dims(board, own_net);
    let pitch = grid.pitch_nm.max(1);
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
        let clr = board.pair_clearance_nm(own_net, seg.net_id);
        let r_nm = own_hw + seg.width_nm / 2 + clr;
        let len = ((seg.bx_nm - seg.ax_nm) as f64).hypot((seg.by_nm - seg.ay_nm) as f64);
        let steps = ((len / (pitch as f64 * 0.5)).ceil() as usize).clamp(1, 2048);
        for i in 0..=steps {
            let t = i as f64 / steps as f64;
            let px = (seg.ax_nm as f64 + (seg.bx_nm - seg.ax_nm) as f64 * t).round() as i64;
            let py = (seg.ay_nm as f64 + (seg.by_nm - seg.ay_nm) as f64 * t).round() as i64;
            let (cx, cy) = grid.nm_to_cell_clamped(px, py);
            stamp_disc(&mut blocked_cells, grid, roi, (cx, cy), seg.layer_idx, r_nm);
        }
    }
    for via in drc.vias.iter().flatten() {
        if via.net_id == own_net {
            continue;
        }
        let (cx, cy) = grid.nm_to_cell_clamped(via.x_nm, via.y_nm);
        let clr = board.pair_clearance_nm(own_net, via.net_id);
        let r_wire = own_hw + via.diameter_nm / 2 + clr;
        let r_via = (own_vr + via.diameter_nm / 2 + clr + board.hole_clearance_for_net(own_net))
            .max(own_dr + via.drill_nm / 2 + board.rules.min_hole_to_hole_nm);
        let lo = via.top_layer.min(via.bottom_layer);
        let hi = via
            .top_layer
            .max(via.bottom_layer)
            .min(grid.layers.saturating_sub(1));
        let rv = ((r_via.max(0) + pitch - 1) / pitch).clamp(0, 8) as usize;
        let near_roi = cx.saturating_sub(rv) <= x1
            && cx.saturating_add(rv) >= x0
            && cy.saturating_sub(rv) <= y1
            && cy.saturating_add(rv) >= y0;
        if lo < grid.layers && near_roi {
            for l in lo..=hi {
                stamp_disc(&mut blocked_cells, grid, roi, (cx, cy), l, r_wire);
            }
            let mut disc: Vec<(usize, usize, usize)> = Vec::new();
            stamp_disc(&mut disc, grid, roi, (cx, cy), 0, r_via);
            for (vx, vy, _) in disc {
                blocked_vias.push((vx, vy));
            }
        }
    }
    // Only strictly-own pad cells are forgiven (never foreign start/goal copper).
    let own_ranges: Vec<(usize, usize, usize, usize, usize)> = board
        .pads
        .iter()
        .filter(|p| p.net_id == own_net)
        .flat_map(|p| {
            let (gx0, gy0) = grid.nm_to_cell_clamped(p.x_nm - p.hx_nm, p.y_nm - p.hy_nm);
            let (gx1, gy1) = grid.nm_to_cell_clamped(p.x_nm + p.hx_nm, p.y_nm + p.hy_nm);
            (0..grid.layers)
                .filter(move |&l| p.is_through_hole || (p.layer_mask & (1u64 << l)) != 0)
                .map(move |l| (gx0, gy0, gx1, gy1, l))
                .collect::<Vec<_>>()
        })
        .collect();
    blocked_cells.retain(|&(x, y, l)| {
        !own_ranges
            .iter()
            .any(|&(a, b, c, d, gl)| l == gl && (a..=c).contains(&x) && (b..=d).contains(&y))
    });
    // Forgiveness runs first; disallowed layers are then blocked unconditionally.
    for l in (0..grid.layers).filter(|&l| !constraints.is_layer_allowed(own_net, l)) {
        blocked_cells.extend((y0..=y1).flat_map(|y| (x0..=x1).map(move |x| (x, y, l))));
    }
    blocked_cells.sort_unstable();
    blocked_cells.dedup();
    blocked_vias.sort_unstable();
    blocked_vias.dedup();
    (blocked_cells, blocked_vias)
}

fn resolve_one_end(
    board: &BoardIR,
    grid: &RoutingGrid,
    tap_ports: &[Vec<TapPort>],
    pad_ids: &[usize],
    cell: (usize, usize, usize),
) -> Option<usize> {
    let exact = |&pid: &usize| {
        tap_ports
            .get(pid)
            .is_some_and(|ps| ps.iter().any(|p| (p.gx, p.gy, p.layer) == cell))
    };
    if let Some(&pid) = pad_ids.iter().find(|&&pid| exact(&pid)) {
        return Some(pid);
    }
    let (cx, cy) = grid.cell_to_nm(cell.0, cell.1);
    pad_ids
        .iter()
        .copied()
        .filter_map(|pid| board.pads.get(pid).map(|p| (pid, p.x_nm, p.y_nm)))
        .min_by_key(|&(_, x, y)| ((x - cx) as i128).pow(2) + ((y - cy) as i128).pow(2))
        .map(|(pid, _, _)| pid)
}

pub(crate) fn resolve_path_terminals(
    board: &BoardIR,
    grid: &RoutingGrid,
    tap_ports: &[Vec<TapPort>],
    hot: &HotWindow,
    path: &[(usize, usize, usize)],
) -> Option<(usize, usize)> {
    let first = *path.first()?;
    let last = *path.last()?;
    let src = resolve_one_end(board, grid, tap_ports, &hot.src_pad_ids, first)?;
    let dst = resolve_one_end(board, grid, tap_ports, &hot.dst_pad_ids, last)?;
    Some((src, dst))
}

pub(crate) fn within_via_budget(
    drc: &DrcEngine,
    constraints: &CompiledConstraints,
    net_id: NetId,
    vias: &[ViaIR],
) -> bool {
    let used = drc.vias[drc.fixed_via_count..]
        .iter()
        .flatten()
        .filter(|v| v.net_id == net_id)
        .count();
    let fresh: HashSet<(i64, i64)> = vias
        .iter()
        .filter(|v| {
            !drc.vias.iter().flatten().any(|o| {
                o.net_id == v.net_id
                    && ((o.x_nm - v.x_nm) as f64).hypot((o.y_nm - v.y_nm) as f64) <= 1_000.0
            })
        })
        .map(|v| (v.x_nm, v.y_nm))
        .collect();
    if !constraints.is_via_allowed(net_id) {
        return fresh.is_empty();
    }
    let Some(max_vias) = constraints.for_net(net_id).and_then(|nc| nc.max_vias) else {
        return true;
    };
    used + fresh.len() <= max_vias
}

pub(crate) fn build_window_batch(
    ctx: WindowCtx<'_>,
    drc: &DrcEngine,
    hot: &HotWindow,
) -> Vec<LocalWindowTask> {
    let WindowCtx {
        board,
        grid,
        tap_ports,
        constraints,
        allow_via_in_pad,
        ..
    } = ctx;
    let starts = tap_cells(tap_ports, &hot.src_pad_ids);
    let goals = tap_cells(tap_ports, &hot.dst_pad_ids);
    if starts.is_empty() || goals.is_empty() {
        return Vec::new();
    }
    let (blocked_cells, blocked_vias) = collect_live_blocks(
        board,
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
pub(crate) fn synth_task_for_pads(
    board: &BoardIR,
    net_id: NetId,
    src: usize,
    dst: usize,
) -> Option<RouteTask> {
    let net = board.nets.iter().find(|n| n.id == net_id)?;
    if board.via_defs.is_empty() || src == dst {
        return None;
    }
    let via_def_idx = net.via_def_idx.min(board.via_defs.len() - 1);
    let vd = &board.via_defs[via_def_idx];
    let (a, b) = (board.pads.get(src)?, board.pads.get(dst)?);
    Some(RouteTask {
        id: 0,
        net_id,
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

pub(crate) use super::foreign::tentative_accept;

pub(crate) fn optimize_hot_window(
    ctx: WindowCtx<'_>,
    drc: &mut DrcEngine,
    hot: &HotWindow,
    mut metal_backend: Option<&mut MetalBackend>,
    stats: &mut WindowOptStats,
    scratch: &mut AStarScratch,
    best_score: &mut OracleScore,
) -> bool {
    let WindowCtx {
        board,
        grid,
        tap_ports,
        constraints,
        allow_via_in_pad,
        t0,
        max_elapsed_ms,
    } = ctx;
    if hot.kind == "starved_thermal" || hot.kind == "plane_cut" {
        return super::foreign::try_foreign_reroute_stats(
            ctx, drc, hot, scratch, best_score, stats,
        );
    }
    if t0.elapsed().as_millis() >= max_elapsed_ms as u128 {
        stats.rejects.deadline += 1;
        return false;
    }
    let task_opt = hot
        .src_pad_ids
        .first()
        .zip(hot.dst_pad_ids.first())
        .and_then(|(&s0, &d0)| synth_task_for_pads(board, hot.net_id, s0, d0));
    let Some(task) = task_opt else {
        stats.rejects.no_terminal += 1;
        return false;
    };
    let batch = build_window_batch(ctx, drc, hot);
    if batch.is_empty() {
        stats.rejects.no_terminal += 1;
        return false;
    }
    let mut paths: Vec<Option<Vec<(usize, usize, usize)>>> = vec![None; batch.len()];
    if let Some(metal) = metal_backend.as_deref_mut() {
        stats.metal_batches += 1;
        let t0 = Instant::now();
        let res = metal.solve_local_window_batch(board, grid, &batch, 48);
        stats.metal_ms += t0.elapsed().as_secs_f64() * 1_000.0;
        if let Ok(results) = res {
            paths.iter_mut().zip(results.iter()).for_each(|(slot, r)| {
                if r.path.is_some() {
                    *slot = r.path.clone();
                }
            });
        }
    }
    macro_rules! cpu_route {
        ($task:expr, $vc:expr, $plm:expr, $pen:expr, $fast:expr) => {
            route_task_drc_clean(
                board,
                grid,
                drc,
                $task,
                tap_ports,
                scratch,
                constraints,
                $vc,
                $plm,
                4,
                0,
                None,
                $pen,
                $fast,
                true,
            )
        };
    }
    let metal_had_path = paths.iter().any(|p| p.is_some());
    for i in 0..batch.len() {
        if t0.elapsed().as_millis() >= max_elapsed_ms as u128 {
            stats.rejects.deadline += 1;
            break;
        }
        if paths[i].is_none() {
            stamp_committed_into_dyn(grid, board, drc, &task, scratch, 0);
            let v = &batch[i];
            paths[i] = cpu_route!(&task, v.via_cost, v.plane_layer_mult, v.smd_via_pen, false)
                .map(|(_, _, g)| g);
        }
    }
    let mut seen: HashSet<Vec<(usize, usize, usize)>> = HashSet::new();
    let unique_paths: Vec<_> = paths
        .iter()
        .flatten()
        .filter(|p| seen.insert((*p).clone()))
        .collect();
    if unique_paths.is_empty() {
        stats.rejects.no_path += 1;
    }
    let goal_cells = super::foreign::goal_cell_idxs(grid, tap_ports, &hot.dst_pad_ids);
    let mut first_resolved_task: Option<RouteTask> = None;
    for path in &unique_paths {
        if t0.elapsed().as_millis() >= max_elapsed_ms as u128 {
            stats.rejects.deadline += 1;
            break;
        }
        let resolved = resolve_path_terminals(board, grid, tap_ports, hot, path)
            .and_then(|(a, b)| synth_task_for_pads(board, hot.net_id, a, b));
        let Some(win_task) = resolved else {
            stats.rejects.no_terminal += 1;
            continue;
        };
        first_resolved_task.get_or_insert_with(|| win_task.clone());
        let Some((segs, vias)) = path_to_geometry_ex(
            board,
            grid,
            &win_task,
            path,
            tap_ports,
            Some(&*drc),
            &hot.dst_pad_ids,
            &goal_cells,
        ) else {
            stats.rejects.conversion_failed += 1;
            continue;
        };
        if !super::foreign::GuardCtx::from_ctx(&ctx, drc, hot.net_id).ok(&segs, &vias) {
            stats.rejects.drc_conflict += 1;
            continue;
        }
        if tentative_accept(board, drc, constraints, &segs, &vias, best_score) {
            return true;
        }
        stats.rejects.oracle_rejected += 1;
    }
    let fb_ok = metal_had_path && t0.elapsed().as_millis() < max_elapsed_ms as u128;
    if let Some(fb_task) = fb_ok.then_some(()).and(first_resolved_task.as_ref()) {
        stamp_committed_into_dyn(grid, board, drc, fb_task, scratch, 0);
        let smd_pen = if allow_via_in_pad { 0 } else { 750 };
        match cpu_route!(fb_task, 55, 3, smd_pen, true) {
            Some((segs, vias, _)) => {
                if !super::foreign::GuardCtx::from_ctx(&ctx, drc, hot.net_id).ok(&segs, &vias) {
                    stats.rejects.drc_conflict += 1;
                } else if tentative_accept(board, drc, constraints, &segs, &vias, best_score) {
                    return true;
                } else {
                    stats.rejects.oracle_rejected += 1;
                }
            }
            None => stats.rejects.no_path += 1,
        }
    }
    if hot.kind == "open" && t0.elapsed().as_millis() < max_elapsed_ms as u128 {
        return try_open_window_ripup(ctx, drc, hot, metal_backend, stats, scratch, best_score);
    }
    false
}
