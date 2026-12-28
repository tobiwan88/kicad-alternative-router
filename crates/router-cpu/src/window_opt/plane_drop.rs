use super::{metal_dispatch::within_via_budget, open_ripup::Candidate, raster::raster, v2::Window};
use crate::{
    escape::splice_access,
    geometry::path_to_geometry_ex,
    search::{
        astar_drc::{astar_hard_blocked_exact, astar_soft_blocked_exact, DynMode},
        remaining_via_budget, HardBlockedOpts,
    },
    types::{AStarScratch, RouteTask, TapPort, TaskGoal},
};
use drc_check::DrcEngine;
use grid_core::{
    geom::{dist_pt_polygon_boundary, point_in_polygon},
    BoardIR, CompiledConstraints, PlaneIR, RoutingGrid,
};
use router_metal::{LocalWindowTask, MetalBackend};
use std::{collections::HashSet, time::Instant};

const PLANE_DROP_MARGIN_NM: i64 = 2_500_000;
const SOFT_CROSS_MODE: DynMode = DynMode::Soft {
    enter: 200,
    stay: 18,
    via: 400,
};
const SOFT_CELL_MODE: DynMode = DynMode::Soft {
    enter: 120,
    stay: 120,
    via: 400,
};

fn plane_already_connected_elsewhere(
    board: &BoardIR,
    drc: &DrcEngine,
    plane: &PlaneIR,
    src_pad_id: usize,
) -> bool {
    let net = board.net(plane.net_id);
    let pad_hits = net.pad_ids.iter().copied().any(|pid| {
        pid != src_pad_id
            && board.pads.get(pid).is_some_and(|p| {
                (p.layer_mask & (1u64 << plane.layer_idx)) != 0
                    && point_in_polygon(p.x_nm, p.y_nm, &plane.polygon_nm)
            })
    });
    if pad_hits {
        return true;
    }
    let src_pad = &board.pads[src_pad_id];
    drc.vias.iter().flatten().any(|v| {
        let lo = v.top_layer.min(v.bottom_layer);
        let hi = v.top_layer.max(v.bottom_layer);
        v.net_id == plane.net_id
            && (lo..=hi).contains(&plane.layer_idx)
            && ((v.x_nm - src_pad.x_nm) as f64).hypot((v.y_nm - src_pad.y_nm) as f64)
                > (src_pad.bound_r_nm + v.diameter_nm) as f64
            && point_in_polygon(v.x_nm, v.y_nm, &plane.polygon_nm)
    })
}

pub(super) fn detect_plane_drop_task(
    board: &BoardIR,
    drc: &DrcEngine,
    constraints: &CompiledConstraints,
    net_id: grid_core::NetId,
    src_pad_ids: &[usize],
) -> Option<(RouteTask, usize)> {
    if src_pad_ids.len() != 1 || board.via_defs.is_empty() || !constraints.is_via_allowed(net_id) {
        return None;
    }
    let src_pad_id = src_pad_ids[0];
    let pad = board.pads.get(src_pad_id)?;
    let net = board.nets.iter().find(|n| n.id == net_id)?;
    let via_def_idx = net.via_def_idx.min(board.via_defs.len() - 1);
    let vd = &board.via_defs[via_def_idx];
    if !within_via_budget(
        drc,
        constraints,
        net_id,
        &[grid_core::ViaIR {
            net_id,
            x_nm: pad.x_nm,
            y_nm: pad.y_nm,
            diameter_nm: vd.diameter_nm,
            drill_nm: vd.drill_nm,
            via_def_idx,
            top_layer: 0,
            bottom_layer: board.num_layers().saturating_sub(1),
        }],
    ) {
        return None;
    }
    for plane in &board.planes {
        if !plane.is_inner
            || plane.net_id != net_id
            || !constraints.is_layer_allowed(net_id, plane.layer_idx)
            || (pad.layer_mask & (1u64 << plane.layer_idx)) != 0
            || pad.x_nm < plane.bbox_nm.0
            || pad.x_nm > plane.bbox_nm.2
            || pad.y_nm < plane.bbox_nm.1
            || pad.y_nm > plane.bbox_nm.3
        {
            continue;
        }
        if board.plane_owner_at(pad.x_nm, pad.y_nm, plane.layer_idx) == net_id
            && point_in_polygon(pad.x_nm, pad.y_nm, &plane.polygon_nm)
            && dist_pt_polygon_boundary(pad.x_nm, pad.y_nm, &plane.polygon_nm) > 250_000.0
            && plane_already_connected_elsewhere(board, drc, plane, src_pad_id)
        {
            let task = RouteTask {
                id: 0,
                net_id,
                class_id: net.class_id,
                width_nm: net.width_nm,
                via_dia_nm: vd.diameter_nm,
                via_drill_nm: vd.drill_nm,
                via_def_idx,
                src_pad_id,
                goal: TaskGoal::PlaneDrop {
                    layer_idx: plane.layer_idx,
                },
                est_dist_nm: 300_000,
                bbox_nm: (
                    pad.x_nm - PLANE_DROP_MARGIN_NM,
                    pad.y_nm - PLANE_DROP_MARGIN_NM,
                    pad.x_nm + PLANE_DROP_MARGIN_NM,
                    pad.y_nm + PLANE_DROP_MARGIN_NM,
                ),
            };
            return Some((task, plane.layer_idx));
        }
    }
    None
}

fn plane_drop_roi(
    grid: &RoutingGrid,
    bbox_nm: (i64, i64, i64, i64),
) -> (usize, usize, usize, usize) {
    let (a, b) = grid.nm_to_cell_clamped(bbox_nm.0, bbox_nm.1);
    let (c, d) = grid.nm_to_cell_clamped(bbox_nm.2, bbox_nm.3);
    (a.min(c), b.min(d), a.max(c), b.max(d))
}

pub(super) fn try_plane_drop(
    win: &mut Window<'_>,
    drc: &mut DrcEngine,
    mut metal: Option<&mut MetalBackend>,
    sc: &mut AStarScratch,
) -> bool {
    let ctx = win.ctx;
    let hot = win.hot;
    if hot.kind != "open" {
        return false;
    }
    let isolated = if hot.src_pad_ids.len() == 1 {
        hot.src_pad_ids.as_slice()
    } else if hot.dst_pad_ids.len() == 1 {
        hot.dst_pad_ids.as_slice()
    } else {
        return false;
    };
    let Some((task, drop_layer)) =
        detect_plane_drop_task(ctx.board, drc, ctx.constraints, hot.net_id, isolated)
    else {
        return false;
    };
    let grid = ctx.grid;
    let roi = plane_drop_roi(grid, task.bbox_nm);
    let starts: Vec<(usize, usize, usize)> = ctx
        .tap_ports
        .get(task.src_pad_id)
        .into_iter()
        .flatten()
        .filter(|p| {
            (roi.0..=roi.2).contains(&p.gx)
                && (roi.1..=roi.3).contains(&p.gy)
                && ctx.constraints.is_layer_allowed(hot.net_id, p.layer)
        })
        .map(|p| (p.gx, p.gy, p.layer))
        .collect();
    if starts.is_empty() {
        return false;
    }
    let extra: Vec<_> = starts
        .iter()
        .map(|&(x, y, l)| TapPort::plain(x, y, l, 0))
        .collect();
    let protected = win.stats.protected_neighbors(ctx.constraints);
    let blocks = raster(ctx, drc, roi, hot.net_id, &protected);
    let (live, mut ban) = if ctx.window_soft_cross {
        blocks.stamp_soft(grid, sc)
    } else {
        blocks.stamp(grid, sc)
    };
    let smd_pen = if ctx.allow_via_in_pad { 0 } else { 750 };
    let mut seen = HashSet::new();
    let mut crossings = Vec::new();

    for soft in [false, true] {
        if soft {
            if blocks.movable.cells.is_empty() && blocks.movable.vias.is_empty() {
                break;
            }
            if !ctx.window_soft_cross {
                ban = sc.next_ban_gen();
            }
        }
        if ctx.t0.elapsed().as_millis() >= ctx.max_elapsed_ms as u128 {
            break;
        }
        let mut paths = Vec::new();
        if let Some(m) = metal.as_deref_mut() {
            let mut cells = blocks.fixed.cells.clone();
            let mut vias = blocks.fixed.vias.clone();
            if !soft {
                cells.extend_from_slice(&blocks.movable.cells);
                vias.extend_from_slice(&blocks.movable.vias);
            }
            let (soft_cells, soft_vias, soft_cell_pen, soft_via_pen) =
                if soft && ctx.window_soft_cross {
                    (
                        blocks.movable.cells.clone(),
                        blocks.movable.vias.clone(),
                        120,
                        400,
                    )
                } else {
                    (Vec::new(), Vec::new(), 0, 0)
                };
            let batch: Vec<_> = [(55u32, 60u32), (85, 35)]
                .into_iter()
                .enumerate()
                .map(|(idx, (via_cost, plane_floor))| LocalWindowTask {
                    window_id: hot.window_id * 16 + 12 + idx,
                    net_id: hot.net_id,
                    roi,
                    starts: starts.clone(),
                    goals: Vec::new(),
                    is_plane_drop: true,
                    drop_layer,
                    layer_bias_mult: Vec::new(),
                    blocked_cells: cells.clone(),
                    blocked_vias: vias.clone(),
                    soft_cells: soft_cells.clone(),
                    soft_vias: soft_vias.clone(),
                    soft_cell_pen,
                    soft_via_pen,
                    via_cost,
                    plane_layer_mult: 3,
                    smd_via_pen: smd_pen,
                    plane_floor,
                    high_speed_ref_pen: false,
                })
                .collect();
            win.stats.metal_batches += 1;
            let t = Instant::now();
            if let Ok(results) = m.solve_local_window_batch(ctx.board, grid, &batch, 36) {
                paths.extend(results.into_iter().filter_map(|r| r.path));
            }
            win.stats.metal_ms += t.elapsed().as_secs_f64() * 1000.0;
        }

        let mut costs = [(55, 3), (85, 1), (30, 2)].into_iter();
        let mut cpu_idx = 0usize;
        let mut gpu = paths.into_iter();
        let mut mid_ban: Option<(usize, usize, usize)> = None;
        let mut inspected = 0usize;
        while inspected < 5 && ctx.t0.elapsed().as_millis() < ctx.max_elapsed_ms as u128 {
            let path = if let Some(p) = gpu.next() {
                p
            } else {
                let Some((vc, pl)) = costs.next() else { break };
                if let Some((mx, my, ml)) = mid_ban.take() {
                    sc.ban_stamp[grid.cell_idx(mx, my, ml)] = 0;
                }
                let opts = HardBlockedOpts {
                    enable_crosstalk_halo: false,
                    extra_starts: &extra,
                    remaining_vias: remaining_via_budget(drc, ctx.constraints, hot.net_id),
                };
                let res = if soft && ctx.window_soft_cross {
                    let mode = if cpu_idx % 2 == 0 {
                        SOFT_CELL_MODE
                    } else {
                        SOFT_CROSS_MODE
                    };
                    cpu_idx += 1;
                    astar_soft_blocked_exact(
                        ctx.board,
                        grid,
                        &task,
                        ctx.tap_ports,
                        sc,
                        ctx.constraints,
                        live,
                        ban,
                        vc,
                        pl,
                        0,
                        0,
                        None,
                        smd_pen,
                        Some(30_000),
                        opts,
                        mode,
                    )
                } else {
                    cpu_idx += 1;
                    astar_hard_blocked_exact(
                        ctx.board,
                        grid,
                        &task,
                        ctx.tap_ports,
                        sc,
                        ctx.constraints,
                        live,
                        ban,
                        vc,
                        pl,
                        0,
                        0,
                        None,
                        smd_pen,
                        Some(30_000),
                        opts,
                    )
                };
                let Some(p) = res else { break };
                if let Some(&(lx, ly, ll)) = p.last() {
                    let idx = grid.cell_idx(lx, ly, ll);
                    if sc.ban_stamp[idx] != ban {
                        sc.ban_stamp[idx] = ban;
                        mid_ban = Some((lx, ly, ll));
                    }
                }
                p
            };
            if !seen.insert(path.clone()) {
                continue;
            }
            inspected += 1;
            let path = splice_access(path, ctx.board, &task, ctx.tap_ports);
            let Some((segs, vias)) = path_to_geometry_ex(
                ctx.board,
                grid,
                &task,
                &path,
                ctx.tap_ports,
                Some(drc),
                &[],
                &[],
            ) else {
                continue;
            };
            match win.try_candidate(drc, &protected, &segs, &vias) {
                Candidate::Accepted => {
                    if let Some((mx, my, ml)) = mid_ban.take() {
                        sc.ban_stamp[grid.cell_idx(mx, my, ml)] = 0;
                    }
                    return true;
                }
                Candidate::Blocked => crossings.push((segs, vias)),
                Candidate::Rejected => {}
            }
        }
        if let Some((mx, my, ml)) = mid_ban.take() {
            sc.ban_stamp[grid.cell_idx(mx, my, ml)] = 0;
        }
    }

    for (segs, vias) in crossings {
        if ctx.t0.elapsed().as_millis() >= ctx.max_elapsed_ms as u128 {
            break;
        }
        let crossing = super::crossing::Crossing {
            ctx,
            hot,
            protected: &protected,
            stats: win.stats,
            scratch: sc,
            best_score: win.best,
        };
        if crossing.reroute(drc, metal.as_deref_mut(), &segs, &vias) {
            return true;
        }
    }
    false
}
