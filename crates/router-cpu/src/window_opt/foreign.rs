use super::candidates::HotWindow;
use super::oracle::{evaluate_board_oracle, OracleScore};
use crate::geometry::{commit_geometry, try_commit_geometry};
use crate::pipeline::ripup::{route_task_drc_clean, stamp_committed_into_dyn};
use crate::post::is_via_in_smd_pad;
use crate::types::{AStarScratch, RouteTask, TapPort, TaskGoal};
use drc_check::DrcEngine;
use grid_core::geom::point_in_polygon;
use grid_core::{BoardIR, CompiledConstraints, NetId, RoutingGrid, SegmentIR};
use std::collections::HashSet;
use std::time::Instant;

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
    let mut scored: Vec<(f64, SegmentIR)> = Vec::new();
    for seg in drc.segs[drc.fixed_seg_count..].iter().flatten() {
        if seg.net_id == hot.net_id
            || seg.net_id == 0
            || protected.contains(&seg.net_id)
            || !intersects_roi(seg, roi)
        {
            continue;
        }
        let (mx, my) = ((seg.ax_nm + seg.bx_nm) / 2, (seg.ay_nm + seg.by_nm) / 2);
        let key = if hot.kind == "plane_cut" {
            if !on_inner_plane(board, seg) {
                continue;
            }
            -seg_len(seg)
        } else {
            match pad_xy {
                Some((px, py)) => ((mx - px) as f64).hypot((my - py) as f64),
                None => seg_len(seg),
            }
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

fn via_budget_ok(
    drc: &DrcEngine,
    constraints: &CompiledConstraints,
    task: &RouteTask,
    vias: &[grid_core::ViaIR],
) -> bool {
    let Some(max_vias) = constraints.for_net(task.net_id).and_then(|nc| nc.max_vias) else {
        return true;
    };
    let used = drc.vias[drc.fixed_via_count..]
        .iter()
        .flatten()
        .filter(|v| v.net_id == task.net_id)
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
    let cands = candidates(board, grid, drc, hot, constraints);
    if cands.is_empty() {
        return false;
    }
    let sizes: Vec<usize> = if cands.len() > 1 { vec![1, 2] } else { vec![1] };
    for &n in &sizes {
        if t0.elapsed().as_millis() >= max_elapsed_ms as u128 {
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
                ok = false;
                break;
            }
            if !remove_geometry(drc, orig) {
                ok = false;
                break;
            }
            removed.push(orig.clone());
            let Some(task) = replacement_task(board, orig) else {
                ok = false;
                break;
            };
            stamp_committed_into_dyn(grid, board, drc, &task, scratch, 0);
            let smd_pen = if allow_via_in_pad { 0 } else { 750 };
            let routed = route_task_drc_clean(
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
            );
            let Some((segs, vias, _)) = routed else {
                ok = false;
                break;
            };
            if segs
                .iter()
                .any(|s| !constraints.is_layer_allowed(s.net_id, s.layer_idx))
                || (!allow_via_in_pad
                    && vias
                        .iter()
                        .any(|v| is_via_in_smd_pad(board, v.x_nm, v.y_nm, v.diameter_nm)))
                || !via_budget_ok(drc, constraints, &task, &vias)
                || !try_commit_geometry(drc, &segs, &vias)
            {
                ok = false;
                break;
            }
            committed.push(commit_geometry(drc, &segs, &vias));
        }
        if ok {
            let cand = evaluate_board_oracle(board, drc, constraints);
            if cand.is_strictly_better(best_score) {
                *best_score = cand;
                return true;
            }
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
