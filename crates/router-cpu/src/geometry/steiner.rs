use crate::types::RouteTask;
use crate::types::TaskGoal;
use drc_check::DrcEngine;
use grid_core::geom::dist_pt_seg;
use grid_core::geom::dist_seg_seg;
use grid_core::pad_to_point_dist;
use grid_core::BoardIR;
use grid_core::RoutingGrid;
use grid_core::SegmentIR;
use grid_core::ViaIR;
/// Grid cells of same-net committed copper connected to the task's dst pad
/// (BFS over segments/vias touching the pad), for Steiner goal tapping.
pub(crate) fn steiner_goal_cells(
    grid: &RoutingGrid,
    board: &BoardIR,
    drc: &DrcEngine,
    task: &RouteTask,
) -> Vec<usize> {
    let dst_id = match task.goal {
        TaskGoal::Pad(id) => id,
        _ => return Vec::new(),
    };
    let dst = &board.pads[dst_id];
    let tol = 1_500.0f64;
    let seg_ids: Vec<usize> = drc
        .segs
        .iter()
        .enumerate()
        .filter_map(|(sid, o)| o.as_ref().filter(|s| s.net_id == task.net_id).map(|_| sid))
        .collect();
    let via_ids: Vec<usize> = drc
        .vias
        .iter()
        .enumerate()
        .filter_map(|(vid, o)| o.as_ref().filter(|v| v.net_id == task.net_id).map(|_| vid))
        .collect();
    let ns = seg_ids.len();
    let nv = via_ids.len();
    // Node 0 = dst pad, 1..=ns segs, ns+1.. vias.
    let seg_at = |i: usize| -> &SegmentIR { drc.segs[seg_ids[i]].as_ref().unwrap() };
    let via_at = |i: usize| -> &ViaIR { drc.vias[via_ids[i]].as_ref().unwrap() };
    let pad_touches_seg = |s: &SegmentIR| -> bool {
        if (dst.layer_mask & (1u64 << s.layer_idx)) == 0 {
            return false;
        }
        // Sample exact pad copper distance at endpoints and closest point (never coarse bound_r_nm!).
        let dx = (s.bx_nm - s.ax_nm) as f64;
        let dy = (s.by_nm - s.ay_nm) as f64;
        let l2 = dx * dx + dy * dy;
        let t = if l2 > 1.0 {
            (((dst.x_nm - s.ax_nm) as f64 * dx + (dst.y_nm - s.ay_nm) as f64 * dy) / l2)
                .clamp(0.0, 1.0)
        } else {
            0.0
        };
        let cx = (s.ax_nm as f64 + t * dx).round() as i64;
        let cy = (s.ay_nm as f64 + t * dy).round() as i64;
        let req = (s.width_nm / 2) as f64 + tol;
        pad_to_point_dist(dst, cx, cy) <= req
            || pad_to_point_dist(dst, s.ax_nm, s.ay_nm) <= req
            || pad_to_point_dist(dst, s.bx_nm, s.by_nm) <= req
    };
    let pad_touches_via = |v: &ViaIR| -> bool {
        let lo = v.top_layer.min(board.num_layers().saturating_sub(1));
        let hi = v.bottom_layer.min(board.num_layers().saturating_sub(1));
        (lo..=hi).any(|l| (dst.layer_mask & (1u64 << l)) != 0)
            && pad_to_point_dist(dst, v.x_nm, v.y_nm) <= (v.diameter_nm / 2) as f64 + tol
    };
    let mut visited = vec![false; 1 + ns + nv];
    let mut stack = vec![0usize];
    visited[0] = true;
    while let Some(node) = stack.pop() {
        for si in 0..ns {
            let nidx = 1 + si;
            if visited[nidx] {
                continue;
            }
            let s = seg_at(si);
            let touch = if node == 0 {
                pad_touches_seg(s)
            } else if node <= ns {
                let o = seg_at(node - 1);
                o.layer_idx == s.layer_idx
                    && dist_seg_seg(
                        o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm,
                    ) <= ((o.width_nm + s.width_nm) / 2) as f64 + tol
            } else {
                let v = via_at(node - 1 - ns);
                s.layer_idx >= v.top_layer.min(v.bottom_layer)
                    && s.layer_idx <= v.top_layer.max(v.bottom_layer)
                    && dist_pt_seg(v.x_nm, v.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
                        <= (v.diameter_nm / 2 + s.width_nm / 2) as f64 + tol
            };
            if touch {
                visited[nidx] = true;
                stack.push(nidx);
            }
        }
        for vi in 0..nv {
            let nidx = 1 + ns + vi;
            if visited[nidx] {
                continue;
            }
            let v = via_at(vi);
            let touch = if node == 0 {
                pad_touches_via(v)
            } else if node <= ns {
                let s = seg_at(node - 1);
                s.layer_idx >= v.top_layer.min(v.bottom_layer)
                    && s.layer_idx <= v.top_layer.max(v.bottom_layer)
                    && dist_pt_seg(v.x_nm, v.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
                        <= (v.diameter_nm / 2 + s.width_nm / 2) as f64 + tol
            } else {
                let o = via_at(node - 1 - ns);
                let overlap = !(v.bottom_layer < o.top_layer || o.bottom_layer < v.top_layer);
                overlap
                    && ((v.x_nm - o.x_nm) as f64).hypot((v.y_nm - o.y_nm) as f64)
                        <= ((v.diameter_nm + o.diameter_nm) / 2) as f64 + tol
            };
            if touch {
                visited[nidx] = true;
                stack.push(nidx);
            }
        }
    }
    let mut cells: Vec<usize> = Vec::new();
    for si in 0..ns {
        if !visited[1 + si] {
            continue;
        }
        let s = seg_at(si);
        let (ax, ay) = grid.nm_to_cell_clamped(s.ax_nm, s.ay_nm);
        let (bx, by) = grid.nm_to_cell_clamped(s.bx_nm, s.by_nm);
        let steps = ax.abs_diff(bx).max(ay.abs_diff(by)).max(1);
        for k in 0..=steps {
            let x =
                (ax as f64 + (bx as f64 - ax as f64) * (k as f64 / steps as f64)).round() as usize;
            let y =
                (ay as f64 + (by as f64 - ay as f64) * (k as f64 / steps as f64)).round() as usize;
            cells.push(grid.cell_idx(x.min(grid.width - 1), y.min(grid.height - 1), s.layer_idx));
        }
    }
    for vi in 0..nv {
        if !visited[1 + ns + vi] {
            continue;
        }
        let v = via_at(vi);
        let (cx, cy) = grid.nm_to_cell_clamped(v.x_nm, v.y_nm);
        let lo = v.top_layer.min(grid.layers.saturating_sub(1));
        let hi = v.bottom_layer.min(grid.layers.saturating_sub(1));
        for l in lo..=hi {
            cells.push(grid.cell_idx(cx, cy, l));
        }
    }
    cells.sort_unstable();
    cells.dedup();
    cells
}
