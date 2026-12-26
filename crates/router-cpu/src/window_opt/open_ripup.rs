use super::candidates::HotWindow;
use super::metal_dispatch::{collect_live_blocks, is_high_speed_net, tap_cells, within_via_budget};
use super::oracle::{evaluate_board_oracle, OracleScore};
use super::WindowOptStats;
use crate::geometry::connectivity::net_pad_components;
use crate::geometry::{
    commit_geometry, merge_collinear_segments, path_to_geometry_ex, try_commit_geometry,
};
use crate::post::is_via_in_smd_pad;
use crate::types::{RouteTask, TapPort};
use drc_check::DrcEngine;
use grid_core::{BoardIR, CompiledConstraints, NetId, RoutingGrid, SegmentIR, ViaIR};
use router_metal::{LocalWindowTask, MetalBackend};
use std::collections::HashSet;
use std::time::Instant;

fn deadline_passed(t0: Instant, max_elapsed_ms: u64) -> bool {
    t0.elapsed().as_millis() >= max_elapsed_ms as u128
}

#[allow(clippy::too_many_arguments)]
fn variant_tasks(
    window_base: usize,
    net_id: NetId,
    roi: (usize, usize, usize, usize),
    starts: Vec<(usize, usize, usize)>,
    goals: Vec<(usize, usize, usize)>,
    blocked_cells: Vec<(usize, usize, usize)>,
    blocked_vias: Vec<(usize, usize)>,
    allow_via_in_pad: bool,
    high_speed: bool,
) -> Vec<LocalWindowTask> {
    let mut out = Vec::new();
    let mut idx = 0usize;
    for &plane_floor in &[60u32, 35] {
        for &via_cost in &[55u32, 85] {
            out.push(LocalWindowTask {
                window_id: window_base + idx,
                net_id,
                roi,
                starts: starts.clone(),
                goals: goals.clone(),
                is_plane_drop: false,
                drop_layer: 0,
                layer_bias_mult: Vec::new(),
                blocked_cells: blocked_cells.clone(),
                blocked_vias: blocked_vias.clone(),
                via_cost,
                plane_layer_mult: 3,
                smd_via_pen: if allow_via_in_pad { 0 } else { 750 },
                plane_floor,
                high_speed_ref_pen: high_speed,
            });
            idx += 1;
        }
    }
    out
}

fn snap_seg(
    r_segs: &mut Vec<SegmentIR>,
    net_id: NetId,
    layer_idx: usize,
    width_nm: i64,
    a: (i64, i64),
    b: (i64, i64),
) {
    if a != b {
        r_segs.push(SegmentIR {
            net_id,
            layer_idx,
            width_nm,
            ax_nm: a.0,
            ay_nm: a.1,
            bx_nm: b.0,
            by_nm: b.1,
        });
    }
}

fn bridge_geometry(
    board: &BoardIR,
    grid: &RoutingGrid,
    orig: &SegmentIR,
    path: &[(usize, usize, usize)],
) -> Option<(Vec<SegmentIR>, Vec<ViaIR>)> {
    let (first, last) = (*path.first()?, *path.last()?);
    let mut r_segs: Vec<SegmentIR> = Vec::new();
    let mut r_vias: Vec<ViaIR> = Vec::new();
    snap_seg(
        &mut r_segs,
        orig.net_id,
        orig.layer_idx,
        orig.width_nm,
        (orig.ax_nm, orig.ay_nm),
        grid.cell_to_nm(first.0, first.1),
    );
    for w in path.windows(2) {
        let (x0, y0, l0) = w[0];
        let (x1, y1, l1) = w[1];
        if l0 != l1 {
            if board.via_defs.is_empty() {
                return None;
            }
            let via_def_idx = board
                .nets
                .iter()
                .find(|n| n.id == orig.net_id)
                .map(|n| n.via_def_idx)
                .unwrap_or(0)
                .min(board.via_defs.len() - 1);
            let vd = &board.via_defs[via_def_idx];
            let (vx, vy) = grid.cell_to_nm(x0, y0);
            r_vias.push(ViaIR {
                net_id: orig.net_id,
                x_nm: vx,
                y_nm: vy,
                diameter_nm: vd.diameter_nm,
                drill_nm: vd.drill_nm,
                via_def_idx,
                top_layer: 0,
                bottom_layer: board.num_layers().saturating_sub(1),
            });
        } else if x0 != x1 || y0 != y1 {
            let (ax, ay) = grid.cell_to_nm(x0, y0);
            let (bx, by) = grid.cell_to_nm(x1, y1);
            r_segs.push(SegmentIR {
                net_id: orig.net_id,
                layer_idx: l0,
                width_nm: orig.width_nm,
                ax_nm: ax,
                ay_nm: ay,
                bx_nm: bx,
                by_nm: by,
            });
        }
    }
    snap_seg(
        &mut r_segs,
        orig.net_id,
        orig.layer_idx,
        orig.width_nm,
        grid.cell_to_nm(last.0, last.1),
        (orig.bx_nm, orig.by_nm),
    );
    Some((merge_collinear_segments(r_segs), r_vias))
}

#[allow(clippy::too_many_arguments)]
fn reroute_blocker(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    constraints: &CompiledConstraints,
    orig: &SegmentIR,
    metal_backend: Option<&mut MetalBackend>,
    stats: &mut WindowOptStats,
    allow_via_in_pad: bool,
    t0: Instant,
    max_elapsed_ms: u64,
    window_base: usize,
) -> bool {
    if deadline_passed(t0, max_elapsed_ms) {
        return false;
    }
    let (gx_a, gy_a) = grid.nm_to_cell_clamped(orig.ax_nm, orig.ay_nm);
    let (gx_b, gy_b) = grid.nm_to_cell_clamped(orig.bx_nm, orig.by_nm);
    let start = (gx_a, gy_a, orig.layer_idx);
    let goal = (gx_b, gy_b, orig.layer_idx);
    let (cx0, cy0) = grid.nm_to_cell_clamped(
        orig.ax_nm.min(orig.bx_nm) - 2_500_000,
        orig.ay_nm.min(orig.by_nm) - 2_500_000,
    );
    let (cx1, cy1) = grid.nm_to_cell_clamped(
        orig.ax_nm.max(orig.bx_nm) + 2_500_000,
        orig.ay_nm.max(orig.by_nm) + 2_500_000,
    );
    let roi = (
        cx0.min(gx_a).min(gx_b),
        cy0.min(gy_a).min(gy_b),
        cx1.max(gx_a).max(gx_b),
        cy1.max(gy_a).max(gy_b),
    );
    let (mut blocked_cells, blocked_vias) =
        collect_live_blocks(grid, drc, roi, orig.net_id, constraints, false);
    blocked_cells.retain(|&c| c != start && c != goal);
    let batch = variant_tasks(
        window_base,
        orig.net_id,
        roi,
        vec![start],
        vec![goal],
        blocked_cells,
        blocked_vias,
        allow_via_in_pad,
        is_high_speed_net(board, orig.net_id),
    );
    let Some(metal) = metal_backend else {
        return false;
    };
    stats.metal_batches += 1;
    let tm = Instant::now();
    let res = metal.solve_local_window_batch(board, grid, &batch, 48);
    stats.metal_ms += tm.elapsed().as_secs_f64() * 1_000.0;
    let Ok(results) = res else {
        return false;
    };
    if results.iter().all(|r| r.path.is_none()) {
        return false;
    }
    for result in &results {
        if deadline_passed(t0, max_elapsed_ms) {
            return false;
        }
        let Some(path) = &result.path else { continue };
        let Some((r_segs, r_vias)) = bridge_geometry(board, grid, orig, path) else {
            continue;
        };
        if r_segs
            .iter()
            .any(|s| !constraints.is_layer_allowed(s.net_id, s.layer_idx))
        {
            continue;
        }
        if !allow_via_in_pad
            && r_vias
                .iter()
                .any(|v| is_via_in_smd_pad(board, v.x_nm, v.y_nm, v.diameter_nm))
        {
            continue;
        }
        if !within_via_budget(drc, constraints, orig.net_id, &r_vias) {
            continue;
        }
        if !try_commit_geometry(drc, &r_segs, &r_vias) {
            continue;
        }
        commit_geometry(drc, &r_segs, &r_vias);
        return true;
    }
    false
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn try_open_window_ripup(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    tap_ports: &[Vec<TapPort>],
    constraints: &CompiledConstraints,
    hot: &HotWindow,
    task: &RouteTask,
    mut metal_backend: Option<&mut MetalBackend>,
    stats: &mut WindowOptStats,
    allow_via_in_pad: bool,
    best_score: &mut OracleScore,
    t0: Instant,
    max_elapsed_ms: u64,
) -> bool {
    let starts = tap_cells(tap_ports, &hot.src_pad_ids);
    let goals = tap_cells(tap_ports, &hot.dst_pad_ids);
    if starts.is_empty() || goals.is_empty() || deadline_passed(t0, max_elapsed_ms) {
        return false;
    }
    let (blocked_cells, blocked_vias) =
        collect_live_blocks(grid, drc, hot.roi_cells, hot.net_id, constraints, true);
    let soft_batch = variant_tasks(
        hot.window_id * 16 + 8,
        hot.net_id,
        hot.roi_cells,
        starts,
        goals,
        blocked_cells,
        blocked_vias,
        allow_via_in_pad,
        is_high_speed_net(board, hot.net_id),
    );
    let Some(metal) = metal_backend.as_deref_mut() else {
        return false;
    };
    stats.metal_batches += 1;
    let tm = Instant::now();
    let res = metal.solve_local_window_batch(board, grid, &soft_batch, 48);
    stats.metal_ms += tm.elapsed().as_secs_f64() * 1_000.0;
    let Ok(results) = res else {
        return false;
    };
    if results.iter().all(|r| r.path.is_none()) {
        return false;
    }
    let protected = super::foreign::protected_nets(constraints);
    let mut seen: HashSet<Vec<(usize, usize, usize)>> = HashSet::new();
    let mut inspected = 0usize;
    for result in &results {
        if inspected >= 2 || deadline_passed(t0, max_elapsed_ms) {
            break;
        }
        let Some(path) = &result.path else { continue };
        if !seen.insert(path.clone()) {
            continue;
        }
        inspected += 1;
        let Some((segs, vias)) =
            path_to_geometry_ex(board, grid, task, path, tap_ports, Some(&*drc), &[], &[])
        else {
            continue;
        };
        if segs
            .iter()
            .any(|s| !constraints.is_layer_allowed(s.net_id, s.layer_idx))
            || (!allow_via_in_pad
                && vias
                    .iter()
                    .any(|v| is_via_in_smd_pad(board, v.x_nm, v.y_nm, v.diameter_nm)))
            || !within_via_budget(drc, constraints, hot.net_id, &vias)
        {
            continue;
        }
        let mut reject = false;
        let mut sids: Vec<usize> = Vec::new();
        let probe = |bs: Option<usize>,
                     bv: Option<usize>,
                     reject: &mut bool,
                     sids: &mut Vec<usize>,
                     drc: &DrcEngine| {
            match (bs, bv) {
                (None, None) | (None, Some(_)) | (Some(_), Some(_)) => *reject = true,
                (Some(sid), None) => {
                    if sid < drc.fixed_seg_count {
                        *reject = true;
                    } else {
                        match drc.segs.get(sid).and_then(|o| o.as_ref()) {
                            Some(s)
                                if s.net_id == 0
                                    || s.net_id == hot.net_id
                                    || protected.contains(&s.net_id) =>
                            {
                                *reject = true
                            }
                            Some(_) => sids.push(sid),
                            None => *reject = true,
                        }
                    }
                }
            }
        };
        for s in &segs {
            for (bs, bv, _) in drc.find_all_segment_conflicts(s, None) {
                probe(bs, bv, &mut reject, &mut sids, drc);
            }
        }
        for v in &vias {
            for (bs, bv, _) in drc.find_all_via_conflicts(v, None) {
                probe(bs, bv, &mut reject, &mut sids, drc);
            }
        }
        if reject {
            continue;
        }
        sids.sort_unstable();
        sids.dedup();
        if sids.is_empty() || sids.len() > 4 {
            continue;
        }
        let hot_before = net_pad_components(board, drc, hot.net_id).len();
        let mut displaced_nets: Vec<NetId> = sids
            .iter()
            .filter_map(|&sid| drc.segs.get(sid).and_then(|o| o.as_ref()).map(|s| s.net_id))
            .collect();
        displaced_nets.sort_unstable();
        displaced_nets.dedup();
        let displaced_before: Vec<(NetId, usize)> = displaced_nets
            .into_iter()
            .map(|nid| (nid, net_pad_components(board, drc, nid).len()))
            .collect();
        let pre_segs = drc.segs.len();
        let pre_vias = drc.vias.len();
        let mut removed: Vec<SegmentIR> = Vec::new();
        for &sid in &sids {
            if let Some(seg) = drc.segs.get(sid).and_then(|o| o.clone()) {
                removed.push(seg);
                drc.remove_segment(sid);
            }
        }
        if !try_commit_geometry(drc, &segs, &vias) {
            for orig in &removed {
                drc.add_segment(orig.clone());
            }
            continue;
        }
        commit_geometry(drc, &segs, &vias);
        let mut ok = true;
        for (i, orig) in removed.iter().enumerate() {
            if deadline_passed(t0, max_elapsed_ms)
                || !reroute_blocker(
                    board,
                    grid,
                    drc,
                    constraints,
                    orig,
                    metal_backend.as_deref_mut(),
                    stats,
                    allow_via_in_pad,
                    t0,
                    max_elapsed_ms,
                    hot.window_id * 64 + 16 + i * 4,
                )
            {
                ok = false;
                break;
            }
        }
        if ok && !deadline_passed(t0, max_elapsed_ms) {
            let hot_improved = net_pad_components(board, drc, hot.net_id).len() < hot_before;
            let displaced_ok = displaced_before
                .iter()
                .all(|&(nid, bc)| net_pad_components(board, drc, nid).len() <= bc);
            if hot_improved && displaced_ok {
                let cand = evaluate_board_oracle(board, drc, constraints);
                if cand.is_strictly_better(best_score) {
                    *best_score = cand;
                    return true;
                }
            }
        }
        let nsegs = drc.segs.len();
        for sid in pre_segs..nsegs {
            if drc.segs.get(sid).and_then(|o| o.as_ref()).is_some() {
                drc.remove_segment(sid);
            }
        }
        let nvias = drc.vias.len();
        for vid in pre_vias..nvias {
            if drc.vias.get(vid).and_then(|o| o.as_ref()).is_some() {
                drc.remove_via(vid);
            }
        }
        for orig in &removed {
            drc.add_segment(orig.clone());
        }
    }
    false
}
