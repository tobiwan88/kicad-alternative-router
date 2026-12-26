use super::candidates::HotWindow;
use super::metal_dispatch::{
    collect_live_blocks, is_high_speed_net, resolve_path_terminals, synth_task_for_pads, tap_cells,
    within_via_budget,
};
use super::oracle::{evaluate_board_oracle, OracleScore};
use super::{WindowCtx, WindowOptStats};
use crate::geometry::connectivity::net_pad_components;
use crate::geometry::{
    commit_geometry, merge_collinear_segments, path_to_geometry_ex, try_commit_geometry,
};
use crate::post::is_via_in_smd_pad;
use crate::types::AStarScratch;
use drc_check::DrcEngine;
use grid_core::{BoardIR, NetId, RoutingGrid, SegmentIR, ViaIR};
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
pub(crate) fn bridge_geometry(
    board: &BoardIR,
    grid: &RoutingGrid,
    orig: &SegmentIR,
    path: &[(usize, usize, usize)],
) -> Option<(Vec<SegmentIR>, Vec<ViaIR>)> {
    let (first, last) = (*path.first()?, *path.last()?);
    let (gx_a, gy_a) = grid.nm_to_cell_clamped(orig.ax_nm, orig.ay_nm);
    let (gx_b, gy_b) = grid.nm_to_cell_clamped(orig.bx_nm, orig.by_nm);
    if first != (gx_a, gy_a, orig.layer_idx) || last != (gx_b, gy_b, orig.layer_idx) {
        return None;
    }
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
fn commit_reroute(
    ctx: &WindowCtx<'_>,
    drc: &mut DrcEngine,
    orig: &SegmentIR,
    stats: &mut WindowOptStats,
    segs: &[SegmentIR],
    vias: &[ViaIR],
) -> bool {
    if !super::foreign::GuardCtx::from_ctx(ctx, drc, orig.net_id).ok(segs, vias) {
        stats.rejects.drc_conflict += 1;
        return false;
    }
    commit_geometry(drc, segs, vias);
    true
}
fn reroute_blocker(
    ctx: WindowCtx<'_>,
    drc: &mut DrcEngine,
    orig: &SegmentIR,
    metal_backend: Option<&mut MetalBackend>,
    stats: &mut WindowOptStats,
    scratch: &mut AStarScratch,
    window_base: usize,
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
    if deadline_passed(t0, max_elapsed_ms) {
        stats.rejects.deadline += 1;
        return false;
    }
    let (gx_a, gy_a) = grid.nm_to_cell_clamped(orig.ax_nm, orig.ay_nm);
    let (gx_b, gy_b) = grid.nm_to_cell_clamped(orig.bx_nm, orig.by_nm);
    let start = (gx_a, gy_a, orig.layer_idx);
    let goal = (gx_b, gy_b, orig.layer_idx);
    let (xlo, xhi) = (orig.ax_nm.min(orig.bx_nm), orig.ax_nm.max(orig.bx_nm));
    let (ylo, yhi) = (orig.ay_nm.min(orig.by_nm), orig.ay_nm.max(orig.by_nm));
    let (cx0, cy0) = grid.nm_to_cell_clamped(xlo - 2_500_000, ylo - 2_500_000);
    let (cx1, cy1) = grid.nm_to_cell_clamped(xhi + 2_500_000, yhi + 2_500_000);
    let roi = (
        cx0.min(gx_a).min(gx_b),
        cy0.min(gy_a).min(gy_b),
        cx1.max(gx_a).max(gx_b),
        cy1.max(gy_a).max(gy_b),
    );
    let (mut blocked_cells, blocked_vias) =
        collect_live_blocks(board, grid, drc, roi, orig.net_id, constraints, false);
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
    if let Some(metal) = metal_backend {
        stats.metal_batches += 1;
        let tm = Instant::now();
        let res = metal.solve_local_window_batch(board, grid, &batch, 48);
        stats.metal_ms += tm.elapsed().as_secs_f64() * 1_000.0;
        if let Ok(results) = res {
            for result in &results {
                if deadline_passed(t0, max_elapsed_ms) {
                    stats.rejects.deadline += 1;
                    return false;
                }
                let Some(path) = &result.path else { continue };
                let Some((r_segs, r_vias)) = bridge_geometry(board, grid, orig, path) else {
                    stats.rejects.conversion_failed += 1;
                    continue;
                };
                if commit_reroute(&ctx, drc, orig, stats, &r_segs, &r_vias) {
                    return true;
                }
            }
        }
    }
    if deadline_passed(t0, max_elapsed_ms) {
        stats.rejects.deadline += 1;
        return false;
    }
    let cpu = super::foreign::local_endpoint_reroute(
        board,
        grid,
        drc,
        orig,
        tap_ports,
        constraints,
        scratch,
        allow_via_in_pad,
    );
    match cpu {
        Some((s, v)) => commit_reroute(&ctx, drc, orig, stats, &s, &v),
        None => {
            stats.rejects.no_path += 1;
            false
        }
    }
}
pub(crate) fn try_open_window_ripup(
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
    let starts = tap_cells(tap_ports, &hot.src_pad_ids);
    let goals = tap_cells(tap_ports, &hot.dst_pad_ids);
    if starts.is_empty() || goals.is_empty() {
        stats.rejects.no_terminal += 1;
        return false;
    }
    if deadline_passed(t0, max_elapsed_ms) {
        stats.rejects.deadline += 1;
        return false;
    }
    let (blocked_cells, blocked_vias) = collect_live_blocks(
        board,
        grid,
        drc,
        hot.roi_cells,
        hot.net_id,
        constraints,
        true,
    );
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
        stats.rejects.no_path += 1;
        return false;
    };
    stats.metal_batches += 1;
    let tm = Instant::now();
    let res = metal.solve_local_window_batch(board, grid, &soft_batch, 48);
    stats.metal_ms += tm.elapsed().as_secs_f64() * 1_000.0;
    let Ok(results) = res else {
        stats.rejects.no_path += 1;
        return false;
    };
    if results.iter().all(|r| r.path.is_none()) {
        stats.rejects.no_path += 1;
        return false;
    }
    let goal_cells: Vec<usize> = tap_cells(tap_ports, &hot.dst_pad_ids)
        .iter()
        .map(|&(a, b, l)| grid.cell_idx(a, b, l))
        .collect();
    let protected = super::foreign::protected_nets(constraints);
    let mut seen: HashSet<Vec<(usize, usize, usize)>> = HashSet::new();
    let mut inspected = 0usize;
    for result in &results {
        if inspected >= 2 {
            break;
        }
        if deadline_passed(t0, max_elapsed_ms) {
            stats.rejects.deadline += 1;
            break;
        }
        let Some(path) = &result.path else { continue };
        if !seen.insert(path.clone()) {
            continue;
        }
        inspected += 1;
        let resolved = resolve_path_terminals(board, grid, tap_ports, hot, path)
            .and_then(|(a, b)| synth_task_for_pads(board, hot.net_id, a, b));
        let Some(win_task) = resolved else {
            stats.rejects.no_terminal += 1;
            continue;
        };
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
        if segs
            .iter()
            .any(|s| !constraints.is_layer_allowed(s.net_id, s.layer_idx))
            || (!allow_via_in_pad
                && vias
                    .iter()
                    .any(|v| is_via_in_smd_pad(board, v.x_nm, v.y_nm, v.diameter_nm)))
            || !within_via_budget(drc, constraints, hot.net_id, &vias)
        {
            stats.rejects.drc_conflict += 1;
            continue;
        }
        let (mut drc_conflict, mut via_conflict) = (false, false);
        let mut sids: Vec<usize> = Vec::new();
        let probe = |bs: Option<usize>,
                     bv: Option<usize>,
                     dc: &mut bool,
                     vc: &mut bool,
                     sids: &mut Vec<usize>,
                     drc: &DrcEngine| {
            match (bs, bv) {
                (None, None) => *dc = true,
                (None, Some(_)) | (Some(_), Some(_)) => *vc = true,
                (Some(sid), None)
                    if sid >= drc.fixed_seg_count
                        && matches!(drc.segs.get(sid).and_then(|o| o.as_ref()), Some(s) if s.net_id != 0 && s.net_id != hot.net_id && !protected.contains(&s.net_id)) =>
                {
                    sids.push(sid)
                }
                (Some(_), None) => *dc = true,
            }
        };
        for s in &segs {
            for (bs, bv, _) in drc.find_all_segment_conflicts(s, None) {
                probe(bs, bv, &mut drc_conflict, &mut via_conflict, &mut sids, drc);
            }
        }
        for v in &vias {
            for (bs, bv, _) in drc.find_all_via_conflicts(v, None) {
                probe(bs, bv, &mut drc_conflict, &mut via_conflict, &mut sids, drc);
            }
        }
        if drc_conflict {
            stats.rejects.drc_conflict += 1;
        }
        if via_conflict {
            stats.rejects.via_blocker += 1;
        }
        if drc_conflict || via_conflict {
            continue;
        }
        sids.sort_unstable();
        sids.dedup();
        if sids.is_empty() || sids.len() > 4 {
            stats.rejects.blocker_limit += 1;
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
        let (pre_segs, pre_vias) = (drc.segs.len(), drc.vias.len());
        let mut removed: Vec<SegmentIR> = Vec::new();
        for &sid in &sids {
            if let Some(seg) = drc.segs.get(sid).and_then(|o| o.clone()) {
                removed.push(seg);
                drc.remove_segment(sid);
            }
        }
        if !try_commit_geometry(drc, &segs, &vias) {
            stats.rejects.drc_conflict += 1;
            for orig in &removed {
                drc.add_segment(orig.clone());
            }
            continue;
        }
        commit_geometry(drc, &segs, &vias);
        let mut ok = true;
        for (i, orig) in removed.iter().enumerate() {
            if deadline_passed(t0, max_elapsed_ms) {
                stats.rejects.deadline += 1;
                ok = false;
                break;
            }
            let wb = hot.window_id * 64 + 16 + i * 4;
            if !reroute_blocker(
                ctx,
                drc,
                orig,
                metal_backend.as_deref_mut(),
                stats,
                scratch,
                wb,
            ) {
                stats.rejects.ripup_failed += 1;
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
            stats.rejects.oracle_rejected += 1;
        }
        for sid in pre_segs..drc.segs.len() {
            if drc.segs[sid].is_some() {
                drc.remove_segment(sid);
            }
        }
        for vid in pre_vias..drc.vias.len() {
            if drc.vias[vid].is_some() {
                drc.remove_via(vid);
            }
        }
        for orig in &removed {
            drc.add_segment(orig.clone());
        }
    }
    false
}
