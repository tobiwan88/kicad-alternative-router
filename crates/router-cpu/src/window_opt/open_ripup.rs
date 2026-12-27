pub(crate) use super::bridge::bridge_geometry;
use super::candidates::HotWindow;
use super::metal_dispatch::{
    collect_live_blocks, is_high_speed_net, resolve_path_terminals, synth_task_for_pads, tap_cells,
};
use super::oracle::OracleScore;
use super::{WindowCtx, WindowOptStats};
use crate::geometry::{path_to_geometry_ex, try_commit_geometry};

use crate::types::AStarScratch;
use drc_check::edit::DrcTxn;
use drc_check::DrcEngine;
use grid_core::{NetId, SegmentIR, ViaIR};
use router_metal::{LocalWindowTask, MetalBackend};
use std::collections::HashSet;
use std::time::Instant;
pub(super) fn deadline_passed(t0: Instant, max_elapsed_ms: u64) -> bool {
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
                soft_cells: Vec::new(),
                soft_vias: Vec::new(),
                soft_cell_pen: 0,
                soft_via_pen: 0,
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
fn commit_reroute(
    ctx: &WindowCtx<'_>,
    txn: &mut DrcTxn<'_, '_>,
    orig: &SegmentIR,
    stats: &mut WindowOptStats,
    segs: &[SegmentIR],
    vias: &[ViaIR],
) -> bool {
    if !super::foreign::GuardCtx::from_ctx(ctx, txn.query(), orig.net_id).ok(segs, vias) {
        stats.rejects.drc_conflict += 1;
        return false;
    }
    for s in segs {
        txn.add_segment(s.clone());
    }
    for v in vias {
        let existing = txn.query().vias.iter().position(|o| {
            o.as_ref().is_some_and(|o| {
                o.net_id == v.net_id
                    && ((o.x_nm - v.x_nm) as f64).hypot((o.y_nm - v.y_nm) as f64) <= 1_000.
            })
        });
        if existing.is_none() {
            txn.add_via(v.clone());
        }
    }
    true
}
pub(super) fn reroute_blocker(
    ctx: WindowCtx<'_>,
    txn: &mut DrcTxn<'_, '_>,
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
        ..
    } = ctx;
    if deadline_passed(t0, max_elapsed_ms) {
        stats.rejects.deadline += 1;
        return false;
    }
    let (gx_a, gy_a) = grid.nm_to_cell_clamped(orig.ax_nm, orig.ay_nm);
    let (gx_b, gy_b) = grid.nm_to_cell_clamped(orig.bx_nm, orig.by_nm);
    super::chain::record_ripup_diag(txn.query(), grid, orig, (gx_a, gy_a), (gx_b, gy_b), stats);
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
    let (mut blocked_cells, blocked_vias) = if ctx.window_v2.is_some() {
        let mut r = super::raster::raster(ctx, txn.query(), roi, orig.net_id, &HashSet::new());
        r.fixed.cells.extend(r.movable.cells);
        r.fixed.vias.extend(r.movable.vias);
        r.fixed.cells.sort_unstable();
        r.fixed.cells.dedup();
        r.fixed.vias.sort_unstable();
        r.fixed.vias.dedup();
        (r.fixed.cells, r.fixed.vias)
    } else {
        collect_live_blocks(
            board,
            grid,
            txn.query(),
            roi,
            orig.net_id,
            constraints,
            false,
        )
    };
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
        let mut metal_had_path = false;
        if let Ok(results) = res {
            for result in &results {
                if deadline_passed(t0, max_elapsed_ms) {
                    stats.rejects.deadline += 1;
                    return false;
                }
                let Some(path) = &result.path else { continue };
                metal_had_path = true;
                let Some((r_segs, r_vias)) = bridge_geometry(board, grid, orig, path) else {
                    stats.rejects.conversion_failed += 1;
                    continue;
                };
                if commit_reroute(&ctx, txn, orig, stats, &r_segs, &r_vias) {
                    return true;
                }
                *stats
                    .shove_diagnostics
                    .entry("ripup_metal_drc".into())
                    .or_default() += 1;
            }
        }
        if !metal_had_path {
            *stats
                .shove_diagnostics
                .entry("ripup_metal_no_path".into())
                .or_default() += 1;
        }
    }
    if deadline_passed(t0, max_elapsed_ms) {
        stats.rejects.deadline += 1;
        return false;
    }
    let cpu = super::foreign::local_endpoint_reroute(
        board,
        grid,
        txn.query(),
        orig,
        tap_ports,
        constraints,
        scratch,
        allow_via_in_pad,
    );
    match cpu {
        Some((s, v)) => {
            if commit_reroute(&ctx, txn, orig, stats, &s, &v) {
                true
            } else {
                *stats
                    .shove_diagnostics
                    .entry("ripup_cpu_drc".into())
                    .or_default() += 1;
                false
            }
        }
        None => {
            *stats
                .shove_diagnostics
                .entry("ripup_cpu_no_path".into())
                .or_default() += 1;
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
        ..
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
        let crossing = super::crossing::Crossing {
            ctx,
            hot,
            protected: &protected,
            stats,
            scratch,
            best_score,
        };
        if crossing.reroute(drc, metal_backend.as_deref_mut(), &segs, &vias) {
            return true;
        }
    }
    false
}

pub(super) enum Candidate {
    Accepted,
    Blocked,
    Rejected,
}
impl super::v2::Window<'_> {
    pub(super) fn try_candidate(
        &mut self,
        drc: &mut DrcEngine,
        protected: &HashSet<NetId>,
        segs: &[SegmentIR],
        vias: &[ViaIR],
    ) -> Candidate {
        use crate::shove::{try_shove, Copper, ShoveEnv, ShoveLimits};
        let ctx = self.ctx;
        let net = self.hot.net_id;
        let is_diff = ctx
            .constraints
            .diff_pairs
            .iter()
            .any(|dp| dp.pos_net == net || dp.neg_net == net);
        if is_diff || (self.hot.kind != "open" && protected.contains(&net)) {
            self.stats.rejects.oracle_rejected += 1;
            return Candidate::Rejected;
        }
        let env = ShoveEnv {
            board: ctx.board,
            constraints: ctx.constraints,
            protected_nets: protected,
            allow_via_in_pad: ctx.allow_via_in_pad,
        };
        let (ns, nv) = (drc.segs.len(), drc.vias.len());
        let mut txn = DrcTxn::begin(drc);
        if !try_commit_geometry(txn.query(), segs, vias) {
            let intruder: Vec<_> = segs
                .iter()
                .cloned()
                .map(Copper::Segment)
                .chain(vias.iter().cloned().map(Copper::Via))
                .collect();
            if self.hot.kind != "open" {
                return Candidate::Blocked;
            }
            let limits = ShoveLimits {
                alternate_bend: ctx.alternate_bend,
                ..Default::default()
            };
            if let Err(reason) = try_shove(&mut txn, &env, &intruder, &limits) {
                *self
                    .stats
                    .shove_diagnostics
                    .entry(format!("failed_{reason:?}"))
                    .or_default() += 1;
                return Candidate::Blocked;
            }
        }
        if !super::foreign::GuardCtx::from_ctx(&ctx, txn.query(), net).ok(segs, vias) {
            self.stats.rejects.drc_conflict += 1;
            return Candidate::Rejected;
        }
        for s in segs {
            txn.add_segment(s.clone());
        }
        for v in vias {
            if !txn.query().vias.iter().flatten().any(|o| {
                o.net_id == net
                    && ((o.x_nm - v.x_nm) as f64).hypot((o.y_nm - v.y_nm) as f64) <= 1000.
            }) {
                txn.add_via(v.clone());
            }
        }
        // DrcTxn appends every replacement, including cascaded moves.
        let d = txn.query();
        let mut touched = HashSet::from([net]);
        touched.extend(d.segs[ns..].iter().flatten().map(|s| s.net_id));
        touched.extend(d.vias[nv..].iter().flatten().map(|v| v.net_id));
        if !self.cache.accept(
            ctx.board,
            d,
            touched,
            (self.hot.kind == "open").then_some(net),
            self.best,
        ) {
            self.stats.rejects.oracle_rejected += 1;
            return Candidate::Rejected;
        }
        txn.commit();
        Candidate::Accepted
    }
}
