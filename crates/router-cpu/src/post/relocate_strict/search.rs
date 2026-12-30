use super::StrictRelocateCtx;
use crate::{
    geometry::connectivity::{ContactMode, NetPartition},
    pipeline::{
        retry::mask::exclude_smd_pad_vias,
        ripup::{route_task_drc_clean_seeded, stamp_committed_into_dyn},
    },
    plane::{PlaneGuard, PourUpdates},
    post::{
        is_via_in_smd_pad,
        via_guard::{
            add_unique_vias, is_through_via_def, validate_candidate_copper, CandidatePolicy,
            PadViaPolicy,
        },
    },
    search::{committed_pad_exit_stems, remaining_via_budget},
    tasks::build_pad_tap_ports,
    types::{AStarScratch, GridPath, RouteTask, TapPort, TaskGoal},
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{BoardIR, NetId, RoutingGrid, SegmentIR, ViaIR};
use std::collections::BTreeSet;

pub(super) type Cand = (Vec<SegmentIR>, Vec<ViaIR>, GridPath);

pub(super) struct AcceptReq<'a> {
    pub task: &'a RouteTask,
    pub old_vip: usize,
    pub before: &'a NetPartition,
    pub removed_segs: &'a [SegmentIR],
    pub removed_vias: &'a [ViaIR],
    pub pg: &'a PlaneGuard,
}

pub(crate) fn mark_smd_dead_access(
    board: &BoardIR,
    grid: &RoutingGrid,
    task: &RouteTask,
    tap_ports: &[Vec<TapPort>],
    sc: &mut AStarScratch,
) {
    sc.dead_access.clear();
    let dst = match task.goal {
        TaskGoal::Pad(p) => Some(p),
        TaskGoal::PlaneDrop { .. } => None,
    };
    for pid in std::iter::once(task.src_pad_id).chain(dst) {
        for p in tap_ports.get(pid).into_iter().flatten() {
            let Some(a) = p.access.as_deref() else {
                continue;
            };
            let v = &a.geom.via;
            if is_via_in_smd_pad(board, v.x_nm, v.y_nm, v.diameter_nm) {
                sc.dead_access.insert(grid.cell_idx(p.gx, p.gy, p.layer));
            }
        }
    }
}

pub(super) fn route_strict_seeded(
    ctx: &StrictRelocateCtx<'_>,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    task: &RouteTask,
    tap_ports: &[Vec<TapPort>],
    scratch: &mut AStarScratch,
    fast_mode: bool,
) -> Option<Cand> {
    let stems = committed_pad_exit_stems(ctx.board, grid, drc, task.src_pad_id, task.net_id);
    let rem = remaining_via_budget(drc, ctx.constraints, task.net_id);
    route_task_drc_clean_seeded(
        ctx.board,
        grid,
        drc,
        task,
        tap_ports,
        scratch,
        ctx.constraints,
        ctx.via_cost,
        ctx.plane_layer_mult,
        4,
        0,
        None,
        1500,
        fast_mode,
        &stems,
        rem,
        true,
        None,
    )
}

pub(super) fn affected_plane_nets(
    board: &BoardIR,
    net_id: NetId,
    removed_segs: &[SegmentIR],
    removed_vias: &[ViaIR],
    cand_segs: &[SegmentIR],
    cand_vias: &[ViaIR],
) -> BTreeSet<NetId> {
    let mut nets = BTreeSet::new();
    nets.insert(net_id);
    let (mut x0, mut y0, mut x1, mut y1) = (i64::MAX, i64::MAX, i64::MIN, i64::MIN);
    let (mut max_seg_hw, mut max_via_r, mut max_drill_r) = (0i64, 0i64, 0i64);
    for s in removed_segs.iter().chain(cand_segs) {
        x0 = x0.min(s.ax_nm.min(s.bx_nm));
        x1 = x1.max(s.ax_nm.max(s.bx_nm));
        y0 = y0.min(s.ay_nm.min(s.by_nm));
        y1 = y1.max(s.ay_nm.max(s.by_nm));
        max_seg_hw = max_seg_hw.max(s.width_nm / 2);
    }
    for v in removed_vias.iter().chain(cand_vias) {
        x0 = x0.min(v.x_nm);
        x1 = x1.max(v.x_nm);
        y0 = y0.min(v.y_nm);
        y1 = y1.max(v.y_nm);
        max_via_r = max_via_r.max(v.diameter_nm / 2);
        max_drill_r = max_drill_r.max(v.drill_nm / 2);
    }
    if x0 > x1 || y0 > y1 {
        return nets;
    }
    let max_hw = max_seg_hw.max(max_via_r);
    for p in &board.planes {
        if p.net_id == 0 || nets.contains(&p.net_id) {
            continue;
        }
        let clr = board
            .pair_clearance_nm(p.net_id, net_id)
            .max(p.clearance_nm);
        let pitch_half = crate::plane::raster_pitch(p) / 2 + 1;
        let max_spoke_w = board
            .pads
            .iter()
            .filter(|pad| {
                pad.net_id == p.net_id
                    && p.layer_idx < u64::BITS as usize
                    && (pad.layer_mask & (1u64 << p.layer_idx)) != 0
            })
            .fold(p.thermal_bridge_width_nm.max(200_000), |acc, pad| {
                acc.max(board.pad_thermal(pad).thermal_bridge_width_nm.unwrap_or(0))
            });
        let raster_m = clr
            .saturating_add(max_hw)
            .max(
                board
                    .rules
                    .min_hole_clearance_nm
                    .saturating_add(max_drill_r),
            )
            .saturating_add(pitch_half);
        let spoke_m = clr
            .saturating_add(max_hw)
            .saturating_add(max_spoke_w / 2 + 1);
        let margin = raster_m.max(spoke_m);
        let (bx0, by0, bx1, by1) = (
            x0.saturating_sub(margin),
            y0.saturating_sub(margin),
            x1.saturating_add(margin),
            y1.saturating_add(margin),
        );
        if !(p.bbox_nm.2 < bx0 || p.bbox_nm.0 > bx1 || p.bbox_nm.3 < by0 || p.bbox_nm.1 > by1) {
            nets.insert(p.net_id);
        }
    }
    nets
}

pub(super) fn accept_candidate(
    ctx: &StrictRelocateCtx<'_>,
    drc: &mut DrcEngine,
    req: &AcceptReq<'_>,
    cand: &Cand,
) -> Option<PourUpdates> {
    let b = ctx.board;
    let new_vip = cand
        .1
        .iter()
        .filter(|v| is_via_in_smd_pad(b, v.x_nm, v.y_nm, v.diameter_nm))
        .count();
    if new_vip >= req.old_vip || cand.1.iter().any(|v| !is_through_via_def(b, v.via_def_idx)) {
        return None;
    }
    let pol = CandidatePolicy {
        pad_via: PadViaPolicy::Allow,
        allow_existing_via_reuse: true,
        count_fixed_vias_in_budget: true,
    };
    let mut tx = DrcTxn::begin(drc);
    validate_candidate_copper(
        b,
        ctx.constraints,
        tx.query(),
        req.task.net_id,
        &cand.0,
        &cand.1,
        pol,
    )
    .ok()?;
    for s in &cand.0 {
        tx.add_segment(s.clone());
    }
    add_unique_vias(&mut tx, &cand.1);
    let after = NetPartition::of(b, tx.query(), req.task.net_id, ContactMode::Exact);
    if !after.preserves(req.before) || after.len() > req.before.len() {
        return None;
    }
    let affected = affected_plane_nets(
        b,
        req.task.net_id,
        req.removed_segs,
        req.removed_vias,
        &cand.0,
        &cand.1,
    );
    req.pg.check_and_prepare(b, tx.query(), &affected).ok()
}

pub(super) fn try_fine_roi(
    ctx: &StrictRelocateCtx<'_>,
    drc: &mut DrcEngine,
    req: &AcceptReq<'_>,
) -> Option<(Cand, PourUpdates)> {
    let b = ctx.board;
    let src = &b.pads[req.task.src_pad_id];
    let (dst, pad_m) = match req.task.goal {
        TaskGoal::Pad(d) => {
            let p = &b.pads[d];
            if (p.x_nm - src.x_nm).abs().max((p.y_nm - src.y_nm).abs()) > 12_000_000 {
                return None;
            }
            (Some(p), 2_000_000i64)
        }
        TaskGoal::PlaneDrop { .. } => (None, 1_500_000i64),
    };
    let x0 = dst
        .map_or(src.x_nm, |p| src.x_nm.min(p.x_nm))
        .checked_sub(pad_m)?;
    let x1 = dst
        .map_or(src.x_nm, |p| src.x_nm.max(p.x_nm))
        .checked_add(pad_m)?;
    let y0 = dst
        .map_or(src.y_nm, |p| src.y_nm.min(p.y_nm))
        .checked_sub(pad_m)?;
    let y1 = dst
        .map_or(src.y_nm, |p| src.y_nm.max(p.y_nm))
        .checked_add(pad_m)?;
    let dst_id = match req.task.goal {
        TaskGoal::Pad(d) => Some(d),
        TaskGoal::PlaneDrop { .. } => None,
    };
    for pitch in [75_000i64, 50_000] {
        let (Some(w), Some(h)) = (
            usize::try_from((x1 - x0) / pitch + 2).ok(),
            usize::try_from((y1 - y0) / pitch + 2).ok(),
        ) else {
            continue;
        };
        let Some(mut roi) = RoutingGrid::build_roi(b, (x0, y0), pitch, w, h, 180_000) else {
            continue;
        };
        exclude_smd_pad_vias(b, &mut roi, req.task.via_dia_nm);
        let mut taps = vec![Vec::new(); b.pads.len()];
        for pid in std::iter::once(req.task.src_pad_id).chain(dst_id) {
            taps[pid] = build_pad_tap_ports(b, &roi, drc, &b.pads[pid], false);
        }
        if taps[req.task.src_pad_id].is_empty() || dst_id.is_some_and(|d| taps[d].is_empty()) {
            continue;
        }
        let mut sc = AStarScratch::new(roi.total_cells(), roi.width * roi.height);
        (sc.exact_stamps, sc.strict_boundary, sc.release_start) = (true, true, true);
        mark_smd_dead_access(b, &roi, req.task, &taps, &mut sc);
        stamp_committed_into_dyn(&roi, b, drc, req.task, &mut sc, 0);
        let Some(cand) = route_strict_seeded(ctx, &roi, drc, req.task, &taps, &mut sc, true) else {
            continue;
        };
        if let Some(updates) = accept_candidate(ctx, drc, req, &cand) {
            return Some((cand, updates));
        }
    }
    None
}
