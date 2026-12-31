use super::mask;
use crate::{
    config::RouterConfig,
    geometry::connectivity::{ContactMode, NetPartition},
    plane::PlaneGuard,
    post::via_guard::{
        is_through_via_def, validate_candidate_copper, CandidatePolicy, PadViaPolicy,
    },
    tasks::build_pad_tap_ports,
    types::{AStarScratch, RouteTask, TapPort},
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{BoardIR, CompiledConstraints, NetId, RoutingGrid, SegmentIR, ViaIR};

pub(crate) struct LocalRouteCtx<'a> {
    pub board: &'a BoardIR,
    pub cfg: &'a RouterConfig,
    pub constraints: &'a CompiledConstraints,
    pub via_cost: u32,
    pub main: Option<(&'a RoutingGrid, &'a [Vec<TapPort>])>,
}

pub(crate) type LocalRouteOut = Result<(Vec<SegmentIR>, Vec<ViaIR>), (&'static str, usize)>;

#[derive(Clone, Copy)]
enum ViaMask {
    None,
    OwnPad,
    SmdPad,
}

struct RoiQuery<'a> {
    dst: usize,
    pitch: i64,
    via_mask: ViaMask,
    fast: bool,
    avoid: &'a [mask::AvoidZone],
}

fn search_local_roi_inner(
    ctx: &LocalRouteCtx<'_>,
    d: &mut DrcEngine,
    t: &RouteTask,
    q: RoiQuery<'_>,
    status: &mut String,
) -> LocalRouteOut {
    let RoiQuery {
        dst,
        pitch,
        via_mask,
        fast,
        avoid,
    } = q;
    let b = ctx.board;
    let (a, z, margin) = (&b.pads[t.src_pad_id], &b.pads[dst], 4_000_000);
    let dim = |x: i64, y: i64| {
        usize::try_from(x.abs_diff(y).checked_add(2 * margin)? / pitch as u64 + 2).ok()
    };
    let origin = (
        a.x_nm
            .min(z.x_nm)
            .checked_sub(margin as i64)
            .ok_or(("bounds", 0))?,
        a.y_nm
            .min(z.y_nm)
            .checked_sub(margin as i64)
            .ok_or(("bounds", 0))?,
    );
    let mut grid = RoutingGrid::build_roi(
        b,
        origin,
        pitch,
        dim(a.x_nm, z.x_nm).ok_or(("bounds", 0))?,
        dim(a.y_nm, z.y_nm).ok_or(("bounds", 0))?,
        1_200_000,
    )
    .ok_or(("grid_limit", 0))?;
    if t.via_dia_nm > 0 {
        match via_mask {
            ViaMask::OwnPad => mask::exclude_pad_vias(b, &mut grid, t.net_id, t.via_dia_nm),
            ViaMask::SmdPad => {
                mask::exclude_smd_pad_vias(b, &mut grid, t.via_dia_nm);
                if ctx.cfg.phase6.qfn_repair {
                    mask::exclude_pad_vias(b, &mut grid, t.net_id, t.via_dia_nm);
                }
            }
            ViaMask::None => {}
        }
    }
    if !avoid.is_empty() {
        mask::apply_avoid_zones(b, &mut grid, [t.src_pad_id, dst], avoid);
    }
    let mut taps = vec![Vec::new(); b.pads.len()];
    for pid in [t.src_pad_id, dst] {
        taps[pid] = build_pad_tap_ports(b, &grid, d, &b.pads[pid], false);
        if fast && ctx.cfg.phase6.qfn_repair {
            super::axial::append(&grid, d, t, &b.pads[pid], &mut taps[pid]);
        }
    }
    *status = format!("ports={}/{}", taps[t.src_pad_id].len(), taps[dst].len());
    if taps[t.src_pad_id].is_empty() || taps[dst].is_empty() {
        return Err(("no_ports", 0));
    }
    let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    let stamps = ctx.cfg.phase6.stamps();
    scratch.exact_stamps = stamps.radii;
    scratch.strict_boundary = stamps.boundary;
    scratch.release_start = stamps.start;
    let pen = crate::search::smd_pen_for_round(ctx.cfg.allow_via_in_pad, 8);
    let route = super::super::repair::route_attempt(
        b,
        &grid,
        d,
        t,
        &taps,
        &mut scratch,
        ctx.constraints,
        ctx.cfg,
        ctx.via_cost,
        2,
        8,
        0,
        0,
        pen,
        fast,
        0,
        None,
    );
    let Some((segments, vias, _)) = route else {
        let g = scratch.gen;
        let visited = scratch
            .closed_gen
            .iter()
            .filter(|&&v| v != 0 && v == g)
            .count();
        status.push_str(&format!(" closed={visited}"));
        return Err(("search_or_drc", visited));
    };
    Ok((segments, vias))
}

pub(crate) fn search_local_roi(
    ctx: &LocalRouteCtx<'_>,
    d: &mut DrcEngine,
    t: &RouteTask,
    dst: usize,
    pitch: i64,
    mask_pad_vias: bool,
    status: &mut String,
) -> Result<(Vec<SegmentIR>, Vec<ViaIR>), &'static str> {
    let q = RoiQuery {
        dst,
        pitch,
        via_mask: if mask_pad_vias {
            ViaMask::OwnPad
        } else {
            ViaMask::None
        },
        fast: false,
        avoid: &[],
    };
    search_local_roi_inner(ctx, d, t, q, status).map_err(|(e, _)| e)
}

pub(crate) fn search_local_roi_fast(
    ctx: &LocalRouteCtx<'_>,
    d: &mut DrcEngine,
    t: &RouteTask,
    dst: usize,
    pitch: i64,
    mask_pad_vias: bool,
    avoid: &[mask::AvoidZone],
) -> LocalRouteOut {
    let mut status = String::new();
    let q = RoiQuery {
        dst,
        pitch,
        via_mask: if mask_pad_vias {
            ViaMask::SmdPad
        } else {
            ViaMask::None
        },
        fast: true,
        avoid,
    };
    search_local_roi_inner(ctx, d, t, q, &mut status)
}

pub(crate) fn search_main_grid(
    ctx: &LocalRouteCtx<'_>,
    d: &mut DrcEngine,
    t: &RouteTask,
    fast: bool,
    scratch_slot: &mut Option<AStarScratch>,
) -> LocalRouteOut {
    let Some((grid, taps)) = ctx.main else {
        return Err(("no_main", 0));
    };
    let (total, plane) = (grid.total_cells(), grid.width * grid.height);
    if scratch_slot
        .as_ref()
        .is_none_or(|s| s.closed_gen.len() != total || s.dyn_via_stamp.len() != plane)
    {
        *scratch_slot = Some(AStarScratch::new(total, plane));
    }
    let Some(scratch) = scratch_slot.as_mut() else {
        return Err(("no_main", 0));
    };
    scratch.steiner_goal_pads.clear();
    scratch.steiner_goals.clear();
    scratch.dead_access.clear();
    let stamps = ctx.cfg.phase6.stamps();
    scratch.exact_stamps = stamps.radii;
    scratch.strict_boundary = stamps.boundary;
    scratch.release_start = stamps.start;
    let pen = crate::search::smd_pen_for_round(ctx.cfg.allow_via_in_pad, 8);
    let prev_gen = scratch.gen;
    let route = super::super::repair::route_attempt(
        ctx.board,
        grid,
        d,
        t,
        taps,
        scratch,
        ctx.constraints,
        ctx.cfg,
        ctx.via_cost,
        2,
        8,
        2,
        0,
        pen,
        fast,
        0,
        None,
    );
    let Some((segments, vias, _)) = route else {
        let g = scratch.gen;
        let visited = if g == prev_gen {
            0
        } else {
            scratch
                .closed_gen
                .iter()
                .filter(|&&v| v != 0 && v == g)
                .count()
        };
        return Err(("search_or_drc", visited));
    };
    Ok((segments, vias))
}

pub(super) struct CommitCandidate {
    pub net_id: NetId,
    pub pitch: i64,
    pub segments: Vec<SegmentIR>,
    pub vias: Vec<ViaIR>,
}

pub(super) fn commit_traced(
    ctx: &LocalRouteCtx<'_>,
    d: &mut DrcEngine,
    cand: CommitCandidate,
    status: &mut String,
    trace: Option<&mut Option<crate::plane::trial::Trial>>,
) -> Result<(), &'static str> {
    let b = ctx.board;
    let start = (d.segs.len(), d.vias.len());
    let guard = PlaneGuard::capture_with(b, d, ctx.cfg.phase6.plane_guard_mode());
    let policy = CandidatePolicy {
        pad_via: if ctx.cfg.allow_via_in_pad {
            PadViaPolicy::Allow
        } else {
            PadViaPolicy::ForbidOwnPad
        },
        allow_existing_via_reuse: false,
        count_fixed_vias_in_budget: true,
    };
    let mut tx = DrcTxn::begin(d);
    if cand
        .vias
        .iter()
        .any(|v| !is_through_via_def(b, v.via_def_idx))
    {
        return Err("span");
    }
    validate_candidate_copper(
        b,
        ctx.constraints,
        tx.query(),
        cand.net_id,
        &cand.segments,
        &cand.vias,
        policy,
    )?;
    for s in cand.segments {
        tx.add_segment(s);
    }
    for v in cand.vias {
        tx.add_via(v);
    }
    if NetPartition::of(b, tx.query(), cand.net_id, ContactMode::Exact).len() != 1 {
        return Err("disconnected");
    }
    if let Some(reason) = guard.regression(b, tx.query()) {
        status.push_str(&format!(" {reason}"));
        if let Some(out) = trace {
            use crate::plane::trial::{snapshot, Track, Trial};
            let after = snapshot(b, tx.query());
            let segments = tx.query().segs[start.0..]
                .iter()
                .flatten()
                .map(|s| Track {
                    layer: b.layers[s.layer_idx].name.clone(),
                    segment: s.clone(),
                })
                .collect();
            let vias = tx.query().vias[start.1..]
                .iter()
                .flatten()
                .cloned()
                .collect();
            drop(tx);
            *out = Some(Trial {
                net: b.net(cand.net_id).name.clone(),
                pitch_nm: cand.pitch,
                reason,
                segments,
                vias,
                before: snapshot(b, d),
                after,
            });
        }
        return Err("plane");
    }
    tx.commit();
    Ok(())
}
