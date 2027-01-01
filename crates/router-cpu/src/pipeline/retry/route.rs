pub(crate) use super::roi::search_local_roi;
use crate::{
    config::RouterConfig,
    geometry::connectivity::{ContactMode, NetPartition},
    plane::PlaneGuard,
    post::via_guard::{
        is_through_via_def, validate_candidate_copper, CandidatePolicy, PadViaPolicy,
    },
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
