use super::cage::{net_width, BlockerSeed};
use super::escape_diag::closest_same_group_pair;
use super::escape_step::{route_pair_step, Step};
use super::mask::AvoidZone;
use super::route::LocalRouteCtx;
use crate::{
    geometry::connectivity::{ContactMode, NetPartition},
    plane::make_pair_task,
    post::via_guard::{
        add_unique_vias, is_through_via_def, validate_candidate_copper, CandidatePolicy,
        PadViaPolicy,
    },
    types::AStarScratch,
    window_opt::connected_mutable_branch_capped,
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{NetId, SegmentIR, ViaIR};
use std::collections::HashMap;

const MAX_RECONNECT_STEPS: usize = 6;
const ESCAPE_MAX_SEGS: usize = 64;
const ESCAPE_MAX_VIAS: usize = 16;

pub(super) struct EvictedNet {
    pub net_id: NetId,
    pub width_nm: i64,
    pub before: NetPartition,
    pub seg_ids: Vec<usize>,
    pub via_ids: Vec<usize>,
}

fn repair_policy(ctx: &LocalRouteCtx<'_>) -> CandidatePolicy {
    let pad_via = if ctx.cfg.allow_via_in_pad {
        PadViaPolicy::Allow
    } else if ctx.cfg.phase6.qfn_repair {
        PadViaPolicy::ForbidOwnPad
    } else {
        PadViaPolicy::ForbidSmd
    };
    CandidatePolicy {
        pad_via,
        allow_existing_via_reuse: true,
        count_fixed_vias_in_budget: true,
    }
}

pub(super) fn add_validated(
    ctx: &LocalRouteCtx<'_>,
    tx: &mut DrcTxn<'_, '_>,
    net_id: NetId,
    segs: Vec<SegmentIR>,
    vias: Vec<ViaIR>,
) -> Result<(), &'static str> {
    let b = ctx.board;
    let pol = repair_policy(ctx);
    if vias.iter().any(|v| !is_through_via_def(b, v.via_def_idx)) {
        return Err("span");
    }
    validate_candidate_copper(b, ctx.constraints, tx.query(), net_id, &segs, &vias, pol)?;
    for s in segs {
        let dup = tx.query().segs.iter().flatten();
        if !dup
            .clone()
            .any(|o| crate::pipeline::ripup::seg_matches(o, &s))
        {
            tx.add_segment(s);
        }
    }
    add_unique_vias(tx, &vias);
    Ok(())
}

pub(super) fn commit_step(
    ctx: &LocalRouteCtx<'_>,
    tx: &mut DrcTxn<'_, '_>,
    net_id: NetId,
    out: (Vec<SegmentIR>, Vec<ViaIR>),
    before: &NetPartition,
    prefix: &str,
) -> Result<NetPartition, String> {
    let sp = tx.savepoint();
    if let Err(e) = add_validated(ctx, tx, net_id, out.0, out.1) {
        tx.rollback_to(sp);
        return Err(format!("{prefix}_val:{e}"));
    }
    let after = NetPartition::of(ctx.board, tx.query(), net_id, ContactMode::Exact);
    if after.preserves(before) && after.len() < before.len() {
        return Ok(after);
    }
    tx.rollback_to(sp);
    Err(format!("{prefix}_part"))
}

pub(super) fn collect_evicted(
    ctx: &LocalRouteCtx<'_>,
    d: &DrcEngine,
    trial_seeds: &[&BlockerSeed],
) -> Result<Vec<EvictedNet>, &'static str> {
    let (ms, mv) = (ESCAPE_MAX_SEGS, ESCAPE_MAX_VIAS);
    trial_seeds
        .iter()
        .map(|s| {
            let (seg_ids, via_ids) =
                connected_mutable_branch_capped(d, s.net_id, &s.seg_ids, &s.via_ids, ms, mv);
            if seg_ids.is_empty() && via_ids.is_empty() {
                return Err("b_empty");
            }
            if seg_ids.len() > ms || via_ids.len() > mv {
                return Err("b_cap");
            }
            let width_nm = net_width(ctx.board, ctx.constraints, s.net_id).ok_or("b_width")?;
            let before = NetPartition::of(ctx.board, d, s.net_id, ContactMode::Exact);
            Ok(EvictedNet {
                net_id: s.net_id,
                width_nm,
                before,
                seg_ids,
                via_ids,
            })
        })
        .collect()
}

pub(super) fn reconnect_evicted(
    ctx: &LocalRouteCtx<'_>,
    tx: &mut DrcTxn<'_, '_>,
    ev: &EvictedNet,
    anchor_xy: (i64, i64),
    avoid: &[AvoidZone],
    main_sc: &mut Option<AStarScratch>,
) -> Result<(), (String, Option<(usize, usize)>)> {
    let b = ctx.board;
    let mut tg = HashMap::new();
    for (gi, g) in ev.before.groups().iter().enumerate() {
        g.iter().for_each(|&pid| {
            tg.insert(pid, gi);
        });
    }
    let d_a = |pid: usize| {
        let p = &b.pads[pid];
        (p.x_nm.abs_diff(anchor_xy.0) as u128).pow(2)
            + (p.y_nm.abs_diff(anchor_xy.1) as u128).pow(2)
    };
    for _ in 0..MAX_RECONNECT_STEPS {
        let cur = NetPartition::of(b, tx.query(), ev.net_id, ContactMode::Exact);
        if cur == ev.before {
            return Ok(());
        }
        let Some((d2, pa, pb)) = closest_same_group_pair(b, &cur, &tg) else {
            return Err(("r_pair".into(), None));
        };
        let (src, dst) = if d_a(pa) <= d_a(pb) {
            (pa, pb)
        } else {
            (pb, pa)
        };
        let task = make_pair_task(
            b,
            ev.net_id,
            ev.width_nm,
            (src, dst, (d2 as f64).sqrt() as i64),
        );
        let step = Step {
            pair: super::roi::RepairPair::Reconnect,
            task: &task,
            dst,
            before: &cur,
            avoid,
        };
        if let Err(e) = route_pair_step(ctx, tx, &step, main_sc).0 {
            return Err((e, Some((src, dst))));
        }
    }
    let fin = NetPartition::of(b, tx.query(), ev.net_id, ContactMode::Exact);
    (fin == ev.before)
        .then_some(())
        .ok_or_else(|| ("r_steps".into(), None))
}
