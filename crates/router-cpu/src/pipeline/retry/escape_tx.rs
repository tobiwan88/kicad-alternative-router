use super::cage::{net_width, BlockerSeed};
use super::route::{search_local_roi_fast, LocalRouteCtx};
use crate::{
    geometry::connectivity::{ContactMode, NetPartition},
    plane::make_pair_task,
    post::via_guard::{
        add_unique_vias, is_through_via_def, validate_candidate_copper, CandidatePolicy,
        PadViaPolicy,
    },
    types::{RouteTask, TaskGoal},
    window_opt::{connected_mutable_branch, MAX_BRANCH_SEGS, MAX_BRANCH_VIAS},
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{NetId, SegmentIR, ViaIR};
use std::collections::HashMap;

const MAX_RECONNECT_STEPS: usize = 4;
pub(super) const PITCHES: [i64; 3] = [75_000, 100_000, 125_000];

pub(super) struct EvictedNet {
    pub net_id: NetId,
    pub width_nm: i64,
    pub before: NetPartition,
    pub seg_ids: Vec<usize>,
    pub via_ids: Vec<usize>,
}

fn repair_policy(allow_via_in_pad: bool) -> CandidatePolicy {
    CandidatePolicy {
        pad_via: if allow_via_in_pad {
            PadViaPolicy::Allow
        } else {
            PadViaPolicy::ForbidOwnPad
        },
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
) -> bool {
    let policy = repair_policy(ctx.cfg.allow_via_in_pad);
    if vias
        .iter()
        .any(|v| !is_through_via_def(ctx.board, v.via_def_idx))
        || validate_candidate_copper(
            ctx.board,
            ctx.constraints,
            tx.query(),
            net_id,
            &segs,
            &vias,
            policy,
        )
        .is_err()
    {
        return false;
    }
    for s in segs {
        if tx
            .query()
            .segs
            .iter()
            .flatten()
            .any(|o| crate::pipeline::ripup::seg_matches(o, &s))
        {
            continue;
        }
        tx.add_segment(s);
    }
    add_unique_vias(tx, &vias);
    true
}

pub(super) fn record_recovered(
    tasks: &[RouteTask],
    n: NetId,
    after: &NetPartition,
    out: &mut Vec<usize>,
) {
    for (tid, t) in tasks.iter().enumerate() {
        let TaskGoal::Pad(dst) = t.goal else { continue };
        if t.net_id == n
            && after
                .groups()
                .iter()
                .any(|g| g.contains(&t.src_pad_id) && g.contains(&dst))
        {
            out.push(tid);
        }
    }
}

pub(super) fn collect_evicted(
    ctx: &LocalRouteCtx<'_>,
    d: &DrcEngine,
    trial_seeds: &[&BlockerSeed],
) -> Option<Vec<EvictedNet>> {
    trial_seeds
        .iter()
        .map(|s| {
            let (seg_ids, via_ids) = connected_mutable_branch(d, s.net_id, &s.seg_ids, &s.via_ids);
            let ok = !(seg_ids.is_empty() && via_ids.is_empty())
                && seg_ids.len() <= MAX_BRANCH_SEGS
                && via_ids.len() <= MAX_BRANCH_VIAS;
            let width_nm = net_width(ctx.board, ctx.constraints, s.net_id)?;
            ok.then(|| EvictedNet {
                net_id: s.net_id,
                width_nm,
                before: NetPartition::of(ctx.board, d, s.net_id, ContactMode::Exact),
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
) -> bool {
    let b = ctx.board;
    let mut target_group = HashMap::new();
    for (gi, g) in ev.before.groups().iter().enumerate() {
        for &pid in g {
            target_group.insert(pid, gi);
        }
    }
    for _ in 0..MAX_RECONNECT_STEPS {
        let cur = NetPartition::of(b, tx.query(), ev.net_id, ContactMode::Exact);
        if cur == ev.before {
            return true;
        }
        let groups = cur.groups();
        let mut best: Option<(u128, usize, usize)> = None;
        for (gi, ga) in groups.iter().enumerate() {
            for gb in &groups[gi + 1..] {
                for &pa in ga {
                    let Some(&tg) = target_group.get(&pa) else {
                        continue;
                    };
                    for &pb in gb {
                        if target_group.get(&pb) != Some(&tg) {
                            continue;
                        }
                        let (a, z) = (&b.pads[pa], &b.pads[pb]);
                        let d2 = (a.x_nm.abs_diff(z.x_nm) as u128).pow(2)
                            + (a.y_nm.abs_diff(z.y_nm) as u128).pow(2);
                        if best.is_none_or(|(bd, ..)| d2 < bd) {
                            best = Some((d2, pa, pb));
                        }
                    }
                }
            }
        }
        let Some((d2, pa, pb)) = best else {
            return false;
        };
        let dist_anchor = |pid: usize| {
            let p = &b.pads[pid];
            (p.x_nm.abs_diff(anchor_xy.0) as u128).pow(2)
                + (p.y_nm.abs_diff(anchor_xy.1) as u128).pow(2)
        };
        let (src, dst) = if dist_anchor(pa) <= dist_anchor(pb) {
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
        let ok = PITCHES.into_iter().any(|pitch| {
            let Ok((segs, vias)) = search_local_roi_fast(
                ctx,
                tx.query(),
                &task,
                dst,
                pitch,
                !ctx.cfg.allow_via_in_pad,
            ) else {
                return false;
            };
            let sp = tx.savepoint();
            if !add_validated(ctx, tx, ev.net_id, segs, vias) {
                tx.rollback_to(sp);
                return false;
            }
            if NetPartition::of(b, tx.query(), ev.net_id, ContactMode::Exact).len() >= cur.len() {
                tx.rollback_to(sp);
                return false;
            }
            true
        });
        if !ok {
            return false;
        }
    }
    NetPartition::of(b, tx.query(), ev.net_id, ContactMode::Exact) == ev.before
}
