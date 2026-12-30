use super::cage::{build_blocker_trials, collect_cage_blockers, net_width};
use super::escape_tx::{
    add_validated, collect_evicted, reconnect_evicted, record_recovered, PITCHES,
};
use super::route::{search_local_roi_fast, LocalRouteCtx};
use crate::{
    geometry::connectivity::{ContactMode, NetPartition},
    plane::{make_pair_task, ordered_open_pairs, PlaneGuard},
    types::RouteTask,
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::NetId;
use std::collections::BTreeMap;

const MAX_TARGETS: usize = 16;
const MAX_TOTAL_TRIALS: usize = 24;

fn try_direct_pair(
    ctx: &LocalRouteCtx<'_>,
    d: &mut DrcEngine,
    guard: &mut Option<PlaneGuard>,
    target: (NetId, i64, usize, usize, i64),
    before: &NetPartition,
) -> (Option<NetPartition>, usize) {
    let (n, w, src, dst, dist) = target;
    let task = make_pair_task(ctx.board, n, w, (src, dst, dist));
    let mut closed = 0usize;
    for pitch in [75_000, 100_000] {
        match search_local_roi_fast(ctx, d, &task, dst, pitch, !ctx.cfg.allow_via_in_pad) {
            Ok((segs, vias)) => {
                let pg = guard.get_or_insert_with(|| {
                    PlaneGuard::capture_with(ctx.board, d, ctx.cfg.phase6.plane_guard_mode())
                });
                let mut tx = DrcTxn::begin(d);
                if add_validated(ctx, &mut tx, n, segs, vias) {
                    let after = NetPartition::of(ctx.board, tx.query(), n, ContactMode::Exact);
                    if after.preserves(before)
                        && after.len() < before.len()
                        && pg.preserved(ctx.board, tx.query())
                    {
                        tx.commit();
                        *guard = None;
                        return (Some(after), 0);
                    }
                }
                return (None, closed);
            }
            Err(("grid_limit", _)) => continue,
            Err((_, v)) => {
                closed = v;
                break;
            }
        }
    }
    (None, closed)
}

fn collect_targets(
    ctx: &LocalRouteCtx<'_>,
    d: &DrcEngine,
) -> Vec<(usize, i64, NetId, i64, usize, usize)> {
    let b = ctx.board;
    let explicit_prot = crate::window_opt::protected_nets(ctx.constraints);
    let mut targets = Vec::new();
    for net in &b.nets {
        let n = net.id;
        if n == 0 || explicit_prot.contains(&n) || b.planes.iter().any(|p| p.net_id == n) {
            continue;
        }
        let Some(w) = net_width(b, ctx.constraints, n) else {
            continue;
        };
        let part = NetPartition::of(b, d, n, ContactMode::Exact);
        if part.len() < 2 {
            continue;
        }
        if let Some((pa, pb, dist)) = ordered_open_pairs(b, &part, 1).into_iter().next() {
            targets.push((part.len(), dist, n, w, pa, pb));
        }
    }
    targets.sort_unstable();
    targets.truncate(MAX_TARGETS);
    targets
}

pub(crate) fn run_escape_repair(
    ctx: &LocalRouteCtx<'_>,
    d: &mut DrcEngine,
    tasks: &[RouteTask],
    report: &mut BTreeMap<String, String>,
) -> Vec<usize> {
    let b = ctx.board;
    let mut blocker_prot = crate::window_opt::protected_nets(ctx.constraints);
    blocker_prot.extend(crate::window_opt::inferred_sensitive(b));
    let mut recovered = Vec::new();
    let mut guard: Option<PlaneGuard> = None;
    let mut total_trials = 0usize;
    for (_, dist, n, w, pa, pb) in collect_targets(ctx, d) {
        let name = b.net(n).name.clone();
        let before = NetPartition::of(b, d, n, ContactMode::Exact);
        if before.len() < 2 {
            continue;
        }
        let (done, closed_a) = try_direct_pair(ctx, d, &mut guard, (n, w, pa, pb, dist), &before);
        if let Some(after) = done {
            record_recovered(tasks, n, &after, &mut recovered);
            report.insert(name, "direct connected".into());
            continue;
        }
        let closed_b = if closed_a > 2_000 {
            let (done_b, cb) = try_direct_pair(ctx, d, &mut guard, (n, w, pb, pa, dist), &before);
            if let Some(after) = done_b {
                record_recovered(tasks, n, &after, &mut recovered);
                report.insert(name, "direct connected".into());
                continue;
            }
            cb
        } else {
            usize::MAX
        };
        let endpoints = if closed_a <= closed_b {
            [pa, pb]
        } else {
            [pb, pa]
        };
        let seeds = collect_cage_blockers(b, d, ctx.constraints, n, endpoints, &blocker_prot);
        if seeds.is_empty() {
            report.insert(name, "no_blockers".into());
            continue;
        }
        let mut connected = false;
        for (anchor_pad, trial_seeds) in build_blocker_trials(&seeds) {
            if total_trials >= MAX_TOTAL_TRIALS {
                break;
            }
            let Some(evicted) = collect_evicted(ctx, d, &trial_seeds) else {
                continue;
            };
            total_trials += 1;
            let pg = guard.get_or_insert_with(|| {
                PlaneGuard::capture_with(b, d, ctx.cfg.phase6.plane_guard_mode())
            });
            let dst_pad = if anchor_pad == pa { pb } else { pa };
            let anchor_xy = (b.pads[anchor_pad].x_nm, b.pads[anchor_pad].y_nm);
            let mut tx = DrcTxn::begin(d);
            for ev in &evicted {
                for &sid in &ev.seg_ids {
                    tx.remove_segment(sid);
                }
                for &vid in &ev.via_ids {
                    tx.remove_via(vid);
                }
            }
            let t_task = make_pair_task(b, n, w, (anchor_pad, dst_pad, dist));
            let after_opt = PITCHES.into_iter().find_map(|pitch| {
                let (segs, vias) = search_local_roi_fast(
                    ctx,
                    tx.query(),
                    &t_task,
                    dst_pad,
                    pitch,
                    !ctx.cfg.allow_via_in_pad,
                )
                .ok()?;
                let sp = tx.savepoint();
                if !add_validated(ctx, &mut tx, n, segs, vias) {
                    tx.rollback_to(sp);
                    return None;
                }
                let after = NetPartition::of(b, tx.query(), n, ContactMode::Exact);
                if after.preserves(&before) && after.len() < before.len() {
                    Some(after)
                } else {
                    tx.rollback_to(sp);
                    None
                }
            });
            let Some(after) = after_opt else { continue };
            if evicted
                .iter()
                .all(|ev| reconnect_evicted(ctx, &mut tx, ev, anchor_xy))
                && pg.preserved(b, tx.query())
            {
                let names: Vec<_> = evicted
                    .iter()
                    .map(|e| b.net(e.net_id).name.clone())
                    .collect();
                tx.commit();
                guard = None;
                record_recovered(tasks, n, &after, &mut recovered);
                report.insert(
                    name.clone(),
                    format!("evicted=[{}] connected", names.join(",")),
                );
                connected = true;
                break;
            }
        }
        if !connected {
            report.insert(name, "evict_failed".into());
        }
    }
    recovered
}
