use super::cage::{build_blocker_trials, collect_cage_blockers, collect_targets};
use super::escape_diag::{avoid_zones_for_pads, record_recovered, TargetDiag};
use super::escape_step::{route_pair_step, try_direct_pair, Step};
use super::escape_tx::{collect_evicted, reconnect_evicted, EvictedNet};
use super::roi::TargetGrids;
use super::route::LocalRouteCtx;
use crate::{
    geometry::connectivity::{ContactMode, NetPartition},
    plane::{make_pair_task, PlaneGuard},
    types::{AStarScratch, RouteTask},
};
use drc_check::{edit::DrcTxn, DrcEngine};
use std::collections::BTreeMap;

const MAX_TOTAL_TRIALS: usize = 64;

struct TrialSpec<'a> {
    t_task: &'a RouteTask,
    endpoints: [usize; 2],
    anchor_pad: usize,
    dst_pad: usize,
    before: &'a NetPartition,
    evicted: &'a [EvictedNet],
    grids: Option<&'a TargetGrids>,
    pg: &'a PlaneGuard,
}

fn try_joint_trial(
    ctx: &LocalRouteCtx<'_>,
    tx: &mut DrcTxn<'_, '_>,
    s: &TrialSpec<'_>,
    t_max_v: &mut usize,
    main_sc: &mut Option<AStarScratch>,
) -> Result<(NetPartition, &'static str), String> {
    let b = ctx.board;
    let anchor_xy = (b.pads[s.anchor_pad].x_nm, b.pads[s.anchor_pad].y_nm);
    let sp_ev = tx.savepoint();
    let base_step = Step {
        task: s.t_task,
        dst: s.dst_pad,
        before: s.before,
        avoid: &[],
        pair: super::roi::RepairPair::Target(s.grids),
    };
    let (t_res, tv) = route_pair_step(ctx, tx, &base_step, main_sc);
    *t_max_v = (*t_max_v).max(tv);
    let after = t_res?;
    let r1 = s
        .evicted
        .iter()
        .find_map(|ev| reconnect_evicted(ctx, tx, ev, anchor_xy, &[], main_sc).err());
    let (mut last_err, fail_pads) = match r1 {
        None => match s.pg.regression(b, tx.query()) {
            None => return Ok((after, "connected")),
            Some(r) => return Err(format!("plane:{r}")),
        },
        Some(err) => err,
    };
    if let Some((b_src, b_dst)) = fail_pads {
        tx.rollback_to(sp_ev);
        let avoid_b = avoid_zones_for_pads(&[b_src, b_dst]);
        let st = Step {
            avoid: &avoid_b,
            ..base_step
        };
        if let Ok(a) = route_pair_step(ctx, tx, &st, main_sc).0 {
            if s.evicted
                .iter()
                .all(|ev| reconnect_evicted(ctx, tx, ev, anchor_xy, &[], main_sc).is_ok())
            {
                match s.pg.regression(b, tx.query()) {
                    None => return Ok((a, "avoid_b connected")),
                    Some(r) => last_err = format!("plane:{r}"),
                }
            }
        }
    }
    tx.rollback_to(sp_ev);
    let t_pads: &[usize] = if s.evicted.len() > 1 {
        &s.endpoints
    } else {
        std::slice::from_ref(&s.anchor_pad)
    };
    let avoid_t = avoid_zones_for_pads(t_pads);
    if s.evicted
        .iter()
        .all(|ev| reconnect_evicted(ctx, tx, ev, anchor_xy, &avoid_t, main_sc).is_ok())
    {
        if let Ok(a) = route_pair_step(ctx, tx, &base_step, main_sc).0 {
            match s.pg.regression(b, tx.query()) {
                None => return Ok((a, "swap_order connected")),
                Some(r) => last_err = format!("plane:{r}"),
            }
        }
    }
    Err(last_err)
}

pub(crate) fn run_escape_repair(
    ctx: &LocalRouteCtx<'_>,
    d: &mut DrcEngine,
    tasks: &[RouteTask],
    report: &mut BTreeMap<String, String>,
) -> Vec<usize> {
    let b = ctx.board;
    let mut prot = crate::window_opt::protected_nets(ctx.constraints);
    prot.extend(crate::window_opt::inferred_sensitive(b));
    let (mut recovered, mut guard, mut total_trials) = (Vec::new(), None, 0usize);
    let mut main_sc: Option<AStarScratch> = None;
    let targets = collect_targets(b, ctx.constraints, d, ctx.cfg.phase6.qfn_repair);
    let per_target = if targets.len() <= 8 { 6 } else { 4 };
    for (_, dist, n, w, pa, pb) in targets {
        let name = b.net(n).name.clone();
        let before = NetPartition::of(b, d, n, ContactMode::Exact);
        if before.len() < 2 {
            continue;
        }
        let grids = ctx.cfg.phase6.qfn_repair.then(TargetGrids::default);
        let grids = grids.as_ref();
        let (done, ca, da) =
            try_direct_pair(ctx, d, &mut guard, grids, (n, w, pa, pb, dist), &before);
        if let Some(after) = done {
            record_recovered(tasks, n, &after, &mut recovered);
            report.insert(name, "direct connected".into());
            continue;
        }
        let (cb, dir_reason) = if ca > 2_000 {
            let (done_b, cb, db) =
                try_direct_pair(ctx, d, &mut guard, grids, (n, w, pb, pa, dist), &before);
            if let Some(after) = done_b {
                record_recovered(tasks, n, &after, &mut recovered);
                report.insert(name, "direct connected".into());
                continue;
            }
            (cb, format!("{da}|{db}"))
        } else {
            (usize::MAX, da)
        };
        if total_trials >= MAX_TOTAL_TRIALS {
            report.insert(name, format!("evict_failed dir={dir_reason} budget=1"));
            continue;
        }
        let endpoints = if ca <= cb { [pa, pb] } else { [pb, pa] };
        let seeds = collect_cage_blockers(b, d, ctx.constraints, n, endpoints, &prot);
        if seeds.is_empty() {
            report.insert(name, "no_blockers".into());
            continue;
        }
        let (mut diag, mut connected) = (TargetDiag::new(dir_reason, seeds.len()), false);
        let trials = if ctx.cfg.phase6.qfn_repair {
            let task = make_pair_task(b, n, w, (pa, pb, dist));
            super::axial::rank_trials(ctx, d, &task, &seeds, per_target)
        } else {
            build_blocker_trials(&seeds, endpoints, per_target)
        };
        for (anchor_pad, trial_seeds) in trials {
            if total_trials >= MAX_TOTAL_TRIALS {
                diag.inc("budget");
                break;
            }
            let evicted = match collect_evicted(ctx, d, &trial_seeds) {
                Ok(v) => v,
                Err(e) => {
                    diag.inc(e);
                    continue;
                }
            };
            total_trials += 1;
            diag.trials += 1;
            let pg = guard.get_or_insert_with(|| {
                PlaneGuard::capture_with(b, d, ctx.cfg.phase6.plane_guard_mode())
            });
            let dst_pad = if anchor_pad == pa { pb } else { pa };
            let t_task = make_pair_task(b, n, w, (anchor_pad, dst_pad, dist));
            let mut tx = DrcTxn::begin(d);
            for ev in &evicted {
                ev.seg_ids.iter().for_each(|&sid| {
                    tx.remove_segment(sid);
                });
                ev.via_ids.iter().for_each(|&vid| {
                    tx.remove_via(vid);
                });
            }
            let spec = TrialSpec {
                t_task: &t_task,
                endpoints: [pa, pb],
                anchor_pad,
                dst_pad,
                before: &before,
                evicted: &evicted,
                grids,
                pg,
            };
            match try_joint_trial(ctx, &mut tx, &spec, &mut diag.t_max_v, &mut main_sc) {
                Ok((after, tag)) => {
                    let names: Vec<_> = evicted
                        .iter()
                        .map(|e| b.net(e.net_id).name.clone())
                        .collect();
                    tx.commit();
                    guard = None;
                    record_recovered(tasks, n, &after, &mut recovered);
                    report.insert(name.clone(), format!("evicted=[{}] {tag}", names.join(",")));
                    connected = true;
                    break;
                }
                Err(e) => diag.inc(e),
            }
        }
        if !connected {
            report.insert(name, diag.format_failed());
        }
    }
    recovered
}
