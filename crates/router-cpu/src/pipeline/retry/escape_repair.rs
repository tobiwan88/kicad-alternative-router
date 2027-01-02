use super::cage::{build_blocker_trials, collect_cage_blockers, collect_targets};
use super::escape_diag::{record_recovered, TargetDiag};
use super::escape_step::try_direct_pair;
use super::escape_tx::collect_evicted;
use super::joint::{try_joint_trial, TrialSpec};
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
