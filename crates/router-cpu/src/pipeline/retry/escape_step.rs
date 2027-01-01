use super::escape_diag::roi_err_tag;
use super::escape_tx::commit_step;
use super::mask::AvoidZone;
use super::roi::{search_local_roi_fast, RepairPair, TargetGrids};
use super::route::{search_main_grid, LocalRouteCtx};
use crate::{
    geometry::connectivity::NetPartition,
    plane::{make_pair_task, PlaneGuard},
    types::{AStarScratch, RouteTask, TaskGoal},
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::NetId;

const CAP_VISITED: usize = 200_000;

pub(super) struct Step<'a> {
    pub task: &'a RouteTask,
    pub dst: usize,
    pub before: &'a NetPartition,
    pub avoid: &'a [AvoidZone],
    pub pair: RepairPair<'a>,
}

pub(super) fn try_direct_pair(
    ctx: &LocalRouteCtx<'_>,
    d: &mut DrcEngine,
    guard: &mut Option<PlaneGuard>,
    grids: Option<&TargetGrids>,
    target: (NetId, i64, usize, usize, i64),
    before: &NetPartition,
) -> (Option<NetPartition>, usize, String) {
    let (n, w, src, dst, dist) = target;
    let task = make_pair_task(ctx.board, n, w, (src, dst, dist));
    let (mut closed, mut reason) = (0usize, "grid_limit".to_string());
    let (mut next_pitch, mut tried_100k) = (Some(75_000i64), false);
    while let Some(pitch) = next_pitch.take() {
        match search_local_roi_fast(ctx, d, &task, dst, pitch, RepairPair::Target(grids), &[]) {
            Ok(out) => {
                let pg = guard.get_or_insert_with(|| {
                    PlaneGuard::capture_with(ctx.board, d, ctx.cfg.phase6.plane_guard_mode())
                });
                let mut tx = DrcTxn::begin(d);
                let after = match commit_step(ctx, &mut tx, n, out, before, "d") {
                    Ok(a) => a,
                    Err(e) => return (None, closed, e.trim_start_matches("d_").into()),
                };
                if let Some(r) = pg.regression(ctx.board, tx.query()) {
                    return (None, closed, format!("plane:{r}"));
                }
                tx.commit();
                *guard = None;
                return (Some(after), 0, String::new());
            }
            Err(("grid_limit", _)) if pitch == 75_000 => {
                (reason, tried_100k, next_pitch) = ("grid_limit".into(), true, Some(100_000));
            }
            Err(("grid_limit", _)) => {}
            Err((tag, v)) if tag == "bounds" || tag == "no_ports" => {
                (closed, reason) = (v, tag.into());
            }
            Err((_, v)) => {
                (closed, reason) = (closed.max(v), format!("search({v})"));
                if pitch == 75_000 && !tried_100k {
                    next_pitch = Some(50_000);
                }
            }
        }
    }
    (None, closed, reason)
}

fn try_pitch_once(
    ctx: &LocalRouteCtx<'_>,
    tx: &mut DrcTxn<'_, '_>,
    s: &Step<'_>,
    pitch: i64,
) -> Result<NetPartition, (&'static str, String, usize)> {
    let out = search_local_roi_fast(ctx, tx.query(), s.task, s.dst, pitch, s.pair, s.avoid)
        .map_err(|(tag, v)| (tag, roi_err_tag(s.pair.prefix(), tag), v))?;
    commit_step(ctx, tx, s.task.net_id, out, s.before, s.pair.prefix())
        .map_err(|e| ("commit", e, 0))
}

fn try_adaptive_roi(
    ctx: &LocalRouteCtx<'_>,
    tx: &mut DrcTxn<'_, '_>,
    s: &Step<'_>,
    allow_coarse: bool,
) -> (Result<NetPartition, String>, usize) {
    match try_pitch_once(ctx, tx, s, 75_000) {
        Ok(a) => (Ok(a), 0),
        Err(("grid_limit", mut err, _)) if allow_coarse => {
            for p in [100_000, 125_000] {
                match try_pitch_once(ctx, tx, s, p) {
                    Ok(a) => return (Ok(a), 0),
                    Err(("grid_limit", e, _)) => err = e,
                    Err((_, e, v)) => return (Err(e), v),
                }
            }
            (Err(err), 0)
        }
        Err(("grid_limit", err, _)) => (Err(err), 0),
        Err((_, err, v)) => match try_pitch_once(ctx, tx, s, 50_000) {
            Ok(a) => (Ok(a), v),
            Err(("grid_limit", _, _)) => (Err(err), v),
            Err((_, e2, v2)) => (Err(e2), v.max(v2)),
        },
    }
}

fn try_main_grid(
    ctx: &LocalRouteCtx<'_>,
    tx: &mut DrcTxn<'_, '_>,
    s: &Step<'_>,
    fast: bool,
    main_sc: &mut Option<AStarScratch>,
) -> (Result<NetPartition, String>, usize) {
    let out = match search_main_grid(ctx, tx.query(), s.task, fast, main_sc) {
        Ok(out) => out,
        Err((tag, v)) => return (Err(roi_err_tag(s.pair.prefix(), tag)), v),
    };
    (
        commit_step(ctx, tx, s.task.net_id, out, s.before, s.pair.prefix()),
        0,
    )
}

fn try_main_escalate(
    ctx: &LocalRouteCtx<'_>,
    tx: &mut DrcTxn<'_, '_>,
    s: &Step<'_>,
    main_sc: &mut Option<AStarScratch>,
) -> (Result<NetPartition, String>, usize) {
    let (r, mut mv) = try_main_grid(ctx, tx, s, true, main_sc);
    if r.is_ok() || !matches!(s.pair, RepairPair::Reconnect) || mv < CAP_VISITED {
        return (r, mv);
    }
    let (rf, vf) = try_main_grid(ctx, tx, s, false, main_sc);
    mv = mv.max(vf);
    (rf, mv)
}

pub(super) fn route_pair_step(
    ctx: &LocalRouteCtx<'_>,
    tx: &mut DrcTxn<'_, '_>,
    s: &Step<'_>,
    main_sc: &mut Option<AStarScratch>,
) -> (Result<NetPartition, String>, usize) {
    let (res, mut max_v) = try_adaptive_roi(ctx, tx, s, true);
    if res.is_ok() {
        return (res, max_v);
    }
    let rev = RouteTask {
        src_pad_id: s.dst,
        goal: TaskGoal::Pad(s.task.src_pad_id),
        ..s.task.clone()
    };
    let rs = Step {
        task: &rev,
        dst: s.task.src_pad_id,
        ..*s
    };
    let mut final_res = res;
    if max_v >= CAP_VISITED {
        let (r2, rv) = try_adaptive_roi(ctx, tx, &rs, false);
        max_v = max_v.max(rv);
        if r2.is_ok() {
            return (r2, max_v);
        }
        final_res = r2;
    }
    if s.avoid.is_empty() && ctx.main.is_some() {
        let (m1, v1) = try_main_escalate(ctx, tx, s, main_sc);
        max_v = max_v.max(v1);
        if m1.is_ok() {
            return (m1, max_v);
        }
        let mut m_err = m1.err().unwrap_or_default();
        if matches!(s.pair, RepairPair::Reconnect) {
            let (m2, v2) = try_main_escalate(ctx, tx, &rs, main_sc);
            max_v = max_v.max(v2);
            if m2.is_ok() {
                return (m2, max_v);
            }
            m_err = m2.err().unwrap_or(m_err);
        }
        if let Err(prev) = final_res {
            final_res = Err(format!("{prev}+main:{m_err}"));
        }
    }
    (final_res, max_v)
}
