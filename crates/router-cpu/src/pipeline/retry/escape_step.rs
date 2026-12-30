use super::escape_diag::roi_err_tag;
use super::escape_tx::add_validated;
use super::mask::AvoidZone;
use super::route::{search_local_roi_fast, search_main_grid, LocalRouteCtx};
use crate::{
    geometry::connectivity::{ContactMode, NetPartition},
    plane::{make_pair_task, PlaneGuard},
    types::{RouteTask, TaskGoal},
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{NetId, SegmentIR, ViaIR};

const PITCHES: [i64; 4] = [75_000, 50_000, 100_000, 125_000];
const REV_PITCHES: [i64; 2] = [75_000, 50_000];
const CAP_VISITED: usize = 200_000;

pub(super) struct Step<'a> {
    pub task: &'a RouteTask,
    pub dst: usize,
    pub before: &'a NetPartition,
    pub avoid: &'a [AvoidZone],
    pub prefix: &'static str,
}

pub(super) fn try_direct_pair(
    ctx: &LocalRouteCtx<'_>,
    d: &mut DrcEngine,
    guard: &mut Option<PlaneGuard>,
    target: (NetId, i64, usize, usize, i64),
    before: &NetPartition,
) -> (Option<NetPartition>, usize, String) {
    let (n, w, src, dst, dist) = target;
    let task = make_pair_task(ctx.board, n, w, (src, dst, dist));
    let (mut closed, mut reason) = (0usize, "grid_limit".to_string());
    for pitch in [75_000, 50_000, 100_000] {
        match search_local_roi_fast(ctx, d, &task, dst, pitch, !ctx.cfg.allow_via_in_pad, &[]) {
            Ok((segs, vias)) => {
                let pg = guard.get_or_insert_with(|| {
                    PlaneGuard::capture_with(ctx.board, d, ctx.cfg.phase6.plane_guard_mode())
                });
                let mut tx = DrcTxn::begin(d);
                if let Err(e) = add_validated(ctx, &mut tx, n, segs, vias) {
                    return (None, closed, format!("val:{e}"));
                }
                let after = NetPartition::of(ctx.board, tx.query(), n, ContactMode::Exact);
                if !after.preserves(before) || after.len() >= before.len() {
                    return (None, closed, "part".into());
                }
                if let Some(r) = pg.regression(ctx.board, tx.query()) {
                    return (None, closed, format!("plane:{r}"));
                }
                tx.commit();
                *guard = None;
                return (Some(after), 0, String::new());
            }
            Err(("grid_limit", _)) => reason = "grid_limit".into(),
            Err((tag, v)) if tag == "bounds" || tag == "no_ports" => {
                closed = v;
                reason = tag.into();
                break;
            }
            Err((_, v)) => {
                closed = closed.max(v);
                reason = format!("search({v})");
            }
        }
    }
    (None, closed, reason)
}

fn commit_step(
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

fn try_pitches(
    ctx: &LocalRouteCtx<'_>,
    tx: &mut DrcTxn<'_, '_>,
    s: &Step<'_>,
    pitches: &[i64],
) -> (Result<NetPartition, String>, usize) {
    let (mut err, mut max_v, mask) = (String::new(), 0usize, !ctx.cfg.allow_via_in_pad);
    for &p in pitches {
        let out = match search_local_roi_fast(ctx, tx.query(), s.task, s.dst, p, mask, s.avoid) {
            Ok(out) => out,
            Err((tag, v)) => {
                max_v = max_v.max(v);
                err = roi_err_tag(s.prefix, tag);
                continue;
            }
        };
        match commit_step(ctx, tx, s.task.net_id, out, s.before, s.prefix) {
            Ok(after) => return (Ok(after), max_v),
            Err(e) => err = e,
        }
    }
    (Err(err), max_v)
}

fn try_main_grid(
    ctx: &LocalRouteCtx<'_>,
    tx: &mut DrcTxn<'_, '_>,
    task: &RouteTask,
    before: &NetPartition,
    fast: bool,
    prefix: &str,
) -> Result<NetPartition, String> {
    let out = search_main_grid(ctx, tx.query(), task, fast)
        .map_err(|(tag, _)| roi_err_tag(prefix, tag))?;
    commit_step(ctx, tx, task.net_id, out, before, prefix)
}

pub(super) fn route_pair_step(
    ctx: &LocalRouteCtx<'_>,
    tx: &mut DrcTxn<'_, '_>,
    s: &Step<'_>,
) -> (Result<NetPartition, String>, usize) {
    let (res, mut max_v) = try_pitches(ctx, tx, s, &PITCHES);
    if res.is_ok() {
        return (res, max_v);
    }
    let rev = RouteTask {
        src_pad_id: s.dst,
        goal: TaskGoal::Pad(s.task.src_pad_id),
        ..s.task.clone()
    };
    let mut final_res = res;
    if max_v >= CAP_VISITED {
        let rs = Step {
            task: &rev,
            dst: s.task.src_pad_id,
            ..*s
        };
        let (r2, rv) = try_pitches(ctx, tx, &rs, &REV_PITCHES);
        max_v = max_v.max(rv);
        if r2.is_ok() {
            return (r2, max_v);
        }
        final_res = r2;
    }
    if s.avoid.is_empty() && ctx.main.is_some() {
        let fast = s.prefix == "t";
        let mut m_err = match try_main_grid(ctx, tx, s.task, s.before, fast, s.prefix) {
            Ok(a) => return (Ok(a), max_v),
            Err(e) => e,
        };
        if !fast {
            match try_main_grid(ctx, tx, &rev, s.before, false, s.prefix) {
                Ok(a) => return (Ok(a), max_v),
                Err(e) => m_err = e,
            }
        }
        if let Err(prev) = final_res {
            final_res = Err(format!("{prev}+main:{m_err}"));
        }
    }
    (final_res, max_v)
}
