use super::route_attempt;
use super::Ctx;
use crate::phase6::AccessMode;
use crate::pipeline::ripup::find_blocking_tasks;
use crate::pipeline::ripup::BlockerProbe;
use crate::search::smd_pen_for_round;
use crate::transaction::min_access_blockers;
use crate::transaction::CopperState;
use crate::transaction::RouteTxn;
use crate::types::TaskGoal;
use grid_core::contact::pad_pad_touch;
use grid_core::contact::pad_seg_gap_nm;
use grid_core::contact::pad_via_gap_nm;
use std::time::Instant;

fn pad_is_bare(ctx: &Ctx<'_, '_>, pad_id: usize) -> bool {
    let Some(pad) = ctx.board.pads.get(pad_id) else {
        return true;
    };
    let tol = 1_000.0f64;
    for s in ctx.drc.segs.iter().flatten() {
        if (pad.layer_mask & (1u64 << s.layer_idx)) != 0 && pad_seg_gap_nm(pad, s) <= tol {
            return false;
        }
    }
    for v in ctx.drc.vias.iter().flatten() {
        let nl = ctx.board.num_layers().saturating_sub(1);
        let (lo, hi) = (v.top_layer.min(nl), v.bottom_layer.min(nl));
        let shares = (lo..=hi).any(|l| (pad.layer_mask & (1u64 << l)) != 0);
        if shares && pad_via_gap_nm(pad, v) <= tol {
            return false;
        }
    }
    ctx.board
        .pads
        .iter()
        .filter(|o| o.id != pad_id)
        .all(|o| !(o.net_id != 0 && o.net_id == pad.net_id && pad_pad_touch(pad, o, tol)))
}

fn either_pad_bare(ctx: &Ctx<'_, '_>, tid: usize) -> bool {
    let task = &ctx.tasks[tid];
    if !pad_is_bare(ctx, task.src_pad_id) {
        return match &task.goal {
            TaskGoal::Pad(dst) => pad_is_bare(ctx, *dst),
            TaskGoal::PlaneDrop { .. } => false,
        };
    }
    true
}

#[allow(clippy::too_many_arguments)]
fn try_txn(
    ctx: &mut Ctx<'_, '_>,
    state: &mut CopperState,
    tid: usize,
    remove_list: &[usize],
    reroute_order: &[usize],
    round: usize,
    plane_mult: u32,
    smd_pen: u32,
    shrink_nm: i64,
) -> bool {
    let board = ctx.board;
    let cfg = ctx.cfg;
    let constraints = ctx.constraints;
    let tap_ports = ctx.tap_ports;
    let via_cost = ctx.via_cost;
    let ntasks = ctx.tasks.len();
    let mut txn = RouteTxn::begin(
        ctx.drc,
        state,
        ctx.grid,
        board,
        constraints,
        cfg.enable_crosstalk_halo,
    );
    let sp = txn.savepoint();
    for &b in remove_list {
        txn.remove_task(b);
    }
    let mut ok = true;
    {
        let (g, e) = txn.parts();
        let route = route_attempt(
            board,
            g,
            e,
            &ctx.tasks[tid],
            tap_ports,
            ctx.scratch,
            constraints,
            cfg,
            via_cost,
            plane_mult,
            round + 4,
            round,
            0,
            smd_pen_for_round(cfg.allow_via_in_pad, round + 4),
            ntasks >= 1_200,
            shrink_nm,
        );
        match route {
            Some((segs, vias, gp)) => txn.commit_task(tid, &segs, &vias, gp),
            None => ok = false,
        }
    }
    if ok {
        for &btid in reroute_order {
            let (g, e) = txn.parts();
            let route = route_attempt(
                board,
                g,
                e,
                &ctx.tasks[btid],
                tap_ports,
                ctx.scratch,
                constraints,
                cfg,
                via_cost,
                plane_mult,
                round + 3,
                round,
                0,
                smd_pen_for_round(cfg.allow_via_in_pad, round + 3),
                true,
                shrink_nm,
            );
            match route {
                Some((segs, vias, gp)) => txn.commit_task(btid, &segs, &vias, gp),
                None => {
                    ok = false;
                    break;
                }
            }
        }
    }
    let _ = smd_pen;
    if ok {
        txn.commit();
    } else {
        txn.rollback_to(sp);
        txn.commit();
    }
    ok
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn run_pass2(
    ctx: &mut Ctx<'_, '_>,
    state: &mut CopperState,
    next_pending: Vec<usize>,
    round: usize,
    plane_mult: u32,
    smd_pen: u32,
    min_budget_round: usize,
    repair_budget_s: f64,
    t_rep_start: Instant,
    pass2_cap_s: f64,
    max_blockers: usize,
) -> (Vec<usize>, bool) {
    let blocker_slack = if round >= 6 {
        14_000_000i64
    } else {
        10_000_000i64
    };
    let ripup_shrink = ctx.grid.pitch_nm / 3;
    let mut still_pending = Vec::new();
    let mut made_progress = false;
    let t_p2 = Instant::now();
    for tid in next_pending {
        if (round >= min_budget_round && ctx.clock(t_rep_start) > repair_budget_s)
            || ctx.clock(t_p2) > pass2_cap_s
        {
            ctx.p6_stats.p2_budget_skipped += 1;
            still_pending.push(tid);
            continue;
        }

        if ctx.cfg.phase6.access_evict
            && ctx.cfg.phase6.access != AccessMode::Off
            && either_pad_bare(ctx, tid)
        {
            let evict = min_access_blockers(ctx.drc, state, ctx.tasks, ctx.tap_ports, tid, 2);
            if let Some(blockers) = evict {
                ctx.p6_stats.evict_tried += 1;
                if try_txn(
                    ctx,
                    state,
                    tid,
                    &blockers.clone(),
                    &blockers,
                    round,
                    plane_mult,
                    smd_pen,
                    ripup_shrink,
                ) {
                    ctx.p6_stats.evict_ok += 1;
                    made_progress = true;
                    continue;
                }
            }
        }

        let probe = find_blocking_tasks(
            ctx.board,
            ctx.grid,
            ctx.drc,
            &ctx.tasks[tid],
            ctx.tap_ports,
            ctx.scratch,
            ctx.constraints,
            state,
            ctx.via_cost,
            plane_mult,
            blocker_slack,
            0,
            smd_pen,
            false,
        );
        let blockers = match probe {
            BlockerProbe::StaticBlocked => {
                ctx.p6_stats.p2_static_blocked += 1;
                still_pending.push(tid);
                continue;
            }
            BlockerProbe::Capped => {
                ctx.p6_stats.p2_capped += 1;
                still_pending.push(tid);
                continue;
            }
            BlockerProbe::Blockers(b) if b.is_empty() => {
                ctx.p6_stats.p2_capped += 1;
                still_pending.push(tid);
                continue;
            }
            BlockerProbe::Blockers(b) if b.len() > max_blockers => {
                ctx.p6_stats.p2_over_limit += 1;
                still_pending.push(tid);
                continue;
            }
            BlockerProbe::Blockers(b) => b,
        };

        let mut reversed = blockers.clone();
        reversed.reverse();
        let mut shortest_first = blockers.clone();
        shortest_first.sort_by_key(|&b| (ctx.tasks[b].est_dist_nm, b));
        let ordering_candidates: Vec<Vec<usize>> = if blockers.len() > 4 {
            vec![blockers.clone(), reversed]
        } else {
            vec![blockers.clone(), reversed, shortest_first]
        };
        let mut orderings: Vec<Vec<usize>> = Vec::new();
        for o in ordering_candidates {
            if !orderings.contains(&o) {
                orderings.push(o);
            }
        }
        let mut succeeded = false;
        for ordering in &orderings {
            if try_txn(
                ctx,
                state,
                tid,
                &blockers,
                ordering,
                round,
                plane_mult,
                smd_pen,
                ripup_shrink,
            ) {
                succeeded = true;
                made_progress = true;
                break;
            }
        }
        if !succeeded {
            still_pending.push(tid);
        }
    }
    (still_pending, made_progress)
}
