use super::Ctx;
use super::Routed;
use crate::config::RouterConfig;
use crate::escape::SiteShield;
use crate::geometry::commit_geometry;
use crate::geometry::record_owner;
use crate::phase6::AccessMode;
use crate::pipeline::dyn_stamp;
use crate::pipeline::ripup::route_task_drc_clean_seeded;
use crate::pipeline::ripup::stamp_committed_into_dyn;
use crate::pipeline::ripup::stamp_xtalk;
use crate::transaction::CopperState;
use crate::types::AStarScratch;
use crate::types::CommittedTask;
use crate::types::RouteTask;
use crate::types::TapPort;
use crate::types::TaskGoal;
use drc_check::DrcEngine;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::RoutingGrid;
use std::time::Instant;

#[allow(clippy::too_many_arguments)]
pub(crate) fn attempt_round(
    ctx: &mut Ctx<'_, '_>,
    state: &mut CopperState,
    shield: &mut SiteShield,
    current_pending: Vec<usize>,
    round: usize,
    plane_mult: u32,
    smd_pen: u32,
    shrink_nm: i64,
    min_budget_round: usize,
    repair_budget_s: f64,
    t_rep_start: Instant,
) -> (Vec<usize>, bool) {
    let mut next_pending = Vec::new();
    let mut made_progress = false;
    for tid in current_pending {
        if round >= min_budget_round && ctx.clock(t_rep_start) > repair_budget_s {
            next_pending.push(tid);
            continue;
        }
        let route_res = route_attempt(
            ctx.board,
            ctx.grid,
            ctx.drc,
            &ctx.tasks[tid],
            ctx.tap_ports,
            ctx.scratch,
            ctx.constraints,
            ctx.cfg,
            ctx.via_cost,
            plane_mult,
            round,
            round,
            0,
            smd_pen,
            false,
            shrink_nm,
            shield.active(),
        );
        if let Some((segs, vias, gpath)) = route_res {
            let (seg_ids, via_ids) = commit_geometry(ctx.drc, &segs, &vias);
            stamp_xtalk(
                ctx.grid,
                ctx.board,
                ctx.constraints,
                ctx.xtalk(),
                &segs,
                true,
            );
            record_owner(
                &mut state.seg_to_task,
                &mut state.via_owners,
                &seg_ids,
                &via_ids,
                tid,
            );
            state.committed[tid] = Some(CommittedTask {
                seg_ids,
                via_ids,
                grid_path: gpath,
            });
            shield.release_task(&ctx.tasks[tid]);
            made_progress = true;
        } else {
            next_pending.push(tid);
        }
    }
    (next_pending, made_progress)
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn route_attempt(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine<'_>,
    task: &RouteTask,
    tap_ports: &[Vec<TapPort>],
    scratch: &mut AStarScratch,
    constraints: &CompiledConstraints,
    cfg: &RouterConfig,
    via_cost: u32,
    plane_mult: u32,
    route_round: usize,
    steiner_round: usize,
    dogbone: u32,
    smd_pen: u32,
    fast: bool,
    shrink_nm: i64,
    shield: Option<&SiteShield>,
) -> Option<Routed> {
    use crate::geometry::steiner_goal_cells;
    use crate::search::committed_pad_exit_stems;
    use crate::search::remaining_via_budget;
    scratch.dead_access.clear();
    if cfg.phase6.access != AccessMode::Off {
        crate::escape::mark_dead_access(grid, drc, task, tap_ports, scratch);
    }
    let stems = committed_pad_exit_stems(board, grid, drc, task.src_pad_id, task.net_id);
    if steiner_round >= 2 && matches!(task.goal, TaskGoal::Pad(_)) {
        scratch.steiner_goals = steiner_goal_cells(grid, board, drc, task);
    }
    if cfg.phase6.roi_stamp {
        let mut extra: Vec<usize> = stems
            .iter()
            .map(|p| grid.cell_idx(p.gx, p.gy, p.layer))
            .collect();
        extra.extend(scratch.steiner_goals.iter().copied());
        let mut pad_ids = vec![task.src_pad_id];
        if let TaskGoal::Pad(d) = task.goal {
            pad_ids.push(d);
        }
        for pid in pad_ids {
            if let Some(ports) = tap_ports.get(pid) {
                extra.extend(ports.iter().map(|p| grid.cell_idx(p.gx, p.gy, p.layer)));
            }
        }
        dyn_stamp::stamp_committed_into_dyn_roi(
            grid,
            board,
            drc,
            task,
            scratch,
            shrink_nm,
            route_round,
            &extra,
        );
    } else {
        stamp_committed_into_dyn(grid, board, drc, task, scratch, shrink_nm);
    }
    let rem = remaining_via_budget(drc, constraints, task.net_id);
    let res = route_task_drc_clean_seeded(
        board,
        grid,
        drc,
        task,
        tap_ports,
        scratch,
        constraints,
        via_cost,
        plane_mult,
        route_round,
        dogbone,
        None,
        smd_pen,
        fast,
        &stems,
        rem,
        cfg.enable_crosstalk_halo,
        shield,
    );
    scratch.steiner_goals.clear();
    res
}

pub(crate) fn initial_commit(
    ctx: &mut Ctx<'_, '_>,
    state: &mut CopperState,
    pf_paths: &[Option<crate::types::GridPath>],
) -> Vec<usize> {
    use crate::geometry::commit_geometry;
    use crate::geometry::path_to_geometry;
    use crate::geometry::record_owner;
    use crate::geometry::try_commit_geometry;
    use crate::pipeline::ripup::stamp_xtalk;
    use crate::search::remaining_via_budget;
    use crate::search::via_budget_excess_idx;
    use crate::types::CommittedTask;
    let xtalk = ctx.xtalk();
    let tap_ports = ctx.tap_ports;
    let mut pending: Vec<usize> = Vec::new();
    super::super::retry::early::seed(ctx, state);
    for tid in 0..ctx.tasks.len() {
        if state.committed[tid].is_some() {
            continue;
        }
        let mut done = false;
        if let Some(gpath) = &pf_paths[tid] {
            if let Some((segs, vias)) = path_to_geometry(
                ctx.board,
                ctx.grid,
                &ctx.tasks[tid],
                gpath,
                tap_ports,
                Some(ctx.drc),
            ) {
                let net_id = ctx.tasks[tid].net_id;
                let rem_vias = remaining_via_budget(ctx.drc, ctx.constraints, net_id);
                // Metal batches do not know about via bans.
                let vias_ok = vias.is_empty() || ctx.constraints.is_via_allowed(net_id);
                if vias_ok
                    && via_budget_excess_idx(ctx.drc, &vias, rem_vias).is_none()
                    && try_commit_geometry(ctx.drc, &segs, &vias)
                {
                    let (seg_ids, via_ids) = commit_geometry(ctx.drc, &segs, &vias);
                    stamp_xtalk(ctx.grid, ctx.board, ctx.constraints, xtalk, &segs, true);
                    state.committed[tid] = Some(CommittedTask {
                        seg_ids,
                        via_ids,
                        grid_path: gpath.clone(),
                    });
                    done = true;
                }
            }
        }
        if !done {
            pending.push(tid);
        }
    }
    state.seg_to_task = vec![usize::MAX; ctx.drc.segs.len()];
    state.via_owners = vec![Vec::new(); ctx.drc.vias.len()];
    for (tid, c) in state.committed.iter().enumerate() {
        if let Some(ct) = c {
            record_owner(
                &mut state.seg_to_task,
                &mut state.via_owners,
                &ct.seg_ids,
                &ct.via_ids,
                tid,
            );
        }
    }

    pending
}
