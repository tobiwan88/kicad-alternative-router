type SavedBlocker = (usize, Vec<SegmentIR>, Vec<ViaIR>, crate::types::GridPath);
type NewEntry = (usize, Vec<usize>, Vec<usize>, crate::types::GridPath);

use crate::config::RouterConfig;
use crate::types::AStarScratch;
use crate::types::CommittedTask;
use crate::types::RouteTask;
use crate::types::TapPort;
use drc_check::DrcEngine;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::RoutingGrid;
use grid_core::SegmentIR;
use grid_core::ViaIR;
use std::time::Instant;
pub(crate) struct RepairArgs<'a, 'd> {
    pub(crate) board: &'a BoardIR,
    pub(crate) grid: &'a mut RoutingGrid,
    pub(crate) drc: &'a mut DrcEngine<'d>,
    pub(crate) tasks: &'a mut Vec<RouteTask>,
    pub(crate) tap_ports: &'a [Vec<TapPort>],
    pub(crate) cfg: &'a RouterConfig,
    pub(crate) constraints: &'a CompiledConstraints,
    pub(crate) main_scratch: &'a mut AStarScratch,
    pub(crate) pf_paths: &'a [Option<crate::types::GridPath>],
    pub(crate) dp_segs: Vec<SegmentIR>,
    pub(crate) dp_vias: Vec<ViaIR>,
    pub(crate) via_cost: u32,
}

pub(crate) struct RepairOut {
    pub(crate) committed: Vec<Option<CommittedTask>>,
    pub(crate) seg_to_task: Vec<usize>,
    pub(crate) via_owners: Vec<Vec<usize>>,
    pub(crate) repair_rounds_used: usize,
    pub(crate) t_rep_start: Instant,
}

pub(crate) fn run_phase_c(args: RepairArgs<'_, '_>) -> RepairOut {
    let RepairArgs {
        board,
        grid,
        drc,
        tasks,
        tap_ports,
        cfg,
        constraints,
        main_scratch,
        pf_paths,
        dp_segs,
        dp_vias,
        via_cost,
    } = args;
    use super::ripup::{
        find_blocking_tasks, route_task_drc_clean_seeded, stamp_committed_into_dyn, stamp_xtalk,
        stamp_xtalk_ids, BlockerProbe,
    };
    use crate::geometry::commit_geometry;
    use crate::geometry::path_to_geometry;
    use crate::geometry::record_owner;
    use crate::geometry::remove_task_copper;
    use crate::geometry::try_commit_geometry;

    use crate::geometry::steiner_goal_cells;

    use crate::search::committed_pad_exit_stems;
    use crate::search::remaining_via_budget;
    use crate::search::smd_pen_for_round;
    use crate::search::via_budget_excess_idx;

    use crate::types::CommittedTask;

    use crate::types::TaskGoal;

    use grid_core::SegmentIR;
    use grid_core::ViaIR;
    use std::time::Instant;
    // Phase C: Exact nm DRC-guarded commit + adaptive retry + local rip-up + stitching + 2L via polish.
    let t_rep_start = Instant::now();
    let repair_budget_s =
        (7.5 + (tasks.len().saturating_sub(250) as f64 / 150.0) * 4.5).clamp(7.5, 55.0);
    let (min_budget_round, plane_fallback_round, pass2_cap_s, max_blockers) =
        if tasks.len() >= 1_200 {
            (4usize, 2usize, 12.0f64, 6usize)
        } else if tasks.len() >= 650 {
            (6, 4, 16.0, 10)
        } else {
            (10, 8, f64::INFINITY, 12)
        };
    // Drop speculative PathFinder crosstalk occupancy so stale halo weights
    // from the negotiation phase never leak into Phase C repair.
    grid.crosstalk_occ.fill(0);
    grid.crosstalk.clear();
    let xtalk = cfg.enable_crosstalk_halo;
    drc.clear_routes();
    // Re-commit Phase A.5 coupled diff-pairs on top of preserved fixed copper.
    for s in &dp_segs {
        drc.add_segment(s.clone());
    }
    for v in &dp_vias {
        drc.add_via(v.clone());
    }
    stamp_xtalk(grid, board, constraints, xtalk, &dp_segs, true);
    let mut committed: Vec<Option<CommittedTask>> = vec![None; tasks.len()];
    let mut pending: Vec<usize> = Vec::new();

    for (tid, task) in tasks.iter().enumerate() {
        if let Some(gpath) = &pf_paths[tid] {
            if let Some((segs, vias)) =
                path_to_geometry(board, grid, task, gpath, tap_ports, Some(drc))
            {
                let rem_vias = remaining_via_budget(drc, constraints, task.net_id);
                if via_budget_excess_idx(drc, &vias, rem_vias).is_none()
                    && try_commit_geometry(drc, &segs, &vias)
                {
                    let (seg_ids, via_ids) = commit_geometry(drc, &segs, &vias);
                    stamp_xtalk(grid, board, constraints, xtalk, &segs, true);
                    committed[tid] = Some(CommittedTask {
                        seg_ids,
                        via_ids,
                        grid_path: gpath.clone(),
                    });
                    continue;
                }
            }
        }
        pending.push(tid);
    }

    let mut seg_to_task: Vec<usize> = vec![usize::MAX; drc.segs.len()];
    let mut via_owners: Vec<Vec<usize>> = vec![Vec::new(); drc.vias.len()];
    for (tid, c) in committed.iter().enumerate() {
        if let Some(ct) = c {
            record_owner(
                &mut seg_to_task,
                &mut via_owners,
                &ct.seg_ids,
                &ct.via_ids,
                tid,
            );
        }
    }

    let mut repair_rounds_used = 0usize;
    for round in 0..cfg.max_repair_rounds {
        if pending.is_empty() {
            break;
        }
        if round >= min_budget_round && t_rep_start.elapsed().as_secs_f64() > repair_budget_s {
            break;
        }
        repair_rounds_used = round + 1;
        let current_pending = std::mem::take(&mut pending);
        let mut next_pending = Vec::new();
        let mut made_progress = false;

        // Keep inner split-plane protection strong in rounds 0..8 (>=60 floor, strictly above
        // the 54 outer-pour spoke cap), then relax to 30 at round >= 8 for dense 6L escapes.
        let cur_plane_mult = if round < 4 {
            cfg.plane_layer_mult.max(4)
        } else if round < 8 {
            4
        } else {
            2
        };
        let cur_dogbone = 0u32;
        let cur_smd_pen = smd_pen_for_round(cfg.allow_via_in_pad, round);
        let margin_shrink_nm = if round >= 4 { grid.pitch_nm / 3 } else { 0 };

        for tid in current_pending {
            if round >= min_budget_round && t_rep_start.elapsed().as_secs_f64() > repair_budget_s {
                next_pending.push(tid);
                continue;
            }
            let task = &tasks[tid];
            stamp_committed_into_dyn(grid, board, drc, task, main_scratch, margin_shrink_nm);
            if round >= 2 && matches!(task.goal, TaskGoal::Pad(_)) {
                main_scratch.steiner_goals = steiner_goal_cells(grid, board, drc, task);
            }
            let stems = committed_pad_exit_stems(board, grid, drc, task.src_pad_id, task.net_id);
            let rem = remaining_via_budget(drc, constraints, task.net_id);
            let route_res = route_task_drc_clean_seeded(
                board,
                grid,
                drc,
                task,
                tap_ports,
                main_scratch,
                constraints,
                via_cost,
                cur_plane_mult,
                round,
                cur_dogbone,
                None,
                cur_smd_pen,
                false,
                &stems,
                rem,
                cfg.enable_crosstalk_halo,
            );
            main_scratch.steiner_goals.clear();
            if let Some((segs, vias, gpath)) = route_res {
                let (seg_ids, via_ids) = commit_geometry(drc, &segs, &vias);
                stamp_xtalk(grid, board, constraints, xtalk, &segs, true);
                record_owner(&mut seg_to_task, &mut via_owners, &seg_ids, &via_ids, tid);
                committed[tid] = Some(CommittedTask {
                    seg_ids,
                    via_ids,
                    grid_path: gpath,
                });
                made_progress = true;
            } else {
                next_pending.push(tid);
            }
        }

        // Fallback: convert stalled PlaneDrop tasks to MST Pad tasks after `plane_fallback_round`.
        if round == plane_fallback_round && !next_pending.is_empty() {
            for &tid in &next_pending {
                if matches!(tasks[tid].goal, TaskGoal::PlaneDrop { .. }) {
                    let src_id = tasks[tid].src_pad_id;
                    let net_id = tasks[tid].net_id;
                    let src_pad = &board.pads[src_id];
                    let nearest = board
                        .net(net_id)
                        .pad_ids
                        .iter()
                        .copied()
                        .filter(|&pid| pid != src_id)
                        .min_by_key(|&pid| {
                            let p = &board.pads[pid];
                            ((p.x_nm - src_pad.x_nm) as f64).hypot((p.y_nm - src_pad.y_nm) as f64)
                                as i64
                        });
                    if let Some(dst_id) = nearest {
                        let dst_pad = &board.pads[dst_id];
                        let d = ((dst_pad.x_nm - src_pad.x_nm) as f64)
                            .hypot((dst_pad.y_nm - src_pad.y_nm) as f64)
                            as i64;
                        tasks[tid].goal = TaskGoal::Pad(dst_id);
                        tasks[tid].est_dist_nm = d;
                        tasks[tid].bbox_nm = (
                            src_pad.x_nm.min(dst_pad.x_nm),
                            src_pad.y_nm.min(dst_pad.y_nm),
                            src_pad.x_nm.max(dst_pad.x_nm),
                            src_pad.y_nm.max(dst_pad.y_nm),
                        );
                    }
                }
            }
        }

        // Wall-clock budget exit after `min_budget_round` (keeps a full Pass 1 retry after PlaneDrop fallback).
        if !next_pending.is_empty()
            && round >= min_budget_round
            && t_rep_start.elapsed().as_secs_f64() > repair_budget_s
        {
            break;
        }

        // Pass 2: bounded local rip-up & reroute with multi-blocker probe and
        // up to 3 blocker orderings; atomic rollback only if all orderings fail.
        if !next_pending.is_empty() {
            let blocker_slack = if round >= 6 {
                14_000_000i64
            } else {
                10_000_000i64
            };
            let ripup_shrink = grid.pitch_nm / 3;
            let ripup_dogbone = 0u32;
            let mut still_pending = Vec::new();
            let t_p2 = Instant::now();
            for tid in next_pending {
                if (round >= min_budget_round
                    && t_rep_start.elapsed().as_secs_f64() > repair_budget_s)
                    || t_p2.elapsed().as_secs_f64() > pass2_cap_s
                {
                    still_pending.push(tid);
                    continue;
                }
                let task = &tasks[tid];
                let probe = find_blocking_tasks(
                    board,
                    grid,
                    drc,
                    task,
                    tap_ports,
                    main_scratch,
                    constraints,
                    &seg_to_task,
                    &via_owners,
                    via_cost,
                    cur_plane_mult,
                    blocker_slack,
                    ripup_dogbone,
                    cur_smd_pen,
                    false,
                );
                let blockers = match probe {
                    BlockerProbe::Blockers(b) if !b.is_empty() && b.len() <= max_blockers => b,
                    _ => {
                        still_pending.push(tid);
                        continue;
                    }
                };
                let mut reversed = blockers.clone();
                reversed.reverse();
                let mut shortest_first = blockers.clone();
                shortest_first.sort_by_key(|&b| (tasks[b].est_dist_nm, b));
                let mut orderings: Vec<Vec<usize>> = Vec::new();
                let ordering_candidates: Vec<Vec<usize>> = if blockers.len() > 4 {
                    vec![blockers.clone(), reversed]
                } else {
                    vec![blockers.clone(), reversed, shortest_first]
                };
                for o in ordering_candidates {
                    if !orderings.contains(&o) {
                        orderings.push(o);
                    }
                }
                let mut succeeded = false;
                for ordering in orderings {
                    let mut saved_blockers: Vec<SavedBlocker> = Vec::new();
                    for &btid in &blockers {
                        if let Some(ct) = committed[btid].take() {
                            let bsegs: Vec<SegmentIR> = ct
                                .seg_ids
                                .iter()
                                .filter_map(|&sid| drc.segs.get(sid).and_then(|o| o.clone()))
                                .collect();
                            let bvias: Vec<ViaIR> = ct
                                .via_ids
                                .iter()
                                .filter_map(|&vid| drc.vias.get(vid).and_then(|o| o.clone()))
                                .collect();
                            saved_blockers.push((btid, bsegs.clone(), bvias, ct.grid_path.clone()));
                            stamp_xtalk(grid, board, constraints, xtalk, &bsegs, false);
                            remove_task_copper(
                                drc,
                                &mut seg_to_task,
                                &mut via_owners,
                                &ct.seg_ids,
                                &ct.via_ids,
                                btid,
                            );
                        }
                    }
                    stamp_committed_into_dyn(grid, board, drc, task, main_scratch, ripup_shrink);
                    if round >= 2 && matches!(task.goal, TaskGoal::Pad(_)) {
                        main_scratch.steiner_goals = steiner_goal_cells(grid, board, drc, task);
                    }
                    let stems =
                        committed_pad_exit_stems(board, grid, drc, task.src_pad_id, task.net_id);
                    let rem = remaining_via_budget(drc, constraints, task.net_id);
                    let tid_route = route_task_drc_clean_seeded(
                        board,
                        grid,
                        drc,
                        task,
                        tap_ports,
                        main_scratch,
                        constraints,
                        via_cost,
                        cur_plane_mult,
                        round + 4,
                        ripup_dogbone,
                        None,
                        smd_pen_for_round(cfg.allow_via_in_pad, round + 4),
                        tasks.len() >= 1_200,
                        &stems,
                        rem,
                        cfg.enable_crosstalk_halo,
                    );
                    main_scratch.steiner_goals.clear();
                    let mut new_entries: Vec<NewEntry> = Vec::new();
                    let mut ok = false;
                    if let Some((segs, vias, gpath)) = tid_route {
                        let (seg_ids, via_ids) = commit_geometry(drc, &segs, &vias);
                        stamp_xtalk(grid, board, constraints, xtalk, &segs, true);
                        record_owner(&mut seg_to_task, &mut via_owners, &seg_ids, &via_ids, tid);
                        new_entries.push((tid, seg_ids, via_ids, gpath));
                        ok = true;
                        for &btid in &ordering {
                            let btask = &tasks[btid];
                            stamp_committed_into_dyn(
                                grid,
                                board,
                                drc,
                                btask,
                                main_scratch,
                                ripup_shrink,
                            );
                            if round >= 2 && matches!(btask.goal, TaskGoal::Pad(_)) {
                                main_scratch.steiner_goals =
                                    steiner_goal_cells(grid, board, drc, btask);
                            }
                            let stems = committed_pad_exit_stems(
                                board,
                                grid,
                                drc,
                                btask.src_pad_id,
                                btask.net_id,
                            );
                            let rem = remaining_via_budget(drc, constraints, btask.net_id);
                            let blocker_route = route_task_drc_clean_seeded(
                                board,
                                grid,
                                drc,
                                btask,
                                tap_ports,
                                main_scratch,
                                constraints,
                                via_cost,
                                cur_plane_mult,
                                round + 3,
                                ripup_dogbone,
                                None,
                                smd_pen_for_round(cfg.allow_via_in_pad, round + 3),
                                true,
                                &stems,
                                rem,
                                cfg.enable_crosstalk_halo,
                            );
                            main_scratch.steiner_goals.clear();
                            if let Some((bsegs2, bvias2, bgpath)) = blocker_route {
                                let (bsids, bvids) = commit_geometry(drc, &bsegs2, &bvias2);
                                stamp_xtalk(grid, board, constraints, xtalk, &bsegs2, true);
                                record_owner(
                                    &mut seg_to_task,
                                    &mut via_owners,
                                    &bsids,
                                    &bvids,
                                    btid,
                                );
                                new_entries.push((btid, bsids, bvids, bgpath));
                            } else {
                                ok = false;
                                break;
                            }
                        }
                    }
                    if ok {
                        for (ntid, sids, vids, gp) in new_entries {
                            committed[ntid] = Some(CommittedTask {
                                seg_ids: sids,
                                via_ids: vids,
                                grid_path: gp,
                            });
                        }
                        made_progress = true;
                        succeeded = true;
                        break;
                    }
                    for (ntid, sids, vids, _) in new_entries {
                        stamp_xtalk_ids(grid, board, constraints, xtalk, drc, &sids, false);
                        remove_task_copper(
                            drc,
                            &mut seg_to_task,
                            &mut via_owners,
                            &sids,
                            &vids,
                            ntid,
                        );
                    }
                    for (btid, bsegs, bvias, bgp) in saved_blockers {
                        let (bsids, bvids) = commit_geometry(drc, &bsegs, &bvias);
                        stamp_xtalk(grid, board, constraints, xtalk, &bsegs, true);
                        record_owner(&mut seg_to_task, &mut via_owners, &bsids, &bvids, btid);
                        committed[btid] = Some(CommittedTask {
                            seg_ids: bsids,
                            via_ids: bvids,
                            grid_path: bgp,
                        });
                    }
                }
                if !succeeded {
                    still_pending.push(tid);
                }
            }
            next_pending = still_pending;
        }

        pending = next_pending;
        if !made_progress && round >= 12 {
            break;
        }
    }
    RepairOut {
        committed,
        seg_to_task,
        via_owners,
        repair_rounds_used,
        t_rep_start,
    }
}
