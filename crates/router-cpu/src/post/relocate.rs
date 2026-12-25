use crate::geometry::commit_geometry;
use crate::geometry::record_owner;
use crate::geometry::remove_task_copper;
use crate::pipeline::ripup::route_task_drc_clean;
use crate::pipeline::ripup::stamp_committed_into_dyn;
use crate::post::is_dogbone_ok;
use crate::post::is_via_in_smd_pad;
use crate::types::AStarScratch;
use crate::types::CommittedTask;
use crate::types::RouteTask;
use crate::types::TapPort;
use crate::types::TaskGoal;
use drc_check::DrcEngine;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::RoutingGrid;
use grid_core::SegmentIR;
use grid_core::ViaIR;
/// Guaranteed-monotone post-Phase-C thermal polish: relocates committed outer-pour SMD
/// `PlaneDrop` vias that landed via-in-pad (`!is_dogbone_ok`) cleanly off-pad, rolling back
/// atomically if no DRC-clean dogbone exists.
#[allow(clippy::too_many_arguments)]
pub(crate) fn polish_via_in_pad_thermals(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    tasks: &[RouteTask],
    tap_ports: &[Vec<TapPort>],
    committed: &mut [Option<CommittedTask>],
    seg_to_task: &mut Vec<usize>,
    via_owners: &mut Vec<Vec<usize>>,
    scratch: &mut AStarScratch,
    constraints: &CompiledConstraints,
    via_cost: u32,
    dogbone_penalty: u32,
    smd_via_pen: u32,
) -> usize {
    let mut relocated = 0usize;
    for tid in 0..tasks.len() {
        let task = &tasks[tid];
        if !matches!(task.goal, TaskGoal::PlaneDrop { .. }) {
            continue;
        }
        let src_pad = &board.pads[task.src_pad_id];
        if src_pad.is_through_hole || !board.outer_pour_covers_pad(src_pad) {
            continue;
        }
        let needs_polish = committed[tid].as_ref().is_some_and(|ct| {
            ct.via_ids.iter().any(|&vid| {
                drc.vias[vid].as_ref().is_some_and(|v| {
                    !is_dogbone_ok(board, task.src_pad_id, task.via_dia_nm, v.x_nm, v.y_nm)
                })
            })
        });
        if !needs_polish {
            continue;
        }

        let ct = committed[tid].take().unwrap();
        let old_segs: Vec<SegmentIR> = ct
            .seg_ids
            .iter()
            .filter_map(|&sid| drc.segs[sid].clone())
            .collect();
        let old_vias: Vec<ViaIR> = ct
            .via_ids
            .iter()
            .filter_map(|&vid| drc.vias[vid].clone())
            .collect();

        remove_task_copper(drc, seg_to_task, via_owners, &ct.seg_ids, &ct.via_ids, tid);

        stamp_committed_into_dyn(grid, board, drc, task, scratch, 0);
        let new_route = route_task_drc_clean(
            board,
            grid,
            drc,
            task,
            tap_ports,
            scratch,
            constraints,
            via_cost,
            1,
            4,
            dogbone_penalty,
            None,
            smd_via_pen,
            false,
            true,
        );
        let accept = new_route.as_ref().is_some_and(|(_, vias, _)| {
            !vias.is_empty()
                && vias
                    .iter()
                    .all(|v| is_dogbone_ok(board, task.src_pad_id, task.via_dia_nm, v.x_nm, v.y_nm))
        });

        if accept {
            let (nsegs, nvias, ngpath) = new_route.unwrap();
            let (sids, vids) = commit_geometry(drc, &nsegs, &nvias);
            record_owner(seg_to_task, via_owners, &sids, &vids, tid);
            committed[tid] = Some(CommittedTask {
                seg_ids: sids,
                via_ids: vids,
                grid_path: ngpath,
            });
            relocated += 1;
        } else {
            let (sids, vids) = commit_geometry(drc, &old_segs, &old_vias);
            record_owner(seg_to_task, via_owners, &sids, &vids, tid);
            committed[tid] = Some(CommittedTask {
                seg_ids: sids,
                via_ids: vids,
                grid_path: ct.grid_path,
            });
        }
    }
    relocated
}

/// Monotone post-Phase-C pass: relocate committed vias that landed in small SMD pads
/// (any pad, any net) with a strong `smd_via_pen`, accepting only strict improvements.
#[allow(clippy::too_many_arguments)]
pub(crate) fn relocate_smd_via_in_pads(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    tasks: &[RouteTask],
    tap_ports: &[Vec<TapPort>],
    committed: &mut [Option<CommittedTask>],
    seg_to_task: &mut Vec<usize>,
    via_owners: &mut Vec<Vec<usize>>,
    scratch: &mut AStarScratch,
    constraints: &CompiledConstraints,
    via_cost: u32,
    plane_layer_mult: u32,
) -> usize {
    let mut relocated = 0usize;
    let fixed_via_count = drc.fixed_via_count;
    for tid in 0..tasks.len() {
        let old_vip = match &committed[tid] {
            Some(ct) => ct
                .via_ids
                .iter()
                .filter(|&&vid| vid >= fixed_via_count)
                .filter_map(|&vid| drc.vias[vid].clone())
                .filter(|v| is_via_in_smd_pad(board, v.x_nm, v.y_nm, v.diameter_nm))
                .count(),
            None => 0,
        };
        if old_vip == 0 {
            continue;
        }
        let task = &tasks[tid];
        let ct = committed[tid].take().unwrap();
        let mut old_segs: Vec<SegmentIR> = Vec::new();
        let mut old_vias: Vec<ViaIR> = Vec::new();
        for &sid in &ct.seg_ids {
            if sid >= drc.fixed_seg_count {
                if let Some(s) = drc.segs[sid].clone() {
                    old_segs.push(s);
                }
            }
        }
        for &vid in &ct.via_ids {
            if vid >= fixed_via_count {
                if let Some(v) = drc.vias[vid].clone() {
                    old_vias.push(v);
                }
            }
        }
        remove_task_copper(drc, seg_to_task, via_owners, &ct.seg_ids, &ct.via_ids, tid);
        // Preserve any fixed-owned ids in ct (none expected for committed tasks) so rollback is exact.
        let kept_seg_ids: Vec<usize> = ct
            .seg_ids
            .iter()
            .copied()
            .filter(|&sid| sid < drc.fixed_seg_count)
            .collect();
        let kept_via_ids: Vec<usize> = ct
            .via_ids
            .iter()
            .copied()
            .filter(|&vid| vid < fixed_via_count)
            .collect();

        stamp_committed_into_dyn(grid, board, drc, task, scratch, 0);
        let new_route = route_task_drc_clean(
            board,
            grid,
            drc,
            task,
            tap_ports,
            scratch,
            constraints,
            via_cost,
            plane_layer_mult,
            4,
            0,
            None,
            1500,
            false,
            true,
        );
        let new_vip = new_route.as_ref().map_or(usize::MAX, |(_, vias, _)| {
            vias.iter()
                .filter(|v| is_via_in_smd_pad(board, v.x_nm, v.y_nm, v.diameter_nm))
                .count()
        });
        if let Some((nsegs, nvias, ngpath)) = new_route.filter(|_| new_vip < old_vip) {
            let (mut sids, mut vids) = commit_geometry(drc, &nsegs, &nvias);
            sids.extend(kept_seg_ids);
            vids.extend(kept_via_ids);
            record_owner(seg_to_task, via_owners, &sids, &vids, tid);
            committed[tid] = Some(CommittedTask {
                seg_ids: sids,
                via_ids: vids,
                grid_path: ngpath,
            });
            relocated += old_vip - new_vip;
        } else {
            let (mut sids, mut vids) = commit_geometry(drc, &old_segs, &old_vias);
            sids.extend(kept_seg_ids);
            vids.extend(kept_via_ids);
            record_owner(seg_to_task, via_owners, &sids, &vids, tid);
            committed[tid] = Some(CommittedTask {
                seg_ids: sids,
                via_ids: vids,
                grid_path: ct.grid_path,
            });
        }
    }
    relocated
}
