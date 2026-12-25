type ViaElimBest = (f64, Vec<SegmentIR>, Vec<ViaIR>, crate::types::GridPath);

use crate::geometry::commit_geometry;
use crate::geometry::record_owner;
use crate::geometry::remove_task_copper;
use crate::pipeline::ripup::route_task_drc_clean;
use crate::pipeline::ripup::stamp_committed_into_dyn;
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
/// Fix D: On 2-layer boards, try replacing each route containing vias with a 0-via single-layer route
/// (if DRC-clean and wirelength <= 1.30x original).
#[allow(clippy::too_many_arguments)]
pub(crate) fn eliminate_unnecessary_vias_2l(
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
    smd_via_pen: u32,
) -> usize {
    let mut eliminated = 0usize;
    for tid in 0..tasks.len() {
        let has_via = committed[tid]
            .as_ref()
            .is_some_and(|ct| !ct.via_ids.is_empty());
        if !has_via {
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
        let old_wl: f64 = old_segs
            .iter()
            .map(|s| ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64))
            .sum();

        remove_task_copper(drc, seg_to_task, via_owners, &ct.seg_ids, &ct.via_ids, tid);

        let task = &tasks[tid];
        stamp_committed_into_dyn(grid, board, drc, task, scratch, 0);
        let mut best_new: Option<ViaElimBest> = None;
        for layer_only in 0..2usize {
            if let Some((segs, vias, gpath)) = route_task_drc_clean(
                board,
                grid,
                drc,
                task,
                tap_ports,
                scratch,
                constraints,
                1000,
                0,
                4,
                0,
                Some(layer_only),
                smd_via_pen,
                false,
                true,
            ) {
                if !vias.is_empty() {
                    continue;
                }
                let wl: f64 = segs
                    .iter()
                    .map(|s| ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64))
                    .sum();
                if wl <= old_wl * 1.35 + 1_500_000.0 && best_new.as_ref().is_none_or(|b| wl < b.0) {
                    best_new = Some((wl, segs, vias, gpath));
                }
            }
        }

        if let Some((_, nsegs, nvias, ngpath)) = best_new {
            let (sids, vids) = commit_geometry(drc, &nsegs, &nvias);
            record_owner(seg_to_task, via_owners, &sids, &vids, tid);
            eliminated += old_vias.len();
            committed[tid] = Some(CommittedTask {
                seg_ids: sids,
                via_ids: vids,
                grid_path: ngpath,
            });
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
    eliminated
}
