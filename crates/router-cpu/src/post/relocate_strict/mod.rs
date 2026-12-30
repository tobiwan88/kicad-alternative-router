mod search;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_guards;
#[cfg(test)]
mod tests_plane;

pub(crate) use search::mark_smd_dead_access;
use search::{accept_candidate, route_strict_seeded, try_fine_roi, AcceptReq};

use crate::{
    config::RouterConfig,
    geometry::{
        commit_geometry,
        connectivity::{ContactMode, NetPartition},
        record_owner,
    },
    pipeline::{retry::mask::stamp_smd_pad_vias_dyn, ripup::stamp_committed_into_dyn},
    plane::PlaneGuard,
    post::{is_via_in_smd_pad, via_guard::coincident_same_net_via},
    types::{AStarScratch, CommittedTask, RouteTask, TapPort},
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{BoardIR, CompiledConstraints, RoutingGrid, ViaIR};
use std::collections::HashSet;

pub(crate) struct StrictRelocateCtx<'a> {
    pub board: &'a BoardIR,
    pub grid: &'a RoutingGrid,
    pub tasks: &'a [RouteTask],
    pub tap_ports: &'a [Vec<TapPort>],
    pub constraints: &'a CompiledConstraints,
    pub cfg: &'a RouterConfig,
    pub via_cost: u32,
    pub plane_layer_mult: u32,
}

fn count_new_phys_vip(board: &BoardIR, drc: &DrcEngine, vias: &[ViaIR]) -> usize {
    let mut seen: Vec<(i64, i64)> = Vec::new();
    let mut count = 0usize;
    for v in vias {
        if !is_via_in_smd_pad(board, v.x_nm, v.y_nm, v.diameter_nm) {
            continue;
        }
        if coincident_same_net_via(drc, v)
            || seen
                .iter()
                .any(|&(x, y)| ((v.x_nm - x) as f64).hypot((v.y_nm - y) as f64) <= 1_000.0)
        {
            continue;
        }
        seen.push((v.x_nm, v.y_nm));
        count += 1;
    }
    count
}

fn unique_ids(ids: &[usize], min_id: usize) -> Vec<usize> {
    let mut seen = HashSet::new();
    ids.iter()
        .copied()
        .filter(|&i| i >= min_id && seen.insert(i))
        .collect()
}

pub(crate) fn relocate_smd_via_in_pads_strict(
    ctx: &StrictRelocateCtx<'_>,
    drc: &mut DrcEngine,
    committed: &mut [Option<CommittedTask>],
    seg_to_task: &mut Vec<usize>,
    via_owners: &mut Vec<Vec<usize>>,
    scratch: &mut AStarScratch,
) -> usize {
    let (b, fsc, fvc) = (ctx.board, drc.fixed_seg_count, drc.fixed_via_count);
    let mut relocated = 0usize;
    let mut guard: Option<PlaneGuard> = None;
    for (tid, task) in ctx.tasks.iter().enumerate() {
        let old_vip = committed[tid].as_ref().map_or(0, |ct| {
            ct.via_ids
                .iter()
                .filter(|&&vid| vid >= fvc)
                .filter_map(|&vid| drc.vias[vid].as_ref())
                .filter(|v| is_via_in_smd_pad(b, v.x_nm, v.y_nm, v.diameter_nm))
                .count()
        });
        if old_vip == 0 {
            continue;
        }
        let before = NetPartition::of(b, drc, task.net_id, ContactMode::Exact);
        let pg = guard.get_or_insert_with(|| {
            PlaneGuard::capture_with(b, drc, ctx.cfg.phase6.plane_guard_mode())
        });
        let Some(ct) = committed[tid].take() else {
            continue;
        };
        let drop_sids: Vec<_> = unique_ids(&ct.seg_ids, fsc)
            .into_iter()
            .filter(|&sid| drc.segs.get(sid).and_then(Option::as_ref).is_some())
            .collect();
        let drop_vids: Vec<_> = unique_ids(&ct.via_ids, fvc)
            .into_iter()
            .filter(|&vid| {
                drc.vias.get(vid).and_then(Option::as_ref).is_some()
                    && via_owners
                        .get(vid)
                        .is_none_or(|owners| owners.iter().all(|&o| o == tid))
            })
            .collect();
        let removed_segs: Vec<_> = drop_sids
            .iter()
            .filter_map(|&i| drc.segs[i].clone())
            .collect();
        let removed_vias: Vec<_> = drop_vids
            .iter()
            .filter_map(|&i| drc.vias[i].clone())
            .collect();
        let fixed_sids: Vec<_> = ct.seg_ids.iter().copied().filter(|&i| i < fsc).collect();
        let fixed_vids: Vec<_> = ct.via_ids.iter().copied().filter(|&i| i < fvc).collect();

        // Removing inside DrcTxn ensures rollback restores exact slot IDs for PlaneGuard.
        let mut tx = DrcTxn::begin(drc);
        for &sid in &drop_sids {
            tx.remove_segment(sid);
        }
        for &vid in &drop_vids {
            tx.remove_via(vid);
        }
        let req = AcceptReq {
            task,
            old_vip,
            before: &before,
            removed_segs: &removed_segs,
            removed_vias: &removed_vias,
            pg,
        };
        mark_smd_dead_access(b, ctx.grid, task, ctx.tap_ports, scratch);
        stamp_committed_into_dyn(ctx.grid, b, tx.query(), task, scratch, 0);
        stamp_smd_pad_vias_dyn(b, ctx.grid, task.via_dia_nm, scratch);
        let main_hit = route_strict_seeded(
            ctx,
            ctx.grid,
            tx.query(),
            task,
            ctx.tap_ports,
            scratch,
            false,
        )
        .and_then(|cand| {
            accept_candidate(ctx, tx.query(), &req, &cand).map(|updates| (cand, updates))
        });
        scratch.dead_access.clear();
        let picked = main_hit.or_else(|| try_fine_roi(ctx, tx.query(), &req));
        let Some(((segs, vias, grid_path), updates)) = picked else {
            drop(tx);
            committed[tid] = Some(ct);
            continue;
        };
        tx.commit();
        for &sid in &drop_sids {
            if sid < seg_to_task.len() {
                seg_to_task[sid] = usize::MAX;
            }
        }
        for &vid in &ct.via_ids {
            if vid < via_owners.len() {
                via_owners[vid].retain(|&o| o != tid);
            }
        }
        let removed_vip = removed_vias
            .iter()
            .filter(|v| is_via_in_smd_pad(b, v.x_nm, v.y_nm, v.diameter_nm))
            .count();
        let new_phys_vip = count_new_phys_vip(b, drc, &vias);
        let (mut sids, mut vids) = commit_geometry(drc, &segs, &vias);
        sids.extend(fixed_sids);
        vids.extend(fixed_vids);
        record_owner(seg_to_task, via_owners, &sids, &vids, tid);
        relocated += removed_vip.saturating_sub(new_phys_vip);
        if let Some(g) = guard.as_mut() {
            g.apply_updates(updates);
        }
        committed[tid] = Some(CommittedTask {
            seg_ids: sids,
            via_ids: vids,
            grid_path,
        });
    }
    relocated
}
