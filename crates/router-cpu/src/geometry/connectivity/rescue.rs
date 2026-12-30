use super::graph::net_pad_components;
use crate::geometry::commit_geometry;
use crate::geometry::steiner_goal_cells;
use crate::geometry::try_commit_geometry;
use crate::pipeline::ripup::route_task_drc_clean;
use crate::pipeline::ripup::stamp_committed_into_dyn;
use crate::types::AStarScratch;
use crate::types::RouteTask;
use crate::types::TapPort;
use crate::types::TaskGoal;
use drc_check::DrcEngine;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::NetId;
use grid_core::RoutingGrid;
use std::collections::HashSet;
/// Final union-find connectivity rescue: bridge any net still split into
/// >= 2 pad components with bounded hard-blocked A* attempts (all of
/// > component B's tap ports + connected copper seeded as goals).
#[allow(clippy::too_many_arguments)]
pub(crate) fn final_connectivity_rescue(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    tap_ports: &[Vec<TapPort>],
    constraints: &CompiledConstraints,
    via_cost: u32,
    scratch: &mut AStarScratch,
    strict_smd: bool,
) -> usize {
    let t_rescue = std::time::Instant::now();
    let rescue_budget_s = if board.pads.len() >= 1_200 {
        15.0
    } else {
        10.0
    };
    let fast_rescue = board.pads.len() >= 1_000;
    let max_pairs = if fast_rescue { 3 } else { 8 };
    let mut bridges = 0usize;
    if board.via_defs.is_empty() {
        return 0;
    }
    let net_ids: Vec<NetId> = board.nets.iter().map(|n| n.id).collect();
    for net_id in net_ids {
        if t_rescue.elapsed().as_secs_f64() > rescue_budget_s {
            break;
        }
        let net = board.net(net_id);
        if net.pad_ids.len() < 2 {
            continue;
        }
        for _attempt in 0..32 {
            if t_rescue.elapsed().as_secs_f64() > rescue_budget_s {
                break;
            }
            let comps = net_pad_components(board, drc, net_id);
            if comps.len() < 2 {
                break;
            }
            let comp_a: Vec<usize> = comps[0].clone();
            let comp_b: Vec<usize> = comps[1].clone();
            // `max_vias` budget for this net: active mutable vias already
            // committed count against it; rescue must never exceed it.
            let rem_vias: Option<usize> = constraints
                .for_net(net_id)
                .and_then(|nc| nc.max_vias)
                .map(|mv| {
                    let used_vias = drc.vias[drc.fixed_via_count..]
                        .iter()
                        .flatten()
                        .filter(|v| v.net_id == net_id)
                        .count();
                    mv.saturating_sub(used_vias)
                });
            // Goal cells: all tap ports of B plus copper connected to B pads.
            let mut goal_cells: Vec<usize> = Vec::new();
            for &pb in &comp_b {
                if pb < tap_ports.len() {
                    for tp in &tap_ports[pb] {
                        goal_cells.push(grid.cell_idx(tp.gx, tp.gy, tp.layer));
                    }
                }
                let vd_idx = net.via_def_idx.min(board.via_defs.len() - 1);
                let vd = &board.via_defs[vd_idx];
                let synth_goal = RouteTask {
                    id: 0,
                    net_id,
                    class_id: net.class_id,
                    width_nm: net.width_nm,
                    via_dia_nm: vd.diameter_nm,
                    via_drill_nm: vd.drill_nm,
                    via_def_idx: vd_idx,
                    src_pad_id: pb,
                    goal: TaskGoal::Pad(pb),
                    est_dist_nm: 0,
                    bbox_nm: board.bbox_nm,
                };
                goal_cells.extend(steiner_goal_cells(grid, board, drc, &synth_goal));
            }
            goal_cells.sort_unstable();
            goal_cells.dedup();
            let mut pairs: Vec<(i64, usize, usize)> = Vec::new();
            for &pa in &comp_a {
                for &pb in &comp_b {
                    let a = &board.pads[pa];
                    let b = &board.pads[pb];
                    let d = (((b.x_nm - a.x_nm) as f64).hypot((b.y_nm - a.y_nm) as f64)) as i64;
                    pairs.push((d, pa, pb));
                }
            }
            pairs.sort_unstable();
            let mut bridged = false;
            for &(dist, pa, pb) in pairs.iter().take(max_pairs) {
                if t_rescue.elapsed().as_secs_f64() > rescue_budget_s {
                    break;
                }
                let vd_idx = net.via_def_idx.min(board.via_defs.len() - 1);
                let vd = &board.via_defs[vd_idx];
                let a = &board.pads[pa];
                let b = &board.pads[pb];
                let synth = RouteTask {
                    id: 0,
                    net_id,
                    class_id: net.class_id,
                    width_nm: net.width_nm,
                    via_dia_nm: vd.diameter_nm,
                    via_drill_nm: vd.drill_nm,
                    via_def_idx: vd_idx,
                    src_pad_id: pa,
                    goal: TaskGoal::Pad(pb),
                    est_dist_nm: dist,
                    bbox_nm: (
                        a.x_nm.min(b.x_nm),
                        a.y_nm.min(b.y_nm),
                        a.x_nm.max(b.x_nm),
                        a.y_nm.max(b.y_nm),
                    ),
                };
                scratch.steiner_goals = goal_cells.clone();
                scratch.steiner_goal_pads = comp_b.clone();
                let route = if strict_smd {
                    stamp_committed_into_dyn(grid, board, drc, &synth, scratch, 0);
                    crate::pipeline::retry::mask::stamp_smd_pad_vias_dyn(
                        board,
                        grid,
                        vd.diameter_nm,
                        scratch,
                    );
                    crate::post::mark_smd_dead_access(board, grid, &synth, tap_ports, scratch);
                    let stems = crate::search::committed_pad_exit_stems(
                        board,
                        grid,
                        drc,
                        synth.src_pad_id,
                        synth.net_id,
                    );
                    let rem = crate::search::remaining_via_budget(drc, constraints, synth.net_id);
                    let strict = crate::pipeline::ripup::route_task_drc_clean_seeded(
                        board,
                        grid,
                        drc,
                        &synth,
                        tap_ports,
                        scratch,
                        constraints,
                        via_cost,
                        4,
                        12,
                        0,
                        None,
                        1500,
                        fast_rescue,
                        &stems,
                        rem,
                        true,
                        None,
                    );
                    scratch.dead_access.clear();
                    strict.or_else(|| {
                        stamp_committed_into_dyn(grid, board, drc, &synth, scratch, 0);
                        route_task_drc_clean(
                            board,
                            grid,
                            drc,
                            &synth,
                            tap_ports,
                            scratch,
                            constraints,
                            via_cost,
                            4,
                            12,
                            0,
                            None,
                            750,
                            fast_rescue,
                            true,
                        )
                    })
                } else {
                    stamp_committed_into_dyn(grid, board, drc, &synth, scratch, 0);
                    route_task_drc_clean(
                        board,
                        grid,
                        drc,
                        &synth,
                        tap_ports,
                        scratch,
                        constraints,
                        via_cost,
                        4,
                        12,
                        0,
                        None,
                        180,
                        fast_rescue,
                        true,
                    )
                };
                scratch.steiner_goals.clear();
                scratch.steiner_goal_pads.clear();
                if let Some((segs, vias, _gpath)) = route {
                    // Reject candidates whose newly added (non-coincident)
                    // vias would exceed the net's remaining `max_vias`
                    // budget; with rem_vias == 0 only zero-via candidates
                    // may commit, so the budget is never exceeded.
                    if let Some(rem) = rem_vias {
                        let mut new_positions: HashSet<(i64, i64)> = HashSet::new();
                        for v in &vias {
                            let coincident = drc.vias.iter().flatten().any(|o| {
                                o.net_id == v.net_id
                                    && ((o.x_nm - v.x_nm) as f64).hypot((o.y_nm - v.y_nm) as f64)
                                        <= 1_000.0
                            });
                            if !coincident {
                                new_positions.insert((v.x_nm, v.y_nm));
                            }
                        }
                        if new_positions.len() > rem {
                            continue;
                        }
                    }
                    if try_commit_geometry(drc, &segs, &vias) {
                        commit_geometry(drc, &segs, &vias);
                        bridges += 1;
                        bridged = true;
                        break;
                    }
                }
            }
            if !bridged {
                break;
            }
        }
    }
    bridges
}
