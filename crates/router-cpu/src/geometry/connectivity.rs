use crate::geometry::commit_geometry;
use crate::geometry::steiner_goal_cells;
use crate::geometry::try_commit_geometry;
use crate::pipeline::ripup::route_task_drc_clean;
use crate::pipeline::ripup::stamp_committed_into_dyn;
use crate::types::AStarScratch;
use crate::types::Dsu;
use crate::types::RouteTask;
use crate::types::TapPort;
use crate::types::TaskGoal;
use drc_check::DrcEngine;
use grid_core::geom::dist_pt_seg;
use grid_core::geom::dist_seg_seg;
use grid_core::geom::point_in_polygon;
use grid_core::pad_to_point_dist;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::NetId;
use grid_core::RoutingGrid;
use grid_core::SegmentIR;
use grid_core::ViaIR;
use std::collections::HashSet;
/// Pad-component groups for one net over pads, planes, and active copper
/// (1.5 um / half-width tolerance, matching `build_fixed_connectivity`).
pub(crate) fn net_pad_components(
    board: &BoardIR,
    drc: &DrcEngine,
    net_id: NetId,
) -> Vec<Vec<usize>> {
    let net = board.net(net_id);
    let pad_ids = net.pad_ids.clone();
    let np = pad_ids.len();
    if np < 2 {
        return Vec::new();
    }
    let planes: Vec<usize> = board
        .planes
        .iter()
        .enumerate()
        .filter(|(_, p)| p.net_id == net_id)
        .map(|(i, _)| i)
        .collect();
    let segs: Vec<&SegmentIR> = drc
        .segs
        .iter()
        .flatten()
        .filter(|s| s.net_id == net_id)
        .collect();
    let vias: Vec<&ViaIR> = drc
        .vias
        .iter()
        .flatten()
        .filter(|v| v.net_id == net_id)
        .collect();
    let npl = planes.len();
    let ns = segs.len();
    let nv = vias.len();
    let off_pl = np;
    let off_seg = np + npl;
    let off_via = off_seg + ns;
    let mut dsu = Dsu::new(np + npl + ns + nv);
    let tol = 1_500.0f64;
    let nl = board.num_layers();
    // Pad <-> pad
    for i in 0..np {
        let pa = &board.pads[pad_ids[i]];
        for j in (i + 1)..np {
            let pb = &board.pads[pad_ids[j]];
            if (pa.layer_mask & pb.layer_mask) == 0 {
                continue;
            }
            if pad_to_point_dist(pa, pb.x_nm, pb.y_nm) - pb.bound_r_nm as f64 <= tol {
                dsu.union(i, j);
            }
        }
    }
    // Pad <-> plane / seg / via
    for (pi, &pid) in pad_ids.iter().enumerate() {
        let pad = &board.pads[pid];
        for (li, &pl) in planes.iter().enumerate() {
            let p = &board.planes[pl];
            if (pad.layer_mask & (1u64 << p.layer_idx)) != 0
                && point_in_polygon(pad.x_nm, pad.y_nm, &p.polygon_nm)
            {
                dsu.union(pi, off_pl + li);
            }
        }
        for (si, s) in segs.iter().enumerate() {
            if (pad.layer_mask & (1u64 << s.layer_idx)) == 0 {
                continue;
            }
            if dist_pt_seg(pad.x_nm, pad.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
                <= (pad.bound_r_nm + s.width_nm / 2) as f64 + tol
            {
                dsu.union(pi, off_seg + si);
            }
        }
        for (vi, v) in vias.iter().enumerate() {
            let lo = v.top_layer.min(nl.saturating_sub(1));
            let hi = v.bottom_layer.min(nl.saturating_sub(1));
            let shares = (lo..=hi).any(|l| (pad.layer_mask & (1u64 << l)) != 0);
            if shares && pad_to_point_dist(pad, v.x_nm, v.y_nm) <= (v.diameter_nm / 2) as f64 + tol
            {
                dsu.union(pi, off_via + vi);
            }
        }
    }
    // Seg <-> plane, seg <-> seg, seg <-> via
    for (si, s) in segs.iter().enumerate() {
        for (li, &pl) in planes.iter().enumerate() {
            let p = &board.planes[pl];
            if p.layer_idx != s.layer_idx {
                continue;
            }
            if point_in_polygon(s.ax_nm, s.ay_nm, &p.polygon_nm)
                || point_in_polygon(s.bx_nm, s.by_nm, &p.polygon_nm)
                || point_in_polygon(
                    (s.ax_nm + s.bx_nm) / 2,
                    (s.ay_nm + s.by_nm) / 2,
                    &p.polygon_nm,
                )
            {
                dsu.union(off_seg + si, off_pl + li);
            }
        }
        for (sj, o) in segs.iter().enumerate().skip(si + 1) {
            if o.layer_idx != s.layer_idx {
                continue;
            }
            let reach = ((s.width_nm + o.width_nm) / 2) as f64 + tol;
            let margin = reach as i64;
            if s.ax_nm.min(s.bx_nm) - margin > o.ax_nm.max(o.bx_nm)
                || o.ax_nm.min(o.bx_nm) - margin > s.ax_nm.max(s.bx_nm)
                || s.ay_nm.min(s.by_nm) - margin > o.ay_nm.max(o.by_nm)
                || o.ay_nm.min(o.by_nm) - margin > s.ay_nm.max(s.by_nm)
            {
                continue;
            }
            if dist_seg_seg(
                s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm, o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm,
            ) <= reach
            {
                dsu.union(off_seg + si, off_seg + sj);
            }
        }
        for (vi, v) in vias.iter().enumerate() {
            let lo = v.top_layer.min(v.bottom_layer);
            let hi = v.top_layer.max(v.bottom_layer);
            if s.layer_idx < lo || s.layer_idx > hi {
                continue;
            }
            if dist_pt_seg(v.x_nm, v.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
                <= (v.diameter_nm / 2 + s.width_nm / 2) as f64 + tol
            {
                dsu.union(off_seg + si, off_via + vi);
            }
        }
    }
    // Via <-> plane, via <-> via
    for (vi, v) in vias.iter().enumerate() {
        let lo = v.top_layer.min(v.bottom_layer);
        let hi = v.top_layer.max(v.bottom_layer);
        for (li, &pl) in planes.iter().enumerate() {
            let p = &board.planes[pl];
            if p.layer_idx >= lo
                && p.layer_idx <= hi
                && point_in_polygon(v.x_nm, v.y_nm, &p.polygon_nm)
            {
                dsu.union(off_via + vi, off_pl + li);
            }
        }
        for (vj, o) in vias.iter().enumerate().skip(vi + 1) {
            let olo = o.top_layer.min(o.bottom_layer);
            let ohi = o.top_layer.max(o.bottom_layer);
            if hi < olo || ohi < lo {
                continue;
            }
            let d = ((v.x_nm - o.x_nm) as f64).hypot((v.y_nm - o.y_nm) as f64);
            if d <= ((v.diameter_nm + o.diameter_nm) / 2) as f64 + tol {
                dsu.union(off_via + vi, off_via + vj);
            }
        }
    }
    let mut groups: Vec<Vec<usize>> = Vec::new();
    let mut roots: Vec<usize> = Vec::new();
    for (pi, &pid) in pad_ids.iter().enumerate() {
        let root = dsu.find(pi);
        match roots.iter().position(|&r| r == root) {
            Some(gi) => groups[gi].push(pid),
            None => {
                roots.push(root);
                groups.push(vec![pid]);
            }
        }
    }
    groups
}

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
                stamp_committed_into_dyn(grid, board, drc, &synth, scratch, 0);
                scratch.steiner_goals = goal_cells.clone();
                scratch.steiner_goal_pads = comp_b.clone();
                let route = route_task_drc_clean(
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
                );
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
