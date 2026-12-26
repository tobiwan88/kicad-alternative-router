type RoutedGeometry = (Vec<SegmentIR>, Vec<ViaIR>, crate::types::GridPath);

use crate::escape::SiteShield;
use crate::geometry::path_to_geometry_ex;
use crate::search::{astar_shielded, HardBlockedOpts};
use crate::search::{committed_pad_exit_stems, intra_path_bad_via, pad_exit_stem_is_legal};
use crate::search::{remaining_via_budget, via_budget_excess_idx};
use crate::transaction::{owners_of, CopperState, OwnerSet};
use crate::types::{AStarScratch, RouteTask, TapPort, TaskGoal};
use drc_check::DrcEngine;
use grid_core::geom::dist_pt_seg;
use grid_core::{BoardIR, CompiledConstraints, RoutingGrid, SegmentIR, ViaIR};

pub(crate) fn stamp_committed_into_dyn(
    grid: &RoutingGrid,
    board: &BoardIR,
    drc: &DrcEngine,
    task: &RouteTask,
    scratch: &mut AStarScratch,
    shrink_nm: i64,
) {
    let dgen = scratch.next_dyn_gen();
    let hw = task.width_nm / 2;
    let vr = task.via_dia_nm / 2;
    let dr = task.via_drill_nm / 2;
    let pitch = grid.pitch_nm;
    let w = grid.width;
    let h = grid.height;

    for seg in drc.segs.iter().flatten() {
        if seg.net_id == task.net_id {
            continue;
        }
        let clr = board.pair_clearance_nm(task.net_id, seg.net_id);
        let r_wire = (seg.width_nm / 2 + hw + clr - shrink_nm).max(0);
        let r_via =
            (seg.width_nm / 2 + vr + clr.max(board.rules.min_hole_clearance_nm) - shrink_nm).max(0);
        let r_max = r_wire.max(r_via);
        let gx0 = (((seg.ax_nm.min(seg.bx_nm) - r_max - grid.origin_x_nm) / pitch).max(0)) as usize;
        let gy0 = (((seg.ay_nm.min(seg.by_nm) - r_max - grid.origin_y_nm) / pitch).max(0)) as usize;
        let gx1 = (((seg.ax_nm.max(seg.bx_nm) + r_max - grid.origin_x_nm) / pitch + 1)
            .min(w as i64 - 1)) as usize;
        let gy1 = (((seg.ay_nm.max(seg.by_nm) + r_max - grid.origin_y_nm) / pitch + 1)
            .min(h as i64 - 1)) as usize;
        if gx0 > gx1 || gy0 > gy1 {
            continue;
        }
        let rw_f = r_wire as f64 + 500.0;
        let rv_f = r_via as f64 + 500.0;
        for y in gy0..=gy1 {
            let yn = grid.origin_y_nm + y as i64 * pitch;
            for x in gx0..=gx1 {
                let xn = grid.origin_x_nm + x as i64 * pitch;
                let d = dist_pt_seg(xn, yn, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm);
                if d <= rw_f {
                    scratch.dyn_stamp[grid.cell_idx(x, y, seg.layer_idx)] = dgen;
                }
                if d <= rv_f {
                    scratch.dyn_via_stamp[grid.col_idx(x, y)] = dgen;
                }
            }
        }
    }

    for v in drc.vias.iter().flatten() {
        if v.net_id == task.net_id {
            continue;
        }
        let clr = board.pair_clearance_nm(task.net_id, v.net_id);
        let r_wire = (v.diameter_nm / 2 + hw + clr.max(board.rules.min_hole_clearance_nm)
            - shrink_nm)
            .max(0);
        let r_via = ((v.diameter_nm / 2 + vr + clr)
            .max(v.drill_nm / 2 + dr + board.rules.min_hole_to_hole_nm)
            .max(v.drill_nm / 2 + vr + board.rules.min_hole_clearance_nm)
            - shrink_nm)
            .max(0);
        let r_max = r_wire.max(r_via);
        let gx0 = (((v.x_nm - r_max - grid.origin_x_nm) / pitch).max(0)) as usize;
        let gy0 = (((v.y_nm - r_max - grid.origin_y_nm) / pitch).max(0)) as usize;
        let gx1 = (((v.x_nm + r_max - grid.origin_x_nm) / pitch + 1).min(w as i64 - 1)) as usize;
        let gy1 = (((v.y_nm + r_max - grid.origin_y_nm) / pitch + 1).min(h as i64 - 1)) as usize;
        if gx0 > gx1 || gy0 > gy1 {
            continue;
        }
        let rw_f = r_wire as f64 + 500.0;
        let rv_f = r_via as f64 + 500.0;
        for y in gy0..=gy1 {
            let yn = grid.origin_y_nm + y as i64 * pitch;
            for x in gx0..=gx1 {
                let xn = grid.origin_x_nm + x as i64 * pitch;
                let d = ((xn - v.x_nm) as f64).hypot((yn - v.y_nm) as f64);
                if d <= rw_f {
                    for l in 0..grid.layers {
                        scratch.dyn_stamp[grid.cell_idx(x, y, l)] = dgen;
                    }
                }
                if d <= rv_f {
                    scratch.dyn_via_stamp[grid.col_idx(x, y)] = dgen;
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn route_task_drc_clean(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    task: &RouteTask,
    tap_ports: &[Vec<TapPort>],
    scratch: &mut AStarScratch,
    constraints: &CompiledConstraints,
    via_cost: u32,
    plane_layer_mult: u32,
    round: usize,
    dogbone_penalty: u32,
    force_layer: Option<usize>,
    smd_via_pen: u32,
    fast_mode: bool,
    enable_crosstalk_halo: bool,
) -> Option<RoutedGeometry> {
    scratch.dead_access.clear();
    let stems = committed_pad_exit_stems(board, grid, drc, task.src_pad_id, task.net_id);
    let rem = remaining_via_budget(drc, constraints, task.net_id);
    route_task_drc_clean_seeded(
        board,
        grid,
        drc,
        task,
        tap_ports,
        scratch,
        constraints,
        via_cost,
        plane_layer_mult,
        round,
        dogbone_penalty,
        force_layer,
        smd_via_pen,
        fast_mode,
        &stems,
        rem,
        enable_crosstalk_halo,
        None,
    )
}

pub(crate) fn seg_matches(a: &SegmentIR, b: &SegmentIR) -> bool {
    let close =
        |x1: i64, y1: i64, x2: i64, y2: i64| ((x1 - x2) as f64).hypot((y1 - y2) as f64) <= 1_000.0;
    a.net_id == b.net_id
        && a.layer_idx == b.layer_idx
        && ((close(a.ax_nm, a.ay_nm, b.ax_nm, b.ay_nm)
            && close(a.bx_nm, a.by_nm, b.bx_nm, b.by_nm))
            || (close(a.ax_nm, a.ay_nm, b.bx_nm, b.by_nm)
                && close(a.bx_nm, a.by_nm, b.ax_nm, b.ay_nm))
            || (dist_pt_seg(b.ax_nm, b.ay_nm, a.ax_nm, a.ay_nm, a.bx_nm, a.by_nm) <= 2_000.0
                && dist_pt_seg(b.bx_nm, b.by_nm, a.ax_nm, a.ay_nm, a.bx_nm, a.by_nm) <= 2_000.0))
}

/// Bans the segment's midpoint cell, or both end cells once the midpoint is banned.
fn ban_segment(grid: &RoutingGrid, scratch: &mut AStarScratch, bgen: u32, s: &SegmentIR) {
    let mx = (s.ax_nm + s.bx_nm) / 2;
    let my = (s.ay_nm + s.by_nm) / 2;
    let (cx, cy) = grid.nm_to_cell_clamped(mx, my);
    let idx = grid.cell_idx(cx, cy, s.layer_idx);
    if scratch.ban_stamp[idx] == bgen {
        let (ax, ay) = grid.nm_to_cell_clamped(s.ax_nm, s.ay_nm);
        let (bx, by) = grid.nm_to_cell_clamped(s.bx_nm, s.by_nm);
        scratch.ban_stamp[grid.cell_idx(ax, ay, s.layer_idx)] = bgen;
        scratch.ban_stamp[grid.cell_idx(bx, by, s.layer_idx)] = bgen;
    } else {
        scratch.ban_stamp[idx] = bgen;
    }
}

/// Bans the cells and columns where the path hits immovable copper. Returns
/// whether anything new was banned, i.e. whether a retry can differ.
pub(crate) fn ban_static(
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    state: &CopperState,
    scratch: &mut AStarScratch,
    bgen: u32,
    segs: &[SegmentIR],
    vias: &[ViaIR],
) -> bool {
    let mut progress = false;
    for s in segs {
        if owners_of(drc, state, std::slice::from_ref(s), &[]) != OwnerSet::Static {
            continue;
        }
        let (dx, dy) = (s.bx_nm - s.ax_nm, s.by_nm - s.ay_nm);
        let steps = (dx.abs().max(dy.abs()) / grid.pitch_nm).max(1);
        let mut located = false;
        for i in 0..=steps {
            let (x, y) = (s.ax_nm + dx * i / steps, s.ay_nm + dy * i / steps);
            let dot = SegmentIR {
                ax_nm: x,
                ay_nm: y,
                bx_nm: x,
                by_nm: y,
                ..s.clone()
            };
            if owners_of(drc, state, &[dot], &[]) == OwnerSet::Static {
                let (gx, gy) = grid.nm_to_cell_clamped(x, y);
                let ban = &mut scratch.ban_stamp[grid.cell_idx(gx, gy, s.layer_idx)];
                progress |= *ban != bgen;
                *ban = bgen;
                located = true;
            }
        }
        if !located {
            ban_segment(grid, scratch, bgen, s);
            progress = true;
        }
    }
    for v in vias {
        if owners_of(drc, state, &[], std::slice::from_ref(v)) == OwnerSet::Static {
            let (gx, gy) = grid.nm_to_cell_clamped(v.x_nm, v.y_nm);
            let ban = &mut scratch.ban_via_stamp[grid.col_idx(gx, gy)];
            progress |= *ban != bgen;
            *ban = bgen;
        }
    }
    progress
}

pub(crate) fn access_landings(
    grid: &RoutingGrid,
    task: &RouteTask,
    tap_ports: &[Vec<TapPort>],
    bad_seg: Option<&SegmentIR>,
    bad_via: Option<&ViaIR>,
) -> Vec<usize> {
    let mut pads = vec![task.src_pad_id];
    if let TaskGoal::Pad(dst) = task.goal {
        pads.push(dst);
    }
    let mut out = Vec::new();
    for &pid in &pads {
        let Some(ports) = tap_ports.get(pid) else {
            continue;
        };
        for p in ports {
            let Some(ap) = p.access.as_deref() else {
                continue;
            };
            let hit = bad_seg.is_some_and(|bs| {
                ap.geom.segs.iter().any(|s| seg_matches(bs, s))
                    || ap.stub.iter().any(|s| seg_matches(bs, s))
            }) || bad_via.is_some_and(|bv| {
                bv.net_id == ap.geom.via.net_id
                    && ((bv.x_nm - ap.geom.via.x_nm) as f64)
                        .hypot((bv.y_nm - ap.geom.via.y_nm) as f64)
                        <= 1_000.0
            });
            if hit {
                out.push(grid.cell_idx(p.gx, p.gy, p.layer));
            }
        }
    }
    out
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn route_task_drc_clean_seeded(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    task: &RouteTask,
    tap_ports: &[Vec<TapPort>],
    scratch: &mut AStarScratch,
    constraints: &CompiledConstraints,
    via_cost: u32,
    plane_layer_mult: u32,
    round: usize,
    dogbone_penalty: u32,
    force_layer: Option<usize>,
    smd_via_pen: u32,
    fast_mode: bool,
    extra_starts: &[TapPort],
    remaining_vias: Option<usize>,
    enable_crosstalk_halo: bool,
    shield: Option<&SiteShield>,
) -> Option<RoutedGeometry> {
    let goal_pad = match task.goal {
        TaskGoal::Pad(d) => Some(d),
        TaskGoal::PlaneDrop { .. } => None,
    };
    let has_access = [Some(task.src_pad_id), goal_pad]
        .into_iter()
        .flatten()
        .any(|pid| {
            tap_ports
                .get(pid)
                .is_some_and(|ps| ps.iter().any(|p| p.access.is_some()))
        });
    if has_access {
        crate::escape::mark_dead_access(grid, drc, task, tap_ports, scratch);
    }
    let bgen = scratch.next_ban_gen();
    let dgen = scratch.dyn_gen;
    let slack = if matches!(task.goal, TaskGoal::PlaneDrop { .. }) {
        if round < 3 {
            3_500_000
        } else {
            8_000_000
        }
    } else if round < 2 {
        5_000_000
    } else if round < 5 {
        14_000_000
    } else {
        i64::MAX / 4
    };
    let tries = if fast_mode || round < 2 { 4 } else { 8 };

    for _attempt in 0..tries {
        let gpath = astar_shielded(
            board,
            grid,
            task,
            tap_ports,
            scratch,
            constraints,
            dgen,
            bgen,
            via_cost,
            plane_layer_mult,
            slack,
            dogbone_penalty,
            force_layer,
            smd_via_pen,
            if fast_mode { Some(220_000) } else { None },
            HardBlockedOpts {
                enable_crosstalk_halo,
                extra_starts,
                remaining_vias,
            },
            shield,
        )?;
        if let Some((mut segs, vias)) = path_to_geometry_ex(
            board,
            grid,
            task,
            &gpath,
            tap_ports,
            Some(&*drc),
            &scratch.steiner_goal_pads,
            &scratch.steiner_goals,
        ) {
            if !extra_starts.is_empty()
                && segs
                    .first()
                    .is_some_and(|s| pad_exit_stem_is_legal(board, grid, drc, task.src_pad_id, s))
            {
                segs.remove(0);
            }
            let mut bad_seg_idx = None;
            let mut bad_via_idx = None;
            for (i, s) in segs.iter().enumerate() {
                if !drc.is_segment_legal(s, None) {
                    bad_seg_idx = Some(i);
                    break;
                }
            }
            let mut bad_via_failed_drc = false;
            if bad_seg_idx.is_none() {
                for (i, v) in vias.iter().enumerate() {
                    if !drc.is_via_legal(v, None) {
                        bad_via_idx = Some(i);
                        bad_via_failed_drc = true;
                        break;
                    }
                }
            }
            if bad_via_idx.is_none() {
                bad_via_idx = via_budget_excess_idx(drc, &vias, remaining_vias);
            }
            if bad_via_idx.is_none() {
                bad_via_idx = intra_path_bad_via(&vias, board.rules.min_hole_to_hole_nm);
            }
            if bad_seg_idx.is_none() && bad_via_idx.is_none() {
                return Some((segs, vias, gpath));
            }
            if let Some(vi) = bad_via_idx {
                let v = &vias[vi];
                let landings = access_landings(grid, task, tap_ports, None, Some(v));
                if landings.is_empty() {
                    let (cx, cy) = grid.nm_to_cell_clamped(v.x_nm, v.y_nm);
                    scratch.ban_via_stamp[grid.col_idx(cx, cy)] = bgen;
                } else {
                    if !bad_via_failed_drc {
                        let (cx, cy) = grid.nm_to_cell_clamped(v.x_nm, v.y_nm);
                        scratch.ban_via_stamp[grid.col_idx(cx, cy)] = bgen;
                    }
                    scratch.dead_access.extend(landings);
                }
            } else if let Some(si) = bad_seg_idx {
                let landings = access_landings(grid, task, tap_ports, Some(&segs[si]), None);
                if !landings.is_empty() {
                    scratch.dead_access.extend(landings);
                    continue;
                }
                ban_segment(grid, scratch, bgen, &segs[si]);
            }
        } else {
            return None;
        }
    }
    None
}

pub(crate) fn stamp_xtalk(
    g: &mut RoutingGrid,
    b: &BoardIR,
    c: &CompiledConstraints,
    on: bool,
    segs: &[SegmentIR],
    add: bool,
) {
    if on {
        super::halos::stamp_segs_crosstalk(g, b, c, segs, add);
    }
}
