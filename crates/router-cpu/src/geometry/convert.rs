use crate::escape::access_at;
use crate::escape::AccessPort;
use crate::types::RouteTask;
use crate::types::TaskGoal;
use crate::types::{TapPort, TapShape};
use drc_check::DrcEngine;
use grid_core::BoardIR;
use grid_core::NetId;
use grid_core::PadIR;
use grid_core::RoutingGrid;
use grid_core::SegmentIR;
use grid_core::ViaIR;
use std::collections::HashSet;
pub(crate) fn path_to_geometry(
    board: &BoardIR,
    grid: &RoutingGrid,
    task: &RouteTask,
    gpath: &[(usize, usize, usize)],
    tap_ports: &[Vec<TapPort>],
    drc: Option<&DrcEngine>,
) -> Option<(Vec<SegmentIR>, Vec<ViaIR>)> {
    path_to_geometry_ex(board, grid, task, gpath, tap_ports, drc, &[], &[])
}

/// `path_to_geometry` with an explicit goal component: `goal_pads` are the
/// pads of the component the path may terminate on (component B in
/// `final_connectivity_rescue`; empty means just the task destination pad)
/// and `goal_cells` are that component's rasterized tap/copper cells, used
/// to restrict the bare-pad snap to component-B copper only.
#[allow(clippy::too_many_arguments)]
pub(crate) fn path_to_geometry_ex(
    board: &BoardIR,
    grid: &RoutingGrid,
    task: &RouteTask,
    gpath: &[(usize, usize, usize)],
    tap_ports: &[Vec<TapPort>],
    drc: Option<&DrcEngine>,
    goal_pads: &[usize],
    goal_cells: &[usize],
) -> Option<(Vec<SegmentIR>, Vec<ViaIR>)> {
    if gpath.is_empty() {
        return None;
    }
    let src_pad: &PadIR = &board.pads[task.src_pad_id];
    let mut segs = Vec::new();
    let mut vias = Vec::new();

    let src_access = tap_ports
        .get(task.src_pad_id)
        .and_then(|ports| access_at(src_pad, ports, gpath));
    let gpath = &gpath[src_access.map_or(0, |(_, skip)| skip)..];
    let goal_access = match task.goal {
        TaskGoal::Pad(dst) => tap_ports.get(dst).and_then(|ports| {
            let rev_tail: Vec<_> = gpath.iter().rev().take(2).copied().collect();
            access_at(&board.pads[dst], ports, &rev_tail)
        }),
        TaskGoal::PlaneDrop { .. } => None,
    };
    let gpath = &gpath[..gpath.len() - goal_access.map_or(0, |(_, skip)| skip)];

    let tap_at = |pid: usize, cell| {
        tap_ports
            .get(pid)?
            .iter()
            .find(|p| p.access.is_none() && (p.gx, p.gy, p.layer) == cell)
            .map(|p| p.shape)
    };
    let (fx, fy, fl) = gpath[0];
    let (fnx, fny) = grid.cell_to_nm(fx, fy);
    if let Some((access, _)) = src_access {
        segs.extend(access_segs(access).cloned());
        vias.push(access.geom.via.clone());
    } else if fnx != src_pad.x_nm || fny != src_pad.y_nm {
        let stub = SegmentIR {
            net_id: task.net_id,
            layer_idx: fl,
            width_nm: task.width_nm,
            ax_nm: src_pad.x_nm,
            ay_nm: src_pad.y_nm,
            bx_nm: fnx,
            by_nm: fny,
        };
        if tap_at(task.src_pad_id, gpath[0]) == Some(TapShape::Axial) {
            segs.extend(super::bend::split(stub, true));
        } else {
            segs.push(stub);
        }
    }

    append_grid_copper(board, grid, task, gpath, &mut segs, &mut vias);

    if let Some((access, _)) = goal_access {
        segs.extend(access_segs(access).rev().map(reversed));
        vias.push(access.geom.via.clone());
    } else if let TaskGoal::Pad(dst_id) = task.goal {
        let dst_pad = &board.pads[dst_id];
        let (lx, ly, ll) = *gpath.last().unwrap();
        let (lnx, lny) = grid.cell_to_nm(lx, ly);
        // Goal component: the dst pad alone for ordinary tasks, or every
        // component-B pad in connectivity rescue. Steiner tap: terminated
        // on existing same-net copper rather than a dst tap port.
        let goal_pad_vec: Vec<usize>;
        let goal_pads_slice: &[usize] = if goal_pads.is_empty() {
            goal_pad_vec = vec![dst_id];
            &goal_pad_vec
        } else {
            goal_pads
        };
        let tap_hit = goal_pads_slice
            .iter()
            .find_map(|&pid| tap_at(pid, (lx, ly, ll)).map(|shape| (pid, shape)));
        let mut target = (dst_pad.x_nm, dst_pad.y_nm);
        if let Some((pb_hit, _)) = tap_hit {
            let hit_pad = &board.pads[pb_hit];
            target = (hit_pad.x_nm, hit_pad.y_nm);
        } else if let Some(engine) = drc {
            {
                // Restrict the snap to goal-component copper when goal
                // cells are known (rescue): never snap back to source-side
                // (component A) copper, which would leave the net split.
                let goal_set: HashSet<usize> = if goal_cells.is_empty() {
                    HashSet::new()
                } else {
                    goal_cells.iter().copied().collect()
                };
                let seg_belongs = |seg: &SegmentIR| -> bool {
                    if goal_cells.is_empty() {
                        return true;
                    }
                    let (ax, ay) = grid.nm_to_cell_clamped(seg.ax_nm, seg.ay_nm);
                    let (bx, by) = grid.nm_to_cell_clamped(seg.bx_nm, seg.by_nm);
                    goal_set.contains(&grid.cell_idx(ax, ay, seg.layer_idx))
                        || goal_set.contains(&grid.cell_idx(bx, by, seg.layer_idx))
                };
                let via_belongs = |via: &ViaIR| -> bool {
                    if goal_cells.is_empty() {
                        return true;
                    }
                    let lo = via.top_layer.min(via.bottom_layer);
                    let hi = via.top_layer.max(via.bottom_layer);
                    let (cx, cy) = grid.nm_to_cell_clamped(via.x_nm, via.y_nm);
                    (lo..=hi).any(|l| goal_set.contains(&grid.cell_idx(cx, cy, l)))
                };
                let mut best: Option<(f64, i64, i64)> = None;
                for seg in engine.segs.iter().flatten() {
                    if seg.net_id != task.net_id || seg.layer_idx != ll || !seg_belongs(seg) {
                        continue;
                    }
                    let vx = (seg.bx_nm - seg.ax_nm) as f64;
                    let vy = (seg.by_nm - seg.ay_nm) as f64;
                    let len2 = vx * vx + vy * vy;
                    let t = if len2 > 0.0 {
                        (((lnx - seg.ax_nm) as f64 * vx + (lny - seg.ay_nm) as f64 * vy) / len2)
                            .clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    let px = (seg.ax_nm as f64 + vx * t).round() as i64;
                    let py = (seg.ay_nm as f64 + vy * t).round() as i64;
                    let d = ((px - lnx) as f64).hypot((py - lny) as f64);
                    if best.is_none_or(|(bd, _, _)| d < bd) {
                        best = Some((d, px, py));
                    }
                }
                for via in engine.vias.iter().flatten() {
                    if via.net_id != task.net_id || !via_belongs(via) {
                        continue;
                    }
                    let lo = via.top_layer.min(via.bottom_layer);
                    let hi = via.top_layer.max(via.bottom_layer);
                    if ll < lo || ll > hi {
                        continue;
                    }
                    let d = ((via.x_nm - lnx) as f64).hypot((via.y_nm - lny) as f64);
                    if best.is_none_or(|(bd, _, _)| d < bd) {
                        best = Some((d, via.x_nm, via.y_nm));
                    }
                }
                if let Some((d, px, py)) = best {
                    if d <= (grid.pitch_nm * 4) as f64 {
                        target = (px, py);
                    }
                }
                if target == (dst_pad.x_nm, dst_pad.y_nm) && !goal_cells.is_empty() {
                    // No goal-component copper within reach: fall back to
                    // the nearest goal-component pad on this layer.
                    let mut best_pad: Option<(f64, i64, i64)> = None;
                    for &pid in goal_pads_slice {
                        let gp = &board.pads[pid];
                        if (gp.layer_mask & (1u64 << ll)) == 0 {
                            continue;
                        }
                        let d = ((gp.x_nm - lnx) as f64).hypot((gp.y_nm - lny) as f64);
                        if best_pad.is_none_or(|(bd, _, _)| d < bd) {
                            best_pad = Some((d, gp.x_nm, gp.y_nm));
                        }
                    }
                    if let Some((_, px, py)) = best_pad {
                        target = (px, py);
                    }
                }
            }
        }
        if (lnx, lny) != target {
            let stub = SegmentIR {
                net_id: task.net_id,
                layer_idx: ll,
                width_nm: task.width_nm,
                ax_nm: lnx,
                ay_nm: lny,
                bx_nm: target.0,
                by_nm: target.1,
            };
            if matches!(tap_hit, Some((_, TapShape::Axial))) {
                segs.extend(super::bend::split(stub, false));
            } else {
                segs.push(stub);
            }
        }
    }

    Some((merge_collinear_segments(segs), vias))
}

/// Dogbone and stub or escape lane of an access, ordered from the pad outwards.
fn access_segs(access: &AccessPort) -> impl DoubleEndedIterator<Item = &SegmentIR> {
    access.geom.segs.iter().chain(&access.stub)
}

fn reversed(s: &SegmentIR) -> SegmentIR {
    SegmentIR {
        ax_nm: s.bx_nm,
        ay_nm: s.by_nm,
        bx_nm: s.ax_nm,
        by_nm: s.ay_nm,
        ..s.clone()
    }
}

pub(crate) fn merge_collinear_segments(segs: Vec<SegmentIR>) -> Vec<SegmentIR> {
    let mut out: Vec<SegmentIR> = Vec::with_capacity(segs.len());
    for s in segs {
        if s.ax_nm == s.bx_nm && s.ay_nm == s.by_nm {
            continue;
        }
        if let Some(prev) = out.last_mut() {
            if prev.net_id == s.net_id
                && prev.layer_idx == s.layer_idx
                && prev.width_nm == s.width_nm
                && prev.bx_nm == s.ax_nm
                && prev.by_nm == s.ay_nm
            {
                let d1x = (prev.bx_nm - prev.ax_nm) as i128;
                let d1y = (prev.by_nm - prev.ay_nm) as i128;
                let d2x = (s.bx_nm - s.ax_nm) as i128;
                let d2y = (s.by_nm - s.ay_nm) as i128;
                let cross = d1x * d2y - d1y * d2x;
                let dot = d1x * d2x + d1y * d2y;
                if cross == 0 && dot >= 0 {
                    prev.bx_nm = s.bx_nm;
                    prev.by_nm = s.by_nm;
                    continue;
                }
            }
        }
        out.push(s);
    }
    out
}

pub(crate) fn deduplicate_vias(vias: Vec<ViaIR>) -> Vec<ViaIR> {
    let mut seen: HashSet<(NetId, i64, i64, usize)> = HashSet::with_capacity(vias.len());
    let mut out = Vec::with_capacity(vias.len());
    for v in vias {
        if seen.insert((v.net_id, v.x_nm, v.y_nm, v.via_def_idx)) {
            out.push(v);
        }
    }
    out
}

pub(crate) fn append_grid_copper(
    board: &BoardIR,
    grid: &RoutingGrid,
    task: &RouteTask,
    gpath: &[(usize, usize, usize)],
    segs: &mut Vec<SegmentIR>,
    vias: &mut Vec<ViaIR>,
) {
    for w in gpath.windows(2) {
        let (x0, y0, l0) = w[0];
        let (x1, y1, l1) = w[1];
        if l0 != l1 {
            let (vx, vy) = grid.cell_to_nm(x0, y0);
            vias.push(ViaIR {
                net_id: task.net_id,
                x_nm: vx,
                y_nm: vy,
                diameter_nm: task.via_dia_nm,
                drill_nm: task.via_drill_nm,
                via_def_idx: task.via_def_idx,
                top_layer: 0,
                bottom_layer: board.num_layers().saturating_sub(1),
            });
        } else if x0 != x1 || y0 != y1 {
            let (ax, ay) = grid.cell_to_nm(x0, y0);
            let (bx, by) = grid.cell_to_nm(x1, y1);
            segs.push(SegmentIR {
                net_id: task.net_id,
                layer_idx: l0,
                width_nm: task.width_nm,
                ax_nm: ax,
                ay_nm: ay,
                bx_nm: bx,
                by_nm: by,
            });
        }
    }
}
