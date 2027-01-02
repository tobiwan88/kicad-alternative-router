use super::{cage::BlockerSeed, roi::RepairPair, route::LocalRouteCtx};
use crate::{
    geometry::bend,
    types::{RouteTask, TapPort, TapShape},
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{
    package::{detect_arrays, ArrayKind},
    BoardIR, PadIR, PadShape, RoutingGrid, SegmentIR,
};
use std::{cmp::Reverse, collections::HashSet};

pub(crate) fn horizontal(pad: &PadIR) -> Option<bool> {
    if pad.hx_nm.min(pad.hy_nm) <= 0
        || pad.is_through_hole
        || pad.layer_mask.count_ones() != 1
        || pad.shape != PadShape::Obb
        || pad.hx_nm == pad.hy_nm
        || pad.angle_deg % 90.0 != 0.0
    {
        return None;
    }
    Some((pad.hx_nm > pad.hy_nm) != (pad.angle_deg % 180.0 != 0.0))
}

pub(super) fn perimeter_leads(board: &BoardIR) -> HashSet<usize> {
    detect_arrays(board)
        .into_iter()
        .filter(|a| a.kind == ArrayKind::Perimeter && a.populated_sides() >= 3)
        .flat_map(|a| a.pad_ids)
        .filter(|&id| horizontal(&board.pads[id]).is_some())
        .collect()
}

fn candidates(
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    task: &RouteTask,
    pad: &PadIR,
    ports: &[TapPort],
) -> Vec<(i64, usize, usize, usize)> {
    let Some(horizontal) = horizontal(pad) else {
        return Vec::new();
    };
    let layer = pad.layer_mask.trailing_zeros() as usize;
    if layer >= grid.layers {
        return Vec::new();
    }
    let edge = pad.hx_nm.max(pad.hy_nm);
    let reach = edge.saturating_add(1_100_000);
    let Some((x0, x1)) = grid.span_x(
        pad.x_nm.saturating_sub(reach),
        pad.x_nm.saturating_add(reach),
    ) else {
        return Vec::new();
    };
    let Some((y0, y1)) = grid.span_y(
        pad.y_nm.saturating_sub(reach),
        pad.y_nm.saturating_add(reach),
    ) else {
        return Vec::new();
    };
    let mut options = Vec::new();
    for gy in y0..=y1 {
        for gx in x0..=x1 {
            let (x, y) = grid.cell_to_nm(gx, gy);
            let (dx, dy) = (x - pad.x_nm, y - pad.y_nm);
            let (along, across) = if horizontal { (dx, dy) } else { (dy, dx) };
            // Do not turn across the neighbouring leads before clearing the pad end.
            let run = along.abs() - across.abs();
            if run < edge
                || across == 0
                || across.abs() > 700_000
                || along.abs() > reach
                || grid.is_blocked(gx, gy, layer)
                || grid.is_pad_blocked_for(task.class_id, task.net_id, grid.cell_idx(gx, gy, layer))
                || ports
                    .iter()
                    .any(|p| (p.gx, p.gy, p.layer) == (gx, gy, layer))
            {
                continue;
            }
            let s = SegmentIR {
                net_id: task.net_id,
                layer_idx: layer,
                width_nm: task.width_nm,
                ax_nm: pad.x_nm,
                ay_nm: pad.y_nm,
                bx_nm: x,
                by_nm: y,
            };
            if !bend::split(s, true)
                .iter()
                .all(|s| drc.is_segment_legal(s, None))
            {
                continue;
            }
            let length = run + (across.abs() as f64 * std::f64::consts::SQRT_2).round() as i64;
            let quadrant = 2 * usize::from(along > 0) + usize::from(across > 0);
            options.push((length, gx, gy, quadrant));
        }
    }
    options
}

pub(super) fn append(
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    task: &RouteTask,
    pad: &PadIR,
    ports: &mut Vec<TapPort>,
    pair: RepairPair<'_>,
) {
    let layer = pad.layer_mask.trailing_zeros() as usize;
    let mut options = candidates(grid, drc, task, pad, ports);
    options.sort_unstable();
    // Displaced branches may need a longer straight exit past the newly routed target.
    let limit = match pair {
        RepairPair::Target(_) => 4,
        RepairPair::Reconnect => 16,
    };
    let mut quota = [0; 4];
    for (length, gx, gy, q) in options {
        if quota[q] >= limit {
            continue;
        }
        quota[q] += 1;
        ports.push(TapPort {
            shape: TapShape::Axial,
            ..TapPort::plain(gx, gy, layer, length)
        });
    }
}

// Probe nearby copper only. The actual eviction still has to restore the full branch.
pub(super) fn rank_trials<'a>(
    ctx: &LocalRouteCtx<'_>,
    drc: &mut DrcEngine,
    task: &RouteTask,
    seeds: &'a [BlockerSeed],
    limit: usize,
) -> Vec<(usize, Vec<&'a BlockerSeed>)> {
    let pid = task.src_pad_id;
    let mut near: Vec<_> = seeds.iter().take(6).collect();
    if !near.iter().any(|s| s.pad_id == pid) {
        if let Some(source) = seeds.iter().find(|s| s.pad_id == pid) {
            near.pop();
            near.push(source);
        }
    }
    let mut trials = Vec::new();
    for (i, &a) in near.iter().enumerate() {
        trials.push((pid, vec![a]));
        for &b in &near[i + 1..] {
            trials.push((pid, vec![a, b]));
        }
    }
    let Some((grid, _)) = ctx.main else {
        trials.sort_by_key(|(_, trial)| trial.len());
        trials.truncate(limit);
        return trials;
    };
    let pad = &ctx.board.pads[pid];
    let openings = |d: &mut DrcEngine| {
        let direct = crate::tasks::build_pad_tap_ports(ctx.board, grid, d, pad, false);
        candidates(grid, d, task, pad, &direct)
            .into_iter()
            .map(|(_, x, y, _)| (x, y))
    };
    let initial: HashSet<_> = openings(drc).collect();
    trials.sort_by_cached_key(|(_, trial)| {
        let mut tx = DrcTxn::begin(drc);
        for s in trial {
            for &id in &s.seg_ids {
                tx.remove_segment(id);
            }
            for &id in &s.via_ids {
                tx.remove_via(id);
            }
        }
        let gain = openings(tx.query())
            .filter(|cell| !initial.contains(cell))
            .count();
        (gain == 0, trial.len(), Reverse(gain))
    });
    trials.truncate(limit);
    trials
}
