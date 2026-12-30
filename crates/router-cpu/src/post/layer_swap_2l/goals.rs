use super::stats::Swap2lCtx;
use crate::geometry::steiner_goal_cells;
use crate::types::{RouteTask, TaskGoal};
use drc_check::DrcEngine;
use grid_core::{BoardIR, NetId, SegmentIR};

const DETOUR_SLACK_NM: i64 = 6_000_000;

pub(super) fn seg_wl(segs: &[SegmentIR]) -> f64 {
    segs.iter()
        .map(|s| ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64))
        .sum()
}

pub(super) fn component_goal_cells(
    ctx: &Swap2lCtx<'_>,
    drc: &DrcEngine,
    net_id: NetId,
    comp: &[usize],
    force_layer: Option<usize>,
) -> Vec<usize> {
    let plane_sz = ctx.grid.width * ctx.grid.height;
    let mut cells = Vec::new();
    for &pb in comp {
        if let Some(ports) = ctx.tap_ports.get(pb) {
            for tp in ports {
                if tp.access.is_none() && force_layer.is_none_or(|fl| tp.layer == fl) {
                    cells.push(ctx.grid.cell_idx(tp.gx, tp.gy, tp.layer));
                }
            }
        }
        let synth = build_pair_task(ctx.board, net_id, pb, pb);
        for c in steiner_goal_cells(ctx.grid, ctx.board, drc, &synth) {
            if force_layer.is_none_or(|fl| c / plane_sz == fl) {
                cells.push(c);
            }
        }
    }
    cells.sort_unstable();
    cells.dedup();
    cells
}

pub(super) fn build_pair_task(board: &BoardIR, net_id: NetId, pa: usize, pb: usize) -> RouteTask {
    let net = board.net(net_id);
    let vd_idx = net.via_def_idx.min(board.via_defs.len() - 1);
    let vd = &board.via_defs[vd_idx];
    let (a, b) = (&board.pads[pa], &board.pads[pb]);
    let dist = ((b.x_nm - a.x_nm) as f64).hypot((b.y_nm - a.y_nm) as f64) as i64;
    RouteTask {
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
            a.x_nm.min(b.x_nm) - DETOUR_SLACK_NM,
            a.y_nm.min(b.y_nm) - DETOUR_SLACK_NM,
            a.x_nm.max(b.x_nm) + DETOUR_SLACK_NM,
            a.y_nm.max(b.y_nm) + DETOUR_SLACK_NM,
        ),
    }
}

pub(super) type PadPair = (i64, usize, usize);

pub(super) fn closest_pairs<'a>(
    board: &BoardIR,
    comps: &'a [Vec<usize>],
) -> Option<(&'a [usize], Vec<PadPair>)> {
    let mut best: Option<(i64, usize, usize)> = None;
    for i in 0..comps.len() {
        for j in (i + 1)..comps.len() {
            for &pa in &comps[i] {
                let a = &board.pads[pa];
                for &pb in &comps[j] {
                    let b = &board.pads[pb];
                    let d = ((b.x_nm - a.x_nm) as f64).hypot((b.y_nm - a.y_nm) as f64) as i64;
                    if best.is_none_or(|(bd, ..)| d < bd) {
                        best = Some((d, i, j));
                    }
                }
            }
        }
    }
    let (_, ci, cj) = best?;
    let (src, dst) = if comps[ci].len() <= comps[cj].len() {
        (&comps[ci], &comps[cj])
    } else {
        (&comps[cj], &comps[ci])
    };
    let mut pairs: Vec<(i64, usize, usize)> = src
        .iter()
        .flat_map(|&pa| {
            let a = &board.pads[pa];
            dst.iter().map(move |&pb| {
                let b = &board.pads[pb];
                let d = ((b.x_nm - a.x_nm) as f64).hypot((b.y_nm - a.y_nm) as f64) as i64;
                (d, pa, pb)
            })
        })
        .collect();
    pairs.sort_unstable();
    Some((dst.as_slice(), pairs))
}
