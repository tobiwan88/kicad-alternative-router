use super::{
    mask,
    route::{LocalRouteCtx, LocalRouteOut},
};
use crate::{
    tasks::build_pad_tap_ports,
    types::{AStarScratch, RouteTask},
};
use drc_check::DrcEngine;
use grid_core::{RoutingGrid, SegmentIR, ViaIR};
use std::cell::OnceCell;

#[derive(Clone, Copy)]
enum ViaMask {
    None,
    OwnPad,
    SmdPad,
}

struct RoiQuery<'a> {
    cache: Option<&'a TargetGrids>,
    dst: usize,
    pitch: i64,
    via_mask: ViaMask,
    fast: bool,
    avoid: &'a [mask::AvoidZone],
}

const MAX_GRID_CELLS: usize = 1_200_000;

#[derive(Default)]
pub(super) struct TargetGrids {
    normal: OnceCell<RoutingGrid>,
    fine: OnceCell<RoutingGrid>,
}

type GridResult = Result<RoutingGrid, (&'static str, usize)>;

fn build_grid(ctx: &LocalRouteCtx<'_>, t: &RouteTask, q: &RoiQuery<'_>) -> GridResult {
    let (dst, pitch, via_mask, avoid) = (q.dst, q.pitch, q.via_mask, q.avoid);
    let b = ctx.board;
    let (a, z, margin) = (&b.pads[t.src_pad_id], &b.pads[dst], 4_000_000);
    let dim = |x: i64, y: i64| {
        usize::try_from(x.abs_diff(y).checked_add(2 * margin)? / pitch as u64 + 2).ok()
    };
    let origin = (
        a.x_nm
            .min(z.x_nm)
            .checked_sub(margin as i64)
            .ok_or(("bounds", 0))?,
        a.y_nm
            .min(z.y_nm)
            .checked_sub(margin as i64)
            .ok_or(("bounds", 0))?,
    );
    let mut grid = RoutingGrid::build_roi(
        b,
        origin,
        pitch,
        dim(a.x_nm, z.x_nm).ok_or(("bounds", 0))?,
        dim(a.y_nm, z.y_nm).ok_or(("bounds", 0))?,
        MAX_GRID_CELLS,
    )
    .ok_or(("grid_limit", 0))?;
    if t.via_dia_nm > 0 {
        match via_mask {
            ViaMask::OwnPad => mask::exclude_pad_vias(b, &mut grid, t.net_id, t.via_dia_nm),
            ViaMask::SmdPad => {
                mask::exclude_smd_pad_vias(b, &mut grid, t.via_dia_nm);
                if ctx.cfg.phase6.qfn_repair {
                    mask::exclude_pad_vias(b, &mut grid, t.net_id, t.via_dia_nm);
                }
            }
            ViaMask::None => {}
        }
    }
    if !avoid.is_empty() {
        mask::apply_avoid_zones(b, &mut grid, [t.src_pad_id, dst], avoid);
    }
    Ok(grid)
}

fn search_local_roi_inner(
    ctx: &LocalRouteCtx<'_>,
    d: &mut DrcEngine,
    t: &RouteTask,
    q: RoiQuery<'_>,
    status: &mut String,
) -> LocalRouteOut {
    let (dst, fast, b) = (q.dst, q.fast, ctx.board);
    let local = OnceCell::new();
    // Only the unchanged target uses the same pad pair and via policy across evictions.
    let slot = match (q.cache, q.pitch, q.avoid.is_empty()) {
        (Some(c), 75_000, true) => &c.normal,
        (Some(c), 50_000, true) => &c.fine,
        _ => &local,
    };
    let grid = if let Some(grid) = slot.get() {
        grid
    } else {
        let grid = build_grid(ctx, t, &q)?;
        // Both pitches together retain at most one full grid's worth of cells.
        let retain = grid.total_cells() <= MAX_GRID_CELLS / 2;
        let slot = if retain { slot } else { &local };
        slot.get_or_init(|| grid)
    };
    let mut taps = vec![Vec::new(); b.pads.len()];
    for pid in [t.src_pad_id, dst] {
        taps[pid] = build_pad_tap_ports(b, grid, d, &b.pads[pid], false);
        if fast && ctx.cfg.phase6.qfn_repair {
            super::axial::append(grid, d, t, &b.pads[pid], &mut taps[pid]);
        }
    }
    *status = format!("ports={}/{}", taps[t.src_pad_id].len(), taps[dst].len());
    if taps[t.src_pad_id].is_empty() || taps[dst].is_empty() {
        return Err(("no_ports", 0));
    }
    let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    let stamps = ctx.cfg.phase6.stamps();
    scratch.exact_stamps = stamps.radii;
    scratch.strict_boundary = stamps.boundary;
    scratch.release_start = stamps.start;
    let pen = crate::search::smd_pen_for_round(ctx.cfg.allow_via_in_pad, 8);
    let route = super::super::repair::route_attempt(
        b,
        grid,
        d,
        t,
        &taps,
        &mut scratch,
        ctx.constraints,
        ctx.cfg,
        ctx.via_cost,
        2,
        8,
        0,
        0,
        pen,
        fast,
        0,
        None,
    );
    let Some((segments, vias, _)) = route else {
        let visited = scratch.expanded;
        status.push_str(&format!(" closed={visited}"));
        return Err(("search_or_drc", visited));
    };
    Ok((segments, vias))
}

pub(crate) fn search_local_roi(
    ctx: &LocalRouteCtx<'_>,
    d: &mut DrcEngine,
    t: &RouteTask,
    dst: usize,
    pitch: i64,
    mask_pad_vias: bool,
    status: &mut String,
) -> Result<(Vec<SegmentIR>, Vec<ViaIR>), &'static str> {
    let q = RoiQuery {
        cache: None,
        dst,
        pitch,
        via_mask: if mask_pad_vias {
            ViaMask::OwnPad
        } else {
            ViaMask::None
        },
        fast: false,
        avoid: &[],
    };
    search_local_roi_inner(ctx, d, t, q, status).map_err(|(e, _)| e)
}

pub(super) fn search_local_roi_fast(
    ctx: &LocalRouteCtx<'_>,
    d: &mut DrcEngine,
    t: &RouteTask,
    dst: usize,
    pitch: i64,
    cache: Option<&TargetGrids>,
    avoid: &[mask::AvoidZone],
) -> LocalRouteOut {
    let q = RoiQuery {
        cache,
        dst,
        pitch,
        via_mask: if !ctx.cfg.allow_via_in_pad {
            ViaMask::SmdPad
        } else {
            ViaMask::None
        },
        fast: true,
        avoid,
    };
    search_local_roi_inner(ctx, d, t, q, &mut String::new())
}

#[cfg(test)]
mod tests;
