use super::{
    mask,
    route::{LocalRouteCtx, LocalRouteOut},
};
use crate::{
    tasks::build_pad_tap_ports,
    types::{AStarScratch, RouteTask},
};
use drc_check::DrcEngine;
use grid_core::{SegmentIR, ViaIR};
use std::cell::OnceCell;

mod grid;
pub(super) use grid::TargetGrids;

#[derive(Clone, Copy)]
pub(super) enum RepairPair<'a> {
    Target(Option<&'a TargetGrids>),
    Reconnect,
}

impl RepairPair<'_> {
    pub(super) fn prefix(self) -> &'static str {
        match self {
            Self::Target(_) => "t",
            Self::Reconnect => "r",
        }
    }
}

#[derive(Clone, Copy)]
enum ViaMask {
    None,
    OwnPad,
    SmdPad,
}

struct RoiQuery<'a> {
    pair: Option<RepairPair<'a>>,
    dst: usize,
    pitch: i64,
    via_mask: ViaMask,
    avoid: &'a [mask::AvoidZone],
}

fn search_local_roi_inner(
    ctx: &LocalRouteCtx<'_>,
    d: &mut DrcEngine,
    t: &RouteTask,
    q: RoiQuery<'_>,
    status: &mut String,
) -> LocalRouteOut {
    let (dst, fast, b) = (q.dst, q.pair.is_some(), ctx.board);
    let local = OnceCell::new();
    let grid = grid::get(ctx, t, &q, &local)?;
    let qfn = fast && ctx.cfg.phase6.qfn_repair;
    let mut taps = vec![Vec::new(); b.pads.len()];
    for pid in [t.src_pad_id, dst] {
        taps[pid] = build_pad_tap_ports(b, grid, d, &b.pads[pid], false);
        if let Some(pair) = q.pair.filter(|_| qfn) {
            super::axial::append(grid, d, t, &b.pads[pid], &mut taps[pid], pair);
        }
    }
    *status = format!("ports={}/{}", taps[t.src_pad_id].len(), taps[dst].len());
    if taps[t.src_pad_id].is_empty() || taps[dst].is_empty() {
        return Err(("no_ports", 0));
    }
    let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    let stamps = ctx.cfg.phase6.stamps();
    // A via's copper and drill have distinct radii and clearance rules.
    scratch.exact_stamps = stamps.radii || qfn;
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
        pair: None,
        dst,
        pitch,
        via_mask: if mask_pad_vias {
            ViaMask::OwnPad
        } else {
            ViaMask::None
        },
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
    pair: RepairPair<'_>,
    avoid: &[mask::AvoidZone],
) -> LocalRouteOut {
    let q = RoiQuery {
        pair: Some(pair),
        dst,
        pitch,
        via_mask: if !ctx.cfg.allow_via_in_pad {
            ViaMask::SmdPad
        } else {
            ViaMask::None
        },
        avoid,
    };
    search_local_roi_inner(ctx, d, t, q, &mut String::new())
}

#[cfg(test)]
mod tests;
