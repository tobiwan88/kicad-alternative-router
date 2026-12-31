use super::{
    legacy_raster::{own_net_dims, BlockedCells, BlockedVias, Roi},
    WindowCtx,
};
use crate::types::AStarScratch;
use drc_check::DrcEngine;
use grid_core::{geom::dist_pt_seg, NetId, RoutingGrid};
use std::collections::HashSet;

#[derive(Default)]
pub(super) struct Blocks {
    pub cells: BlockedCells,
    pub vias: BlockedVias,
}

#[derive(Default)]
pub(super) struct Raster {
    pub fixed: Blocks,
    pub movable: Blocks,
}

impl Raster {
    pub fn stamp(&self, grid: &RoutingGrid, sc: &mut AStarScratch) -> (u32, u32) {
        let live = sc.next_dyn_gen();
        let ban = sc.next_ban_gen();
        for &(x, y, l) in &self.fixed.cells {
            sc.dyn_stamp[grid.cell_idx(x, y, l)] = live;
        }
        for &(x, y) in &self.fixed.vias {
            sc.dyn_via_stamp[grid.col_idx(x, y)] = live;
        }
        // Switching ban generation releases only movable copper, including at overlaps.
        for &(x, y, l) in &self.movable.cells {
            sc.ban_stamp[grid.cell_idx(x, y, l)] = ban;
        }
        for &(x, y) in &self.movable.vias {
            sc.ban_via_stamp[grid.col_idx(x, y)] = ban;
        }
        (live, ban)
    }

    pub fn stamp_soft(&self, grid: &RoutingGrid, sc: &mut AStarScratch) -> (u32, u32) {
        let live = sc.next_dyn_gen();
        let ban = sc.next_ban_gen();
        for &(x, y, l) in &self.movable.cells {
            sc.dyn_stamp[grid.cell_idx(x, y, l)] = live;
        }
        for &(x, y) in &self.movable.vias {
            sc.dyn_via_stamp[grid.col_idx(x, y)] = live;
        }
        for &(x, y, l) in &self.fixed.cells {
            sc.ban_stamp[grid.cell_idx(x, y, l)] = ban;
        }
        for &(x, y) in &self.fixed.vias {
            sc.ban_via_stamp[grid.col_idx(x, y)] = ban;
        }
        (live, ban)
    }
}

pub(super) fn raster(
    ctx: WindowCtx<'_>,
    drc: &DrcEngine,
    roi: Roi,
    net: NetId,
    protected: &HashSet<NetId>,
) -> Raster {
    let board = ctx.board;
    let grid = ctx.grid;
    let (hw, vr, dr) = own_net_dims(board, net);
    let mut result = Raster::default();
    let mut paint = |other: NetId,
                     fixed: bool,
                     a: (i64, i64),
                     b: (i64, i64),
                     layers: std::ops::RangeInclusive<usize>,
                     wire: i64,
                     via: i64| {
        let out = if fixed || other == 0 || protected.contains(&other) {
            &mut result.fixed
        } else {
            &mut result.movable
        };
        let r = wire.max(via);
        let (x0, y0) = grid.nm_to_cell_clamped(a.0.min(b.0) - r, a.1.min(b.1) - r);
        let (x1, y1) = grid.nm_to_cell_clamped(a.0.max(b.0) + r, a.1.max(b.1) + r);
        for y in y0.max(roi.1)..=y1.min(roi.3) {
            for x in x0.max(roi.0)..=x1.min(roi.2) {
                let (px, py) = grid.cell_to_nm(x, y);
                let d = dist_pt_seg(px, py, a.0, a.1, b.0, b.1);
                if d < wire as f64 - 0.5 {
                    out.cells.extend(layers.clone().map(|l| (x, y, l)));
                }
                if d < via as f64 - 0.5 {
                    out.vias.push((x, y));
                }
            }
        }
    };
    let clearances = |other| {
        (
            board.pair_clearance_nm(net, other),
            board
                .hole_clearance_for_net(net)
                .max(board.hole_clearance_for_net(other)),
        )
    };
    for (id, s) in drc.segs.iter().enumerate() {
        let Some(s) = s else { continue };
        if s.net_id == net || s.layer_idx >= grid.layers {
            continue;
        }
        let (c, h) = clearances(s.net_id);
        let w = s.width_nm / 2;
        paint(
            s.net_id,
            id < drc.fixed_seg_count,
            (s.ax_nm, s.ay_nm),
            (s.bx_nm, s.by_nm),
            s.layer_idx..=s.layer_idx,
            w + hw + c,
            w + (vr + c).max(dr + h),
        );
    }
    let mut same_net_vias: Vec<(bool, (usize, usize))> = Vec::new();
    for (id, v) in drc.vias.iter().enumerate() {
        let Some(v) = v else { continue };
        if v.net_id == net {
            let hh = dr + v.drill_nm / 2 + board.via_via_hole_to_hole_nm(true);
            let (x0, y0) = grid.nm_to_cell_clamped(v.x_nm - hh, v.y_nm - hh);
            let (x1, y1) = grid.nm_to_cell_clamped(v.x_nm + hh, v.y_nm + hh);
            for y in y0.max(roi.1)..=y1.min(roi.3) {
                for x in x0.max(roi.0)..=x1.min(roi.2) {
                    let (px, py) = grid.cell_to_nm(x, y);
                    let dist = ((px - v.x_nm) as f64).hypot((py - v.y_nm) as f64);
                    if dist > 1_000.0 && dist < hh as f64 - 0.5 {
                        same_net_vias.push((id < drc.fixed_via_count, (x, y)));
                    }
                }
            }
            continue;
        }
        let (c, h) = clearances(v.net_id);
        let tr = &board.rules.type_rules;
        let lo = v.top_layer.min(v.bottom_layer);
        let hi = v.top_layer.max(v.bottom_layer);
        let has_inner = grid.layers > 2 && lo <= hi && lo < grid.layers - 1 && hi > 0;
        let c_sw = c.max(tr.via_to_track_clearance_nm);
        let c_vv = c.max(tr.via_to_via_clearance_nm);
        let h_sw =
            h.max(
                tr.via_track_outer_nm
                    .max(if has_inner { tr.via_track_inner_nm } else { 0 }),
            );
        let h_vv = h.max(
            tr.via_via_outer_nm
                .max(if has_inner { tr.via_via_inner_nm } else { 0 }),
        );
        let (r, d) = (v.diameter_nm / 2, v.drill_nm / 2);
        let via = (vr + r + c_vv)
            .max(dr + d + board.via_via_hole_to_hole_nm(false))
            .max(grid_core::via_pair_hole_reach_nm(vr, dr, r, d, h_vv));
        let p = (v.x_nm, v.y_nm);
        paint(
            v.net_id,
            ctx.window_pin_vias || id < drc.fixed_via_count,
            p,
            p,
            lo..=hi.min(grid.layers.saturating_sub(1)),
            hw + (r + c_sw).max(d + h_sw),
            via,
        );
    }
    for (fixed, cell) in same_net_vias {
        if fixed {
            result.fixed.vias.push(cell);
        } else {
            result.movable.vias.push(cell);
        }
    }
    for l in 0..grid.layers {
        if !ctx.constraints.is_layer_allowed(net, l) {
            result
                .fixed
                .cells
                .extend((roi.1..=roi.3).flat_map(|y| (roi.0..=roi.2).map(move |x| (x, y, l))));
        }
    }
    for b in [&mut result.fixed, &mut result.movable] {
        b.cells.sort_unstable();
        b.cells.dedup();
        b.vias.sort_unstable();
        b.vias.dedup();
    }
    result
}
