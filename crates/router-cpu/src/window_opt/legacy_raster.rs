use drc_check::DrcEngine;
use grid_core::{BoardIR, CompiledConstraints, NetId, RoutingGrid};
use std::collections::HashSet;
pub(crate) type BlockedCells = Vec<(usize, usize, usize)>;
pub(crate) type BlockedVias = Vec<(usize, usize)>;
pub(crate) type Roi = (usize, usize, usize, usize);

pub(super) fn own_net_dims(board: &BoardIR, own_net: NetId) -> (i64, i64, i64) {
    let net = board.nets.iter().find(|n| n.id == own_net);
    let hw = net.map_or(board.rules.default_track_width_nm, |n| n.width_nm) / 2;
    let vdi = net
        .map_or(0, |n| n.via_def_idx)
        .min(board.via_defs.len().saturating_sub(1));
    let (vr, dr) = board.via_defs.get(vdi).map_or(
        (
            board.rules.min_via_diameter_nm / 2,
            board.rules.min_via_drill_nm / 2,
        ),
        |vd| (vd.diameter_nm / 2, vd.drill_nm / 2),
    );
    (hw, vr, dr)
}

#[allow(clippy::too_many_arguments)]
fn stamp_disc(
    out: &mut BlockedCells,
    grid: &RoutingGrid,
    roi: Roi,
    c: (usize, usize),
    layer: usize,
    r_nm: i64,
) {
    let (cx, cy) = c;
    let pitch = grid.pitch_nm.max(1);
    let r_cells = ((r_nm.max(0) + pitch - 1) / pitch).clamp(0, 8);
    let r_f = r_nm as f64;
    for dy in -r_cells..=r_cells {
        for dx in -r_cells..=r_cells {
            let (fx, fy) = ((dx * pitch) as f64, (dy * pitch) as f64);
            // Negative offsets wrap to huge usize and fail the ROI test.
            let (ux, uy) = ((cx as i64 + dx) as usize, (cy as i64 + dy) as usize);
            if fx * fx + fy * fy <= r_f * r_f
                && (roi.0..=roi.2).contains(&ux)
                && (roi.1..=roi.3).contains(&uy)
            {
                out.push((ux, uy, layer));
            }
        }
    }
}

/// Rasterize live copper blocking `own_net` inside `roi`, inflated by wire
/// half-width + clearance. Frozen mode blocks every foreign segment; soft
/// mode blocks only disallowed layers, fixed and protected foreign segments.
#[allow(clippy::too_many_arguments)]
pub(crate) fn collect_live_blocks(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &DrcEngine,
    roi: Roi,
    own_net: NetId,
    constraints: &CompiledConstraints,
    soft: bool,
) -> (BlockedCells, BlockedVias) {
    let protected = if soft {
        super::foreign::protected_nets(constraints)
    } else {
        HashSet::new()
    };
    let (x0, y0, x1, y1) = roi;
    let (own_hw, own_vr, own_dr) = own_net_dims(board, own_net);
    let pitch = grid.pitch_nm.max(1);
    let mut blocked_cells: Vec<(usize, usize, usize)> = Vec::new();
    let mut blocked_vias: Vec<(usize, usize)> = Vec::new();
    for (sid, seg_opt) in drc.segs.iter().enumerate() {
        let Some(seg) = seg_opt else { continue };
        if seg.net_id == own_net || seg.layer_idx >= grid.layers {
            continue;
        }
        if soft && sid >= drc.fixed_seg_count && !protected.contains(&seg.net_id) {
            continue;
        }
        let clr = board.pair_clearance_nm(own_net, seg.net_id);
        let r_nm = own_hw + seg.width_nm / 2 + clr;
        let len = ((seg.bx_nm - seg.ax_nm) as f64).hypot((seg.by_nm - seg.ay_nm) as f64);
        let steps = ((len / (pitch as f64 * 0.5)).ceil() as usize).clamp(1, 2048);
        for i in 0..=steps {
            let t = i as f64 / steps as f64;
            let px = (seg.ax_nm as f64 + (seg.bx_nm - seg.ax_nm) as f64 * t).round() as i64;
            let py = (seg.ay_nm as f64 + (seg.by_nm - seg.ay_nm) as f64 * t).round() as i64;
            let (cx, cy) = grid.nm_to_cell_clamped(px, py);
            stamp_disc(&mut blocked_cells, grid, roi, (cx, cy), seg.layer_idx, r_nm);
        }
    }
    for via in drc.vias.iter().flatten() {
        if via.net_id == own_net {
            continue;
        }
        let (cx, cy) = grid.nm_to_cell_clamped(via.x_nm, via.y_nm);
        let clr_sw = board.seg_via_clearance_nm(own_net, via.net_id);
        let clr_vv = board.via_via_clearance_nm(own_net, via.net_id);
        let r_wire = own_hw + via.diameter_nm / 2 + clr_sw;
        let r_via = (own_vr + via.diameter_nm / 2 + clr_vv + board.hole_clearance_for_net(own_net))
            .max(own_dr + via.drill_nm / 2 + board.via_via_hole_to_hole_nm(false));
        let lo = via.top_layer.min(via.bottom_layer);
        let hi = via
            .top_layer
            .max(via.bottom_layer)
            .min(grid.layers.saturating_sub(1));
        let rv = ((r_via.max(0) + pitch - 1) / pitch).clamp(0, 8) as usize;
        let near_roi = cx.saturating_sub(rv) <= x1
            && cx.saturating_add(rv) >= x0
            && cy.saturating_sub(rv) <= y1
            && cy.saturating_add(rv) >= y0;
        if lo < grid.layers && near_roi {
            for l in lo..=hi {
                stamp_disc(&mut blocked_cells, grid, roi, (cx, cy), l, r_wire);
            }
            let mut disc: Vec<(usize, usize, usize)> = Vec::new();
            stamp_disc(&mut disc, grid, roi, (cx, cy), 0, r_via);
            for (vx, vy, _) in disc {
                blocked_vias.push((vx, vy));
            }
        }
    }
    // Only strictly-own pad cells are forgiven (never foreign start/goal copper).
    let own_ranges: Vec<(usize, usize, usize, usize, usize)> = board
        .pads
        .iter()
        .filter(|p| p.net_id == own_net)
        .flat_map(|p| {
            let (gx0, gy0) = grid.nm_to_cell_clamped(p.x_nm - p.hx_nm, p.y_nm - p.hy_nm);
            let (gx1, gy1) = grid.nm_to_cell_clamped(p.x_nm + p.hx_nm, p.y_nm + p.hy_nm);
            (0..grid.layers)
                .filter(move |&l| p.is_through_hole || (p.layer_mask & (1u64 << l)) != 0)
                .map(move |l| (gx0, gy0, gx1, gy1, l))
                .collect::<Vec<_>>()
        })
        .collect();
    blocked_cells.retain(|&(x, y, l)| {
        !own_ranges
            .iter()
            .any(|&(a, b, c, d, gl)| l == gl && (a..=c).contains(&x) && (b..=d).contains(&y))
    });
    // Forgiveness runs first; disallowed layers are then blocked unconditionally.
    for l in (0..grid.layers).filter(|&l| !constraints.is_layer_allowed(own_net, l)) {
        blocked_cells.extend((y0..=y1).flat_map(|y| (x0..=x1).map(move |x| (x, y, l))));
    }
    blocked_cells.sort_unstable();
    blocked_cells.dedup();
    blocked_vias.sort_unstable();
    blocked_vias.dedup();
    (blocked_cells, blocked_vias)
}
