use crate::types::RouteTask;
use grid_core::geom::dist_pt_seg;
use grid_core::geom::dist_seg_seg;
use grid_core::geom::point_in_polygon;
use grid_core::pad_to_point_dist;
use grid_core::BoardIR;
use grid_core::NetId;
use grid_core::RoutingGrid;
use grid_core::SegmentIR;
use grid_core::ViaIR;
#[inline]
pub(crate) fn is_dogbone_ok(
    board: &BoardIR,
    src_pad_id: usize,
    via_dia_nm: i64,
    x_nm: i64,
    y_nm: i64,
) -> bool {
    let src_pad = &board.pads[src_pad_id];
    if src_pad.is_through_hole {
        return true;
    }
    let min_clear = (via_dia_nm / 2 + 120_000) as f64;
    pad_to_point_dist(src_pad, x_nm, y_nm) >= min_clear
}

#[inline]
pub(crate) fn is_via_in_smd_pad(board: &BoardIR, x_nm: i64, y_nm: i64, via_dia_nm: i64) -> bool {
    board.pads.iter().any(|pad| {
        !pad.is_through_hole
            && pad.hx_nm.min(pad.hy_nm) < 1_000_000
            && pad_to_point_dist(pad, x_nm, y_nm) <= (via_dia_nm / 2).min(50_000) as f64
    })
}

#[allow(dead_code)]
pub(crate) fn plane_drop_is_dogbone(
    board: &BoardIR,
    grid: &RoutingGrid,
    task: &RouteTask,
    path: &[(usize, usize, usize)],
) -> bool {
    if let Some(&(gx, gy, _)) = path.last() {
        let (vx, vy) = grid.cell_to_nm(gx, gy);
        return is_dogbone_ok(board, task.src_pad_id, task.via_dia_nm, vx, vy);
    }
    false
}

/// Returns true if no foreign-net segment on `layer_idx` passes within `clr_nm` of `(ax,ay)-(bx,by)`.
pub(crate) fn path_clear_of_foreign_segs_slice(
    segs: &[SegmentIR],
    net_id: NetId,
    ax: i64,
    ay: i64,
    bx: i64,
    by: i64,
    clr_nm: i64,
) -> bool {
    for seg in segs {
        if seg.net_id == net_id {
            continue;
        }
        let d = dist_seg_seg(ax, ay, bx, by, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm);
        if d < (seg.width_nm / 2 + clr_nm) as f64 {
            return false;
        }
    }
    true
}

/// Deterministic thermal-choke & split-plane risk estimator for portfolio arm ranking.
/// Lower is better (0 = no risky pads or split-plane crossings detected).
pub(crate) fn compute_thermal_and_split_risk(
    board: &BoardIR,
    segs: &[SegmentIR],
    vias: &[ViaIR],
) -> usize {
    let mut risk = 0usize;
    let board_area = ((board.bbox_nm.2 - board.bbox_nm.0).max(1) as f64)
        * ((board.bbox_nm.3 - board.bbox_nm.1).max(1) as f64);

    // 1. Outer-pour thermal relief spoke blockage check (4 cardinal rays).
    //    Covers PTH pads and outer-pour SMD pads (`!is_through_hole`): starving
    //    the spokes on e.g. U6 Pad 1 / C6 Pad 2 must penalize the arm just like
    //    a PTH `starved_thermal`. SMD pads are checked on their copper outer
    //    layer(s) only (the layer_mask gate below).
    for pad in &board.pads {
        if pad.net_id == 0 || !board.outer_pour_covers_pad(pad) {
            continue;
        }
        let is_outer_smd_pad = !pad.is_through_hole;
        let clr = board.pair_clearance_nm(pad.net_id, pad.net_id).max(150_000);
        let reach_x = pad.hx_nm + 450_000;
        let reach_y = pad.hy_nm + 450_000;
        let dirs = [
            (pad.x_nm + reach_x, pad.y_nm),
            (pad.x_nm - reach_x, pad.y_nm),
            (pad.x_nm, pad.y_nm + reach_y),
            (pad.x_nm, pad.y_nm - reach_y),
        ];

        for l in [0usize, board.num_layers().saturating_sub(1)] {
            if l >= board.num_layers() || (pad.layer_mask & (1u64 << l)) == 0 {
                continue;
            }
            // Per-layer outer-pour check (not `plane_owner_at`, whose
            // smallest-first ordering can shadow this pad's own pour with a
            // smaller foreign polygon covering the pad centre and skip the
            // pad entirely — a real hazard for outer-pour SMD pads).
            let layer_has_outer_pour = board.planes.iter().any(|p| {
                !p.is_inner
                    && p.layer_idx == l
                    && p.net_id == pad.net_id
                    && point_in_polygon(pad.x_nm, pad.y_nm, &p.polygon_nm)
            });
            if !layer_has_outer_pour {
                continue;
            }
            let mut clear_spokes = 0usize;
            for &(ex, ey) in &dirs {
                let mut blocked = false;
                for s in segs {
                    if s.layer_idx != l || s.net_id == pad.net_id {
                        continue;
                    }
                    let d = dist_seg_seg(
                        pad.x_nm, pad.y_nm, ex, ey, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm,
                    );
                    if d < (s.width_nm / 2 + clr) as f64 {
                        blocked = true;
                        break;
                    }
                }
                if !blocked {
                    for v in vias {
                        if v.net_id == pad.net_id {
                            // Same-net via-in-pad also destroys thermal spokes on outer SMD pours.
                            let dv_pad = pad_to_point_dist(pad, v.x_nm, v.y_nm);
                            if !pad.is_through_hole && dv_pad < (v.diameter_nm / 2 + 120_000) as f64
                            {
                                let d_ray = dist_pt_seg(v.x_nm, v.y_nm, pad.x_nm, pad.y_nm, ex, ey);
                                if d_ray < (v.diameter_nm / 2 + 80_000) as f64 {
                                    blocked = true;
                                    break;
                                }
                            }
                            continue;
                        }
                        let d = dist_pt_seg(v.x_nm, v.y_nm, pad.x_nm, pad.y_nm, ex, ey);
                        if d < (v.diameter_nm / 2 + clr) as f64 {
                            blocked = true;
                            break;
                        }
                    }
                }
                if !blocked {
                    clear_spokes += 1;
                }
            }
            if clear_spokes < 2 {
                risk += if is_outer_smd_pad { 4 } else { 6 };
            }
            if l == 0 && board.num_layers() == 1 {
                break;
            }
        }
    }

    // 2. Foreign track length cutting across small split inner planes (area < 35% of board).
    let mut split_plane_foreign_nm = 0.0f64;
    for p in &board.planes {
        if !p.is_inner || p.area_nm2 <= 0.0 || p.area_nm2 >= board_area * 0.35 {
            continue;
        }
        for s in segs {
            if s.layer_idx != p.layer_idx || s.net_id == p.net_id {
                continue;
            }
            let mx = (s.ax_nm + s.bx_nm) / 2;
            let my = (s.ay_nm + s.by_nm) / 2;
            if mx >= p.bbox_nm.0
                && mx <= p.bbox_nm.2
                && my >= p.bbox_nm.1
                && my <= p.bbox_nm.3
                && point_in_polygon(mx, my, &p.polygon_nm)
            {
                split_plane_foreign_nm +=
                    ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64);
            }
        }
    }
    risk += (split_plane_foreign_nm / 2_000_000.0).floor() as usize;
    risk
}
