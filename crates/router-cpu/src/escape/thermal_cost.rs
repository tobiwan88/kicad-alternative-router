use super::AccessGeom;
use grid_core::{
    geom::{dist_pt_seg, dist_seg_seg, point_in_polygon},
    pad_to_point_dist, BoardIR, PadIR, PlaneIR, ZoneConnection,
};

const OWN_MOAT_PENALTY: u32 = 550_000;
const SPOKE_BLOCK_PENALTY: u32 = 420_000;
const MULTI_SPOKE_BONUS: u32 = 450_000;
const NEIGHBOR_SCAN_NM: i64 = 2_500_000;

pub(super) fn has_outer_thermal_pours(board: &BoardIR) -> bool {
    board.planes.iter().any(|p| !p.is_inner && p.net_id != 0)
}

fn thermal_gap_nm(board: &BoardIR, pad: &PadIR, plane: &PlaneIR) -> i64 {
    board
        .pad_thermal(pad)
        .thermal_gap_nm
        .filter(|&v| v > 0)
        .unwrap_or(if plane.thermal_gap_nm > 0 {
            plane.thermal_gap_nm
        } else {
            250_000
        })
}

fn thermal_width_nm(board: &BoardIR, pad: &PadIR, plane: &PlaneIR) -> i64 {
    board
        .pad_thermal(pad)
        .thermal_bridge_width_nm
        .filter(|&v| v > 0)
        .unwrap_or(if plane.thermal_bridge_width_nm > 0 {
            plane.thermal_bridge_width_nm
        } else {
            200_000
        })
}

fn radial_extent(pad: &PadIR, dx: f64, dy: f64, offset: i64) -> i64 {
    let mut lo = 0;
    let mut hi = pad.bound_r_nm.saturating_add(offset).saturating_add(2);
    while hi - lo > 1 {
        let mid = lo + (hi - lo) / 2;
        let x = pad.x_nm.saturating_add((dx * mid as f64).round() as i64);
        let y = pad.y_nm.saturating_add((dy * mid as f64).round() as i64);
        if pad_to_point_dist(pad, x, y) <= offset as f64 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}

fn spoke_rays(board: &BoardIR, pad: &PadIR, plane: &PlaneIR) -> ([(i64, i64, i64, i64); 4], i64) {
    let local = board.pad_thermal(pad);
    let width = thermal_width_nm(board, pad, plane);
    let gap = thermal_gap_nm(board, pad, plane);
    let angle = local
        .thermal_spoke_angle_deg
        .unwrap_or_default()
        .rem_euclid(90.0);
    let (sin, cos) = (-pad.angle_deg - angle).to_radians().sin_cos();
    let dirs = [
        (cos, sin, pad.hx_nm),
        (-cos, -sin, pad.hx_nm),
        (-sin, cos, pad.hy_nm),
        (sin, -cos, pad.hy_nm),
    ];
    let mut out = [(0i64, 0i64, 0i64, 0i64); 4];
    for (slot, (dx, dy, axis)) in out.iter_mut().zip(dirs) {
        let (half, outer) = if angle == 0.0 {
            (axis, axis.saturating_add(gap))
        } else {
            (
                radial_extent(pad, dx, dy, 0),
                radial_extent(pad, dx, dy, gap),
            )
        };
        let reach = outer.saturating_add(width / 2);
        *slot = (
            pad.x_nm + (dx * half as f64).round() as i64,
            pad.y_nm + (dy * half as f64).round() as i64,
            pad.x_nm + (dx * reach as f64).round() as i64,
            pad.y_nm + (dy * reach as f64).round() as i64,
        );
    }
    (out, width)
}

pub(super) fn spoke_surcharge(board: &BoardIR, pad: &PadIR, geom: &AccessGeom) -> u32 {
    let v = &geom.via;
    let mut pen = 0u32;
    let outer_layers = [0usize, board.num_layers().saturating_sub(1)];

    for &l in &outer_layers {
        if l >= board.num_layers() || (pad.layer_mask & (1u64 << l)) == 0 {
            continue;
        }
        for p in board
            .planes
            .iter()
            .filter(|p| !p.is_inner && p.layer_idx == l && p.net_id == pad.net_id)
        {
            if board.effective_zone_connection(pad, p) != ZoneConnection::Thermal
                || !point_in_polygon(pad.x_nm, pad.y_nm, &p.polygon_nm)
            {
                continue;
            }
            let gap = thermal_gap_nm(board, pad, p);
            if pad_to_point_dist(pad, v.x_nm, v.y_nm) < (v.diameter_nm / 2 + gap / 2) as f64 {
                pen = pen.saturating_add(OWN_MOAT_PENALTY);
            }
            let (rays, width) = spoke_rays(board, pad, p);
            let mut own_hits = 0u32;
            for (ax, ay, bx, by) in rays {
                if dist_pt_seg(v.x_nm, v.y_nm, ax, ay, bx, by)
                    < ((v.diameter_nm + width) / 2) as f64
                {
                    own_hits += 1;
                }
            }
            if own_hits >= 2 {
                pen = pen.saturating_add(MULTI_SPOKE_BONUS);
            }
        }
    }

    for q in &board.pads {
        if q.id == pad.id
            || q.net_id == 0
            || (q.x_nm - v.x_nm).abs() > NEIGHBOR_SCAN_NM
            || (q.y_nm - v.y_nm).abs() > NEIGHBOR_SCAN_NM
        {
            continue;
        }
        for &l in &outer_layers {
            if l >= board.num_layers() || (q.layer_mask & (1u64 << l)) == 0 {
                continue;
            }
            for p in board
                .planes
                .iter()
                .filter(|p| !p.is_inner && p.layer_idx == l && p.net_id == q.net_id)
            {
                if board.effective_zone_connection(q, p) != ZoneConnection::Thermal
                    || !point_in_polygon(q.x_nm, q.y_nm, &p.polygon_nm)
                {
                    continue;
                }
                let (rays, width) = spoke_rays(board, q, p);
                let clr = board
                    .pair_clearance_nm(q.net_id, pad.net_id)
                    .max(p.clearance_nm);
                let mut blocked = 0u32;
                for (ax, ay, bx, by) in rays {
                    let via_hit = if q.net_id != pad.net_id {
                        dist_pt_seg(v.x_nm, v.y_nm, ax, ay, bx, by)
                            < (clr + (v.diameter_nm + width) / 2) as f64
                    } else {
                        !q.is_through_hole
                            && pad_to_point_dist(q, v.x_nm, v.y_nm)
                                < (v.diameter_nm / 2 + thermal_gap_nm(board, q, p) / 2) as f64
                            && dist_pt_seg(v.x_nm, v.y_nm, ax, ay, bx, by)
                                < ((v.diameter_nm + width) / 2) as f64
                    };
                    let seg_hit = q.net_id != pad.net_id
                        && geom.segs.iter().any(|s| {
                            s.layer_idx == l
                                && dist_seg_seg(ax, ay, bx, by, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
                                    < (clr + (s.width_nm + width) / 2) as f64
                        });
                    if via_hit || seg_hit {
                        blocked += 1;
                    }
                }
                if blocked > 0 {
                    pen = pen.saturating_add(blocked.saturating_mul(SPOKE_BLOCK_PENALTY));
                    if blocked >= 2 {
                        pen = pen.saturating_add(MULTI_SPOKE_BONUS);
                    }
                }
                if l == 0 && board.num_layers() == 1 {
                    break;
                }
            }
        }
    }
    pen
}
