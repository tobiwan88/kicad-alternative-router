use super::AccessGeom;
use crate::plane::{spoke_rays, thermal_gap_nm};
use grid_core::{
    geom::{dist_pt_seg, dist_seg_seg, point_in_polygon},
    pad_to_point_dist, BoardIR, PadIR, ZoneConnection,
};

const OWN_MOAT_PENALTY: u32 = 550_000;
pub(super) const SPOKE_BLOCK_PENALTY: u32 = 420_000;
const MULTI_SPOKE_BONUS: u32 = 450_000;
const NEIGHBOR_SCAN_NM: i64 = 2_500_000;

pub(super) fn has_outer_thermal_pours(board: &BoardIR) -> bool {
    board.planes.iter().any(|p| !p.is_inner && p.net_id != 0)
}

pub(super) fn rerank(board: &BoardIR, pad: &PadIR, sites: &mut [super::Candidate]) {
    if !has_outer_thermal_pours(board) {
        return;
    }
    for site in sites.iter_mut() {
        site.cost = site
            .cost
            .saturating_add(spoke_surcharge(board, pad, &site.geom));
    }
    sites.sort_by_key(|s| s.cost);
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
            let rays = spoke_rays(board, pad, p, 0);
            let mut own_hits = 0u32;
            for ray in rays {
                let (ax, ay, bx, by, width) =
                    (ray.ax_nm, ray.ay_nm, ray.bx_nm, ray.by_nm, ray.width_nm);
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
                let rays = spoke_rays(board, q, p, 0);
                let clr = board
                    .pair_clearance_nm(q.net_id, pad.net_id)
                    .max(p.clearance_nm);
                let mut blocked = 0u32;
                for ray in rays {
                    let (ax, ay, bx, by, width) =
                        (ray.ax_nm, ray.ay_nm, ray.bx_nm, ray.by_nm, ray.width_nm);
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
