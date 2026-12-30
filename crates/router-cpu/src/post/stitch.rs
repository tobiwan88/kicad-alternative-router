use crate::post::{
    path_clear_of_foreign_segs_slice,
    via_guard::{
        coincident_same_net_via, is_through_via_def, remaining_plane_vias, via_spans_layer,
    },
};
use drc_check::DrcEngine;
use grid_core::geom::{dist_pt_polygon_boundary, point_in_polygon};
use grid_core::{pad_to_point_dist, BoardIR, CompiledConstraints, PadIR, RoutingGrid};
use grid_core::{SegmentIR, ViaIR};
fn on_inner_plane(b: &BoardIR, net: u32, x: i64, y: i64, via: Option<&ViaIR>) -> bool {
    b.planes.iter().any(|ip| {
        ip.is_inner
            && ip.net_id == net
            && via.is_none_or(|v| via_spans_layer(v, ip.layer_idx))
            && b.plane_owner_at(x, y, ip.layer_idx) == net
    })
}

pub(crate) fn stitch_small_outer_pours(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    constraints: &CompiledConstraints,
    forbid_smd: bool,
) -> usize {
    let board_area = ((board.bbox_nm.2 - board.bbox_nm.0).max(1) as f64)
        * ((board.bbox_nm.3 - board.bbox_nm.1).max(1) as f64);
    if board.num_layers() == 0 {
        return 0;
    }
    let mut added = 0usize;

    for p in &board.planes {
        if p.is_inner || p.area_nm2 >= board_area * 0.25 || p.area_nm2 <= 0.0 {
            continue;
        }
        let mut rem = remaining_plane_vias(drc, constraints, p.net_id);
        if rem == 0 {
            continue;
        }
        let clr_nm = board.pair_clearance_nm(p.net_id, p.net_id).max(200_000);
        // Check all PTH pads of this net inside the outer pour.
        let pth_pads: Vec<&PadIR> = board
            .pads
            .iter()
            .filter(|pad| {
                pad.net_id == p.net_id
                    && pad.is_through_hole
                    && point_in_polygon(pad.x_nm, pad.y_nm, &p.polygon_nm)
                    && dist_pt_polygon_boundary(pad.x_nm, pad.y_nm, &p.polygon_nm) >= 250_000.0
            })
            .collect();
        if pth_pads.is_empty() {
            continue;
        }
        let has_inner_mate = board.planes.iter().any(|ip| {
            ip.is_inner
                && ip.net_id == p.net_id
                && !(ip.bbox_nm.2 < p.bbox_nm.0
                    || ip.bbox_nm.0 > p.bbox_nm.2
                    || ip.bbox_nm.3 < p.bbox_nm.1
                    || ip.bbox_nm.1 > p.bbox_nm.3)
        });
        if !has_inner_mate {
            continue;
        }

        let net = board.net(p.net_id);
        let Some(vd) = board
            .via_defs
            .get(net.via_def_idx)
            .filter(|_| is_through_via_def(board, net.via_def_idx))
        else {
            continue;
        };
        let pour_foreign_segs: Vec<SegmentIR> = drc
            .segs
            .iter()
            .flatten()
            .filter(|s| {
                if s.layer_idx != p.layer_idx || s.net_id == p.net_id {
                    return false;
                }
                let sx0 = s.ax_nm.min(s.bx_nm) - clr_nm - s.width_nm;
                let sx1 = s.ax_nm.max(s.bx_nm) + clr_nm + s.width_nm;
                let sy0 = s.ay_nm.min(s.by_nm) - clr_nm - s.width_nm;
                let sy1 = s.ay_nm.max(s.by_nm) + clr_nm + s.width_nm;
                !(sx1 < p.bbox_nm.0 || sx0 > p.bbox_nm.2 || sy1 < p.bbox_nm.1 || sy0 > p.bbox_nm.3)
            })
            .cloned()
            .collect();
        let (Some((gx0, gx1)), Some((gy0, gy1))) = (
            grid.span_x(p.bbox_nm.0, p.bbox_nm.2),
            grid.span_y(p.bbox_nm.1, p.bbox_nm.3),
        ) else {
            continue;
        };

        for anchor in pth_pads {
            if rem == 0 {
                break;
            }
            let already_stitched = drc.vias.iter().flatten().any(|v| {
                v.net_id == p.net_id
                    && via_spans_layer(v, p.layer_idx)
                    && on_inner_plane(board, p.net_id, v.x_nm, v.y_nm, Some(v))
                    && ((v.x_nm - anchor.x_nm) as f64).hypot((v.y_nm - anchor.y_nm) as f64)
                        <= 2_600_000.0
                    && point_in_polygon(v.x_nm, v.y_nm, &p.polygon_nm)
                    && dist_pt_polygon_boundary(v.x_nm, v.y_nm, &p.polygon_nm) >= 180_000.0
                    && path_clear_of_foreign_segs_slice(
                        &pour_foreign_segs,
                        p.net_id,
                        anchor.x_nm,
                        anchor.y_nm,
                        v.x_nm,
                        v.y_nm,
                        clr_nm,
                    )
            });
            if already_stitched {
                continue;
            }

            let min_edge_dist = (vd.diameter_nm / 2 + clr_nm + 50_000) as f64;
            let mut cands: Vec<(i64, i64, i64)> = Vec::new();
            for y in gy0..=gy1 {
                for x in gx0..=gx1 {
                    if grid.is_via_blocked(x, y) {
                        continue;
                    }
                    let (vx, vy) = grid.cell_to_nm(x, y);
                    let dist = ((vx - anchor.x_nm) as f64).hypot((vy - anchor.y_nm) as f64) as i64;
                    if dist > 3_800_000 {
                        continue;
                    }
                    let pad_d = pad_to_point_dist(anchor, vx, vy);
                    if pad_d < min_edge_dist {
                        continue;
                    }
                    if !point_in_polygon(vx, vy, &p.polygon_nm)
                        || dist_pt_polygon_boundary(vx, vy, &p.polygon_nm)
                            < (vd.diameter_nm / 2 + 180_000) as f64
                    {
                        continue;
                    }
                    if !on_inner_plane(board, p.net_id, vx, vy, None) {
                        continue;
                    }
                    if !path_clear_of_foreign_segs_slice(
                        &pour_foreign_segs,
                        p.net_id,
                        anchor.x_nm,
                        anchor.y_nm,
                        vx,
                        vy,
                        150_000,
                    ) {
                        continue;
                    }
                    cands.push((pad_d.round() as i64, vx, vy));
                }
            }
            cands.sort_by_key(|c| (c.0, c.1, c.2));
            for (_, vx, vy) in cands {
                let via = ViaIR {
                    net_id: p.net_id,
                    x_nm: vx,
                    y_nm: vy,
                    diameter_nm: vd.diameter_nm,
                    drill_nm: vd.drill_nm,
                    via_def_idx: net.via_def_idx,
                    top_layer: 0,
                    bottom_layer: board.num_layers().saturating_sub(1),
                };
                if forbid_smd
                    && crate::post::is_via_in_smd_pad(board, via.x_nm, via.y_nm, via.diameter_nm)
                {
                    continue;
                }
                if drc.is_via_legal(&via, None) && !coincident_same_net_via(drc, &via) {
                    drc.add_via(via);
                    added += 1;
                    rem -= 1;
                    break;
                }
            }
        }
    }
    added
}

pub(crate) fn legal_stitch(
    board: &BoardIR,
    drc: &mut DrcEngine,
    via: &ViaIR,
    allow_via_in_pad: bool,
) -> bool {
    drc.is_via_legal(via, None) && (allow_via_in_pad || !touches_own_pad(board, via))
}

pub(crate) fn touches_own_pad(board: &BoardIR, via: &ViaIR) -> bool {
    board.pads.iter().any(|pad| {
        pad.net_id == via.net_id
            && pad_to_point_dist(pad, via.x_nm, via.y_nm) <= (via.diameter_nm / 2) as f64
    })
}
