use super::{raster::Raster, thermal::ThermalSite};
use drc_check::DrcEngine;
use grid_core::{geom::dist_pt_seg, BoardIR, RoutingGrid, SegmentIR, ZoneConnection};

pub(crate) fn reserve_thermal_exits(
    board: &BoardIR,
    grid: &mut RoutingGrid,
    cost: u16,
    focus: &[crate::FocusWindow],
) {
    if cost == 0 {
        return;
    }
    let targeted = focus.iter().any(|f| f.kind == "starved_thermal");
    let drc = DrcEngine::new(board);
    visit_sites(
        board,
        &drc,
        |pad| {
            if targeted {
                focus.iter().any(|f| {
                    let (x0, y0, x1, y1) = f.bbox_nm;
                    f.kind == "starved_thermal"
                        && f.net_id == pad.net_id
                        && (x0..=x1).contains(&pad.x_nm)
                        && (y0..=y1).contains(&pad.y_nm)
                })
            } else {
                let local = board.pad_thermal(pad);
                local.thermal_bridge_width_nm.is_some() || local.thermal_gap_nm.is_some()
            }
        },
        |plane, site| {
            let margin = plane.clearance_nm.max(board.rules.min_clearance_nm)
                + board.rules.default_track_width_nm / 2;
            for (_, ray) in site.spokes {
                reserve_ray(grid, &ray, margin, cost);
            }
        },
    );
}

pub(super) fn visit_sites(
    board: &BoardIR,
    drc: &DrcEngine,
    select: impl Fn(&grid_core::PadIR) -> bool,
    mut visit: impl FnMut(&grid_core::PlaneIR, ThermalSite),
) {
    for plane in board
        .planes
        .iter()
        .filter(|p| p.net_id != 0 && !p.is_inner && p.layer_idx < 64)
    {
        let mut raster = None;
        for pad in board.pads.iter().filter(|pad| pad.net_id == plane.net_id) {
            if !select(pad)
                || pad.layer_mask & (1 << plane.layer_idx) == 0
                || board.effective_zone_connection(pad, plane) != ZoneConnection::Thermal
                || !grid_core::geom::point_in_polygon(pad.x_nm, pad.y_nm, &plane.polygon_nm)
            {
                continue;
            }
            let Some(r) = raster.get_or_insert_with(|| Raster::new(board, drc, plane)) else {
                break;
            };
            let site = ThermalSite::new(board, drc, plane, pad, r);
            visit(plane, site);
        }
    }
}

fn reserve_ray(grid: &mut RoutingGrid, ray: &SegmentIR, margin: i64, cost: u16) {
    let (a, b, c, d) = (ray.ax_nm, ray.ay_nm, ray.bx_nm, ray.by_nm);
    let radius = margin + ray.width_nm / 2;
    let (x0, y0) = grid.nm_to_cell_clamped(a.min(c) - radius, b.min(d) - radius);
    let (x1, y1) = grid.nm_to_cell_clamped(a.max(c) + radius, b.max(d) + radius);
    for y in y0..=y1 {
        for x in x0..=x1 {
            let idx = grid.cell_idx(x, y, ray.layer_idx);
            if grid.plane_net[idx] != ray.net_id {
                continue;
            }
            let (px, py) = grid.cell_to_nm(x, y);
            if dist_pt_seg(px, py, a, b, c, d) <= radius as f64 {
                grid.pad_proximity_penalty[idx] = grid.pad_proximity_penalty[idx].max(cost);
            }
        }
    }
}
