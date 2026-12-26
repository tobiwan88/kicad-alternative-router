use super::raster::Raster;
use drc_check::DrcEngine;
use grid_core::{
    contact::pad_seg_gap_nm,
    geom::{dist_pt_polygon_boundary, dist_pt_seg, dist_seg_seg, point_in_polygon},
    BoardIR, PadIR, PlaneIR, SegmentIR,
};

pub(super) fn gap(board: &BoardIR, pad: &PadIR, p: &PlaneIR) -> i64 {
    board
        .pad_thermal(pad)
        .thermal_gap_nm
        .filter(|&value| value > 0)
        .unwrap_or(if p.thermal_gap_nm > 0 {
            p.thermal_gap_nm
        } else {
            250_000
        })
}

// The radial distance to an offset rounded pad differs from half-width + gap on diagonal rays.
fn radial_extent(pad: &PadIR, dx: f64, dy: f64, offset: i64) -> i64 {
    let mut lo = 0;
    let mut hi = pad.bound_r_nm.saturating_add(offset).saturating_add(2);
    while hi - lo > 1 {
        let mid = lo + (hi - lo) / 2;
        let x = pad.x_nm.saturating_add((dx * mid as f64).round() as i64);
        let y = pad.y_nm.saturating_add((dy * mid as f64).round() as i64);
        if grid_core::pad_to_point_dist(pad, x, y) <= offset as f64 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}

pub(super) struct ThermalSite {
    pub spokes: Vec<(usize, SegmentIR)>,
    pub(super) minimum: usize,
}
impl ThermalSite {
    pub fn starved(&self) -> bool {
        self.spokes.len() < self.minimum
    }
    pub fn new(board: &BoardIR, drc: &DrcEngine, p: &PlaneIR, pad: &PadIR, r: &Raster) -> Self {
        let local = board.pad_thermal(pad);
        let width = local
            .thermal_bridge_width_nm
            .filter(|&value| value > 0)
            .unwrap_or(if p.thermal_bridge_width_nm > 0 {
                p.thermal_bridge_width_nm
            } else {
                200_000
            });
        let minimum = if p.thermal_min_spokes == 0 {
            2
        } else {
            p.thermal_min_spokes as usize
        };
        if board.effective_zone_connection(pad, p) != grid_core::ZoneConnection::Thermal {
            return Self {
                spokes: Vec::new(),
                minimum,
            };
        }
        let mut spokes = Vec::new();
        let angle = local
            .thermal_spoke_angle_deg
            .unwrap_or_default()
            .rem_euclid(90.0);
        let (sin, cos) = (-pad.angle_deg - angle).to_radians().sin_cos();
        let gap = gap(board, pad, p);
        for (dx, dy, axis) in [
            (cos, sin, pad.hx_nm),
            (-cos, -sin, pad.hx_nm),
            (-sin, cos, pad.hy_nm),
            (sin, -cos, pad.hy_nm),
        ] {
            let (half, outer) = if angle == 0.0 {
                (axis, axis.saturating_add(gap))
            } else {
                (
                    radial_extent(pad, dx, dy, 0),
                    radial_extent(pad, dx, dy, gap),
                )
            };
            let point = |len: i64| {
                (
                    pad.x_nm + (dx * len as f64).round() as i64,
                    pad.y_nm + (dy * len as f64).round() as i64,
                )
            };
            let (ax_nm, ay_nm) = point(half);
            let (bx_nm, by_nm) = point(outer.saturating_add(r.pitch.max(width / 2)));
            let Some(id) = r.at(bx_nm, by_nm) else {
                continue;
            };
            let ray = SegmentIR {
                net_id: p.net_id,
                layer_idx: p.layer_idx,
                width_nm: width,
                ax_nm,
                ay_nm,
                bx_nm,
                by_nm,
            };
            if contained(board, p, &ray) && clear(board, drc, p, &ray) {
                spokes.push((id, ray))
            }
        }
        Self { spokes, minimum }
    }
}
fn contained(b: &BoardIR, p: &PlaneIR, s: &SegmentIR) -> bool {
    let half = s.width_nm / 2;
    let (dx, dy) = ((s.bx_nm - s.ax_nm) as f64, (s.by_nm - s.ay_nm) as f64);
    let len = dx.hypot(dy);
    if len <= 0.0 {
        return false;
    }
    let (px, py) = (-dy / len, dx / len);
    let steps = ((len / 25_000.0).ceil() as i64).clamp(1, 256);
    let edge = b.rules.min_copper_edge_clearance_nm as f64 + half as f64;
    for k in 0..=steps {
        let t = k as f64 / steps as f64;
        let cx = s.ax_nm as f64 + dx * t;
        let cy = s.ay_nm as f64 + dy * t;
        for off in [-half as f64, 0.0, half as f64] {
            let x = (cx + px * off).round() as i64;
            let y = (cy + py * off).round() as i64;
            if !point_in_polygon(x, y, &p.polygon_nm) {
                return false;
            }
            if !b.outline_nm.is_empty()
                && (!point_in_polygon(x, y, &b.outline_nm)
                    || dist_pt_polygon_boundary(x, y, &b.outline_nm) < edge)
            {
                return false;
            }
        }
    }
    true
}
fn clear(b: &BoardIR, d: &DrcEngine, p: &PlaneIR, s: &SegmentIR) -> bool {
    let l = p.layer_idx;
    let (a, c, e, f) = (s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm);
    let clr = |n| b.pair_clearance_nm(p.net_id, n).max(p.clearance_nm);
    !b.keepouts.iter().any(|k| {
        k.layer_mask & (1 << l) != 0 && (k.block_tracks || k.is_board_cutout) && {
            let distance = match k.circle {
                Some((x, y, r)) => dist_pt_seg(x, y, a, c, e, f) - r as f64,
                None => grid_core::geom::dist_seg_polygon_with_holes(
                    a,
                    c,
                    e,
                    f,
                    &k.polygon_nm,
                    &k.holes_nm,
                ),
            };
            distance < (s.width_nm / 2 + k.clearance_nm) as f64
        }
    }) && !b.planes.iter().any(|q| {
        q.layer_idx == l
            && q.net_id != p.net_id
            && q.priority > p.priority
            && grid_core::geom::dist_seg_polygon(a, c, e, f, &q.polygon_nm)
                < (s.width_nm / 2 + clr(q.net_id).max(q.clearance_nm)) as f64
    }) && !b.pads.iter().any(|q| {
        q.net_id != p.net_id
            && q.layer_mask & (1 << l) != 0
            && {
                let reach = q.bound_r_nm + clr(q.net_id).max(q.local_clearance_nm) + s.width_nm / 2;
                q.x_nm >= a.min(e) - reach
                    && q.x_nm <= a.max(e) + reach
                    && q.y_nm >= c.min(f) - reach
                    && q.y_nm <= c.max(f) + reach
            }
            && pad_seg_gap_nm(q, s) < clr(q.net_id).max(q.local_clearance_nm) as f64
    }) && !d.segs.iter().flatten().any(|t| {
        t.net_id != p.net_id
            && t.layer_idx == l
            && dist_seg_seg(a, c, e, f, t.ax_nm, t.ay_nm, t.bx_nm, t.by_nm)
                < (clr(t.net_id) + (t.width_nm + s.width_nm) / 2) as f64
    }) && !d.vias.iter().flatten().any(|v| {
        v.net_id != p.net_id
            && (v.top_layer.min(v.bottom_layer)..=v.top_layer.max(v.bottom_layer)).contains(&l)
            && dist_pt_seg(v.x_nm, v.y_nm, a, c, e, f)
                < (clr(v.net_id) + (v.diameter_nm + s.width_nm) / 2) as f64
    })
}
