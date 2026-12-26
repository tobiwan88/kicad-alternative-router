use super::raster::Raster;
use drc_check::DrcEngine;
use grid_core::{
    contact::pad_seg_gap_nm,
    geom::{dist_pt_seg, dist_seg_seg},
    BoardIR, PadIR, PlaneIR, SegmentIR,
};

pub(super) fn gap(p: &PlaneIR) -> i64 {
    if p.thermal_gap_nm > 0 {
        p.thermal_gap_nm
    } else {
        250_000
    }
}

pub(super) struct ThermalSite {
    pub spokes: Vec<(usize, SegmentIR)>,
    minimum: usize,
}
impl ThermalSite {
    pub fn starved(&self) -> bool {
        self.spokes.len() < self.minimum
    }
    pub fn new(board: &BoardIR, drc: &DrcEngine, p: &PlaneIR, pad: &PadIR, r: &Raster) -> Self {
        let width = if p.thermal_bridge_width_nm > 0 {
            p.thermal_bridge_width_nm
        } else {
            200_000
        };
        let minimum = if p.thermal_min_spokes == 0 {
            2
        } else {
            p.thermal_min_spokes as usize
        };
        let mut spokes = Vec::new();
        let (sin, cos) = (-pad.angle_deg).to_radians().sin_cos();
        for (dx, dy, half) in [
            (cos, sin, pad.hx_nm),
            (-cos, -sin, pad.hx_nm),
            (-sin, cos, pad.hy_nm),
            (sin, -cos, pad.hy_nm),
        ] {
            let point = |len: i64| {
                (
                    pad.x_nm + (dx * len as f64).round() as i64,
                    pad.y_nm + (dy * len as f64).round() as i64,
                )
            };
            let (ax_nm, ay_nm) = point(half);
            let (bx_nm, by_nm) = point(half + gap(p) + r.pitch.max(width / 2));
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
            if clear(board, drc, p, &ray) {
                spokes.push((id, ray))
            }
        }
        Self { spokes, minimum }
    }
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
