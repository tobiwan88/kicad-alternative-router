use super::raster::Raster;
use drc_check::DrcEngine;
use grid_core::{
    contact::pad_seg_gap_nm,
    geom::{
        dist_pt_seg, dist_seg_polygon, dist_seg_polygon_with_holes, dist_seg_seg, point_in_polygon,
        segments_intersect,
    },
    BoardIR, PadIR, PlaneIR, SegmentIR,
};

fn pos_or(v: i64, fallback: i64) -> i64 {
    if v > 0 {
        v
    } else {
        fallback
    }
}

pub(crate) fn gap(board: &BoardIR, pad: &PadIR, p: &PlaneIR) -> i64 {
    let local = board.pad_thermal(pad).thermal_gap_nm.unwrap_or(0);
    pos_or(local, pos_or(p.thermal_gap_nm, 250_000))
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

// `min_extension_nm` extends past the moat for raster sampling; `0` is the physical bridge.
pub(crate) fn spoke_rays(
    board: &BoardIR,
    pad: &PadIR,
    p: &PlaneIR,
    min_extension_nm: i64,
) -> [SegmentIR; 4] {
    let local = board.pad_thermal(pad);
    let local_w = local.thermal_bridge_width_nm.unwrap_or(0);
    let width = pos_or(local_w, pos_or(p.thermal_bridge_width_nm, 200_000));
    let angle = local.thermal_spoke_angle_deg.unwrap_or(0.0);
    let angle = angle.rem_euclid(90.0);
    let (sin, cos) = (-pad.angle_deg - angle).to_radians().sin_cos();
    let gap = gap(board, pad, p);
    [
        (cos, sin, pad.hx_nm),
        (-cos, -sin, pad.hx_nm),
        (-sin, cos, pad.hy_nm),
        (sin, -cos, pad.hy_nm),
    ]
    .map(|(dx, dy, axis)| {
        let ext = |off| radial_extent(pad, dx, dy, off);
        let (half, outer) = if angle == 0.0 {
            (axis, axis.saturating_add(gap))
        } else {
            (ext(0), ext(gap))
        };
        let point = |len: i64| {
            (
                pad.x_nm + (dx * len as f64).round() as i64,
                pad.y_nm + (dy * len as f64).round() as i64,
            )
        };
        let (ax_nm, ay_nm) = point(half);
        let (bx_nm, by_nm) = point(outer.saturating_add(min_extension_nm));
        SegmentIR {
            net_id: p.net_id,
            layer_idx: p.layer_idx,
            width_nm: width,
            ax_nm,
            ay_nm,
            bx_nm,
            by_nm,
        }
    })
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
        let max_clr = super::raster_static::max_plane_clearance(board, p);
        let mut ids = Vec::new();
        Self::new_indexed(board, drc, p, pad, r, max_clr, &mut ids)
    }

    pub fn new_indexed(
        board: &BoardIR,
        drc: &DrcEngine,
        p: &PlaneIR,
        pad: &PadIR,
        r: &Raster,
        max_clr: i64,
        ids: &mut Vec<u32>,
    ) -> Self {
        let minimum = pos_or(p.thermal_min_spokes as i64, 2) as usize;
        let mut spokes = Vec::new();
        if board.effective_zone_connection(pad, p) != grid_core::ZoneConnection::Thermal {
            return Self { spokes, minimum };
        }
        let physical = spoke_rays(board, pad, p, 0);
        let probes = spoke_rays(board, pad, p, r.pitch + r.pitch / 2);
        // Diagonal cell centers can lag the sample point by 0.707*pitch vs cut's 0.5*pitch.
        for (ray, probe) in physical.into_iter().zip(probes) {
            if !contained(board, p, &ray) || !clear(board, drc, p, &ray, max_clr, ids) {
                continue;
            }
            let id = r.at(ray.bx_nm, ray.by_nm).or_else(|| {
                let tail = SegmentIR {
                    ax_nm: ray.bx_nm,
                    ay_nm: ray.by_nm,
                    width_nm: 0,
                    ..probe
                };
                (contained(board, p, &tail) && clear(board, drc, p, &tail, max_clr, ids))
                    .then(|| r.at(probe.bx_nm, probe.by_nm))?
            });
            if let Some(id) = id {
                spokes.push((id, ray));
            }
        }
        Self { spokes, minimum }
    }
}
fn seg_in_poly(x0: i64, y0: i64, x1: i64, y1: i64, poly: &[(i64, i64)], clearance: f64) -> bool {
    if !point_in_polygon(x0, y0, poly) || !point_in_polygon(x1, y1, poly) {
        return false;
    }
    (0..poly.len()).all(|i| {
        let ((a, c), (e, f)) = (poly[i], poly[(i + 1) % poly.len()]);
        if clearance <= 0.0 {
            !segments_intersect(x0, y0, x1, y1, a, c, e, f)
        } else {
            dist_seg_seg(x0, y0, x1, y1, a, c, e, f) >= clearance
        }
    })
}
fn contained(b: &BoardIR, p: &PlaneIR, s: &SegmentIR) -> bool {
    let min_half = (pos_or(p.min_thickness_nm, 150_000) / 2).min(s.width_nm / 2) as f64;
    let (dx, dy) = ((s.bx_nm - s.ax_nm) as f64, (s.by_nm - s.ay_nm) as f64);
    let len = dx.hypot(dy);
    if len <= 0.0 {
        return false;
    }
    let (px, py) = (-dy / len, dx / len);
    let edge = b.zone_edge_clearance_nm() as f64;
    let three = [-min_half, 0.0, min_half];
    let offs: &[f64] = if min_half > 0.0 { &three } else { &[0.0] };
    offs.iter().all(|&off| {
        let (ox, oy) = ((px * off).round() as i64, (py * off).round() as i64);
        let (x0, y0, x1, y1) = (s.ax_nm + ox, s.ay_nm + oy, s.bx_nm + ox, s.by_nm + oy);
        seg_in_poly(x0, y0, x1, y1, &p.polygon_nm, 0.0)
            && (b.outline_nm.is_empty() || seg_in_poly(x0, y0, x1, y1, &b.outline_nm, edge))
    })
}
fn clear(
    b: &BoardIR,
    d: &DrcEngine,
    p: &PlaneIR,
    s: &SegmentIR,
    max_clr: i64,
    ids: &mut Vec<u32>,
) -> bool {
    let l = p.layer_idx;
    let edge = b.zone_edge_clearance_nm();
    let (a, c, e, f) = (s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm);
    let clr = |n| {
        b.pair_clearance_nm(p.net_id, n)
            .max(p.clearance_nm)
            .max(b.rules.type_rules.zone_clearance_nm)
    };
    let static_blocked = b.keepouts.iter().any(|k| {
        k.layer_mask & (1 << l) != 0 && (k.block_tracks || k.is_board_cutout) && {
            let distance = match k.circle {
                Some((x, y, r)) => dist_pt_seg(x, y, a, c, e, f) - r as f64,
                None => dist_seg_polygon_with_holes(a, c, e, f, &k.polygon_nm, &k.holes_nm),
            };
            let clearance = k.clearance_nm.max(if k.is_board_cutout { edge } else { 0 });
            distance < (s.width_nm / 2 + clearance) as f64
        }
    }) || b.planes.iter().any(|q| {
        q.layer_idx == l
            && q.net_id != p.net_id
            && q.priority > p.priority
            && dist_seg_polygon(a, c, e, f, &q.polygon_nm)
                < (s.width_nm / 2 + clr(q.net_id).max(q.clearance_nm)) as f64
    }) || b.pads.iter().any(|q| {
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
    });
    if static_blocked {
        return false;
    }
    let pad = max_clr.saturating_add(s.width_nm / 2).saturating_add(1);
    let bbox = (
        a.min(e).saturating_sub(pad),
        c.min(f).saturating_sub(pad),
        a.max(e).saturating_add(pad),
        c.max(f).saturating_add(pad),
    );
    d.query_segs_in_bbox(l, bbox, ids);
    if ids.iter().any(|&sid| {
        d.segs
            .get(sid as usize)
            .and_then(Option::as_ref)
            .is_some_and(|t| {
                t.net_id != p.net_id
                    && t.layer_idx == l
                    && dist_seg_seg(a, c, e, f, t.ax_nm, t.ay_nm, t.bx_nm, t.by_nm)
                        < clr(t.net_id).saturating_add(t.width_nm.saturating_add(s.width_nm) / 2)
                            as f64
            })
    }) {
        return false;
    }
    d.query_vias_in_bbox(bbox, ids);
    !ids.iter().any(|&vid| {
        d.vias
            .get(vid as usize)
            .and_then(Option::as_ref)
            .is_some_and(|v| {
                v.net_id != p.net_id
                    && (v.top_layer.min(v.bottom_layer)..=v.top_layer.max(v.bottom_layer))
                        .contains(&l)
                    && dist_pt_seg(v.x_nm, v.y_nm, a, c, e, f)
                        < clr(v.net_id).saturating_add(v.diameter_nm.saturating_add(s.width_nm) / 2)
                            as f64
            })
    })
}
