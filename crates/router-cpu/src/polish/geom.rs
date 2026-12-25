use drc_check::DrcEngine;
use grid_core::geom::dist_pt_seg;
use grid_core::geom::dist_seg_obb;
use grid_core::geom::dist_seg_seg;
use grid_core::geom::point_in_polygon;
use grid_core::pad_to_point_dist;
use grid_core::BoardIR;
use grid_core::NetId;
use grid_core::PadIR;
use grid_core::PadShape;
use grid_core::SegmentIR;
use grid_core::ViaIR;
use std::collections::HashSet;
// ---------------------------------------------------------------------------
// Small geometry helpers
// ---------------------------------------------------------------------------

#[inline]
pub(crate) fn seg_len(s: &SegmentIR) -> f64 {
    ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64)
}

#[inline]
pub(crate) fn pt_len(ax: i64, ay: i64, bx: i64, by: i64) -> f64 {
    ((bx - ax) as f64).hypot((by - ay) as f64)
}

/// Angle (degrees) between vectors `(ax, ay)` and `(bx, by)`.
#[inline]
pub(crate) fn angle_between_deg(ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
    let la = ax.hypot(ay);
    let lb = bx.hypot(by);
    if la <= 0.0 || lb <= 0.0 {
        return 0.0;
    }
    let cos = ((ax * bx + ay * by) / (la * lb)).clamp(-1.0, 1.0);
    cos.acos().to_degrees()
}

/// The endpoint of `s` opposite `pt`, or `None` if `pt` is not an endpoint
/// (or the segment is a degenerate loop at `pt`).
pub(crate) fn other_end(s: &SegmentIR, pt: (i64, i64)) -> Option<(i64, i64)> {
    if (s.ax_nm, s.ay_nm) == pt && (s.bx_nm, s.by_nm) != pt {
        Some((s.bx_nm, s.by_nm))
    } else if (s.bx_nm, s.by_nm) == pt && (s.ax_nm, s.ay_nm) != pt {
        Some((s.ax_nm, s.ay_nm))
    } else {
        None
    }
}

/// Physical copper-contact test: does `pad` touch the centreline segment
/// `(a)-(b)` once the segment half-width and a 2 um tolerance are included?
/// Coarse `bound_r` cull first, then exact circle distance (`dist_pt_seg`
/// minus radius, identical to the minimum of `pad_to_point_dist` over the
/// segment) or exact `dist_seg_obb` for rotated/rectangular pads.
pub(crate) fn pad_touches_segment(
    pad: &PadIR,
    a: (i64, i64),
    b: (i64, i64),
    seg_width_nm: i64,
) -> bool {
    let thresh = (seg_width_nm / 2).max(0) as f64 + 2_000.0;
    let centre_d = dist_pt_seg(pad.x_nm, pad.y_nm, a.0, a.1, b.0, b.1);
    if centre_d > pad.bound_r_nm as f64 + thresh {
        return false;
    }
    match pad.shape {
        PadShape::Circle => (centre_d - pad.hx_nm as f64).max(0.0) <= thresh,
        PadShape::Obb => {
            dist_seg_obb(
                a.0,
                a.1,
                b.0,
                b.1,
                pad.x_nm,
                pad.y_nm,
                pad.hx_nm,
                pad.hy_nm,
                pad.corner_r_nm,
                pad.angle_deg,
            ) <= thresh
        }
    }
}

/// True if `(x, y)` lies on GND plane copper on >= 2 distinct layers,
/// where the GND polygon is also the effective plane owner on that layer
/// (so an embedded smaller foreign split plane nested inside a larger GND
/// polygon on the same layer is NOT counted as GND).
pub(crate) fn is_gnd_plane_point(board: &BoardIR, gnd_net: NetId, x: i64, y: i64) -> bool {
    let mut layers: Vec<usize> = Vec::new();
    for p in &board.planes {
        if p.net_id == gnd_net
            && point_in_polygon(x, y, &p.polygon_nm)
            && board.plane_owner_at(x, y, p.layer_idx) == gnd_net
            && !layers.contains(&p.layer_idx)
        {
            layers.push(p.layer_idx);
        }
    }
    layers.len() >= 2
}

/// Does `via` physically span `layer_idx` (allowing either endpoint order)?
#[inline]
pub(crate) fn via_spans_layer(via: &ViaIR, layer_idx: usize) -> bool {
    let lo = via.top_layer.min(via.bottom_layer);
    let hi = via.top_layer.max(via.bottom_layer);
    layer_idx >= lo && layer_idx <= hi
}

#[inline]
pub(crate) fn make_seg(
    net_id: NetId,
    layer_idx: usize,
    width_nm: i64,
    a: (i64, i64),
    b: (i64, i64),
) -> SegmentIR {
    SegmentIR {
        net_id,
        layer_idx,
        width_nm,
        ax_nm: a.0,
        ay_nm: a.1,
        bx_nm: b.0,
        by_nm: b.1,
    }
}

/// Endpoint of `s` opposite the endpoint lying within `tol_nm` of `p`.
pub(crate) fn other_end_within(s: &SegmentIR, p: (i64, i64), tol_nm: f64) -> Option<(i64, i64)> {
    let da = ((s.ax_nm - p.0) as f64).hypot((s.ay_nm - p.1) as f64);
    let db = ((s.bx_nm - p.0) as f64).hypot((s.by_nm - p.1) as f64);
    if da <= tol_nm && db > tol_nm {
        Some((s.bx_nm, s.by_nm))
    } else if db <= tol_nm && da > tol_nm {
        Some((s.ax_nm, s.ay_nm))
    } else {
        None
    }
}

/// Count acute (< 85 deg) incident segment pairs at each of `points`.
pub(crate) fn count_acute_pairs_at_points(segs: &[SegmentIR], points: &[(i64, i64)]) -> usize {
    let mut count = 0usize;
    for &p in points {
        let mut dirs: Vec<(f64, f64)> = Vec::new();
        for s in segs {
            if let Some(o) = other_end_within(s, p, 2_000.0) {
                dirs.push(((o.0 - p.0) as f64, (o.1 - p.1) as f64));
            }
        }
        for i in 0..dirs.len() {
            for j in (i + 1)..dirs.len() {
                let ang = angle_between_deg(dirs[i].0, dirs[i].1, dirs[j].0, dirs[j].1);
                if ang < 85.0 {
                    count += 1;
                }
            }
        }
    }
    count
}

/// True if any acute (< 85 deg) pair at `p` involves a segment whose index
/// in `segs` is in `new_idx`.
pub(crate) fn has_acute_pair_involving(
    segs: &[SegmentIR],
    new_idx: &HashSet<usize>,
    p: (i64, i64),
) -> bool {
    let mut inc: Vec<(usize, (f64, f64))> = Vec::new();
    for (idx, s) in segs.iter().enumerate() {
        if let Some(o) = other_end_within(s, p, 2_000.0) {
            inc.push((idx, ((o.0 - p.0) as f64, (o.1 - p.1) as f64)));
        }
    }
    for i in 0..inc.len() {
        for j in (i + 1)..inc.len() {
            if !new_idx.contains(&inc[i].0) && !new_idx.contains(&inc[j].0) {
                continue;
            }
            let ang = angle_between_deg(inc[i].1 .0, inc[i].1 .1, inc[j].1 .0, inc[j].1 .1);
            if ang < 85.0 {
                return true;
            }
        }
    }
    false
}

#[inline]
pub(crate) fn proj_along_nm(px: i64, py: i64, v: (i64, i64), b: (i64, i64), len: f64) -> f64 {
    if len <= 0.0 {
        return 0.0;
    }
    (((px - v.0) as f64) * ((b.0 - v.0) as f64) + ((py - v.1) as f64) * ((b.1 - v.1) as f64)) / len
}

#[inline]
pub(crate) fn point_at_along(v: (i64, i64), b: (i64, i64), t: f64, len: f64) -> (f64, f64) {
    if len <= 0.0 {
        return (v.0 as f64, v.1 as f64);
    }
    (
        v.0 as f64 + (b.0 - v.0) as f64 * (t / len),
        v.1 as f64 + (b.1 - v.1) as f64 * (t / len),
    )
}

/// True if any other same-net segment / via / pad touches the open interior
/// of `v -> b` (further than `width/2 + 2 um` from both endpoints). Removing
/// `v -> b` would sever such a branch, so the candidate must be skipped.
/// Branches touching only at `v` or `b` do not block.
#[allow(clippy::too_many_arguments)]
pub(crate) fn interior_touch_blocked(
    board: &BoardIR,
    drc: &DrcEngine,
    net_id: NetId,
    layer_idx: usize,
    v: (i64, i64),
    b: (i64, i64),
    width_nm: i64,
    exclude: [usize; 2],
) -> bool {
    let len = pt_len(v.0, v.1, b.0, b.1);
    if len <= 0.0 {
        return true;
    }
    let margin = (width_nm / 2).max(0) as f64 + 2_000.0;
    let interior = |t: f64| t > margin && len - t > margin;
    for (oid, opt) in drc.segs.iter().enumerate() {
        let Some(o) = opt else { continue };
        if oid == exclude[0] || oid == exclude[1] || o.net_id != net_id || o.layer_idx != layer_idx
        {
            continue;
        }
        let thresh = (width_nm / 2 + o.width_nm / 2 + 2_000).max(0) as f64;
        if dist_seg_seg(v.0, v.1, b.0, b.1, o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm) > thresh {
            continue;
        }
        let mut cand_ts = vec![
            proj_along_nm(o.ax_nm, o.ay_nm, v, b, len).clamp(0.0, len),
            proj_along_nm(o.bx_nm, o.by_nm, v, b, len).clamp(0.0, len),
            len / 2.0,
        ];
        cand_ts.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
        cand_ts.dedup_by(|x, y| (*x - *y).abs() <= 1.0);
        for t in cand_ts {
            if !interior(t) {
                continue;
            }
            let (qx, qy) = point_at_along(v, b, t, len);
            if dist_pt_seg(qx as i64, qy as i64, o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm) <= thresh {
                return true;
            }
        }
    }
    for opt in drc.vias.iter() {
        let Some(via) = opt else { continue };
        if via.net_id != net_id || !via_spans_layer(via, layer_idx) {
            continue;
        }
        let t = proj_along_nm(via.x_nm, via.y_nm, v, b, len);
        if !interior(t) {
            continue;
        }
        let dv = ((via.x_nm - v.0) as f64).hypot((via.y_nm - v.1) as f64);
        let db = ((via.x_nm - b.0) as f64).hypot((via.y_nm - b.1) as f64);
        if dv <= margin || db <= margin {
            continue;
        }
        let thresh = (width_nm / 2 + via.diameter_nm / 2 + 2_000).max(0) as f64;
        if dist_pt_seg(via.x_nm, via.y_nm, v.0, v.1, b.0, b.1) <= thresh {
            return true;
        }
    }
    if len > 2.0 * margin {
        let vin = (
            (v.0 as f64 + (b.0 - v.0) as f64 * (margin / len)).round() as i64,
            (v.1 as f64 + (b.1 - v.1) as f64 * (margin / len)).round() as i64,
        );
        let bin = (
            (b.0 as f64 - (b.0 - v.0) as f64 * (margin / len)).round() as i64,
            (b.1 as f64 - (b.1 - v.1) as f64 * (margin / len)).round() as i64,
        );
        for pad in &board.pads {
            if pad.net_id != net_id || (pad.layer_mask & (1u64 << layer_idx)) == 0 {
                continue;
            }
            // The fanout pad at `v` (or a pad at `b`) is expected; only a pad
            // touching the interior away from both endpoints blocks.
            if pad_to_point_dist(pad, v.0, v.1) <= 2_000.0
                || pad_to_point_dist(pad, b.0, b.1) <= 2_000.0
            {
                continue;
            }
            if pad_touches_segment(pad, vin, bin, width_nm) {
                return true;
            }
        }
    }
    false
}

#[inline]
pub(crate) fn quant_um_1(x_nm: i64) -> i64 {
    ((x_nm as f64) / 1_000.0).round() as i64
}

// ---------------------------------------------------------------------------
// 1. Acute-angle elimination (chafering)
// ---------------------------------------------------------------------------

pub(crate) fn bridge_candidates(
    net_id: NetId,
    layer_idx: usize,
    width_nm: i64,
    p: (i64, i64),
    q: (i64, i64),
) -> Vec<Vec<SegmentIR>> {
    let mut out: Vec<Vec<SegmentIR>> = Vec::new();
    let push = |pts: &[(i64, i64)], out: &mut Vec<Vec<SegmentIR>>| {
        let mut segs = Vec::new();
        for w in pts.windows(2) {
            if w[0] != w[1] {
                segs.push(make_seg(net_id, layer_idx, width_nm, w[0], w[1]));
            }
        }
        if !segs.is_empty() {
            out.push(segs);
        }
    };
    // Direct.
    push(&[p, q], &mut out);
    let dx = q.0 - p.0;
    let dy = q.1 - p.1;
    let sx = dx.signum();
    let sy = dy.signum();
    // Both 45-degree octilinear doglegs (diagonal first from either end).
    if dx.abs() >= dy.abs() && dy != 0 {
        let a = (p.0 + sx * dy.abs(), p.1 + sy * dy.abs());
        push(&[p, a, q], &mut out);
        let b = (q.0 - sx * dy.abs(), q.1 - sy * dy.abs());
        push(&[p, b, q], &mut out);
    } else if dx != 0 {
        let a = (p.0 + sx * dx.abs(), p.1 + sy * dx.abs());
        push(&[p, a, q], &mut out);
        let b = (q.0 - sx * dx.abs(), q.1 - sy * dx.abs());
        push(&[p, b, q], &mut out);
    }
    // Both L corners as a final fallback.
    push(&[p, (q.0, p.1), q], &mut out);
    push(&[p, (p.0, q.1), q], &mut out);
    out
}
