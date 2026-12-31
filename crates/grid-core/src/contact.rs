//! Exact pad-to-copper gaps (0.0 = touching): inner OBB (circle: point,
//! oval: segment, rect: full) Minkowski-added with disk radius `corner_r`.

use crate::geom::{dist_pt_obb, dist_pt_seg, dist_seg_obb};
use crate::ir::{PadIR, PadShape, SegmentIR, ViaIR};

fn disk_r(p: &PadIR) -> f64 {
    if p.shape == PadShape::Circle {
        p.hx_nm.max(0) as f64
    } else {
        p.corner_r_nm.clamp(0, p.hx_nm.min(p.hy_nm).max(0)) as f64
    }
}

pub fn pad_seg_gap_nm(pad: &PadIR, s: &SegmentIR) -> f64 {
    let d = if pad.shape == PadShape::Circle {
        (dist_pt_seg(pad.x_nm, pad.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
            - pad.hx_nm.max(0) as f64)
            .max(0.0)
    } else {
        dist_seg_obb(
            s.ax_nm,
            s.ay_nm,
            s.bx_nm,
            s.by_nm,
            pad.x_nm,
            pad.y_nm,
            pad.hx_nm,
            pad.hy_nm,
            pad.corner_r_nm,
            pad.angle_deg,
        )
    };
    (d - s.width_nm.max(0) as f64 / 2.0).max(0.0)
}

pub fn pad_via_gap_nm(pad: &PadIR, v: &ViaIR) -> f64 {
    let d = if pad.shape == PadShape::Circle {
        let dx = v.x_nm - pad.x_nm;
        let dy = v.y_nm - pad.y_nm;
        ((dx as f64).hypot(dy as f64) - pad.hx_nm.max(0) as f64).max(0.0)
    } else {
        dist_pt_obb(
            v.x_nm,
            v.y_nm,
            pad.x_nm,
            pad.y_nm,
            pad.hx_nm,
            pad.hy_nm,
            pad.corner_r_nm,
            pad.angle_deg,
        )
    };
    (d - v.diameter_nm.max(0) as f64 / 2.0).max(0.0)
}

fn inner_half(p: &PadIR) -> (f64, f64) {
    if p.shape == PadShape::Circle {
        // Disk of radius hx (parity with pad_seg_gap_nm/pad_via_gap_nm):
        // inner core is the centre point regardless of hy.
        return (0.0, 0.0);
    }
    let r = disk_r(p);
    (
        (p.hx_nm.max(0) as f64 - r).max(0.0),
        (p.hy_nm.max(0) as f64 - r).max(0.0),
    )
}

/// Inner-OBB corners in world coords (inverse of the local transform in `geom`).
fn inner_pts(p: &PadIR) -> Vec<(f64, f64)> {
    let (ihx, ihy) = inner_half(p);
    let locals: &[(f64, f64)] = if ihx > 1e-9 && ihy > 1e-9 {
        &[(ihx, ihy), (-ihx, ihy), (-ihx, -ihy), (ihx, -ihy)]
    } else if ihx > 1e-9 {
        &[(ihx, 0.0), (-ihx, 0.0)]
    } else if ihy > 1e-9 {
        &[(0.0, ihy), (0.0, -ihy)]
    } else {
        &[(0.0, 0.0)]
    };
    let rad = p.angle_deg.to_radians();
    let (s, c) = rad.sin_cos();
    locals
        .iter()
        .map(|&(lx, ly)| {
            (
                p.x_nm as f64 + lx * c + ly * s,
                p.y_nm as f64 - lx * s + ly * c,
            )
        })
        .collect()
}

fn inner_segs(pts: &[(f64, f64)]) -> Vec<((f64, f64), (f64, f64))> {
    match pts.len() {
        4 => (0..4).map(|i| (pts[i], pts[(i + 1) % 4])).collect(),
        2 => vec![(pts[0], pts[1])],
        _ => vec![(pts[0], pts[0])],
    }
}

fn pt_in_inner(p: &PadIR, wx: f64, wy: f64) -> bool {
    let (ihx, ihy) = inner_half(p);
    let rad = p.angle_deg.to_radians();
    let (s, c) = rad.sin_cos();
    let dx = wx - p.x_nm as f64;
    let dy = wy - p.y_nm as f64;
    (dx * c - dy * s).abs() <= ihx + 1e-9 && (dx * s + dy * c).abs() <= ihy + 1e-9
}

fn pt_seg(px: f64, py: f64, a: (f64, f64), b: (f64, f64)) -> f64 {
    let (abx, aby, apx, apy) = (b.0 - a.0, b.1 - a.1, px - a.0, py - a.1);
    let len2 = abx * abx + aby * aby;
    if len2 <= 1e-18 {
        return apx.hypot(apy);
    }
    let t = ((apx * abx + apy * aby) / len2).clamp(0.0, 1.0);
    (apx - t * abx).hypot(apy - t * aby)
}

fn seg_seg(a1: (f64, f64), a2: (f64, f64), b1: (f64, f64), b2: (f64, f64)) -> f64 {
    let cr = |p: (f64, f64), q: (f64, f64), r: (f64, f64)| {
        (q.0 - p.0) * (r.1 - p.1) - (q.1 - p.1) * (r.0 - p.0)
    };
    let (o1, o2) = (cr(a1, a2, b1), cr(a1, a2, b2));
    let (o3, o4) = (cr(b1, b2, a1), cr(b1, b2, a2));
    if ((o1 > 0.0 && o2 < 0.0) || (o1 < 0.0 && o2 > 0.0))
        && ((o3 > 0.0 && o4 < 0.0) || (o3 < 0.0 && o4 > 0.0))
    {
        return 0.0;
    }
    pt_seg(a1.0, a1.1, b1, b2)
        .min(pt_seg(a2.0, a2.1, b1, b2))
        .min(pt_seg(b1.0, b1.1, a1, a2))
        .min(pt_seg(b2.0, b2.1, a1, a2))
}

/// Exact pad-to-pad copper gap in nm (0.0 when touching/overlapping).
pub fn pad_pad_gap_nm(a: &PadIR, b: &PadIR) -> f64 {
    let (pa, pb) = (inner_pts(a), inner_pts(b));
    let inner = if pa.iter().any(|&(x, y)| pt_in_inner(b, x, y))
        || pb.iter().any(|&(x, y)| pt_in_inner(a, x, y))
    {
        0.0
    } else {
        let mut best = f64::INFINITY;
        for &(a1, a2) in &inner_segs(&pa) {
            for &(b1, b2) in &inner_segs(&pb) {
                best = best.min(seg_seg(a1, a2, b1, b2));
                if best == 0.0 {
                    return (0.0 - disk_r(a) - disk_r(b)).max(0.0);
                }
            }
        }
        best
    };
    (inner - disk_r(a) - disk_r(b)).max(0.0)
}

pub fn pad_pad_touch(a: &PadIR, b: &PadIR, tol_nm: f64) -> bool {
    pad_pad_gap_nm(a, b) <= tol_nm.max(0.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ir::PadShape;

    fn pad(x: i64, y: i64, hx: i64, hy: i64, corner_r: i64, angle: f64) -> PadIR {
        PadIR {
            id: 0,
            reference: "U1".into(),
            pad_num: "1".into(),
            net_id: 1,
            x_nm: x,
            y_nm: y,
            layer_mask: 1,
            shape: if corner_r == hx && hx == hy {
                PadShape::Circle
            } else {
                PadShape::Obb
            },
            hx_nm: hx,
            hy_nm: hy,
            corner_r_nm: corner_r,
            angle_deg: angle,
            is_through_hole: false,
            is_npth: false,
            drill_nm: 0,
            local_clearance_nm: 0,
            bound_r_nm: ((hx as f64).hypot(hy as f64)).ceil() as i64,
        }
    }

    fn seg(ax: i64, ay: i64, bx: i64, by: i64, w: i64) -> SegmentIR {
        SegmentIR {
            net_id: 2,
            layer_idx: 0,
            width_nm: w,
            ax_nm: ax,
            ay_nm: ay,
            bx_nm: bx,
            by_nm: by,
        }
    }

    fn via(x: i64, y: i64, d: i64) -> ViaIR {
        ViaIR {
            net_id: 2,
            x_nm: x,
            y_nm: y,
            diameter_nm: d,
            drill_nm: d / 2,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 1,
        }
    }

    #[test]
    fn long_pad_false_contact() {
        let p = pad(0, 0, 100_000, 1_000_000, 0, 90.0); // rotated: |x|<=1mm, |y|<=0.1mm
        let off = seg(0, 300_000, 0, 400_000, 100_000);
        let dc = crate::geom::dist_pt_seg(0, 300_000, off.ax_nm, off.ay_nm, off.bx_nm, off.by_nm);
        assert!(dc < p.bound_r_nm as f64, "fixture inside bound_r");
        let gap = pad_seg_gap_nm(&p, &off);
        assert!(gap > 0.0, "off-copper must not touch, gap={gap}");
        assert!((gap - 150_000.0).abs() < 1_000.0, "gap={gap}");
        assert_eq!(pad_seg_gap_nm(&p, &seg(0, 0, 500_000, 0, 100_000)), 0.0);
        let on = seg(0, 100_000, 500_000, 100_000, 100_000);
        assert_eq!(pad_seg_gap_nm(&p, &on), 0.0);
    }

    #[test]
    fn circle_pad_pad_gap_uses_hx_disk() {
        // hy deliberately != hx: pad-pad must match seg/via disk-of-hx parity.
        let mut c = pad(0, 0, 250_000, 500_000, 250_000, 0.0);
        c.shape = PadShape::Circle;
        let mut c2 = pad(700_000, 0, 250_000, 250_000, 250_000, 0.0);
        c2.shape = PadShape::Circle;
        assert!((pad_pad_gap_nm(&c, &c2) - 200_000.0).abs() < 1.0);
        assert!(!pad_pad_touch(&c, &c2, 100_000.0));
        assert!(pad_pad_touch(&c, &c2, 200_000.0));
    }

    #[test]
    fn circle_and_via_gaps() {
        let c = pad(0, 0, 250_000, 250_000, 250_000, 0.0);
        let v = via(600_000, 0, 400_000);
        assert!((pad_via_gap_nm(&c, &v) - 150_000.0).abs() < 1.0);
        let c2 = pad(400_000, 0, 250_000, 250_000, 250_000, 0.0);
        assert!(pad_pad_touch(&c, &c2, 0.0));
        let c3 = pad(700_000, 0, 250_000, 250_000, 250_000, 0.0);
        assert!(!pad_pad_touch(&c, &c3, 100_000.0));
        assert!(pad_pad_touch(&c, &c3, 200_000.0));
        let a = pad(0, 0, 500_000, 100_000, 0, 45.0); // rotated rect; oval below
        let b = pad(1_000_000, 0, 500_000, 100_000, 0, 0.0);
        assert!(!pad_pad_touch(&a, &b, 0.0));
        let near = pad(600_000, 0, 500_000, 100_000, 0, 0.0);
        assert!(pad_pad_touch(&a, &near, 0.0), "overlapping rotated rects");
        let oval = pad(0, 0, 600_000, 200_000, 200_000, 0.0);
        let v = via(0, 500_000, 200_000);
        assert!((pad_via_gap_nm(&oval, &v) - 200_000.0).abs() < 1_000.0);
    }
}
