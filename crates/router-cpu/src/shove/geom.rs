use super::*;
use grid_core::geom::{dist_pt_seg, dist_seg_seg};

impl Copper {
    pub(super) fn net(&self) -> NetId {
        match self {
            Self::Segment(s) => s.net_id,
            Self::Via(v) => v.net_id,
        }
    }

    pub(super) fn ends(&self) -> [(i64, i64); 2] {
        match self {
            Self::Segment(s) => [(s.ax_nm, s.ay_nm), (s.bx_nm, s.by_nm)],
            Self::Via(v) => [(v.x_nm, v.y_nm); 2],
        }
    }

    fn radii(&self) -> (i64, i64) {
        match self {
            Self::Segment(s) => (s.width_nm / 2, 0),
            Self::Via(v) => (v.diameter_nm / 2, v.drill_nm / 2),
        }
    }

    pub(super) fn required(&self, b: &BoardIR, other: &Copper) -> i64 {
        let (a, c) = (self.net(), other.net());
        let ((r, d), (s, e)) = (self.radii(), other.radii());
        let holes = if d > 0 && e > 0 {
            d + e + b.via_via_hole_to_hole_nm(a == c && a != 0)
        } else {
            0
        };
        if a == c && a != 0 {
            return holes;
        }
        let clr = match (self, other) {
            (Self::Segment(_), Self::Segment(_)) => b.seg_seg_clearance_nm(a, c),
            (Self::Via(_), Self::Via(_)) => b.via_via_clearance_nm(a, c),
            _ => b.seg_via_clearance_nm(a, c),
        };
        let mut req = holes.max(r + s + clr);
        if d.max(e) > 0 {
            let hole = match (self, other) {
                (Self::Segment(s), Self::Via(_)) | (Self::Via(_), Self::Segment(s)) => {
                    let is_inner = s.layer_idx > 0 && s.layer_idx + 1 < b.num_layers();
                    b.seg_via_hole_clearance_nm(a, c, is_inner)
                }
                (Self::Via(v1), Self::Via(v2)) => {
                    b.via_via_hole_clearance_nm(a, c, b.vias_share_inner_layer(v1, v2))
                }
                _ => b.hole_clearance_for_net(a).max(b.hole_clearance_for_net(c)),
            };
            let radius = if d == 0 {
                r
            } else if e == 0 {
                s
            } else {
                r.max(s)
            };
            req = req.max(radius + d.max(e) + hole);
        }
        req
    }

    pub(super) fn distance(&self, s: &SegmentIR) -> f64 {
        let [(ax, ay), (bx, by)] = self.ends();
        dist_seg_seg(ax, ay, bx, by, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
    }

    pub(super) fn point_distance(&self, x: i64, y: i64) -> f64 {
        let [(ax, ay), (bx, by)] = self.ends();
        dist_pt_seg(x, y, ax, ay, bx, by)
    }
}
