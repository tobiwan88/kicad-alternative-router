use drc_check::DrcEngine;
use grid_core::geom::{
    dist_pt_polygon, dist_pt_polygon_boundary, dist_pt_polygon_with_holes, dist_pt_seg,
    point_in_polygon,
};
use grid_core::{pad_to_point_dist, BoardIR, PlaneIR, ZoneConnection};

type Bounds = (i64, i64, i64, i64);
pub(super) struct Raster {
    origin: (i64, i64),
    pub width: usize,
    pub pitch: i64,
    pub cells: Vec<usize>,
}
pub(super) const COPPER: usize = usize::MAX;

impl Raster {
    pub fn new(board: &BoardIR, drc: &DrcEngine, p: &PlaneIR) -> Option<Self> {
        let (x, y, right, bottom) = p.bbox_nm;
        let (w, h) = (right.checked_sub(x)?, bottom.checked_sub(y)?);
        if w <= 0 || h <= 0 || p.layer_idx >= board.num_layers().min(64) {
            return None;
        }
        let thickness = if p.min_thickness_nm > 0 {
            p.min_thickness_nm
        } else {
            150_000
        };
        let mut pitch = (thickness / 3).clamp(25_000, 75_000);
        let (width, len) = loop {
            let width = ((w - 1) / pitch + 1) as usize;
            let height = ((h - 1) / pitch + 1) as usize;
            if let Some(len) = width.checked_mul(height).filter(|&n| n <= 1_048_576) {
                break (width, len);
            }
            pitch = pitch.checked_mul(2)?;
        };
        let mut r = Self {
            origin: (x, y),
            width,
            pitch,
            cells: vec![0; len],
        };
        for i in 0..len {
            let (a, b) = r.point(i);
            if point_in_polygon(a, b, &p.polygon_nm)
                && (board.outline_nm.is_empty()
                    || (point_in_polygon(a, b, &board.outline_nm)
                        && dist_pt_polygon_boundary(a, b, &board.outline_nm)
                            >= board.rules.min_copper_edge_clearance_nm as f64))
            {
                r.cells[i] = COPPER;
            }
        }
        r.subtract(board, drc, p);
        let size = ((thickness - 1) / pitch + 1) as usize;
        if size > 1 {
            // A cell survives iff covered by a fully copper square of minimum width.
            for (stride, restore) in [(1, false), (width, false), (width, true), (1, true)] {
                r.filter(stride, size, restore);
            }
        }
        Some(r)
    }
    fn filter(&mut self, stride: usize, size: usize, restore: bool) {
        let n = if stride == 1 {
            self.width
        } else {
            self.cells.len() / self.width
        };
        let mut dst = vec![0; self.cells.len()];
        for line in 0..self.cells.len() / n {
            let start = if stride == 1 { line * n } else { line };
            let mut run = 0;
            for k in 0..n {
                let i = start + stride * if restore { n - 1 - k } else { k };
                if restore {
                    if self.cells[i] != 0 {
                        run = size
                    }
                    if run > 0 {
                        dst[i] = COPPER;
                        run -= 1
                    }
                } else {
                    run = if self.cells[i] != 0 { run + 1 } else { 0 };
                    if run >= size {
                        dst[i] = COPPER
                    }
                }
            }
        }
        self.cells = dst;
    }
    pub fn point(&self, i: usize) -> (i64, i64) {
        let coord = |base: i64, k: usize| {
            base.saturating_add(k as i64 * self.pitch)
                .saturating_add(self.pitch / 2)
        };
        (
            coord(self.origin.0, i % self.width),
            coord(self.origin.1, i / self.width),
        )
    }
    pub fn at(&self, x: i64, y: i64) -> Option<usize> {
        let col = usize::try_from(x.checked_sub(self.origin.0)?.div_euclid(self.pitch)).ok()?;
        let row = usize::try_from(y.checked_sub(self.origin.1)?.div_euclid(self.pitch)).ok()?;
        if col >= self.width {
            return None;
        }
        self.cells
            .get(row.checked_mul(self.width)?.checked_add(col)?)
            .copied()?
            .checked_sub(1)
    }
    fn cut(&mut self, b: Bounds, margin: i64, distance: impl Fn(i64, i64) -> f64) {
        // Half a cell prevents sub-pitch barriers disappearing between sample centres.
        let m = margin.saturating_add(self.pitch / 2);
        let col = |x: i64| x.saturating_sub(self.origin.0).div_euclid(self.pitch);
        let row = |y: i64| y.saturating_sub(self.origin.1).div_euclid(self.pitch);
        for j in row(b.1.saturating_sub(m)).max(0)
            ..=row(b.3.saturating_add(m)).min((self.cells.len() / self.width) as i64 - 1)
        {
            for k in col(b.0.saturating_sub(m)).max(0)
                ..=col(b.2.saturating_add(m)).min(self.width as i64 - 1)
            {
                let i = j as usize * self.width + k as usize;
                let (x, y) = self.point(i);
                if self.cells[i] != 0 && distance(x, y) <= m as f64 {
                    self.cells[i] = 0
                }
            }
        }
    }
    fn subtract(&mut self, b: &BoardIR, d: &DrcEngine, p: &PlaneIR) {
        let l = p.layer_idx;
        let mask = 1u64 << l;
        let clr = |n| b.pair_clearance_nm(p.net_id, n).max(p.clearance_nm);
        for s in d
            .segs
            .iter()
            .flatten()
            .filter(|s| s.layer_idx == l && s.net_id != p.net_id)
        {
            let (a, c, e, f) = (s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm);
            self.cut(
                (a.min(e), c.min(f), a.max(e), c.max(f)),
                clr(s.net_id) + s.width_nm / 2,
                |x, y| dist_pt_seg(x, y, a, c, e, f),
            );
        }
        for v in d.vias.iter().flatten().filter(|v| {
            v.net_id != p.net_id
                && (v.top_layer.min(v.bottom_layer)..=v.top_layer.max(v.bottom_layer)).contains(&l)
        }) {
            let (a, c) = (v.x_nm, v.y_nm);
            self.cut(
                (a, c, a, c),
                (clr(v.net_id) + v.diameter_nm / 2)
                    .max(b.rules.min_hole_clearance_nm + v.drill_nm / 2),
                |x, y| (x as f64 - a as f64).hypot(y as f64 - c as f64),
            );
        }
        for pad in b.pads.iter().filter(|a| a.layer_mask & mask != 0) {
            let (a, c, r) = (pad.x_nm, pad.y_nm, pad.bound_r_nm);
            let margin = if pad.net_id == p.net_id {
                if !point_in_polygon(a, c, &p.polygon_nm) {
                    continue;
                }
                match b.effective_zone_connection(pad, p) {
                    ZoneConnection::Solid => continue,
                    ZoneConnection::None => clr(pad.net_id).max(pad.local_clearance_nm),
                    _ => super::thermal::gap(b, pad, p),
                }
            } else {
                clr(pad.net_id).max(pad.local_clearance_nm)
            };
            self.cut((a - r, c - r, a + r, c + r), margin, |x, y| {
                pad_to_point_dist(pad, x, y)
            });
        }
        for k in b
            .keepouts
            .iter()
            .filter(|k| k.layer_mask & mask != 0 && (k.block_tracks || k.is_board_cutout))
        {
            let margin = if k.is_board_cutout {
                b.rules.min_copper_edge_clearance_nm
            } else {
                0
            };
            self.cut(k.bbox_nm, margin.max(k.clearance_nm), |x, y| {
                match k.circle {
                    Some((a, c, r)) => (x as f64 - a as f64).hypot(y as f64 - c as f64) - r as f64,
                    None => dist_pt_polygon_with_holes(x, y, &k.polygon_nm, &k.holes_nm),
                }
            });
        }
        for q in b
            .planes
            .iter()
            .filter(|q| q.layer_idx == l && q.net_id != p.net_id && q.priority > p.priority)
        {
            self.cut(q.bbox_nm, clr(q.net_id).max(q.clearance_nm), |x, y| {
                dist_pt_polygon(x, y, &q.polygon_nm)
            });
        }
    }
}
