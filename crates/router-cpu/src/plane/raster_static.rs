use drc_check::DrcEngine;
use grid_core::{
    geom::{
        dist_pt_polygon, dist_pt_polygon_boundary, dist_pt_polygon_with_holes, point_in_polygon,
    },
    pad_to_point_dist, BoardIR, PlaneIR, ZoneConnection,
};

pub(super) type Bounds = (i64, i64, i64, i64);

#[derive(Clone, Copy)]
pub(super) struct GridSpec {
    pub origin: (i64, i64),
    pub width: usize,
    pub pitch: i64,
    pub rows: usize,
}

impl GridSpec {
    #[inline]
    pub fn point(self, i: usize) -> (i64, i64) {
        let coord = |base: i64, k: usize| {
            base.saturating_add(k as i64 * self.pitch)
                .saturating_add(self.pitch / 2)
        };
        (
            coord(self.origin.0, i % self.width),
            coord(self.origin.1, i / self.width),
        )
    }

    pub fn cut_in<T: Copy>(
        self,
        cells: &mut [T],
        zero: T,
        is_set: impl Fn(T) -> bool,
        b: Bounds,
        margin: i64,
        distance: impl Fn(i64, i64) -> f64,
    ) {
        // Half a cell prevents sub-pitch barriers disappearing between sample centres.
        let m = margin.saturating_add(self.pitch / 2);
        let col = |x: i64| x.saturating_sub(self.origin.0).div_euclid(self.pitch);
        let row = |y: i64| y.saturating_sub(self.origin.1).div_euclid(self.pitch);
        let max_row = self.rows as i64 - 1;
        let max_col = self.width as i64 - 1;
        for j in row(b.1.saturating_sub(m)).max(0)..=row(b.3.saturating_add(m)).min(max_row) {
            for k in col(b.0.saturating_sub(m)).max(0)..=col(b.2.saturating_add(m)).min(max_col) {
                let i = j as usize * self.width + k as usize;
                let (x, y) = self.point(i);
                if is_set(cells[i]) && distance(x, y) <= m as f64 {
                    cells[i] = zero;
                }
            }
        }
    }
}

pub(super) struct StaticRaster {
    pub spec: GridSpec,
    pub size: usize,
    pub max_clr: i64,
    pub mask: Vec<u8>,
}

pub(super) fn max_plane_clearance(board: &BoardIR, p: &PlaneIR) -> i64 {
    let mut clr = board.rules.min_clearance_nm.max(p.clearance_nm);
    for net in &board.nets {
        clr = clr.max(net.clearance_nm);
    }
    for &v in board.rules.class_pair_clearances.values() {
        clr = clr.max(v);
    }
    clr
}

pub(super) fn max_via_drill_excess(drc: &DrcEngine) -> i64 {
    drc.vias
        .iter()
        .flatten()
        .map(|v| (v.drill_nm / 2).saturating_sub(v.diameter_nm / 2).max(0))
        .max()
        .unwrap_or(0)
}

impl StaticRaster {
    pub fn new(board: &BoardIR, p: &PlaneIR) -> Option<Self> {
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
        let (pitch, width, len, size) = super::raster_grid::choose_grid(w, h, thickness)?;
        let spec = GridSpec {
            origin: (x, y),
            width,
            pitch,
            rows: len / width,
        };
        let mut mask = vec![0u8; len];
        let edge = board.rules.min_copper_edge_clearance_nm as f64;
        for (i, cell) in mask.iter_mut().enumerate() {
            let (a, b) = spec.point(i);
            if !point_in_polygon(a, b, &p.polygon_nm) {
                continue;
            }
            if board.outline_nm.is_empty()
                || (point_in_polygon(a, b, &board.outline_nm)
                    && dist_pt_polygon_boundary(a, b, &board.outline_nm) >= edge)
            {
                *cell = 1;
            }
        }
        let mut out = Self {
            spec,
            size,
            max_clr: max_plane_clearance(board, p),
            mask,
        };
        out.subtract_static(board, p);
        Some(out)
    }

    fn subtract_static(&mut self, b: &BoardIR, p: &PlaneIR) {
        let (l, mask) = (p.layer_idx, 1u64 << p.layer_idx);
        let clr = |n| b.pair_clearance_nm(p.net_id, n).max(p.clearance_nm);
        let spec = self.spec;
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
            spec.cut_in(
                &mut self.mask,
                0u8,
                |v| v != 0,
                (a - r, c - r, a + r, c + r),
                margin,
                |x, y| pad_to_point_dist(pad, x, y),
            );
        }
        for k in b
            .keepouts
            .iter()
            .filter(|k| k.layer_mask & mask != 0 && (k.block_tracks || k.is_board_cutout))
        {
            let edge = if k.is_board_cutout {
                b.rules.min_copper_edge_clearance_nm
            } else {
                0
            };
            spec.cut_in(
                &mut self.mask,
                0u8,
                |v| v != 0,
                k.bbox_nm,
                edge.max(k.clearance_nm),
                |x, y| match k.circle {
                    Some((a, c, r)) => (x as f64 - a as f64).hypot(y as f64 - c as f64) - r as f64,
                    None => dist_pt_polygon_with_holes(x, y, &k.polygon_nm, &k.holes_nm),
                },
            );
        }
        for q in b
            .planes
            .iter()
            .filter(|q| q.layer_idx == l && q.net_id != p.net_id && q.priority > p.priority)
        {
            spec.cut_in(
                &mut self.mask,
                0u8,
                |v| v != 0,
                q.bbox_nm,
                clr(q.net_id).max(q.clearance_nm),
                |x, y| dist_pt_polygon(x, y, &q.polygon_nm),
            );
        }
    }
}
