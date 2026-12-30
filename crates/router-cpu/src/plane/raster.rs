use super::raster_static::{max_via_drill_excess, GridSpec, StaticRaster};
use drc_check::DrcEngine;
use grid_core::{geom::dist_pt_seg, BoardIR, PlaneIR};

pub(super) struct Raster {
    spec: GridSpec,
    pub width: usize,
    pub pitch: i64,
    pub cells: Vec<usize>,
}
pub(super) const COPPER: usize = usize::MAX;

#[cfg(test)]
pub(super) use super::raster_grid::choose_grid;

impl Raster {
    pub fn new(board: &BoardIR, drc: &DrcEngine, p: &PlaneIR) -> Option<Self> {
        let base = StaticRaster::new(board, p)?;
        let drill_excess = max_via_drill_excess(drc);
        let mut ids = Vec::new();
        Some(Self::from_static(
            &base,
            board,
            drc,
            p,
            drill_excess,
            &mut ids,
        ))
    }

    pub fn from_static(
        base: &StaticRaster,
        board: &BoardIR,
        drc: &DrcEngine,
        p: &PlaneIR,
        drill_excess: i64,
        ids: &mut Vec<u32>,
    ) -> Self {
        let cells = base
            .mask
            .iter()
            .map(|&m| if m != 0 { COPPER } else { 0 })
            .collect();
        let mut r = Self {
            spec: base.spec,
            width: base.spec.width,
            pitch: base.spec.pitch,
            cells,
        };
        r.subtract_dynamic(board, drc, p, base.max_clr, drill_excess, ids);
        if base.size > 1 {
            // A cell survives iff covered by a fully copper square of minimum width.
            for (stride, restore) in [(1, false), (r.width, false), (r.width, true), (1, true)] {
                r.filter(stride, base.size, restore);
            }
        }
        r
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
        self.spec.point(i)
    }

    pub fn at(&self, x: i64, y: i64) -> Option<usize> {
        let col =
            usize::try_from(x.checked_sub(self.spec.origin.0)?.div_euclid(self.pitch)).ok()?;
        let row =
            usize::try_from(y.checked_sub(self.spec.origin.1)?.div_euclid(self.pitch)).ok()?;
        if col >= self.width {
            return None;
        }
        self.cells
            .get(row.checked_mul(self.width)?.checked_add(col)?)
            .copied()?
            .checked_sub(1)
    }

    fn subtract_dynamic(
        &mut self,
        b: &BoardIR,
        d: &DrcEngine,
        p: &PlaneIR,
        max_clr: i64,
        drill_excess: i64,
        ids: &mut Vec<u32>,
    ) {
        let l = p.layer_idx;
        let clr = |n| b.pair_clearance_nm(p.net_id, n).max(p.clearance_nm);
        let (rx0, ry0) = self.spec.origin;
        let rx1 = rx0.saturating_add((self.spec.width as i64).saturating_mul(self.pitch));
        let ry1 = ry0.saturating_add((self.spec.rows as i64).saturating_mul(self.pitch));
        let half_pitch = self.pitch / 2;

        let seg_pad = max_clr.saturating_add(half_pitch).saturating_add(1);
        d.query_segs_in_bbox(
            l,
            (
                rx0.saturating_sub(seg_pad),
                ry0.saturating_sub(seg_pad),
                rx1.saturating_add(seg_pad),
                ry1.saturating_add(seg_pad),
            ),
            ids,
        );
        for &sid in ids.iter() {
            let Some(s) = d.segs.get(sid as usize).and_then(Option::as_ref) else {
                continue;
            };
            if s.layer_idx != l || s.net_id == p.net_id {
                continue;
            }
            let (a, c, e, f) = (s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm);
            self.spec.cut_in(
                &mut self.cells,
                0,
                |v| v != 0,
                (a.min(e), c.min(f), a.max(e), c.max(f)),
                clr(s.net_id).saturating_add(s.width_nm / 2),
                |x, y| dist_pt_seg(x, y, a, c, e, f),
            );
        }

        let via_pad = max_clr
            .max(b.rules.min_hole_clearance_nm)
            .saturating_add(drill_excess)
            .saturating_add(half_pitch)
            .saturating_add(1);
        d.query_vias_in_bbox(
            (
                rx0.saturating_sub(via_pad),
                ry0.saturating_sub(via_pad),
                rx1.saturating_add(via_pad),
                ry1.saturating_add(via_pad),
            ),
            ids,
        );
        for &vid in ids.iter() {
            let Some(v) = d.vias.get(vid as usize).and_then(Option::as_ref) else {
                continue;
            };
            if v.net_id == p.net_id
                || !(v.top_layer.min(v.bottom_layer)..=v.top_layer.max(v.bottom_layer)).contains(&l)
            {
                continue;
            }
            let (a, c) = (v.x_nm, v.y_nm);
            let m = clr(v.net_id)
                .saturating_add(v.diameter_nm / 2)
                .max(b.rules.min_hole_clearance_nm.saturating_add(v.drill_nm / 2));
            self.spec.cut_in(
                &mut self.cells,
                0,
                |v| v != 0,
                (a, c, a, c),
                m,
                |x, y| (x as f64 - a as f64).hypot(y as f64 - c as f64),
            );
        }
    }
}
