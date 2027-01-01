use super::{BoardIR, GridSpec, NetId};
use crate::grid::span_cells;

#[derive(Clone, Copy)]
pub(super) struct Raster<'a> {
    pub(super) board: &'a BoardIR,
    pub(super) width: usize,
    pub(super) height: usize,
    pub(super) layers: usize,
    pub(super) spec: GridSpec,
}

pub(super) struct Owners {
    pub(super) rep_net: NetId,
    pub(super) track_half: i64,
    pub(super) via_r: i64,
    pub(super) via_drill_r: i64,
    pub(super) hole_clr_prof: i64,
    pub(super) pad_owner: Vec<u32>,
    pub(super) via_owner: Vec<u32>,
}

pub(super) fn claim(owner: &mut u32, net: u32) {
    if *owner == 0 {
        *owner = net;
    } else if *owner != net {
        *owner = u32::MAX;
    }
}

impl Raster<'_> {
    pub(super) fn x_nm(self, x: usize) -> i64 {
        self.spec.origin_nm.0 + x as i64 * self.spec.pitch_nm
    }
    pub(super) fn y_nm(self, y: usize) -> i64 {
        self.spec.origin_nm.1 + y as i64 * self.spec.pitch_nm
    }

    pub(super) fn around(
        self,
        x: i64,
        y: i64,
        radius: i64,
    ) -> Option<(usize, usize, usize, usize)> {
        self.window((x, y, x, y), radius)
    }

    pub(super) fn window(
        self,
        bbox: (i64, i64, i64, i64),
        margin: i64,
    ) -> Option<(usize, usize, usize, usize)> {
        let (x0, y0, x1, y1) = bbox;
        let (gx0, gx1) = span_cells(
            x0.saturating_sub(margin),
            x1.saturating_add(margin),
            self.spec.origin_nm.0,
            self.spec.pitch_nm,
            self.width,
        )?;
        let (gy0, gy1) = span_cells(
            y0.saturating_sub(margin),
            y1.saturating_add(margin),
            self.spec.origin_nm.1,
            self.spec.pitch_nm,
            self.height,
        )?;
        Some((gx0, gx1, gy0, gy1))
    }

    pub(super) fn hole_clearances(self, is_npth: bool) -> (i64, i64, i64) {
        let tr = &self.board.rules.type_rules;
        let (inner, outer, via_outer, via_inner) = if is_npth {
            (
                tr.npth_track_inner_nm,
                tr.npth_track_outer_nm,
                tr.npth_via_outer_nm,
                tr.npth_via_inner_nm,
            )
        } else {
            (
                tr.pth_track_inner_nm,
                tr.pth_track_outer_nm,
                tr.pth_via_outer_nm,
                tr.pth_via_inner_nm,
            )
        };
        let via_inner = if self.layers > 2 {
            via_inner.max(tr.via_pad_inner_nm)
        } else {
            0
        };
        (
            inner,
            outer,
            via_outer.max(tr.via_pad_outer_nm).max(via_inner),
        )
    }
}
