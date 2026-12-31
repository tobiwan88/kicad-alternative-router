//! Exact integer-nanometer geometric DRC engine backed by a flat Layered Uniform Spatial Grid.

use grid_core::geom::{
    dist_pt_obb, dist_pt_polygon_boundary, dist_pt_polygon_with_holes, dist_seg_obb,
    dist_seg_polygon_with_holes, dist_seg_seg, point_in_polygon,
};
use grid_core::{BoardIR, NetId, PadIR, PadShape, SegmentIR, ViaIR};
use serde::{Deserialize, Serialize};

pub mod edit;

const CELL_NM: i64 = 2_000_000; // 2.0 mm uniform spatial hash bucket

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum ViolationKind {
    SegmentSegmentClearance,
    SegmentPadClearance,
    SegmentHoleClearance,
    SegmentViaClearance,
    ViaViaClearance,
    ViaHoleToHole,
    ViaPadClearance,
    ViaHoleClearance,
    CopperEdgeClearance,
    KeepoutViolation,
    ViaForbidden,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DrcViolation {
    pub kind: ViolationKind,
    pub layer_idx: Option<usize>,
    pub net_a: NetId,
    pub net_b: NetId,
    pub seg_a: Option<usize>,
    pub seg_b: Option<usize>,
    pub via_a: Option<usize>,
    pub via_b: Option<usize>,
    pub x_nm: i64,
    pub y_nm: i64,
    pub gap_nm: i64,
    pub required_nm: i64,
}

#[derive(Debug, Clone)]
pub(crate) struct LayeredGrid {
    origin_x: i64,
    origin_y: i64,
    cols: usize,
    rows: usize,
    /// `buckets[(layer * rows + r) * cols + c]`
    buckets: Vec<Vec<u32>>,
}

impl LayeredGrid {
    fn new(bbox: (i64, i64, i64, i64), layers: usize) -> Self {
        let origin_x = bbox.0 - 2 * CELL_NM;
        let origin_y = bbox.1 - 2 * CELL_NM;
        let cols = (((bbox.2 - bbox.0 + 4 * CELL_NM) / CELL_NM) + 2).max(1) as usize;
        let rows = (((bbox.3 - bbox.1 + 4 * CELL_NM) / CELL_NM) + 2).max(1) as usize;
        Self {
            origin_x,
            origin_y,
            cols,
            rows,
            buckets: vec![Vec::new(); cols * rows * layers],
        }
    }

    #[inline]
    fn range(&self, x0: i64, y0: i64, x1: i64, y1: i64) -> (usize, usize, usize, usize) {
        let c0 = ((x0.saturating_sub(self.origin_x) / CELL_NM).max(0) as usize).min(self.cols - 1);
        let r0 = ((y0.saturating_sub(self.origin_y) / CELL_NM).max(0) as usize).min(self.rows - 1);
        let c1 = ((x1.saturating_sub(self.origin_x) / CELL_NM).max(0) as usize).min(self.cols - 1);
        let r1 = ((y1.saturating_sub(self.origin_y) / CELL_NM).max(0) as usize).min(self.rows - 1);
        (c0, r0, c1, r1)
    }

    pub(crate) fn insert(&mut self, layer: usize, x0: i64, y0: i64, x1: i64, y1: i64, id: u32) {
        let (c0, r0, c1, r1) = self.range(x0, y0, x1, y1);
        let base = layer * self.rows * self.cols;
        for r in r0..=r1 {
            let row_off = base + r * self.cols;
            for c in c0..=c1 {
                self.buckets[row_off + c].push(id);
            }
        }
    }

    pub(crate) fn remove(&mut self, layer: usize, x0: i64, y0: i64, x1: i64, y1: i64, id: u32) {
        let (c0, r0, c1, r1) = self.range(x0, y0, x1, y1);
        let base = layer * self.rows * self.cols;
        for r in r0..=r1 {
            let row_off = base + r * self.cols;
            for c in c0..=c1 {
                let b = &mut self.buckets[row_off + c];
                if let Some(pos) = b.iter().position(|&v| v == id) {
                    b.swap_remove(pos);
                }
            }
        }
    }

    #[allow(dead_code)]
    fn clear(&mut self) {
        for b in &mut self.buckets {
            b.clear();
        }
    }

    fn query_unique(&self, layer: usize, x0: i64, y0: i64, x1: i64, y1: i64, out: &mut Vec<u32>) {
        out.clear();
        let (c0, r0, c1, r1) = self.range(x0, y0, x1, y1);
        let base = layer * self.rows * self.cols;
        for r in r0..=r1 {
            let row_off = base + r * self.cols;
            for c in c0..=c1 {
                for &id in &self.buckets[row_off + c] {
                    out.push(id);
                }
            }
        }
        out.sort_unstable();
        out.dedup();
    }
}

/// Exact geometric DRC engine supporting both full-board checks and fast incremental queries.
pub struct DrcEngine<'a> {
    pub board: &'a BoardIR,
    pad_grid: LayeredGrid,
    keepout_grid: LayeredGrid,
    pub(crate) seg_grid: LayeredGrid,
    pub(crate) via_grid: LayeredGrid, // uses layer 0 only (through-hole vias span all layers)
    pub segs: Vec<Option<SegmentIR>>,
    pub vias: Vec<Option<ViaIR>>,
    pub fixed_seg_count: usize,
    pub fixed_via_count: usize,
    max_clr: i64,
    max_rule_clr_nm: i64,
    max_via_drill_r_nm: i64,
    max_via_drill_excess_nm: i64,
    scratch: Vec<u32>,
}

#[inline]
fn dist_seg_pad(ax: i64, ay: i64, bx: i64, by: i64, pad: &PadIR) -> f64 {
    match pad.shape {
        PadShape::Circle => {
            let d =
                grid_core::geom::dist_pt_seg(pad.x_nm, pad.y_nm, ax, ay, bx, by) - pad.hx_nm as f64;
            d.max(0.0)
        }
        PadShape::Obb => dist_seg_obb(
            ax,
            ay,
            bx,
            by,
            pad.x_nm,
            pad.y_nm,
            pad.hx_nm,
            pad.hy_nm,
            pad.corner_r_nm,
            pad.angle_deg,
        ),
    }
}

#[inline]
fn dist_pt_pad(px: i64, py: i64, pad: &PadIR) -> f64 {
    match pad.shape {
        PadShape::Circle => {
            let d = ((px - pad.x_nm) as f64).hypot((py - pad.y_nm) as f64) - pad.hx_nm as f64;
            d.max(0.0)
        }
        PadShape::Obb => dist_pt_obb(
            px,
            py,
            pad.x_nm,
            pad.y_nm,
            pad.hx_nm,
            pad.hy_nm,
            pad.corner_r_nm,
            pad.angle_deg,
        ),
    }
}

impl<'a> DrcEngine<'a> {
    pub fn new(board: &'a BoardIR) -> Self {
        let layers = board.num_layers();
        let mut pad_grid = LayeredGrid::new(board.bbox_nm, layers);
        let mut keepout_grid = LayeredGrid::new(board.bbox_nm, layers);
        let seg_grid = LayeredGrid::new(board.bbox_nm, layers);
        let via_grid = LayeredGrid::new(board.bbox_nm, 1);

        let max_clr = board
            .netclasses
            .iter()
            .map(|nc| nc.clearance_nm)
            .max()
            .unwrap_or(board.rules.min_clearance_nm)
            .max(
                board
                    .nets
                    .iter()
                    .map(|n| n.clearance_nm)
                    .max()
                    .unwrap_or(board.rules.min_clearance_nm),
            )
            .max(board.rules.inner_pth_hole_clearance_nm)
            .max(board.rules.min_hole_to_hole_nm)
            .max(board.rules.min_copper_edge_clearance_nm)
            .max(
                board
                    .pads
                    .iter()
                    .map(|p| p.local_clearance_nm)
                    .max()
                    .unwrap_or(0),
            )
            .max(
                board
                    .rules
                    .class_pair_clearances
                    .values()
                    .copied()
                    .max()
                    .unwrap_or(0),
            )
            .max(
                board
                    .rules
                    .net_hole_clearances
                    .values()
                    .copied()
                    .max()
                    .unwrap_or(0),
            )
            .max(
                board
                    .keepouts
                    .iter()
                    .map(|k| k.clearance_nm)
                    .max()
                    .unwrap_or(0),
            );

        for pad in &board.pads {
            let r = pad.bound_r_nm;
            for l in 0..layers {
                if (pad.layer_mask & (1u64 << l)) != 0 || pad.is_through_hole {
                    pad_grid.insert(
                        l,
                        pad.x_nm - r,
                        pad.y_nm - r,
                        pad.x_nm + r,
                        pad.y_nm + r,
                        pad.id as u32,
                    );
                }
            }
        }
        for (kid, ko) in board.keepouts.iter().enumerate() {
            for l in 0..layers {
                if (ko.layer_mask & (1u64 << l)) != 0 {
                    keepout_grid.insert(
                        l,
                        ko.bbox_nm.0,
                        ko.bbox_nm.1,
                        ko.bbox_nm.2,
                        ko.bbox_nm.3,
                        kid as u32,
                    );
                }
            }
        }

        let max_rule_clr_nm = board
            .rules
            .min_clearance_nm
            .max(board.rules.min_hole_clearance_nm)
            .max(board.rules.min_hole_to_hole_nm)
            .max(board.nets.iter().map(|n| n.clearance_nm).max().unwrap_or(0))
            .max(
                board
                    .rules
                    .class_pair_clearances
                    .values()
                    .copied()
                    .max()
                    .unwrap_or(0),
            )
            .max(
                board
                    .rules
                    .net_hole_clearances
                    .values()
                    .copied()
                    .max()
                    .unwrap_or(0),
            )
            .max(0);
        let mut engine = Self {
            board,
            pad_grid,
            keepout_grid,
            seg_grid,
            via_grid,
            segs: Vec::new(),
            vias: Vec::new(),
            fixed_seg_count: 0,
            fixed_via_count: 0,
            max_clr,
            max_rule_clr_nm,
            max_via_drill_r_nm: 0,
            max_via_drill_excess_nm: 0,
            scratch: Vec::with_capacity(64),
        };
        for fs in &board.fixed_segments {
            engine.add_segment(fs.clone());
        }
        for fv in &board.fixed_vias {
            engine.add_via(fv.clone());
        }
        engine.fixed_seg_count = engine.segs.len();
        engine.fixed_via_count = engine.vias.len();
        engine
    }

    pub fn clear_routes(&mut self) {
        let fsc = self.fixed_seg_count;
        let fvc = self.fixed_via_count;
        for sid in fsc..self.segs.len() {
            if let Some(seg) = self.segs[sid].take() {
                let hw = (seg.width_nm / 2).max(0);
                let x0 = seg.ax_nm.min(seg.bx_nm) - hw;
                let y0 = seg.ay_nm.min(seg.by_nm) - hw;
                let x1 = seg.ax_nm.max(seg.bx_nm) + hw;
                let y1 = seg.ay_nm.max(seg.by_nm) + hw;
                self.seg_grid
                    .remove(seg.layer_idx, x0, y0, x1, y1, sid as u32);
            }
        }
        for vid in fvc..self.vias.len() {
            if let Some(via) = self.vias[vid].take() {
                let r = (via.diameter_nm / 2).max(0);
                self.via_grid.remove(
                    0,
                    via.x_nm - r,
                    via.y_nm - r,
                    via.x_nm + r,
                    via.y_nm + r,
                    vid as u32,
                );
            }
        }
        self.segs.truncate(fsc);
        self.vias.truncate(fvc);
        self.max_via_drill_r_nm = 0;
        self.max_via_drill_excess_nm = 0;
        for vid in 0..fvc {
            if let Some(via) = self.vias[vid].as_ref() {
                let (drill_nm, diameter_nm) = (via.drill_nm, via.diameter_nm);
                self.track_via_dims(drill_nm, diameter_nm);
            }
        }
    }

    pub(crate) fn track_via_dims(&mut self, drill_nm: i64, diameter_nm: i64) {
        let dr = (drill_nm / 2).max(0);
        self.max_via_drill_r_nm = self.max_via_drill_r_nm.max(dr);
        self.max_via_drill_excess_nm = self
            .max_via_drill_excess_nm
            .max(dr.saturating_sub((diameter_nm / 2).max(0)).max(0));
    }

    #[inline]
    pub fn max_clearance_nm(&self) -> i64 {
        self.max_rule_clr_nm
    }

    #[inline]
    pub fn max_via_drill_r_nm(&self) -> i64 {
        self.max_via_drill_r_nm
    }

    #[inline]
    pub fn max_via_drill_excess_nm(&self) -> i64 {
        self.max_via_drill_excess_nm
    }

    pub fn add_segment(&mut self, seg: SegmentIR) -> usize {
        let id = self.segs.len();
        let hw = (seg.width_nm / 2).max(0);
        let x0 = seg.ax_nm.min(seg.bx_nm) - hw;
        let y0 = seg.ay_nm.min(seg.by_nm) - hw;
        let x1 = seg.ax_nm.max(seg.bx_nm) + hw;
        let y1 = seg.ay_nm.max(seg.by_nm) + hw;
        self.seg_grid
            .insert(seg.layer_idx, x0, y0, x1, y1, id as u32);
        self.segs.push(Some(seg));
        id
    }

    pub fn remove_segment(&mut self, id: usize) {
        if let Some(seg) = self.segs.get_mut(id).and_then(|s| s.take()) {
            let hw = (seg.width_nm / 2).max(0);
            let x0 = seg.ax_nm.min(seg.bx_nm) - hw;
            let y0 = seg.ay_nm.min(seg.by_nm) - hw;
            let x1 = seg.ax_nm.max(seg.bx_nm) + hw;
            let y1 = seg.ay_nm.max(seg.by_nm) + hw;
            self.seg_grid
                .remove(seg.layer_idx, x0, y0, x1, y1, id as u32);
        }
    }

    pub fn add_via(&mut self, via: ViaIR) -> usize {
        let id = self.vias.len();
        let r = (via.diameter_nm / 2).max(0);
        self.via_grid.insert(
            0,
            via.x_nm - r,
            via.y_nm - r,
            via.x_nm + r,
            via.y_nm + r,
            id as u32,
        );
        self.track_via_dims(via.drill_nm, via.diameter_nm);
        self.vias.push(Some(via));
        id
    }

    pub fn remove_via(&mut self, id: usize) {
        if let Some(via) = self.vias.get_mut(id).and_then(|v| v.take()) {
            let r = (via.diameter_nm / 2).max(0);
            self.via_grid.remove(
                0,
                via.x_nm - r,
                via.y_nm - r,
                via.x_nm + r,
                via.y_nm + r,
                id as u32,
            );
        }
    }

    pub fn query_segs_in_bbox(&self, layer: usize, bbox: (i64, i64, i64, i64), out: &mut Vec<u32>) {
        if layer >= self.board.num_layers() || bbox.0 > bbox.2 || bbox.1 > bbox.3 {
            out.clear();
            return;
        }
        self.seg_grid
            .query_unique(layer, bbox.0, bbox.1, bbox.2, bbox.3, out);
    }

    pub fn query_vias_in_bbox(&self, bbox: (i64, i64, i64, i64), out: &mut Vec<u32>) {
        if self.board.num_layers() == 0 || bbox.0 > bbox.2 || bbox.1 > bbox.3 {
            out.clear();
            return;
        }
        self.via_grid
            .query_unique(0, bbox.0, bbox.1, bbox.2, bbox.3, out);
    }

    /// Returns `Some((x, y, gap_nm))` if the segment (endpoints or midpoint outside the
    /// board outline, or segment-to-boundary distance below edge clearance) violates the
    /// outline. Segment-to-boundary is used (not point-to-boundary) so concave notches
    /// crossed mid-span are caught even when both endpoints are safely inside.
    pub fn segment_violates_outline(&self, seg: &SegmentIR) -> Option<(i64, i64, i64)> {
        let hw = seg.width_nm / 2;
        let edge_req = self.board.rules.min_copper_edge_clearance_nm + hw;
        let outline = &self.board.outline_nm;
        // Minimum segment-to-boundary distance and a point attaining it approx (midpoint).
        let mid = ((seg.ax_nm + seg.bx_nm) / 2, (seg.ay_nm + seg.by_nm) / 2);
        let mut best = f64::INFINITY;
        if outline.len() >= 2 {
            let n = outline.len();
            for i in 0..n {
                let p0 = outline[i];
                let p1 = outline[(i + 1) % n];
                let d = dist_seg_seg(
                    seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm, p0.0, p0.1, p1.0, p1.1,
                );
                if d < best {
                    best = d;
                }
            }
        }
        let gap_nm = if best.is_finite() {
            best as i64 - hw
        } else {
            -hw
        };
        for &(x, y) in &[(seg.ax_nm, seg.ay_nm), (seg.bx_nm, seg.by_nm), mid] {
            if !point_in_polygon(x, y, outline) {
                return Some((x, y, gap_nm));
            }
        }
        if best < edge_req as f64 - 0.5 {
            return Some((mid.0, mid.1, gap_nm));
        }
        None
    }

    /// Fast boolean legality test for adding a candidate segment (ignoring `ignore_net` = same net).
    pub fn is_segment_legal(&mut self, seg: &SegmentIR, skip_seg: Option<usize>) -> bool {
        self.find_segment_conflict(seg, skip_seg).is_none()
    }

    /// Fast conflict lookup for a candidate segment; returns `(Option<blocking_seg_id>, Option<blocking_via_id>, ViolationKind)`.
    pub fn find_segment_conflict(
        &mut self,
        seg: &SegmentIR,
        skip_seg: Option<usize>,
    ) -> Option<(Option<usize>, Option<usize>, ViolationKind)> {
        let hw = seg.width_nm / 2;
        let is_inner = seg.layer_idx > 0 && seg.layer_idx + 1 < self.board.num_layers();
        // Board outline / edge clearance (segment-to-boundary: catches concave notches).
        if self.segment_violates_outline(seg).is_some() {
            return Some((None, None, ViolationKind::CopperEdgeClearance));
        }

        let pad_margin = hw + self.max_clr + 50_000;
        let qx0 = seg.ax_nm.min(seg.bx_nm) - pad_margin;
        let qy0 = seg.ay_nm.min(seg.by_nm) - pad_margin;
        let qx1 = seg.ax_nm.max(seg.bx_nm) + pad_margin;
        let qy1 = seg.ay_nm.max(seg.by_nm) + pad_margin;

        // Keepouts
        let mut scratch = std::mem::take(&mut self.scratch);
        self.keepout_grid
            .query_unique(seg.layer_idx, qx0, qy0, qx1, qy1, &mut scratch);
        for &kid in &scratch {
            let ko = &self.board.keepouts[kid as usize];
            if !ko.block_tracks {
                continue;
            }
            let d = if let Some((cx, cy, r)) = ko.circle {
                (grid_core::geom::dist_pt_seg(cx, cy, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm)
                    - r as f64)
                    .max(0.0)
            } else {
                dist_seg_polygon_with_holes(
                    seg.ax_nm,
                    seg.ay_nm,
                    seg.bx_nm,
                    seg.by_nm,
                    &ko.polygon_nm,
                    &ko.holes_nm,
                )
            };
            let req = if ko.is_board_cutout {
                hw + self
                    .board
                    .rules
                    .min_copper_edge_clearance_nm
                    .max(ko.clearance_nm)
            } else {
                hw + ko.clearance_nm.max(0)
            };
            if d < req as f64 - 0.5 {
                self.scratch = scratch;
                return Some((None, None, ViolationKind::KeepoutViolation));
            }
        }

        // Foreign pads
        self.pad_grid
            .query_unique(seg.layer_idx, qx0, qy0, qx1, qy1, &mut scratch);
        for &pid in &scratch {
            let pad = &self.board.pads[pid as usize];
            if pad.net_id == seg.net_id && seg.net_id != 0 {
                continue;
            }
            let has_cu = (pad.layer_mask & (1u64 << seg.layer_idx)) != 0;
            if has_cu {
                let clr = self
                    .board
                    .pair_clearance_nm(seg.net_id, pad.net_id)
                    .max(pad.local_clearance_nm);
                let d = dist_seg_pad(seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm, pad);
                if d < (hw + clr) as f64 - 0.5 {
                    self.scratch = scratch;
                    return Some((None, None, ViolationKind::SegmentPadClearance));
                }
            }
            if pad.is_through_hole && pad.drill_nm > 0 {
                let hclr = (if is_inner {
                    self.board.rules.inner_pth_hole_clearance_nm
                } else {
                    self.board.rules.min_hole_clearance_nm
                })
                .max(pad.local_clearance_nm)
                .max(self.board.hole_clearance_for_net(seg.net_id))
                .max(self.board.hole_clearance_for_net(pad.net_id));
                let d_h = grid_core::geom::dist_pt_seg(
                    pad.x_nm, pad.y_nm, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm,
                );
                if d_h < (pad.drill_nm / 2 + hw + hclr) as f64 - 0.5 {
                    self.scratch = scratch;
                    return Some((None, None, ViolationKind::SegmentHoleClearance));
                }
            }
        }

        // Foreign vias
        self.via_grid
            .query_unique(0, qx0, qy0, qx1, qy1, &mut scratch);
        for &vid in &scratch {
            let Some(ref v) = self.vias[vid as usize] else {
                continue;
            };
            if v.net_id == seg.net_id {
                continue;
            }
            if !(seg.layer_idx >= v.top_layer && seg.layer_idx <= v.bottom_layer) {
                continue;
            }
            let clr = self.board.pair_clearance_nm(seg.net_id, v.net_id);
            let d = grid_core::geom::dist_pt_seg(
                v.x_nm, v.y_nm, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm,
            );
            if d < (hw + v.diameter_nm / 2 + clr) as f64 - 0.5 {
                self.scratch = scratch;
                return Some((None, Some(vid as usize), ViolationKind::SegmentViaClearance));
            }
            let hclr = self
                .board
                .hole_clearance_for_net(seg.net_id)
                .max(self.board.hole_clearance_for_net(v.net_id));
            if v.drill_nm > 0 && d < (hw + v.drill_nm / 2 + hclr) as f64 - 0.5 {
                self.scratch = scratch;
                return Some((
                    None,
                    Some(vid as usize),
                    ViolationKind::SegmentHoleClearance,
                ));
            }
        }

        // Foreign segments on same layer
        self.seg_grid
            .query_unique(seg.layer_idx, qx0, qy0, qx1, qy1, &mut scratch);
        for &sid in &scratch {
            if skip_seg == Some(sid as usize) {
                continue;
            }
            let Some(ref o) = self.segs[sid as usize] else {
                continue;
            };
            if o.net_id == seg.net_id {
                continue;
            }
            let clr = self.board.pair_clearance_nm(seg.net_id, o.net_id);
            let d = dist_seg_seg(
                seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm, o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm,
            );
            if d < (hw + o.width_nm / 2 + clr) as f64 - 0.5 {
                self.scratch = scratch;
                return Some((
                    Some(sid as usize),
                    None,
                    ViolationKind::SegmentSegmentClearance,
                ));
            }
        }

        self.scratch = scratch;
        None
    }

    pub fn is_via_legal(&mut self, via: &ViaIR, skip_via: Option<usize>) -> bool {
        self.find_via_conflict(via, skip_via).is_none()
    }

    pub fn find_via_conflict(
        &mut self,
        via: &ViaIR,
        skip_via: Option<usize>,
    ) -> Option<(Option<usize>, Option<usize>, ViolationKind)> {
        let disallowed = &self.board.rules.dru_disallowed_via_nets;
        if disallowed.contains(&via.net_id) {
            return Some((None, None, ViolationKind::ViaForbidden));
        }
        let vr = via.diameter_nm / 2;
        let dr = via.drill_nm / 2;
        let edge_req = self.board.rules.min_copper_edge_clearance_nm + vr;
        if !point_in_polygon(via.x_nm, via.y_nm, &self.board.outline_nm)
            || dist_pt_polygon_boundary(via.x_nm, via.y_nm, &self.board.outline_nm)
                < edge_req as f64 - 0.5
        {
            return Some((None, None, ViolationKind::CopperEdgeClearance));
        }

        let margin = vr + self.max_clr + 50_000;
        let (qx0, qy0, qx1, qy1) = (
            via.x_nm - margin,
            via.y_nm - margin,
            via.x_nm + margin,
            via.y_nm + margin,
        );
        let mut scratch = std::mem::take(&mut self.scratch);

        // Keepouts across all layers (honor via keepouts; respect layer mask)
        for l in 0..self.board.num_layers() {
            self.keepout_grid
                .query_unique(l, qx0, qy0, qx1, qy1, &mut scratch);
            for &kid in &scratch {
                let ko = &self.board.keepouts[kid as usize];
                if !ko.block_vias {
                    continue;
                }
                let d = if let Some((cx, cy, r)) = ko.circle {
                    (((via.x_nm - cx) as f64).hypot((via.y_nm - cy) as f64) - r as f64).max(0.0)
                } else {
                    dist_pt_polygon_with_holes(via.x_nm, via.y_nm, &ko.polygon_nm, &ko.holes_nm)
                };
                let req = if ko.is_board_cutout {
                    vr + self
                        .board
                        .rules
                        .min_copper_edge_clearance_nm
                        .max(ko.clearance_nm)
                } else {
                    vr + ko.clearance_nm.max(0)
                };
                if d < req as f64 - 0.5 {
                    self.scratch = scratch;
                    return Some((None, None, ViolationKind::KeepoutViolation));
                }
            }
        }

        // Pads across all layers (drill hole-to-hole applies regardless of net identity!)
        for l in 0..self.board.num_layers() {
            let is_inner = l > 0 && l + 1 < self.board.num_layers();
            self.pad_grid
                .query_unique(l, qx0, qy0, qx1, qy1, &mut scratch);
            for &pid in &scratch {
                let pad = &self.board.pads[pid as usize];
                let same_net = pad.net_id == via.net_id && via.net_id != 0;
                if pad.is_through_hole && pad.drill_nm > 0 && dr > 0 {
                    let dc = ((via.x_nm - pad.x_nm) as f64).hypot((via.y_nm - pad.y_nm) as f64);
                    let hh = (dr + pad.drill_nm / 2 + self.board.rules.min_hole_to_hole_nm) as f64;
                    if dc < hh - 0.5 {
                        self.scratch = scratch;
                        return Some((None, None, ViolationKind::ViaHoleToHole));
                    }
                }
                if same_net {
                    continue;
                }
                let clr = self
                    .board
                    .pair_clearance_nm(via.net_id, pad.net_id)
                    .max(pad.local_clearance_nm);
                if (pad.layer_mask & (1u64 << l)) != 0 {
                    let d = dist_pt_pad(via.x_nm, via.y_nm, pad);
                    if d < (vr + clr) as f64 - 0.5 {
                        self.scratch = scratch;
                        return Some((None, None, ViolationKind::ViaPadClearance));
                    }
                    // Also check via drill to pad copper hole_clearance
                    if dr > 0
                        && d < (dr
                            + self
                                .board
                                .hole_clearance_for_net(via.net_id)
                                .max(self.board.hole_clearance_for_net(pad.net_id))
                                .max(pad.local_clearance_nm)) as f64
                            - 0.5
                    {
                        self.scratch = scratch;
                        return Some((None, None, ViolationKind::ViaHoleClearance));
                    }
                }
                if pad.is_through_hole && pad.drill_nm > 0 {
                    let dc = ((via.x_nm - pad.x_nm) as f64).hypot((via.y_nm - pad.y_nm) as f64);
                    let hc_inner = (vr
                        + pad.drill_nm / 2
                        + (if is_inner {
                            self.board.rules.inner_pth_hole_clearance_nm
                        } else {
                            self.board.rules.min_hole_clearance_nm
                        })
                        .max(pad.local_clearance_nm)
                        .max(self.board.hole_clearance_for_net(via.net_id))
                        .max(self.board.hole_clearance_for_net(pad.net_id)))
                        as f64;
                    if dc < hc_inner - 0.5 {
                        self.scratch = scratch;
                        return Some((None, None, ViolationKind::ViaHoleClearance));
                    }
                }
            }
        }

        // Vias (drill hole-to-hole applies regardless of net identity; allow exact coincident same-net reuse <= 1 um)
        self.via_grid
            .query_unique(0, qx0, qy0, qx1, qy1, &mut scratch);
        for &vid in &scratch {
            if skip_via == Some(vid as usize) {
                continue;
            }
            let Some(ref o) = self.vias[vid as usize] else {
                continue;
            };
            let dc = ((via.x_nm - o.x_nm) as f64).hypot((via.y_nm - o.y_nm) as f64);
            let same_net = o.net_id == via.net_id && via.net_id != 0;
            if same_net && dc <= 1_000.0 {
                continue;
            }
            if dr > 0 && o.drill_nm > 0 {
                let hh = (dr + o.drill_nm / 2 + self.board.rules.min_hole_to_hole_nm) as f64;
                if dc < hh - 0.5 {
                    self.scratch = scratch;
                    return Some((None, Some(vid as usize), ViolationKind::ViaHoleToHole));
                }
            }
            if same_net {
                continue;
            }
            let clr = self.board.pair_clearance_nm(via.net_id, o.net_id);
            if dc < (vr + o.diameter_nm / 2 + clr) as f64 - 0.5 {
                self.scratch = scratch;
                return Some((None, Some(vid as usize), ViolationKind::ViaViaClearance));
            }
            let hc = (dr.max(o.drill_nm / 2)
                + vr.max(o.diameter_nm / 2)
                + self
                    .board
                    .hole_clearance_for_net(via.net_id)
                    .max(self.board.hole_clearance_for_net(o.net_id))) as f64;
            if dc < hc - 0.5 {
                self.scratch = scratch;
                return Some((None, Some(vid as usize), ViolationKind::ViaHoleClearance));
            }
        }

        // Foreign segments across all layers
        for l in 0..self.board.num_layers() {
            self.seg_grid
                .query_unique(l, qx0, qy0, qx1, qy1, &mut scratch);
            for &sid in &scratch {
                let Some(ref s) = self.segs[sid as usize] else {
                    continue;
                };
                if s.net_id == via.net_id {
                    continue;
                }
                if !(s.layer_idx >= via.top_layer && s.layer_idx <= via.bottom_layer) {
                    continue;
                }
                let clr = self.board.pair_clearance_nm(via.net_id, s.net_id);
                let d = grid_core::geom::dist_pt_seg(
                    via.x_nm, via.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm,
                );
                if d < (vr + s.width_nm / 2 + clr) as f64 - 0.5 {
                    self.scratch = scratch;
                    return Some((Some(sid as usize), None, ViolationKind::SegmentViaClearance));
                }
                if dr > 0
                    && d < (dr
                        + s.width_nm / 2
                        + self
                            .board
                            .hole_clearance_for_net(via.net_id)
                            .max(self.board.hole_clearance_for_net(s.net_id)))
                        as f64
                        - 0.5
                {
                    self.scratch = scratch;
                    return Some((Some(sid as usize), None, ViolationKind::ViaHoleClearance));
                }
            }
        }

        self.scratch = scratch;
        None
    }

    /// All segment conflicts (deduped), not just the first. Static blockers are `(None, None, kind)`.
    pub fn find_all_segment_conflicts(
        &mut self,
        seg: &SegmentIR,
        skip_seg: Option<usize>,
    ) -> Vec<(Option<usize>, Option<usize>, ViolationKind)> {
        fn push_unique(
            out: &mut Vec<(Option<usize>, Option<usize>, ViolationKind)>,
            e: (Option<usize>, Option<usize>, ViolationKind),
        ) {
            if !out.contains(&e) {
                out.push(e);
            }
        }
        let mut out: Vec<(Option<usize>, Option<usize>, ViolationKind)> = Vec::new();
        let hw = seg.width_nm / 2;
        let is_inner = seg.layer_idx > 0 && seg.layer_idx + 1 < self.board.num_layers();
        if self.segment_violates_outline(seg).is_some() {
            push_unique(&mut out, (None, None, ViolationKind::CopperEdgeClearance));
        }
        let pad_margin = hw + self.max_clr + 50_000;
        let qx0 = seg.ax_nm.min(seg.bx_nm) - pad_margin;
        let qy0 = seg.ay_nm.min(seg.by_nm) - pad_margin;
        let qx1 = seg.ax_nm.max(seg.bx_nm) + pad_margin;
        let qy1 = seg.ay_nm.max(seg.by_nm) + pad_margin;
        let mut scratch = std::mem::take(&mut self.scratch);

        self.keepout_grid
            .query_unique(seg.layer_idx, qx0, qy0, qx1, qy1, &mut scratch);
        for &kid in &scratch {
            let ko = &self.board.keepouts[kid as usize];
            if !ko.block_tracks {
                continue;
            }
            let d = if let Some((cx, cy, r)) = ko.circle {
                (grid_core::geom::dist_pt_seg(cx, cy, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm)
                    - r as f64)
                    .max(0.0)
            } else {
                dist_seg_polygon_with_holes(
                    seg.ax_nm,
                    seg.ay_nm,
                    seg.bx_nm,
                    seg.by_nm,
                    &ko.polygon_nm,
                    &ko.holes_nm,
                )
            };
            let req = if ko.is_board_cutout {
                hw + self
                    .board
                    .rules
                    .min_copper_edge_clearance_nm
                    .max(ko.clearance_nm)
            } else {
                hw + ko.clearance_nm.max(0)
            };
            if d < req as f64 - 0.5 {
                push_unique(&mut out, (None, None, ViolationKind::KeepoutViolation));
            }
        }

        self.pad_grid
            .query_unique(seg.layer_idx, qx0, qy0, qx1, qy1, &mut scratch);
        for &pid in &scratch {
            let pad = &self.board.pads[pid as usize];
            if pad.net_id == seg.net_id && seg.net_id != 0 {
                continue;
            }
            if (pad.layer_mask & (1u64 << seg.layer_idx)) != 0 {
                let clr = self
                    .board
                    .pair_clearance_nm(seg.net_id, pad.net_id)
                    .max(pad.local_clearance_nm);
                let d = dist_seg_pad(seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm, pad);
                if d < (hw + clr) as f64 - 0.5 {
                    push_unique(&mut out, (None, None, ViolationKind::SegmentPadClearance));
                }
            }
            if pad.is_through_hole && pad.drill_nm > 0 {
                let hclr = (if is_inner {
                    self.board.rules.inner_pth_hole_clearance_nm
                } else {
                    self.board.rules.min_hole_clearance_nm
                })
                .max(pad.local_clearance_nm)
                .max(self.board.hole_clearance_for_net(seg.net_id))
                .max(self.board.hole_clearance_for_net(pad.net_id));
                let d_h = grid_core::geom::dist_pt_seg(
                    pad.x_nm, pad.y_nm, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm,
                );
                if d_h < (pad.drill_nm / 2 + hw + hclr) as f64 - 0.5 {
                    push_unique(&mut out, (None, None, ViolationKind::SegmentHoleClearance));
                }
            }
        }

        self.via_grid
            .query_unique(0, qx0, qy0, qx1, qy1, &mut scratch);
        for &vid in &scratch {
            let Some(ref v) = self.vias[vid as usize] else {
                continue;
            };
            if v.net_id == seg.net_id {
                continue;
            }
            if !(seg.layer_idx >= v.top_layer && seg.layer_idx <= v.bottom_layer) {
                continue;
            }
            let clr = self.board.pair_clearance_nm(seg.net_id, v.net_id);
            let d = grid_core::geom::dist_pt_seg(
                v.x_nm, v.y_nm, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm,
            );
            if d < (hw + v.diameter_nm / 2 + clr) as f64 - 0.5 {
                push_unique(
                    &mut out,
                    (None, Some(vid as usize), ViolationKind::SegmentViaClearance),
                );
            }
            if v.drill_nm > 0
                && d < (hw
                    + v.drill_nm / 2
                    + self
                        .board
                        .hole_clearance_for_net(seg.net_id)
                        .max(self.board.hole_clearance_for_net(v.net_id)))
                    as f64
                    - 0.5
            {
                push_unique(
                    &mut out,
                    (
                        None,
                        Some(vid as usize),
                        ViolationKind::SegmentHoleClearance,
                    ),
                );
            }
        }

        self.seg_grid
            .query_unique(seg.layer_idx, qx0, qy0, qx1, qy1, &mut scratch);
        for &sid in &scratch {
            if skip_seg == Some(sid as usize) {
                continue;
            }
            let Some(ref o) = self.segs[sid as usize] else {
                continue;
            };
            if o.net_id == seg.net_id {
                continue;
            }
            let clr = self.board.pair_clearance_nm(seg.net_id, o.net_id);
            let d = dist_seg_seg(
                seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm, o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm,
            );
            if d < (hw + o.width_nm / 2 + clr) as f64 - 0.5 {
                push_unique(
                    &mut out,
                    (
                        Some(sid as usize),
                        None,
                        ViolationKind::SegmentSegmentClearance,
                    ),
                );
            }
        }

        self.scratch = scratch;
        out
    }

    /// All via conflicts (deduped), not just the first. Static blockers are `(None, None, kind)`.
    pub fn find_all_via_conflicts(
        &mut self,
        via: &ViaIR,
        skip_via: Option<usize>,
    ) -> Vec<(Option<usize>, Option<usize>, ViolationKind)> {
        fn push_unique(
            out: &mut Vec<(Option<usize>, Option<usize>, ViolationKind)>,
            e: (Option<usize>, Option<usize>, ViolationKind),
        ) {
            if !out.contains(&e) {
                out.push(e);
            }
        }
        let mut out: Vec<(Option<usize>, Option<usize>, ViolationKind)> = Vec::new();
        let vr = via.diameter_nm / 2;
        let dr = via.drill_nm / 2;
        let edge_req = self.board.rules.min_copper_edge_clearance_nm + vr;
        if !point_in_polygon(via.x_nm, via.y_nm, &self.board.outline_nm)
            || dist_pt_polygon_boundary(via.x_nm, via.y_nm, &self.board.outline_nm)
                < edge_req as f64 - 0.5
        {
            push_unique(&mut out, (None, None, ViolationKind::CopperEdgeClearance));
        }
        let margin = vr + self.max_clr + 50_000;
        let (qx0, qy0, qx1, qy1) = (
            via.x_nm - margin,
            via.y_nm - margin,
            via.x_nm + margin,
            via.y_nm + margin,
        );
        let mut scratch = std::mem::take(&mut self.scratch);

        for l in 0..self.board.num_layers() {
            self.keepout_grid
                .query_unique(l, qx0, qy0, qx1, qy1, &mut scratch);
            for &kid in &scratch {
                let ko = &self.board.keepouts[kid as usize];
                if !ko.block_vias {
                    continue;
                }
                let d = if let Some((cx, cy, r)) = ko.circle {
                    (((via.x_nm - cx) as f64).hypot((via.y_nm - cy) as f64) - r as f64).max(0.0)
                } else {
                    dist_pt_polygon_with_holes(via.x_nm, via.y_nm, &ko.polygon_nm, &ko.holes_nm)
                };
                let req = if ko.is_board_cutout {
                    vr + self
                        .board
                        .rules
                        .min_copper_edge_clearance_nm
                        .max(ko.clearance_nm)
                } else {
                    vr + ko.clearance_nm.max(0)
                };
                if d < req as f64 - 0.5 {
                    push_unique(&mut out, (None, None, ViolationKind::KeepoutViolation));
                }
            }
        }

        for l in 0..self.board.num_layers() {
            let is_inner = l > 0 && l + 1 < self.board.num_layers();
            self.pad_grid
                .query_unique(l, qx0, qy0, qx1, qy1, &mut scratch);
            for &pid in &scratch {
                let pad = &self.board.pads[pid as usize];
                let same_net = pad.net_id == via.net_id && via.net_id != 0;
                if pad.is_through_hole && pad.drill_nm > 0 && dr > 0 {
                    let dc = ((via.x_nm - pad.x_nm) as f64).hypot((via.y_nm - pad.y_nm) as f64);
                    let hh = (dr + pad.drill_nm / 2 + self.board.rules.min_hole_to_hole_nm) as f64;
                    if dc < hh - 0.5 {
                        push_unique(&mut out, (None, None, ViolationKind::ViaHoleToHole));
                    }
                }
                if same_net {
                    continue;
                }
                let clr = self
                    .board
                    .pair_clearance_nm(via.net_id, pad.net_id)
                    .max(pad.local_clearance_nm);
                if (pad.layer_mask & (1u64 << l)) != 0 {
                    let d = dist_pt_pad(via.x_nm, via.y_nm, pad);
                    if d < (vr + clr) as f64 - 0.5 {
                        push_unique(&mut out, (None, None, ViolationKind::ViaPadClearance));
                    }
                    if dr > 0
                        && d < (dr
                            + self
                                .board
                                .hole_clearance_for_net(via.net_id)
                                .max(self.board.hole_clearance_for_net(pad.net_id))
                                .max(pad.local_clearance_nm)) as f64
                            - 0.5
                    {
                        push_unique(&mut out, (None, None, ViolationKind::ViaHoleClearance));
                    }
                }
                if pad.is_through_hole && pad.drill_nm > 0 {
                    let dc = ((via.x_nm - pad.x_nm) as f64).hypot((via.y_nm - pad.y_nm) as f64);
                    let hclr = (if is_inner {
                        self.board.rules.inner_pth_hole_clearance_nm
                    } else {
                        self.board.rules.min_hole_clearance_nm
                    })
                    .max(pad.local_clearance_nm)
                    .max(self.board.hole_clearance_for_net(via.net_id))
                    .max(self.board.hole_clearance_for_net(pad.net_id));
                    if dc < (vr + pad.drill_nm / 2 + hclr) as f64 - 0.5 {
                        push_unique(&mut out, (None, None, ViolationKind::ViaHoleClearance));
                    }
                }
            }
        }

        self.via_grid
            .query_unique(0, qx0, qy0, qx1, qy1, &mut scratch);
        for &vid in &scratch {
            if skip_via == Some(vid as usize) {
                continue;
            }
            let Some(ref o) = self.vias[vid as usize] else {
                continue;
            };
            let dc = ((via.x_nm - o.x_nm) as f64).hypot((via.y_nm - o.y_nm) as f64);
            let same_net = o.net_id == via.net_id && via.net_id != 0;
            if same_net && dc <= 1_000.0 {
                continue;
            }
            if dr > 0 && o.drill_nm > 0 {
                let hh = (dr + o.drill_nm / 2 + self.board.rules.min_hole_to_hole_nm) as f64;
                if dc < hh - 0.5 {
                    push_unique(
                        &mut out,
                        (None, Some(vid as usize), ViolationKind::ViaHoleToHole),
                    );
                }
            }
            if same_net {
                continue;
            }
            let clr = self.board.pair_clearance_nm(via.net_id, o.net_id);
            if dc < (vr + o.diameter_nm / 2 + clr) as f64 - 0.5 {
                push_unique(
                    &mut out,
                    (None, Some(vid as usize), ViolationKind::ViaViaClearance),
                );
            }
            let hc = (dr.max(o.drill_nm / 2)
                + vr.max(o.diameter_nm / 2)
                + self
                    .board
                    .hole_clearance_for_net(via.net_id)
                    .max(self.board.hole_clearance_for_net(o.net_id))) as f64;
            if dc < hc - 0.5 {
                push_unique(
                    &mut out,
                    (None, Some(vid as usize), ViolationKind::ViaHoleClearance),
                );
            }
        }

        for l in 0..self.board.num_layers() {
            self.seg_grid
                .query_unique(l, qx0, qy0, qx1, qy1, &mut scratch);
            for &sid in &scratch {
                let Some(ref s) = self.segs[sid as usize] else {
                    continue;
                };
                if s.net_id == via.net_id {
                    continue;
                }
                if !(s.layer_idx >= via.top_layer && s.layer_idx <= via.bottom_layer) {
                    continue;
                }
                let clr = self.board.pair_clearance_nm(via.net_id, s.net_id);
                let d = grid_core::geom::dist_pt_seg(
                    via.x_nm, via.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm,
                );
                if d < (vr + s.width_nm / 2 + clr) as f64 - 0.5 {
                    push_unique(
                        &mut out,
                        (Some(sid as usize), None, ViolationKind::SegmentViaClearance),
                    );
                }
                if dr > 0
                    && d < (dr
                        + s.width_nm / 2
                        + self
                            .board
                            .hole_clearance_for_net(via.net_id)
                            .max(self.board.hole_clearance_for_net(s.net_id)))
                        as f64
                        - 0.5
                {
                    push_unique(
                        &mut out,
                        (Some(sid as usize), None, ViolationKind::ViaHoleClearance),
                    );
                }
            }
        }

        self.scratch = scratch;
        out
    }

    /// Runs a full exact geometric DRC check over all committed segments and vias.
    pub fn check_all(&mut self) -> Vec<DrcViolation> {
        let mut out = Vec::new();
        let segs_len = self.segs.len();
        let vias_len = self.vias.len();
        let mut scratch = Vec::with_capacity(64);

        for sid in 0..segs_len {
            let Some(seg) = self.segs[sid].clone() else {
                continue;
            };
            let is_fixed_seg = sid < self.fixed_seg_count;
            let hw = seg.width_nm / 2;
            let is_inner = seg.layer_idx > 0 && seg.layer_idx + 1 < self.board.num_layers();
            if !is_fixed_seg {
                if let Some((vx, vy, gap_nm)) = self.segment_violates_outline(&seg) {
                    out.push(DrcViolation {
                        kind: ViolationKind::CopperEdgeClearance,
                        layer_idx: Some(seg.layer_idx),
                        net_a: seg.net_id,
                        net_b: 0,
                        seg_a: Some(sid),
                        seg_b: None,
                        via_a: None,
                        via_b: None,
                        x_nm: vx,
                        y_nm: vy,
                        gap_nm,
                        required_nm: self.board.rules.min_copper_edge_clearance_nm,
                    });
                }
            }

            let margin = hw + self.max_clr + 50_000;
            let qx0 = seg.ax_nm.min(seg.bx_nm) - margin;
            let qy0 = seg.ay_nm.min(seg.by_nm) - margin;
            let qx1 = seg.ax_nm.max(seg.bx_nm) + margin;
            let qy1 = seg.ay_nm.max(seg.by_nm) + margin;

            // Keepouts & Pads (only for newly routed segments)
            if !is_fixed_seg {
                self.keepout_grid
                    .query_unique(seg.layer_idx, qx0, qy0, qx1, qy1, &mut scratch);
                for &kid in &scratch {
                    let ko = &self.board.keepouts[kid as usize];
                    if !ko.block_tracks {
                        continue;
                    }
                    let d = if let Some((cx, cy, r)) = ko.circle {
                        (grid_core::geom::dist_pt_seg(
                            cx, cy, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm,
                        ) - r as f64)
                            .max(0.0)
                    } else {
                        dist_seg_polygon_with_holes(
                            seg.ax_nm,
                            seg.ay_nm,
                            seg.bx_nm,
                            seg.by_nm,
                            &ko.polygon_nm,
                            &ko.holes_nm,
                        )
                    };
                    let req = if ko.is_board_cutout {
                        hw + self
                            .board
                            .rules
                            .min_copper_edge_clearance_nm
                            .max(ko.clearance_nm)
                    } else {
                        hw + ko.clearance_nm.max(0)
                    };
                    if d < req as f64 - 0.5 {
                        out.push(DrcViolation {
                            kind: ViolationKind::KeepoutViolation,
                            layer_idx: Some(seg.layer_idx),
                            net_a: seg.net_id,
                            net_b: 0,
                            seg_a: Some(sid),
                            seg_b: None,
                            via_a: None,
                            via_b: None,
                            x_nm: (seg.ax_nm + seg.bx_nm) / 2,
                            y_nm: (seg.ay_nm + seg.by_nm) / 2,
                            gap_nm: (d - req as f64) as i64,
                            required_nm: if ko.is_board_cutout {
                                self.board
                                    .rules
                                    .min_copper_edge_clearance_nm
                                    .max(ko.clearance_nm)
                            } else {
                                ko.clearance_nm.max(0)
                            },
                        });
                    }
                }

                // Pads
                self.pad_grid
                    .query_unique(seg.layer_idx, qx0, qy0, qx1, qy1, &mut scratch);
                for &pid in &scratch {
                    let pad = &self.board.pads[pid as usize];
                    if pad.net_id == seg.net_id && seg.net_id != 0 {
                        continue;
                    }
                    if (pad.layer_mask & (1u64 << seg.layer_idx)) != 0 {
                        let clr = self
                            .board
                            .pair_clearance_nm(seg.net_id, pad.net_id)
                            .max(pad.local_clearance_nm);
                        let d = dist_seg_pad(seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm, pad);
                        if d < (hw + clr) as f64 - 0.5 {
                            out.push(DrcViolation {
                                kind: ViolationKind::SegmentPadClearance,
                                layer_idx: Some(seg.layer_idx),
                                net_a: seg.net_id,
                                net_b: pad.net_id,
                                seg_a: Some(sid),
                                seg_b: None,
                                via_a: None,
                                via_b: None,
                                x_nm: (seg.ax_nm + seg.bx_nm) / 2,
                                y_nm: (seg.ay_nm + seg.by_nm) / 2,
                                gap_nm: (d as i64) - hw,
                                required_nm: clr,
                            });
                        }
                    }
                    if pad.is_through_hole && pad.drill_nm > 0 {
                        let hclr = (if is_inner {
                            self.board.rules.inner_pth_hole_clearance_nm
                        } else {
                            self.board.rules.min_hole_clearance_nm
                        })
                        .max(pad.local_clearance_nm)
                        .max(self.board.hole_clearance_for_net(seg.net_id))
                        .max(self.board.hole_clearance_for_net(pad.net_id));
                        let d = grid_core::geom::dist_pt_seg(
                            pad.x_nm, pad.y_nm, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm,
                        );
                        if d < (pad.drill_nm / 2 + hw + hclr) as f64 - 0.5 {
                            out.push(DrcViolation {
                                kind: ViolationKind::SegmentHoleClearance,
                                layer_idx: Some(seg.layer_idx),
                                net_a: seg.net_id,
                                net_b: pad.net_id,
                                seg_a: Some(sid),
                                seg_b: None,
                                via_a: None,
                                via_b: None,
                                x_nm: (seg.ax_nm + seg.bx_nm) / 2,
                                y_nm: (seg.ay_nm + seg.by_nm) / 2,
                                gap_nm: (d as i64) - hw - pad.drill_nm / 2,
                                required_nm: hclr,
                            });
                        }
                    }
                }
            } // end !is_fixed_seg

            // Segments (sid2 > sid to report once; skip fixed-vs-fixed pairs)
            self.seg_grid
                .query_unique(seg.layer_idx, qx0, qy0, qx1, qy1, &mut scratch);
            for &sid2_u in &scratch {
                let sid2 = sid2_u as usize;
                if sid2 <= sid || (sid < self.fixed_seg_count && sid2 < self.fixed_seg_count) {
                    continue;
                }
                let Some(ref o) = self.segs[sid2] else {
                    continue;
                };
                if o.net_id == seg.net_id {
                    continue;
                }
                let clr = self.board.pair_clearance_nm(seg.net_id, o.net_id);
                let d = dist_seg_seg(
                    seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm, o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm,
                );
                if d < (hw + o.width_nm / 2 + clr) as f64 - 0.5 {
                    out.push(DrcViolation {
                        kind: ViolationKind::SegmentSegmentClearance,
                        layer_idx: Some(seg.layer_idx),
                        net_a: seg.net_id,
                        net_b: o.net_id,
                        seg_a: Some(sid),
                        seg_b: Some(sid2),
                        via_a: None,
                        via_b: None,
                        x_nm: (seg.ax_nm + seg.bx_nm) / 2,
                        y_nm: (seg.ay_nm + seg.by_nm) / 2,
                        gap_nm: (d as i64) - hw - o.width_nm / 2,
                        required_nm: clr,
                    });
                }
            }

            // Vias
            self.via_grid
                .query_unique(0, qx0, qy0, qx1, qy1, &mut scratch);
            for &vid_u in &scratch {
                let vid = vid_u as usize;
                if sid < self.fixed_seg_count && vid < self.fixed_via_count {
                    continue;
                }
                let Some(ref v) = self.vias[vid] else {
                    continue;
                };
                if v.net_id == seg.net_id {
                    continue;
                }
                if !(seg.layer_idx >= v.top_layer && seg.layer_idx <= v.bottom_layer) {
                    continue;
                }
                let clr = self.board.pair_clearance_nm(seg.net_id, v.net_id);
                let d = grid_core::geom::dist_pt_seg(
                    v.x_nm, v.y_nm, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm,
                );
                if v.drill_nm > 0
                    && d < (hw
                        + v.drill_nm / 2
                        + self
                            .board
                            .hole_clearance_for_net(seg.net_id)
                            .max(self.board.hole_clearance_for_net(v.net_id)))
                        as f64
                        - 0.5
                {
                    out.push(DrcViolation {
                        kind: ViolationKind::SegmentHoleClearance,
                        layer_idx: Some(seg.layer_idx),
                        net_a: seg.net_id,
                        net_b: v.net_id,
                        seg_a: Some(sid),
                        seg_b: None,
                        via_a: Some(vid),
                        via_b: None,
                        x_nm: v.x_nm,
                        y_nm: v.y_nm,
                        gap_nm: (d as i64) - hw - v.drill_nm / 2,
                        required_nm: self
                            .board
                            .hole_clearance_for_net(seg.net_id)
                            .max(self.board.hole_clearance_for_net(v.net_id)),
                    });
                }
                if d < (hw + v.diameter_nm / 2 + clr) as f64 - 0.5 {
                    out.push(DrcViolation {
                        kind: ViolationKind::SegmentViaClearance,
                        layer_idx: Some(seg.layer_idx),
                        net_a: seg.net_id,
                        net_b: v.net_id,
                        seg_a: Some(sid),
                        seg_b: None,
                        via_a: Some(vid),
                        via_b: None,
                        x_nm: v.x_nm,
                        y_nm: v.y_nm,
                        gap_nm: (d as i64) - hw - v.diameter_nm / 2,
                        required_nm: clr,
                    });
                }
            }
        }

        // Via-only checks (edge, keepout, pads, via-via; skip fixed-only violations)
        for vid in 0..vias_len {
            let Some(v) = self.vias[vid].clone() else {
                continue;
            };
            let vr = v.diameter_nm / 2;
            let dr = v.drill_nm / 2;
            let is_fixed_via = vid < self.fixed_via_count;
            if !is_fixed_via && self.board.rules.dru_disallowed_via_nets.contains(&v.net_id) {
                out.push(DrcViolation {
                    kind: ViolationKind::ViaForbidden,
                    layer_idx: None,
                    net_a: v.net_id,
                    net_b: 0,
                    seg_a: None,
                    seg_b: None,
                    via_a: Some(vid),
                    via_b: None,
                    x_nm: v.x_nm,
                    y_nm: v.y_nm,
                    gap_nm: 0,
                    required_nm: 0,
                });
            }
            let edge_d = dist_pt_polygon_boundary(v.x_nm, v.y_nm, &self.board.outline_nm);
            if !is_fixed_via
                && (!point_in_polygon(v.x_nm, v.y_nm, &self.board.outline_nm)
                    || edge_d < (self.board.rules.min_copper_edge_clearance_nm + vr) as f64 - 0.5)
            {
                out.push(DrcViolation {
                    kind: ViolationKind::CopperEdgeClearance,
                    layer_idx: None,
                    net_a: v.net_id,
                    net_b: 0,
                    seg_a: None,
                    seg_b: None,
                    via_a: Some(vid),
                    via_b: None,
                    x_nm: v.x_nm,
                    y_nm: v.y_nm,
                    gap_nm: (edge_d as i64) - vr,
                    required_nm: self.board.rules.min_copper_edge_clearance_nm,
                });
            }
            let margin = vr + self.max_clr + 50_000;
            let (qx0, qy0, qx1, qy1) = (
                v.x_nm - margin,
                v.y_nm - margin,
                v.x_nm + margin,
                v.y_nm + margin,
            );

            // Via vs keepouts (for newly routed vias)
            if !is_fixed_via {
                let mut ko_hit = false;
                for l in 0..self.board.num_layers() {
                    if ko_hit {
                        break;
                    }
                    self.keepout_grid
                        .query_unique(l, qx0, qy0, qx1, qy1, &mut scratch);
                    for &kid in &scratch {
                        let ko = &self.board.keepouts[kid as usize];
                        if !ko.block_vias {
                            continue;
                        }
                        let d = if let Some((cx, cy, r)) = ko.circle {
                            (((v.x_nm - cx) as f64).hypot((v.y_nm - cy) as f64) - r as f64).max(0.0)
                        } else {
                            dist_pt_polygon_with_holes(v.x_nm, v.y_nm, &ko.polygon_nm, &ko.holes_nm)
                        };
                        let req = if ko.is_board_cutout {
                            vr + self
                                .board
                                .rules
                                .min_copper_edge_clearance_nm
                                .max(ko.clearance_nm)
                        } else {
                            vr + ko.clearance_nm.max(0)
                        };
                        if d < req as f64 - 0.5 {
                            out.push(DrcViolation {
                                kind: ViolationKind::KeepoutViolation,
                                layer_idx: Some(l),
                                net_a: v.net_id,
                                net_b: 0,
                                seg_a: None,
                                seg_b: None,
                                via_a: Some(vid),
                                via_b: None,
                                x_nm: v.x_nm,
                                y_nm: v.y_nm,
                                gap_nm: (d as i64) - req,
                                required_nm: if ko.is_board_cutout {
                                    self.board
                                        .rules
                                        .min_copper_edge_clearance_nm
                                        .max(ko.clearance_nm)
                                } else {
                                    ko.clearance_nm.max(0)
                                },
                            });
                            ko_hit = true;
                            break;
                        }
                    }
                }
            }

            self.via_grid
                .query_unique(0, qx0, qy0, qx1, qy1, &mut scratch);
            for &vid2_u in &scratch {
                let vid2 = vid2_u as usize;
                if vid2 <= vid || (is_fixed_via && vid2 < self.fixed_via_count) {
                    continue;
                }
                let Some(ref o) = self.vias[vid2] else {
                    continue;
                };
                let dc = ((v.x_nm - o.x_nm) as f64).hypot((v.y_nm - o.y_nm) as f64);
                let same_net = o.net_id == v.net_id && v.net_id != 0;
                if same_net && dc <= 1_000.0 {
                    continue;
                }
                if dr > 0 && o.drill_nm > 0 {
                    let hh = dr + o.drill_nm / 2 + self.board.rules.min_hole_to_hole_nm;
                    if dc < hh as f64 - 0.5 {
                        out.push(DrcViolation {
                            kind: ViolationKind::ViaHoleToHole,
                            layer_idx: None,
                            net_a: v.net_id,
                            net_b: o.net_id,
                            seg_a: None,
                            seg_b: None,
                            via_a: Some(vid),
                            via_b: Some(vid2),
                            x_nm: v.x_nm,
                            y_nm: v.y_nm,
                            gap_nm: (dc as i64) - dr - o.drill_nm / 2,
                            required_nm: self.board.rules.min_hole_to_hole_nm,
                        });
                    }
                }
                if same_net {
                    continue;
                }
                let clr = self.board.pair_clearance_nm(v.net_id, o.net_id);
                if dc < (vr + o.diameter_nm / 2 + clr) as f64 - 0.5 {
                    out.push(DrcViolation {
                        kind: ViolationKind::ViaViaClearance,
                        layer_idx: None,
                        net_a: v.net_id,
                        net_b: o.net_id,
                        seg_a: None,
                        seg_b: None,
                        via_a: Some(vid),
                        via_b: Some(vid2),
                        x_nm: v.x_nm,
                        y_nm: v.y_nm,
                        gap_nm: (dc as i64) - vr - o.diameter_nm / 2,
                        required_nm: clr,
                    });
                }
                let max_dr = dr.max(o.drill_nm / 2);
                let max_vr = vr.max(o.diameter_nm / 2);
                if max_dr > 0
                    && dc
                        < (max_dr
                            + max_vr
                            + self
                                .board
                                .hole_clearance_for_net(v.net_id)
                                .max(self.board.hole_clearance_for_net(o.net_id)))
                            as f64
                            - 0.5
                {
                    out.push(DrcViolation {
                        kind: ViolationKind::ViaHoleClearance,
                        layer_idx: None,
                        net_a: v.net_id,
                        net_b: o.net_id,
                        seg_a: None,
                        seg_b: None,
                        via_a: Some(vid),
                        via_b: Some(vid2),
                        x_nm: v.x_nm,
                        y_nm: v.y_nm,
                        gap_nm: (dc as i64) - max_dr - max_vr,
                        required_nm: self
                            .board
                            .hole_clearance_for_net(v.net_id)
                            .max(self.board.hole_clearance_for_net(o.net_id)),
                    });
                }
            }

            // Via vs pads (only for newly routed vias)
            if is_fixed_via {
                continue;
            }
            // Per-(pad, kind) dedupe: an outer-layer ViaPadClearance must not
            // suppress an inner-layer ViaHoleClearance for the same pad.
            let mut reported_pads: Vec<(u32, ViolationKind)> = Vec::new();
            for l in 0..self.board.num_layers() {
                self.pad_grid
                    .query_unique(l, qx0, qy0, qx1, qy1, &mut scratch);
                for &pid in &scratch {
                    let pad = &self.board.pads[pid as usize];
                    let same_net = pad.net_id == v.net_id && v.net_id != 0;
                    if pad.is_through_hole && pad.drill_nm > 0 && dr > 0 {
                        let dc = ((v.x_nm - pad.x_nm) as f64).hypot((v.y_nm - pad.y_nm) as f64);
                        if dc
                            < (dr + pad.drill_nm / 2 + self.board.rules.min_hole_to_hole_nm) as f64
                                - 0.5
                            && !reported_pads.contains(&(pid, ViolationKind::ViaHoleToHole))
                        {
                            reported_pads.push((pid, ViolationKind::ViaHoleToHole));
                            out.push(DrcViolation {
                                kind: ViolationKind::ViaHoleToHole,
                                layer_idx: None,
                                net_a: v.net_id,
                                net_b: pad.net_id,
                                seg_a: None,
                                seg_b: None,
                                via_a: Some(vid),
                                via_b: None,
                                x_nm: v.x_nm,
                                y_nm: v.y_nm,
                                gap_nm: (dc as i64) - dr - pad.drill_nm / 2,
                                required_nm: self.board.rules.min_hole_to_hole_nm,
                            });
                            continue;
                        }
                    }
                    if same_net {
                        continue;
                    }
                    let clr = self
                        .board
                        .pair_clearance_nm(v.net_id, pad.net_id)
                        .max(pad.local_clearance_nm);
                    let mut hole_emitted_for_pad = false;
                    if (pad.layer_mask & (1u64 << l)) != 0 {
                        let d = dist_pt_pad(v.x_nm, v.y_nm, pad);
                        if d < (vr + clr) as f64 - 0.5
                            && !reported_pads.contains(&(pid, ViolationKind::ViaPadClearance))
                        {
                            reported_pads.push((pid, ViolationKind::ViaPadClearance));
                            out.push(DrcViolation {
                                kind: ViolationKind::ViaPadClearance,
                                layer_idx: Some(l),
                                net_a: v.net_id,
                                net_b: pad.net_id,
                                seg_a: None,
                                seg_b: None,
                                via_a: Some(vid),
                                via_b: None,
                                x_nm: v.x_nm,
                                y_nm: v.y_nm,
                                gap_nm: (d as i64) - vr,
                                required_nm: clr,
                            });
                        }
                        if dr > 0
                            && d < (dr
                                + self
                                    .board
                                    .hole_clearance_for_net(v.net_id)
                                    .max(self.board.hole_clearance_for_net(pad.net_id))
                                    .max(pad.local_clearance_nm))
                                as f64
                                - 0.5
                            && !reported_pads.contains(&(pid, ViolationKind::ViaHoleClearance))
                        {
                            reported_pads.push((pid, ViolationKind::ViaHoleClearance));
                            hole_emitted_for_pad = true;
                            out.push(DrcViolation {
                                kind: ViolationKind::ViaHoleClearance,
                                layer_idx: Some(l),
                                net_a: v.net_id,
                                net_b: pad.net_id,
                                seg_a: None,
                                seg_b: None,
                                via_a: Some(vid),
                                via_b: None,
                                x_nm: v.x_nm,
                                y_nm: v.y_nm,
                                gap_nm: (d as i64) - dr,
                                required_nm: self
                                    .board
                                    .hole_clearance_for_net(v.net_id)
                                    .max(self.board.hole_clearance_for_net(pad.net_id))
                                    .max(pad.local_clearance_nm),
                            });
                        }
                    }
                    if pad.is_through_hole && pad.drill_nm > 0 {
                        let is_inner = l > 0 && l + 1 < self.board.num_layers();
                        let hclr = (if is_inner {
                            self.board.rules.inner_pth_hole_clearance_nm
                        } else {
                            self.board.rules.min_hole_clearance_nm
                        })
                        .max(pad.local_clearance_nm)
                        .max(self.board.hole_clearance_for_net(v.net_id))
                        .max(self.board.hole_clearance_for_net(pad.net_id));
                        let dc = ((v.x_nm - pad.x_nm) as f64).hypot((v.y_nm - pad.y_nm) as f64);
                        if !hole_emitted_for_pad
                            && dc < (vr + pad.drill_nm / 2 + hclr) as f64 - 0.5
                            && !reported_pads.contains(&(pid, ViolationKind::ViaHoleClearance))
                        {
                            reported_pads.push((pid, ViolationKind::ViaHoleClearance));
                            out.push(DrcViolation {
                                kind: ViolationKind::ViaHoleClearance,
                                layer_idx: Some(l),
                                net_a: v.net_id,
                                net_b: pad.net_id,
                                seg_a: None,
                                seg_b: None,
                                via_a: Some(vid),
                                via_b: None,
                                x_nm: v.x_nm,
                                y_nm: v.y_nm,
                                gap_nm: (dc as i64) - vr - pad.drill_nm / 2,
                                required_nm: hclr,
                            });
                        }
                    }
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use dsn_ses_io::dsn::DsnViaDef;
    use grid_core::{DesignRules, LayerIR, NetClassIR, NetIR};

    fn simple_board() -> BoardIR {
        BoardIR {
            pad_zone_connections: Vec::new(),
            pad_thermals: Default::default(),
            name: "test".into(),
            layers: vec![
                LayerIR {
                    index: 0,
                    name: "F.Cu".into(),
                    is_power_plane: false,
                },
                LayerIR {
                    index: 1,
                    name: "In1.Cu".into(),
                    is_power_plane: false,
                },
                LayerIR {
                    index: 2,
                    name: "B.Cu".into(),
                    is_power_plane: false,
                },
            ],
            outline_nm: vec![
                (0, 0),
                (10_000_000, 0),
                (10_000_000, 10_000_000),
                (0, 10_000_000),
            ],
            bbox_nm: (0, 0, 10_000_000, 10_000_000),
            rules: DesignRules::default(),
            netclasses: vec![NetClassIR {
                id: 0,
                name: "Default".into(),
                width_nm: 200_000,
                clearance_nm: 200_000,
                via_def_idx: 0,
            }],
            nets: vec![
                NetIR {
                    id: 1,
                    name: "A".into(),
                    class_id: 0,
                    width_nm: 200_000,
                    clearance_nm: 200_000,
                    via_def_idx: 0,
                    pad_ids: vec![],
                },
                NetIR {
                    id: 2,
                    name: "B".into(),
                    class_id: 0,
                    width_nm: 200_000,
                    clearance_nm: 200_000,
                    via_def_idx: 0,
                    pad_ids: vec![],
                },
            ],
            pads: vec![PadIR {
                id: 0,
                reference: "J1".into(),
                pad_num: "1".into(),
                net_id: 2,
                x_nm: 5_000_000,
                y_nm: 5_000_000,
                layer_mask: 0b111,
                shape: PadShape::Circle,
                hx_nm: 500_000,
                hy_nm: 500_000,
                corner_r_nm: 500_000,
                angle_deg: 0.0,
                is_through_hole: true,
                drill_nm: 400_000,
                local_clearance_nm: 0,
                bound_r_nm: 500_000,
            }],
            keepouts: vec![],
            planes: vec![],
            via_defs: vec![DsnViaDef {
                name: "V".into(),
                diameter_nm: 600_000,
                drill_nm: 300_000,
                layers: vec!["F.Cu".into(), "In1.Cu".into(), "B.Cu".into()],
            }],
            dominant_inner_plane_net: vec![None; 3],
            ref_pad_pair_clearance_nm: Default::default(),
            stackup: grid_core::StackupIR::default_fr4(&[
                "F.Cu".into(),
                "In1.Cu".into(),
                "B.Cu".into(),
            ]),
            fixed_segments: vec![],
            fixed_vias: vec![],
            tuning_profiles: Default::default(),
        }
    }

    #[test]
    fn fixed_copper_survives_clear_routes_and_blocks_foreign_nets() {
        let mut board = simple_board();
        board.fixed_segments.push(SegmentIR {
            net_id: 1,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: 2_000_000,
            ay_nm: 2_000_000,
            bx_nm: 8_000_000,
            by_nm: 2_000_000,
        });
        let mut drc = DrcEngine::new(&board);
        assert_eq!(drc.fixed_seg_count, 1);
        drc.add_segment(SegmentIR {
            net_id: 2,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: 2_000_000,
            ay_nm: 8_000_000,
            bx_nm: 8_000_000,
            by_nm: 8_000_000,
        });
        assert_eq!(drc.segs.len(), 2);
        drc.clear_routes();
        assert_eq!(drc.segs.len(), 1);
        let conflict = SegmentIR {
            net_id: 2,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: 2_000_000,
            ay_nm: 2_250_000,
            bx_nm: 4_000_000,
            by_nm: 2_250_000,
        };
        assert!(!drc.is_segment_legal(&conflict, None));
    }

    #[test]
    fn detects_seg_seg_and_hole_to_hole() {
        let mut board = simple_board();
        board.rules.inner_pth_hole_clearance_nm = 300_000;
        let mut drc = DrcEngine::new(&board);
        drc.add_segment(SegmentIR {
            net_id: 1,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: 2_000_000,
            ay_nm: 2_000_000,
            bx_nm: 4_000_000,
            by_nm: 2_000_000,
        });
        // Too close parallel segment (center dist 350 um, need 200 + 200 = 400 um)
        let bad = SegmentIR {
            net_id: 2,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: 2_000_000,
            ay_nm: 2_350_000,
            bx_nm: 4_000_000,
            by_nm: 2_350_000,
        };
        assert!(!drc.is_segment_legal(&bad, None));
        let ok = SegmentIR {
            ay_nm: 2_450_000,
            by_nm: 2_450_000,
            ..bad
        };
        assert!(drc.is_segment_legal(&ok, None));

        // Via too close to PTH hole (hole_to_hole = 300 um + 150 + 200 = 650 um)
        let bad_via = ViaIR {
            net_id: 1,
            x_nm: 5_600_000,
            y_nm: 5_000_000,
            diameter_nm: 600_000,
            drill_nm: 300_000,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 2,
        };
        assert!(!drc.is_via_legal(&bad_via, None));
    }

    #[test]
    fn rejects_same_net_overlapping_drills_and_allows_coincident_reuse() {
        let mut board = simple_board();
        board.fixed_vias.push(ViaIR {
            net_id: 1,
            x_nm: 3_000_000,
            y_nm: 3_000_000,
            diameter_nm: 600_000,
            drill_nm: 300_000,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 2,
        });
        let mut drc = DrcEngine::new(&board);
        let overlap_via = ViaIR {
            net_id: 1,
            x_nm: 3_112_000,
            y_nm: 3_000_000,
            diameter_nm: 600_000,
            drill_nm: 300_000,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 2,
        };
        assert!(!drc.is_via_legal(&overlap_via, None));
        drc.add_via(overlap_via);
        assert!(drc
            .check_all()
            .iter()
            .any(|v| v.kind == ViolationKind::ViaHoleToHole));
        drc.clear_routes();

        let reuse_via = ViaIR {
            net_id: 1,
            x_nm: 3_000_500,
            y_nm: 3_000_000,
            diameter_nm: 600_000,
            drill_nm: 300_000,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 2,
        };
        assert!(drc.is_via_legal(&reuse_via, None));

        let same_net_pth_overlap = ViaIR {
            net_id: 2,
            x_nm: 5_200_000,
            y_nm: 5_000_000,
            diameter_nm: 600_000,
            drill_nm: 300_000,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 2,
        };
        assert!(!drc.is_via_legal(&same_net_pth_overlap, None));
    }

    #[test]
    fn enforces_large_per_net_clearance_override_3mm() {
        let mut board = simple_board();
        board.nets[0].clearance_nm = 3_000_000;
        let mut drc = DrcEngine::new(&board);
        drc.add_segment(SegmentIR {
            net_id: 1,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: 1_000_000,
            ay_nm: 2_000_000,
            bx_nm: 9_000_000,
            by_nm: 2_000_000,
        });
        let too_close = SegmentIR {
            net_id: 2,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: 1_000_000,
            ay_nm: 4_500_000,
            bx_nm: 9_000_000,
            by_nm: 4_500_000,
        };
        assert!(!drc.is_segment_legal(&too_close, None));
        let ok = SegmentIR {
            ay_nm: 5_300_000,
            by_nm: 5_300_000,
            ..too_close
        };
        assert!(drc.is_segment_legal(&ok, None));
    }

    #[test]
    fn concave_outline_notch_caught_by_find_and_check_all() {
        let mut board = simple_board();
        // L-shaped outline: missing notch is x>4mm,y>4mm.
        board.outline_nm = vec![
            (0, 0),
            (10_000_000, 0),
            (10_000_000, 4_000_000),
            (4_000_000, 4_000_000),
            (4_000_000, 10_000_000),
            (0, 10_000_000),
        ];
        board.pads.clear();
        let mut drc = DrcEngine::new(&board);
        // Endpoints in the two legs; straight span crosses the notch corner at (4mm,4mm).
        let seg = SegmentIR {
            net_id: 1,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: 2_000_000,
            ay_nm: 6_000_000,
            bx_nm: 6_000_000,
            by_nm: 2_000_000,
        };
        assert!(drc.segment_violates_outline(&seg).is_some());
        let conflict = drc.find_segment_conflict(&seg, None);
        assert_eq!(
            conflict.map(|c| c.2),
            Some(ViolationKind::CopperEdgeClearance)
        );
        drc.add_segment(seg);
        assert!(drc
            .check_all()
            .iter()
            .any(|v| v.kind == ViolationKind::CopperEdgeClearance));
    }

    #[test]
    fn check_all_catches_segment_and_via_hole_clearance() {
        let mut board = simple_board();
        board.rules.min_hole_clearance_nm = 500_000;
        let mut drc = DrcEngine::new(&board);
        // Foreign via (net 2) at (5mm,2mm): segment 700um away.
        // Copper req 100+300+200=600 passes; hole req 100+150+500=750 fails.
        drc.add_via(ViaIR {
            net_id: 2,
            x_nm: 5_000_000,
            y_nm: 2_000_000,
            diameter_nm: 600_000,
            drill_nm: 300_000,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 2,
        });
        drc.add_segment(SegmentIR {
            net_id: 1,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: 2_000_000,
            ay_nm: 2_700_000,
            bx_nm: 8_000_000,
            by_nm: 2_700_000,
        });
        // Foreign PTH pad (net 2, r=500um) at (5mm,5mm): via centre 600um from pad copper edge.
        // Copper req 300+200=500 passes; via-drill hole req 150+500=650 fails.
        drc.add_via(ViaIR {
            net_id: 1,
            x_nm: 6_100_000,
            y_nm: 5_000_000,
            diameter_nm: 600_000,
            drill_nm: 300_000,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 2,
        });
        let violations = drc.check_all();
        assert!(
            violations
                .iter()
                .any(|v| v.kind == ViolationKind::SegmentHoleClearance),
            "{violations:?}"
        );
        assert!(
            violations
                .iter()
                .any(|v| v.kind == ViolationKind::ViaHoleClearance),
            "{violations:?}"
        );
    }

    #[test]
    fn find_all_segment_conflicts_returns_multiple_blockers() {
        let mut board = simple_board();
        board.pads[0].x_nm = 9_000_000;
        board.pads[0].y_nm = 9_000_000;
        let mut drc = DrcEngine::new(&board);
        for y in [3_000_000i64, 4_000_000] {
            drc.add_segment(SegmentIR {
                net_id: 2,
                layer_idx: 0,
                width_nm: 200_000,
                ax_nm: 2_000_000,
                ay_nm: y,
                bx_nm: 8_000_000,
                by_nm: y,
            });
        }
        let candidate = SegmentIR {
            net_id: 1,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: 5_000_000,
            ay_nm: 2_000_000,
            bx_nm: 5_000_000,
            by_nm: 5_000_000,
        };
        let all = drc.find_all_segment_conflicts(&candidate, None);
        let seg_blockers: Vec<Option<usize>> =
            all.iter().filter(|e| e.0.is_some()).map(|e| e.0).collect();
        assert!(seg_blockers.len() >= 2, "{all:?}");
        let mut uniq = seg_blockers.clone();
        uniq.sort_unstable();
        uniq.dedup();
        assert!(uniq.len() >= 2, "{all:?}");
    }

    #[test]
    fn interior_cutout_enforces_copper_edge_clearance() {
        let cutout = grid_core::KeepoutIR {
            layer_mask: 0b111,
            block_tracks: true,
            block_vias: true,
            polygon_nm: vec![
                (4_000_000, 4_000_000),
                (6_000_000, 4_000_000),
                (6_000_000, 6_000_000),
                (4_000_000, 6_000_000),
            ],
            holes_nm: Vec::new(),
            circle: None,
            bbox_nm: (4_000_000, 4_000_000, 6_000_000, 6_000_000),
            is_board_cutout: true,
            clearance_nm: 0,
        };
        let mut board = simple_board();
        board.pads.clear();
        board.keepouts.push(cutout);
        let mut drc = DrcEngine::new(&board);
        // Centreline 300 um from the cutout edge: clears the bare half-width
        // (100 um) but not half-width + 300 um edge clearance (400 um).
        let seg = SegmentIR {
            net_id: 1,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: 2_000_000,
            ay_nm: 3_700_000,
            bx_nm: 8_000_000,
            by_nm: 3_700_000,
        };
        assert_eq!(
            drc.find_segment_conflict(&seg, None).map(|c| c.2),
            Some(ViolationKind::KeepoutViolation)
        );
        assert!(!drc.is_segment_legal(&seg, None));
        // Via centre likewise 300 um from the edge: bare via radius is
        // 300 um, but radius + edge clearance requires 600 um.
        let via = ViaIR {
            net_id: 1,
            x_nm: 5_000_000,
            y_nm: 3_700_000,
            diameter_nm: 600_000,
            drill_nm: 300_000,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 2,
        };
        assert_eq!(
            drc.find_via_conflict(&via, None).map(|c| c.2),
            Some(ViolationKind::KeepoutViolation)
        );
        // check_all must report the same cutout clearance on committed copper.
        drc.add_segment(seg);
        drc.add_via(via);
        assert!(drc
            .check_all()
            .iter()
            .any(|v| v.kind == ViolationKind::KeepoutViolation));
    }

    #[test]
    fn check_all_catches_foreign_via_to_via_hole_clearance() {
        let mut board = simple_board();
        board.pads.clear();
        board.rules.min_clearance_nm = 0;
        board.rules.min_hole_clearance_nm = 500_000;
        for n in &mut board.nets {
            n.clearance_nm = 0;
        }
        let mut drc = DrcEngine::new(&board);
        // 800 um apart: via-via copper req 300+300+0=600 passes and
        // hole-to-hole req 150+150+300=600 passes, but hole req
        // max(150)+max(300)+500=950 fails.
        drc.add_via(ViaIR {
            net_id: 1,
            x_nm: 3_000_000,
            y_nm: 3_000_000,
            diameter_nm: 600_000,
            drill_nm: 300_000,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 2,
        });
        drc.add_via(ViaIR {
            net_id: 2,
            x_nm: 3_800_000,
            y_nm: 3_000_000,
            diameter_nm: 600_000,
            drill_nm: 300_000,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 2,
        });
        let violations = drc.check_all();
        assert!(
            violations
                .iter()
                .any(|v| v.kind == ViolationKind::ViaHoleClearance),
            "{violations:?}"
        );
    }

    #[test]
    fn perimeter_keepout_with_hole_allows_interior_and_blocks_rim() {
        let rim = grid_core::KeepoutIR {
            layer_mask: 0b111,
            block_tracks: true,
            block_vias: true,
            polygon_nm: vec![
                (0, 0),
                (10_000_000, 0),
                (10_000_000, 10_000_000),
                (0, 10_000_000),
            ],
            holes_nm: vec![vec![
                (1_500_000, 1_500_000),
                (8_500_000, 1_500_000),
                (8_500_000, 8_500_000),
                (1_500_000, 8_500_000),
            ]],
            circle: None,
            bbox_nm: (0, 0, 10_000_000, 10_000_000),
            is_board_cutout: false,
            clearance_nm: 0,
        };
        let mut board = simple_board();
        board.pads.clear();
        board.keepouts.push(rim);
        let mut drc = DrcEngine::new(&board);

        let inside_seg = SegmentIR {
            net_id: 1,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: 3_000_000,
            ay_nm: 5_000_000,
            bx_nm: 7_000_000,
            by_nm: 5_000_000,
        };
        assert!(drc.is_segment_legal(&inside_seg, None));

        let rim_seg = SegmentIR {
            ax_nm: 800_000,
            ay_nm: 5_000_000,
            bx_nm: 4_000_000,
            by_nm: 5_000_000,
            ..inside_seg.clone()
        };
        assert_eq!(
            drc.find_segment_conflict(&rim_seg, None).map(|c| c.2),
            Some(ViolationKind::KeepoutViolation)
        );

        let inside_via = ViaIR {
            net_id: 1,
            x_nm: 5_000_000,
            y_nm: 5_000_000,
            diameter_nm: 600_000,
            drill_nm: 300_000,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 2,
        };
        assert!(drc.is_via_legal(&inside_via, None));

        let rim_via = ViaIR {
            x_nm: 1_000_000,
            ..inside_via.clone()
        };
        assert_eq!(
            drc.find_via_conflict(&rim_via, None).map(|c| c.2),
            Some(ViolationKind::KeepoutViolation)
        );
    }

    #[test]
    fn npth_local_clearance_rejects_close_copper_on_all_layers() {
        let mut board = simple_board();
        let pad = &mut board.pads[0];
        pad.net_id = 0;
        pad.layer_mask = 0;
        pad.is_through_hole = true;
        pad.drill_nm = 3_200_000;
        pad.hx_nm = 1_600_000;
        pad.hy_nm = 1_600_000;
        pad.corner_r_nm = 1_600_000;
        pad.bound_r_nm = 2_262_742;
        pad.local_clearance_nm = 1_550_000;

        let seg_at = |layer_idx: usize, gap_nm: i64| SegmentIR {
            net_id: 1,
            layer_idx,
            width_nm: 200_000,
            ax_nm: 2_000_000,
            ay_nm: 5_000_000 + 1_600_000 + 100_000 + gap_nm,
            bx_nm: 8_000_000,
            by_nm: 5_000_000 + 1_600_000 + 100_000 + gap_nm,
        };
        let via_at = |gap_nm: i64| ViaIR {
            net_id: 1,
            x_nm: 5_000_000 + 1_600_000 + 300_000 + gap_nm,
            y_nm: 5_000_000,
            diameter_nm: 600_000,
            drill_nm: 300_000,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 2,
        };

        for layer in 0..3 {
            let mut drc = DrcEngine::new(&board);
            let bad_seg = seg_at(layer, 940_000);
            assert_eq!(
                drc.find_segment_conflict(&bad_seg, None).map(|c| c.2),
                Some(ViolationKind::SegmentHoleClearance),
                "layer {layer}"
            );
            assert!(!drc.find_all_segment_conflicts(&bad_seg, None).is_empty());
            let mut drc = DrcEngine::new(&board);
            drc.add_segment(bad_seg);
            assert!(drc
                .check_all()
                .iter()
                .any(|v| v.kind == ViolationKind::SegmentHoleClearance));

            let mut drc = DrcEngine::new(&board);
            let ok_seg = seg_at(layer, 1_700_000);
            assert!(
                drc.find_segment_conflict(&ok_seg, None).is_none(),
                "layer {layer}"
            );
            assert!(drc.find_all_segment_conflicts(&ok_seg, None).is_empty());
            let mut drc = DrcEngine::new(&board);
            drc.add_segment(ok_seg);
            assert!(!drc
                .check_all()
                .iter()
                .any(|v| v.kind == ViolationKind::SegmentHoleClearance));
        }

        let mut drc = DrcEngine::new(&board);
        let bad_via = via_at(940_000);
        assert_eq!(
            drc.find_via_conflict(&bad_via, None).map(|c| c.2),
            Some(ViolationKind::ViaHoleClearance)
        );
        assert!(!drc.find_all_via_conflicts(&bad_via, None).is_empty());
        let mut drc = DrcEngine::new(&board);
        drc.add_via(bad_via);
        assert!(drc
            .check_all()
            .iter()
            .any(|v| v.kind == ViolationKind::ViaHoleClearance));

        let mut drc = DrcEngine::new(&board);
        let ok_via = via_at(1_700_000);
        assert!(drc.find_via_conflict(&ok_via, None).is_none());
        assert!(drc.find_all_via_conflicts(&ok_via, None).is_empty());
        let mut drc = DrcEngine::new(&board);
        drc.add_via(ok_via);
        assert!(!drc
            .check_all()
            .iter()
            .any(|v| v.kind == ViolationKind::ViaHoleClearance));
    }

    #[test]
    fn smd_fiducial_local_clearance_rejects_close_track_and_via() {
        let mut board = simple_board();
        let pad = &mut board.pads[0];
        pad.net_id = 0;
        pad.is_through_hole = false;
        pad.drill_nm = 0;
        pad.layer_mask = 0b001;
        pad.hx_nm = 500_000;
        pad.hy_nm = 500_000;
        pad.corner_r_nm = 500_000;
        pad.bound_r_nm = 707_107;
        pad.local_clearance_nm = 250_000;

        let seg_at = |gap_nm: i64| SegmentIR {
            net_id: 1,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: 2_000_000,
            ay_nm: 5_000_000 + 500_000 + 100_000 + gap_nm,
            bx_nm: 8_000_000,
            by_nm: 5_000_000 + 500_000 + 100_000 + gap_nm,
        };
        let via_at = |gap_nm: i64| ViaIR {
            net_id: 1,
            x_nm: 5_000_000 + 500_000 + 300_000 + gap_nm,
            y_nm: 5_000_000,
            diameter_nm: 600_000,
            drill_nm: 300_000,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 2,
        };

        let mut drc = DrcEngine::new(&board);
        let bad_seg = seg_at(240_000);
        assert_eq!(
            drc.find_segment_conflict(&bad_seg, None).map(|c| c.2),
            Some(ViolationKind::SegmentPadClearance)
        );
        let mut drc = DrcEngine::new(&board);
        drc.add_segment(bad_seg);
        assert!(drc
            .check_all()
            .iter()
            .any(|v| v.kind == ViolationKind::SegmentPadClearance));

        let mut drc = DrcEngine::new(&board);
        assert!(drc.find_segment_conflict(&seg_at(260_000), None).is_none());

        let mut drc = DrcEngine::new(&board);
        let bad_via = via_at(240_000);
        assert_eq!(
            drc.find_via_conflict(&bad_via, None).map(|c| c.2),
            Some(ViolationKind::ViaPadClearance)
        );
        let mut drc = DrcEngine::new(&board);
        drc.add_via(bad_via);
        assert!(drc
            .check_all()
            .iter()
            .any(|v| v.kind == ViolationKind::ViaPadClearance));

        let mut drc = DrcEngine::new(&board);
        assert!(drc.find_via_conflict(&via_at(260_000), None).is_none());
    }

    #[test]
    fn poe_default_pair_clearance_enforced_by_find_and_check_all() {
        let mut board = simple_board();
        board.pads.clear();
        board.netclasses.push(NetClassIR {
            id: 1,
            name: "PoE".into(),
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_def_idx: 0,
        });
        board.nets[1].class_id = 1;
        board.nets[1].name = "POE_NET".into();
        board.rules.class_pair_clearances.insert((0, 1), 500_000);
        assert_eq!(board.pair_clearance_nm(1, 2), 500_000);
        let mut drc = DrcEngine::new(&board);
        drc.add_segment(SegmentIR {
            net_id: 1,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: 1_000_000,
            ay_nm: 2_000_000,
            bx_nm: 9_000_000,
            by_nm: 2_000_000,
        });
        // 0.3 mm copper gap: passes the 0.2 mm default, fails the 0.5 mm PoE pair rule.
        let bad = SegmentIR {
            net_id: 2,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: 1_000_000,
            ay_nm: 2_500_000,
            bx_nm: 9_000_000,
            by_nm: 2_500_000,
        };
        assert_eq!(
            drc.find_segment_conflict(&bad, None).map(|c| c.2),
            Some(ViolationKind::SegmentSegmentClearance)
        );
        assert!(!drc.find_all_segment_conflicts(&bad, None).is_empty());
        drc.add_segment(bad);
        assert!(drc
            .check_all()
            .iter()
            .any(|v| v.kind == ViolationKind::SegmentSegmentClearance && v.required_nm == 500_000));
    }

    #[test]
    fn gnd_net_hole_clearance_enforced_against_npth() {
        let mut board = simple_board();
        board.rules.min_hole_clearance_nm = 100_000;
        board.rules.inner_pth_hole_clearance_nm = 100_000;
        board.nets[0].name = "GND".into();
        board.rules.net_hole_clearances.insert(1, 250_000);
        let pad = &mut board.pads[0];
        pad.net_id = 0;
        pad.layer_mask = 0;
        pad.is_through_hole = true;
        pad.drill_nm = 400_000;
        let seg_at = |gap_nm: i64| SegmentIR {
            net_id: 1,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: 2_000_000,
            ay_nm: 5_000_000 + 200_000 + 100_000 + gap_nm,
            bx_nm: 8_000_000,
            by_nm: 5_000_000 + 200_000 + 100_000 + gap_nm,
        };
        let mut drc = DrcEngine::new(&board);
        // 0.1 mm hole gap passes the 0.1 mm global rule but fails GND's 0.25 mm rule.
        let bad = seg_at(100_000);
        assert_eq!(
            drc.find_segment_conflict(&bad, None).map(|c| c.2),
            Some(ViolationKind::SegmentHoleClearance)
        );
        assert!(!drc.find_all_segment_conflicts(&bad, None).is_empty());
        let mut drc = DrcEngine::new(&board);
        drc.add_segment(bad);
        assert!(drc
            .check_all()
            .iter()
            .any(|v| v.kind == ViolationKind::SegmentHoleClearance && v.required_nm >= 250_000));
        let mut drc = DrcEngine::new(&board);
        assert!(drc.find_segment_conflict(&seg_at(300_000), None).is_none());
    }

    #[test]
    fn cynthion_close_vias_0_0244mm_gap_caught_by_find_and_check_all() {
        let mut board = simple_board();
        board.pads.clear();
        board.outline_nm = vec![
            (100_000_000, 90_000_000),
            (120_000_000, 90_000_000),
            (120_000_000, 110_000_000),
            (100_000_000, 110_000_000),
        ];
        board.bbox_nm = (100_000_000, 90_000_000, 120_000_000, 110_000_000);
        board.rules.min_clearance_nm = 127_000;
        board.rules.min_hole_clearance_nm = 0;
        board.rules.min_hole_to_hole_nm = 0;
        for n in &mut board.nets {
            n.clearance_nm = 127_000;
        }
        // Centre distance ~481.3 um; copper gap ~24.4 um < 127 um required.
        let v1 = ViaIR {
            net_id: 1,
            x_nm: 108_625_000,
            y_nm: 99_975_500,
            diameter_nm: 457_200,
            drill_nm: 203_200,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 2,
        };
        let v2 = ViaIR {
            net_id: 2,
            x_nm: 108_950_000,
            y_nm: 100_330_900,
            diameter_nm: 457_200,
            drill_nm: 203_200,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 2,
        };
        let mut drc = DrcEngine::new(&board);
        drc.add_via(v1.clone());
        assert!(drc.find_via_conflict(&v2, None).is_some());
        assert!(!drc.find_all_via_conflicts(&v2, None).is_empty());
        drc.add_via(v2);
        let violations = drc.check_all();
        assert!(
            violations
                .iter()
                .any(|v| v.kind == ViolationKind::ViaViaClearance),
            "{violations:?}"
        );
    }

    #[test]
    fn t31_disallow_via_rejected_by_find_and_check_all() {
        let mut board = simple_board();
        board.rules.dru_disallowed_via_nets = vec![1];
        let mut drc = DrcEngine::new(&board);
        let via = ViaIR {
            net_id: 1,
            x_nm: 2_000_000,
            y_nm: 5_000_000,
            diameter_nm: 600_000,
            drill_nm: 300_000,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 2,
        };
        assert_eq!(
            drc.find_via_conflict(&via, None).map(|t| t.2),
            Some(ViolationKind::ViaForbidden)
        );
        assert!(!drc.is_via_legal(&via, None));
        drc.add_via(via);
        assert!(drc
            .check_all()
            .iter()
            .any(|v| v.kind == ViolationKind::ViaForbidden && v.via_a == Some(0)));
    }

    #[test]
    fn fixed_via_on_forbidden_net_ignored_new_via_flagged() {
        let mut board = simple_board();
        board.rules.dru_disallowed_via_nets = vec![1];
        let via = ViaIR {
            net_id: 1,
            x_nm: 2_000_000,
            y_nm: 5_000_000,
            diameter_nm: 600_000,
            drill_nm: 300_000,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 2,
        };
        board.fixed_vias = vec![via.clone()];
        let mut drc = DrcEngine::new(&board);
        assert!(
            !drc.check_all()
                .iter()
                .any(|v| v.kind == ViolationKind::ViaForbidden),
            "{:?}",
            drc.check_all()
        );
        let fresh = ViaIR {
            x_nm: 8_000_000,
            ..via
        };
        drc.add_via(fresh);
        assert!(drc
            .check_all()
            .iter()
            .any(|v| v.kind == ViolationKind::ViaForbidden && v.via_a == Some(1)));
    }
}
