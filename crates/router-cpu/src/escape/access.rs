use grid_core::PadIR;
use grid_core::SegmentIR;
use grid_core::ViaIR;
use std::sync::Arc;

#[derive(Debug, Clone)]
pub(crate) struct AccessGeom {
    pub(crate) pad_id: usize,
    pub(crate) segs: Vec<SegmentIR>,
    pub(crate) via: ViaIR,
}

#[derive(Debug, Clone)]
pub(crate) struct AccessPort {
    pub(crate) geom: Arc<AccessGeom>,
    /// Off-grid copper from the via to the landing cell; empty when they coincide.
    pub(crate) stub: Vec<SegmentIR>,
    pub(crate) assigned: bool,
}

impl AccessPort {
    pub(crate) fn stub_len_nm(&self) -> i64 {
        self.stub.iter().map(seg_len_nm).sum()
    }
}

/// First copper layer of a pad; the only one for the SMD pads that get accesses.
#[inline]
pub(crate) fn pad_layer(pad: &PadIR) -> usize {
    pad.layer_mask.trailing_zeros() as usize
}

#[inline]
pub(crate) fn pad_on_layer(pad: &PadIR, layer: usize) -> bool {
    layer < 64 && (pad.layer_mask & (1u64 << layer)) != 0
}

#[inline]
pub(crate) fn seg_len_nm(s: &SegmentIR) -> i64 {
    ((s.bx_nm - s.ax_nm) as f64)
        .hypot((s.by_nm - s.ay_nm) as f64)
        .round() as i64
}
