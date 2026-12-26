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
    pub(crate) stub: Option<SegmentIR>,
    pub(crate) assigned: bool,
}
