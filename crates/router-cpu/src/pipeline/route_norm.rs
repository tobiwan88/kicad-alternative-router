use crate::geometry::{deduplicate_vias, merge_collinear_segments};
use drc_check::DrcEngine;
use grid_core::{SegmentIR, ViaIR};

pub(crate) fn normalize_routes(drc: &mut DrcEngine, fsc: usize, fvc: usize) {
    let mut_segs: Vec<SegmentIR> = drc.segs[fsc..].iter().filter_map(|s| s.clone()).collect();
    let cur_vias: Vec<ViaIR> =
        deduplicate_vias(drc.vias[fvc..].iter().filter_map(|v| v.clone()).collect());
    let merged_segs =
        crate::length_match::normalize_and_dedup_segments(merge_collinear_segments(mut_segs));
    drc.clear_routes();
    for s in merged_segs {
        drc.add_segment(s);
    }
    for v in cur_vias {
        drc.add_via(v);
    }
}
