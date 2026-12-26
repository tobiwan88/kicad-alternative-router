use super::seg_len_nm;
use drc_check::DrcEngine;
use grid_core::{BoardIR, DelayTable, NetId};
use std::collections::BTreeSet;

/// Segment plus via delay; coincident duplicate vias are one physical barrel.
pub(super) fn net_delay_ps(
    board: &BoardIR,
    drc: &DrcEngine,
    table: &DelayTable,
    net: NetId,
) -> f64 {
    let mut total = 0.0;
    for s in drc.segs.iter().flatten().filter(|s| s.net_id == net) {
        total += table.segment_delay_ps(s.layer_idx, seg_len_nm(s).round() as i64);
    }
    let mut seen = BTreeSet::new();
    for v in drc.vias.iter().flatten().filter(|v| v.net_id == net) {
        if seen.insert((v.x_nm, v.y_nm, v.top_layer, v.bottom_layer)) {
            total += table.via_delay_ps(board, v.top_layer, v.bottom_layer);
        }
    }
    total
}

/// False on layers absent from the net's tuning profile, where copper adds no delay.
pub(super) fn is_tunable_layer(table: &DelayTable, layer: usize) -> bool {
    table.segment_delay_ps(layer, 1_000_000) > 0.0
}
