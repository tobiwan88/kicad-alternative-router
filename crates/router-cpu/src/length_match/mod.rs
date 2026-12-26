//! Deterministic DRC-clean serpentine length-matching pass (Phase D).

mod delay;
mod extend;
mod joint;
mod meander;
mod mm;
mod normalize;
mod ps;
mod reroute;
mod tuned;

pub use mm::apply_length_matching;
pub(crate) use normalize::normalize_and_dedup_segments;

use drc_check::DrcEngine;
use grid_core::{BoardIR, CompiledLengthGroup, NetId, SegmentIR};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

/// Phase D entry point: KiCad tuning-profile delays when `tuning_delay`, stackup
/// picoseconds when only `dru_hs`, else the mm path.
pub fn apply_length_matching_ps(
    board: &BoardIR,
    drc: &mut DrcEngine,
    groups: &[CompiledLengthGroup],
    dru_hs: bool,
    tuning_delay: bool,
) -> Vec<LengthMatchResult> {
    if tuning_delay {
        tuned::apply(board, drc, groups)
    } else if dru_hs {
        ps::apply(board, drc, groups)
    } else {
        apply_length_matching(board, drc, groups)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NetLengthEntry {
    pub net_name: String,
    pub initial_mm: f64,
    pub final_mm: f64,
    pub meanders_added: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LengthMatchResult {
    pub group_name: String,
    pub target_mm: f64,
    pub max_skew_mm: f64,
    pub achieved_skew_mm: f64,
    pub met: bool,
    pub nets: Vec<NetLengthEntry>,
}

#[inline]
fn seg_len_nm(s: &SegmentIR) -> f64 {
    ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64)
}

fn round_mm(nm: f64) -> f64 {
    (nm / 1e4).round() / 100.0
}

fn length_entries(
    board: &BoardIR,
    ids: &[NetId],
    before_nm: &HashMap<NetId, f64>,
    after_nm: &HashMap<NetId, f64>,
    bumps: &HashMap<NetId, usize>,
) -> Vec<NetLengthEntry> {
    ids.iter()
        .map(|nid| NetLengthEntry {
            net_name: board.net(*nid).name.clone(),
            initial_mm: round_mm(before_nm.get(nid).copied().unwrap_or(0.0)),
            final_mm: round_mm(after_nm.get(nid).copied().unwrap_or(0.0)),
            meanders_added: bumps.get(nid).copied().unwrap_or(0),
        })
        .collect()
}

#[cfg(test)]
mod tests;
