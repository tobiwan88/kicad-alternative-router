mod adapter;
mod cascade;
mod geom;
mod segment;
#[cfg(test)]
mod tests;
pub(crate) mod via;

pub(crate) use adapter::try_shove_route_txn;
use drc_check::edit::DrcTxn;
use grid_core::{BoardIR, CompiledConstraints, NetId, SegmentIR, ViaIR};
use std::collections::HashSet;

pub(crate) struct ShoveLimits {
    pub alternate_bend: bool,
    pub depth: u8,
    pub max_moved: u16,
    pub max_disp_nm: i64,
    pub max_queries: u32,
}

impl Default for ShoveLimits {
    fn default() -> Self {
        Self {
            alternate_bend: false,
            depth: 3,
            max_moved: 12,
            max_disp_nm: 600_000,
            max_queries: 2000,
        }
    }
}

#[derive(Debug, PartialEq, Eq)]
pub(crate) enum ShoveFail {
    Fixed,
    Protected,
    Depth,
    Displacement,
    Budget,
    Partition,
}

#[derive(Default, Debug)]
pub(crate) struct ShoveStats {
    pub moved_segs: usize,
    pub moved_vias: usize,
    pub queries: u32,
    segments: Vec<(usize, SegmentIR, Vec<usize>)>,
    vias: Vec<(usize, usize)>,
}

impl ShoveStats {
    pub(crate) fn single_moved_via(&self) -> Option<usize> {
        match self.vias.as_slice() {
            [(_, new)] => Some(*new),
            _ => None,
        }
    }
}

pub(crate) struct ShoveEnv<'a> {
    pub board: &'a BoardIR,
    pub constraints: &'a CompiledConstraints,
    pub protected_nets: &'a HashSet<NetId>,
    pub allow_via_in_pad: bool,
}

#[derive(Clone)]
pub(crate) enum Copper {
    Segment(SegmentIR),
    Via(ViaIR),
}

/// Leaves the corridor clear. The caller owns insertion of the proposed copper.
pub(crate) fn try_shove(
    txn: &mut DrcTxn,
    env: &ShoveEnv,
    intruder: &[Copper],
    lim: &ShoveLimits,
) -> Result<ShoveStats, ShoveFail> {
    let entry = txn.savepoint();
    let result = cascade::run(txn, env, intruder, lim);
    if result.is_err() {
        txn.rollback_to(entry);
    }
    result
}
