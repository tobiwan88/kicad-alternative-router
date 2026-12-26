//! Deterministic, DRC-checked post-route polish passes with atomic rollback.
pub(crate) mod acute;
pub(crate) mod acute_fanout;
pub(crate) mod geom;
pub(crate) mod prune_ml;
pub(crate) mod return_vias;
pub(crate) mod spurs;

pub use prune_ml::prune_short_hop_vias_ml;
pub use return_vias::{insert_return_path_vias, MAX_RETURN_VIAS};
pub(crate) use spurs::prune_spurs;

pub fn eliminate_acute_angles(
    board: &grid_core::BoardIR,
    drc: &mut drc_check::DrcEngine,
    exempt_nets: &std::collections::HashSet<grid_core::NetId>,
) -> usize {
    let fixed = drc.fixed_seg_count;
    acute::eliminate_degree2(board, drc, exempt_nets, fixed)
        + acute_fanout::eliminate_pad_fanout(board, drc, exempt_nets, fixed)
}

#[cfg(test)]
pub(crate) mod tests_acute;
#[cfg(test)]
pub(crate) mod tests_return;
#[cfg(test)]
pub(crate) mod tests_spurs;
#[cfg(test)]
pub(crate) mod tests_vias;
