pub(crate) mod layer_swap_2l;
pub(crate) mod relocate;
mod relocate_strict;
pub(crate) mod stitch;
pub(crate) mod thermal_risk;
pub(crate) mod via_elim_2l;
pub(crate) mod via_guard;

pub(crate) use layer_swap_2l::{polish_2l_layer_swaps, Swap2lCtx};
pub(crate) use relocate::{polish_via_in_pad_thermals, relocate_smd_via_in_pads};
pub(crate) use relocate_strict::{
    mark_smd_dead_access, relocate_smd_via_in_pads_strict, StrictRelocateCtx,
};
pub(crate) use stitch::stitch_small_outer_pours;
pub(crate) use thermal_risk::{
    compute_thermal_and_split_risk, is_dogbone_ok, is_via_in_smd_pad,
    path_clear_of_foreign_segs_slice,
};
pub(crate) use via_elim_2l::eliminate_unnecessary_vias_2l;
