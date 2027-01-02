mod bridge;
pub(crate) mod trial;
pub(crate) use bridge::bridge_isolated;
mod anchor;
mod anchor_sites;
mod joint;
pub(crate) use anchor::anchor_isolated;
pub(crate) use anchor_sites::coincident;
mod copper;
mod exit;
mod guard;
mod reconnect;
mod reconnect_task;
mod relief;
pub(crate) use reconnect::{reconnect_split_planes, ReconnectCtx};
pub(crate) use reconnect_task::{make_task as make_pair_task, ordered_open_pairs_where};
pub(crate) use relief::repair;
mod minimum;
pub(crate) mod trace;
pub(crate) use guard::{GuardMode, PlaneGuard, PourUpdates};
pub(crate) use minimum::SpokeBudget;
mod reserve;
pub(crate) use reserve::reserve_thermal_exits;
mod islands;
mod raster;
mod raster_grid;
mod raster_static;
mod stitch;
mod support;
#[cfg(test)]
mod tests;
mod thermal;

pub(crate) use islands::Islands;
pub(crate) use raster_grid::raster_pitch;
pub(crate) use stitch::stitch_orphan_islands;
pub(crate) use thermal::{gap as thermal_gap_nm, spoke_rays};

fn protected_copper(
    b: &grid_core::BoardIR,
    c: &grid_core::CompiledConstraints,
) -> std::collections::HashSet<grid_core::NetId> {
    let mut protected = crate::window_opt::protected_nets(c);
    protected.extend(crate::window_opt::inferred_sensitive(b));
    protected
}
