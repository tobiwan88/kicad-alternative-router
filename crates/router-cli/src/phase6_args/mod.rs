#[cfg(test)]
mod tests;

use router_cpu::phase6::StampParts;
use router_cpu::{AccessMode, Phase6Config};

#[derive(clap::ValueEnum, Debug, Clone, Copy, PartialEq, Eq)]
enum StampPart {
    Radii,
    Margins,
    Start,
    Boundary,
}

#[derive(clap::ValueEnum, Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum AccessArg {
    #[default]
    Off,
    Ports,
    Assigned,
}

impl From<AccessArg> for AccessMode {
    fn from(value: AccessArg) -> Self {
        match value {
            AccessArg::Off => AccessMode::Off,
            AccessArg::Ports => AccessMode::Ports,
            AccessArg::Assigned => AccessMode::Assigned,
        }
    }
}

#[derive(clap::Args, Debug, Clone)]
pub struct Phase6Args {
    /// Soft cost for crossing locally constrained thermal spokes.
    #[arg(long, default_value_t = 0, conflicts_with = "off")]
    thermal_exit_cost: u16,
    /// Select a single named policy arm for a controlled run.
    #[arg(long = "policy-arm")]
    policy_arm: Option<String>,
    /// Retain the island model but omit orphan stitch vias.
    #[arg(long = "no-island-stitching", conflicts_with = "off")]
    skip_island_stitching: bool,
    #[arg(long = "p6-off", conflicts_with = "dru_hs", default_value_t = false)]
    pub off: bool,
    #[arg(long = "p6-access", value_enum, default_value_t = AccessArg::Assigned)]
    pub access: AccessArg,
    #[arg(long = "p6-reserve-cost", default_value_t = 300)]
    pub reserve_cost: u32,
    #[arg(long = "p6-evict", default_value_t = false)]
    pub evict: bool,
    #[arg(
        long = "p6-roi-stamp",
        default_value_t = true,
        action = clap::ArgAction::Set,
        num_args = 0..=1,
        default_missing_value = "true"
    )]
    pub roi_stamp: bool,
    /// Use separate copper/drill radii, full repair margins and endpoint start release.
    #[arg(long = "p6-exact-stamps", conflicts_with = "off")]
    pub exact_stamps: bool,
    /// Isolate individual clearance experiments for fixed-arm comparisons.
    #[arg(long = "p6-stamp-parts", value_enum, value_delimiter = ',', conflicts_with_all = ["off", "exact_stamps"])]
    stamp_parts: Vec<StampPart>,
    /// Use full DRC masks for unresolved tasks in the last scheduled first pass.
    #[arg(long = "p6-final-masks", conflicts_with_all = ["off", "exact_stamps", "stamp_parts"])]
    final_masks: bool,
    #[arg(long = "p6-fixed-rounds")]
    pub fixed_rounds: Option<usize>,
    #[arg(
        long = "p6-rows",
        default_value_t = true,
        action = clap::ArgAction::Set,
        num_args = 0..=1,
        default_missing_value = "true"
    )]
    pub rows: bool,
    #[arg(long = "p6-row-jogs", conflicts_with = "off")]
    pub row_jogs: bool,
    /// Retry V2 via attachments with axial-first bends after local failure.
    #[arg(long = "p6-alternate-bend", conflicts_with = "off")]
    pub alternate_bend: bool,
    /// Keep foreign vias blocked in the V2 soft raster. Same-net drill bans can
    /// still be released and later shove operations can still move vias.
    #[arg(long = "p6-window-pin-vias", conflicts_with = "off")]
    pub window_pin_vias: bool,
    /// Protect inferred pair and clock neighbors during V2 window repairs.
    #[arg(long = "p6-window-guard-pairs", conflicts_with = "off")]
    pub window_guard_pairs: bool,
    /// Penalize movable foreign copper in the V2 soft window search instead of ignoring it.
    #[arg(long = "p6-window-soft-cross", conflicts_with = "off")]
    pub window_soft_cross: bool,
    /// Coalesce removed same-net crossing chains across free interior vertices before rerouting.
    #[arg(long = "p6-window-merge-chains", conflicts_with = "off")]
    pub window_merge_chains: bool,
    /// Transactionally evict and end-to-end reroute a single non-protected blocking net (including movable vias) in V2 window repairs.
    #[arg(long = "p6-window-net-evict", conflicts_with = "off")]
    pub window_net_evict: bool,
    /// Retry unresolved open V2 windows on a cropped fine-pitch (50-75 um) sub-grid.
    #[arg(long = "p6-window-fine-pitch", conflicts_with = "off")]
    pub window_fine_pitch: bool,
    #[arg(
        long = "p6-grid-snap",
        default_value_t = true,
        action = clap::ArgAction::Set,
        num_args = 0..=1,
        default_missing_value = "true"
    )]
    pub grid_snap: bool,
    #[arg(
        long = "p6-soft-probe",
        default_value_t = true,
        action = clap::ArgAction::Set,
        num_args = 0..=1,
        default_missing_value = "true"
    )]
    pub soft_probe: bool,
    #[arg(
        long = "p6-spur-prune",
        default_value_t = true,
        action = clap::ArgAction::Set,
        num_args = 0..=1,
        default_missing_value = "true"
    )]
    pub spur_prune: bool,
    #[arg(long = "p6-depart-layers", default_value_t = 0)]
    pub depart_layers: usize,
    #[arg(
        long = "p6-lanes",
        default_value_t = true,
        action = clap::ArgAction::Set,
        num_args = 0..=1,
        default_missing_value = "true"
    )]
    pub lanes: bool,
    #[arg(long = "p6-site-shield", default_value_t = 40)]
    pub site_shield: u32,
    #[arg(long = "dru-hs", default_value_t = false)]
    pub dru_hs: bool,
    #[arg(
        long = "p6c-fair-pass2",
        default_value_t = true,
        action = clap::ArgAction::Set,
        num_args = 0..=1,
        default_missing_value = "true"
    )]
    pub fair_pass2: bool,
    #[arg(
        long = "p6c-crossing-probe",
        default_value_t = true,
        action = clap::ArgAction::Set,
        num_args = 0..=1,
        default_missing_value = "true"
    )]
    pub crossing_probe: bool,
    #[arg(long = "p6c-hs-pairs", default_value_t = false)]
    pub hs_pairs: bool,
    #[arg(long = "p6c-tuning-delay", default_value_t = false)]
    pub tuning_delay: bool,
    #[arg(
        long = "p6c-plane-islands",
        default_value_t = true,
        action = clap::ArgAction::Set,
        num_args = 0..=1,
        default_missing_value = "true"
    )]
    pub plane_islands: bool,
    #[arg(
        long = "p6c-snap-tracks",
        default_value_t = true,
        action = clap::ArgAction::Set,
        num_args = 0..=1,
        default_missing_value = "true"
    )]
    pub snap_tracks: bool,
    #[arg(long = "p6c-shove", default_value_t = 3)]
    pub shove_depth: u8,
    #[arg(
        long = "p6c-window-v2",
        default_value_t = true,
        action = clap::ArgAction::Set,
        num_args = 0..=1,
        default_missing_value = "true"
    )]
    pub window_v2: bool,
}

impl Phase6Args {
    pub fn select_arm(
        &self,
        policy: &policy_api::PolicyResponse,
    ) -> anyhow::Result<Option<Vec<policy_api::PortfolioArmPolicy>>> {
        let Some(name) = &self.policy_arm else {
            return Ok(None);
        };
        let arm = policy
            .portfolio_arms
            .iter()
            .find(|arm| &arm.name == name)
            .ok_or_else(|| anyhow::anyhow!("unknown policy arm {name}"))?;
        Ok(Some(vec![arm.clone()]))
    }
}

impl From<&Phase6Args> for Phase6Config {
    fn from(args: &Phase6Args) -> Self {
        if args.off {
            return Self {
                fixed_rounds: args.fixed_rounds,
                ..Self::off()
            };
        }
        Self {
            access: args.access.into(),
            reserve_cost: args.reserve_cost,
            access_evict: args.evict,
            roi_stamp: args.roi_stamp,
            final_masks: args.final_masks,
            exact_stamps: args.exact_stamps,
            stamp_parts: StampParts {
                radii: args.stamp_parts.contains(&StampPart::Radii),
                margins: args.stamp_parts.contains(&StampPart::Margins),
                start: args.stamp_parts.contains(&StampPart::Start),
                boundary: args.stamp_parts.contains(&StampPart::Boundary),
            },
            fixed_rounds: args.fixed_rounds,
            rows: args.rows,
            alternate_bend: args.alternate_bend,
            window_pin_vias: args.window_pin_vias,
            window_guard_pairs: args.window_guard_pairs,
            window_soft_cross: args.window_soft_cross,
            window_merge_chains: args.window_merge_chains,
            window_net_evict: args.window_net_evict,
            window_fine_pitch: args.window_fine_pitch,
            row_jogs: args.rows && args.row_jogs,
            grid_snap: args.grid_snap,
            soft_probe: args.soft_probe,
            spur_prune: args.spur_prune,
            depart_layers: args.depart_layers,
            lanes: args.lanes,
            site_shield: args.site_shield,
            dru_hs: args.dru_hs,
            fair_pass2: args.fair_pass2,
            crossing_probe: args.crossing_probe,
            hs_pairs: args.hs_pairs,
            tuning_delay: args.tuning_delay,
            plane_islands: args.plane_islands,
            thermal_exit_cost: args.thermal_exit_cost,
            skip_island_stitching: args.skip_island_stitching,
            snap_tracks: args.snap_tracks,
            shove_depth: args.shove_depth,
            window_v2: args.window_v2,
        }
    }
}
