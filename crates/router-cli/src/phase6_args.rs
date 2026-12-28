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

#[cfg(test)]
mod tests {
    use super::*;
    use clap::Parser;

    #[derive(Parser, Debug)]
    struct TestCli {
        #[command(flatten)]
        phase6: Phase6Args,
    }

    fn config(args: &[&str]) -> Phase6Config {
        let cli = TestCli::try_parse_from(args).expect("parse args");
        (&cli.phase6).into()
    }

    #[test]
    fn default_parse_yields_promoted_bundle() {
        let cfg = config(&["prog"]);
        assert_eq!(cfg.access, AccessMode::Assigned);
        assert_eq!(cfg.reserve_cost, 300);
        assert!(!cfg.access_evict);
        assert!(cfg.roi_stamp);
        assert_eq!(cfg.fixed_rounds, None);
        assert!(cfg.rows);
        assert!(cfg.grid_snap);
        assert!(cfg.soft_probe);
        assert!(cfg.spur_prune);
        assert_eq!(cfg.depart_layers, 0);
        assert!(cfg.lanes);
        assert_eq!(cfg.site_shield, 40);
        assert!(!cfg.dru_hs);
        assert!(cfg.fair_pass2);
        assert!(cfg.crossing_probe);
        assert!(!cfg.hs_pairs);
        assert!(!cfg.tuning_delay);
        assert!(cfg.plane_islands);
        assert!(cfg.snap_tracks);
        assert_eq!(cfg.shove_depth, 3);
        assert!(cfg.window_v2);
    }

    #[test]
    fn p6_off_yields_off_config() {
        assert!(TestCli::try_parse_from(["prog", "--p6-off", "--dru-hs"]).is_err());
        let cfg = config(&["prog", "--p6-off"]);
        assert_eq!(cfg.access, AccessMode::Off);
        assert_eq!(cfg.reserve_cost, 0);
        assert!(!cfg.access_evict);
        assert!(!cfg.roi_stamp);
        assert!(!cfg.rows);
        assert!(!cfg.grid_snap);
        assert!(!cfg.soft_probe);
        assert!(!cfg.spur_prune);
        assert_eq!(cfg.depart_layers, 0);
        assert!(!cfg.lanes);
        assert_eq!(cfg.site_shield, 0);
        assert!(!cfg.dru_hs);
        assert!(!cfg.fair_pass2);
        assert!(!cfg.crossing_probe);
        assert!(!cfg.hs_pairs);
        assert!(!cfg.tuning_delay);
        assert!(!cfg.plane_islands);
        assert!(!cfg.snap_tracks);
        assert_eq!(cfg.shove_depth, 0);
        assert!(!cfg.window_v2);
    }

    #[test]
    fn false_overrides_and_bare_flags_work() {
        let cfg = config(&[
            "prog",
            "--p6-access=ports",
            "--p6-roi-stamp=false",
            "--p6c-window-v2=false",
            "--p6-soft-probe",
            "--p6c-fair-pass2",
            "--p6-evict",
            "--p6-fixed-rounds=6",
        ]);
        assert_eq!(cfg.access, AccessMode::Ports);
        assert!(!cfg.roi_stamp);
        assert!(!cfg.window_v2);
        assert!(cfg.soft_probe);
        assert!(cfg.fair_pass2);
        assert!(cfg.access_evict);
        assert_eq!(cfg.fixed_rounds, Some(6));
    }

    #[test]
    fn stitching_control_keeps_island_evaluation() {
        let cfg = config(&["prog", "--no-island-stitching"]);
        assert!(cfg.skip_island_stitching && cfg.plane_islands);
        assert!(!config(&["prog"]).skip_island_stitching);
        assert_eq!(
            config(&["prog", "--p6-off", "--p6-fixed-rounds=13"]).fixed_rounds,
            Some(13)
        );
        assert!(TestCli::try_parse_from(["prog", "--no-island-stitching", "--p6-off"]).is_err());
    }

    #[test]
    fn stamp_parts_are_independent() {
        let parts = |value| config(&["prog", "--p6-stamp-parts", value]).stamps();
        assert_eq!(config(&["prog"]).stamps(), StampParts::default());
        assert_eq!(
            parts("radii,margins,start"),
            config(&["prog", "--p6-exact-stamps"]).stamps()
        );
        for (name, expected) in [
            (
                "radii",
                StampParts {
                    radii: true,
                    ..Default::default()
                },
            ),
            (
                "margins",
                StampParts {
                    margins: true,
                    ..Default::default()
                },
            ),
            (
                "start",
                StampParts {
                    start: true,
                    ..Default::default()
                },
            ),
            (
                "boundary",
                StampParts {
                    boundary: true,
                    ..Default::default()
                },
            ),
        ] {
            assert_eq!(parts(name), expected);
        }
        for incompatible in ["--p6-off", "--p6-exact-stamps"] {
            assert!(
                TestCli::try_parse_from(["prog", incompatible, "--p6-stamp-parts=start"]).is_err()
            );
        }
    }

    #[test]
    fn final_masks_are_isolated() {
        assert!(!config(&["prog"]).final_masks);
        let cfg = config(&["prog", "--p6-final-masks"]);
        assert!(cfg.final_masks);
        assert_eq!(cfg.stamps(), StampParts::default());
        for flag in ["--p6-off", "--p6-exact-stamps", "--p6-stamp-parts=start"] {
            assert!(TestCli::try_parse_from(["prog", flag, "--p6-final-masks"]).is_err());
        }
    }

    #[test]
    fn exact_stamps_are_opt_in() {
        assert!(!config(&["prog"]).exact_stamps);
        assert!(!config(&["prog", "--p6-off"]).exact_stamps);
        assert!(config(&["prog", "--p6-exact-stamps"]).exact_stamps);
        assert!(TestCli::try_parse_from(["prog", "--p6-off", "--p6-exact-stamps"]).is_err());
    }

    #[test]
    fn window_experiments_are_independent_and_opt_in() {
        let baseline = config(&["prog"]);
        assert!(!baseline.alternate_bend && !baseline.window_pin_vias);
        assert!(!baseline.window_guard_pairs && !baseline.window_soft_cross);
        assert!(!baseline.window_merge_chains);
        let guard = config(&["prog", "--p6-window-guard-pairs"]);
        assert!(guard.window_guard_pairs && !guard.window_pin_vias && !guard.window_soft_cross);
        assert!(!guard.window_merge_chains);
        let soft = config(&["prog", "--p6-window-soft-cross"]);
        assert!(soft.window_soft_cross && !soft.window_pin_vias && !soft.window_guard_pairs);
        assert!(!soft.window_merge_chains);
        let merge = config(&["prog", "--p6-window-merge-chains"]);
        assert!(merge.window_merge_chains && !merge.window_soft_cross && !merge.window_net_evict);
        let evict = config(&["prog", "--p6-window-net-evict"]);
        assert!(evict.window_net_evict && !evict.window_merge_chains);
        assert!(TestCli::try_parse_from(["prog", "--p6-window-net-evict", "--p6-off"]).is_err());
        assert!(TestCli::try_parse_from(["prog", "--p6-window-merge-chains", "--p6-off"]).is_err());
        assert!(TestCli::try_parse_from(["prog", "--p6-window-soft-cross", "--p6-off"]).is_err());
        let pin = config(&["prog", "--p6-window-pin-vias"]);
        assert!(pin.window_pin_vias && !pin.alternate_bend);
        let bend = config(&["prog", "--p6-alternate-bend"]);
        assert!(!bend.window_pin_vias && bend.alternate_bend);
    }

    #[test]
    fn row_jogs_require_row_access() {
        assert!(!config(&["prog"]).row_jogs);
        assert!(config(&["prog", "--p6-row-jogs"]).row_jogs);
        assert!(!config(&["prog", "--p6-row-jogs", "--p6-rows=false"]).row_jogs);
    }

    #[test]
    fn wave6b_flags_parse() {
        let cfg = config(&[
            "prog",
            "--p6-rows",
            "--p6-grid-snap",
            "--p6-soft-probe",
            "--p6-spur-prune",
            "--p6-depart-layers=3",
            "--p6-lanes",
            "--p6-site-shield=250",
            "--dru-hs",
        ]);
        assert!(cfg.rows);
        assert!(cfg.grid_snap);
        assert!(cfg.soft_probe);
        assert!(cfg.spur_prune);
        assert_eq!(cfg.depart_layers, 3);
        assert!(cfg.lanes);
        assert_eq!(cfg.site_shield, 250);
        assert!(cfg.dru_hs);
    }

    #[test]
    fn wave6c_flags_parse() {
        let cfg = config(&[
            "prog",
            "--p6c-fair-pass2",
            "--p6c-crossing-probe",
            "--p6c-hs-pairs",
            "--p6c-tuning-delay",
            "--p6c-plane-islands",
            "--p6c-snap-tracks",
            "--p6c-shove=3",
            "--p6c-window-v2",
        ]);
        assert!(cfg.fair_pass2);
        assert!(cfg.crossing_probe);
        assert!(cfg.hs_pairs);
        assert!(cfg.tuning_delay);
        assert!(cfg.plane_islands);
        assert!(cfg.snap_tracks);
        assert_eq!(cfg.shove_depth, 3);
        assert!(cfg.window_v2);
    }
}
