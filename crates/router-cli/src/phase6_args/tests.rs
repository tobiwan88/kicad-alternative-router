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
        assert!(TestCli::try_parse_from(["prog", incompatible, "--p6-stamp-parts=start"]).is_err());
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
    assert!(
        !baseline.window_merge_chains && !baseline.window_net_evict && !baseline.window_fine_pitch
    );
    let guard = config(&["prog", "--p6-window-guard-pairs"]);
    assert!(guard.window_guard_pairs && !guard.window_pin_vias && !guard.window_soft_cross);
    assert!(!guard.window_merge_chains);
    let soft = config(&["prog", "--p6-window-soft-cross"]);
    assert!(soft.window_soft_cross && !soft.window_pin_vias && !soft.window_guard_pairs);
    assert!(!soft.window_merge_chains);
    let merge = config(&["prog", "--p6-window-merge-chains"]);
    assert!(merge.window_merge_chains && !merge.window_soft_cross && !merge.window_net_evict);
    let evict = config(&["prog", "--p6-window-net-evict"]);
    assert!(evict.window_net_evict && !evict.window_merge_chains && !evict.window_fine_pitch);
    assert!(!baseline.layer_swap_2l);
    assert!(config(&["prog", "--p6-layer-swap-2l"]).layer_swap_2l);
    assert!(TestCli::try_parse_from(["prog", "--p6-layer-swap-2l", "--p6-off"]).is_err());
    let fine = config(&["prog", "--p6-window-fine-pitch"]);
    assert!(fine.window_fine_pitch && !fine.window_net_evict);
    assert!(TestCli::try_parse_from(["prog", "--p6-window-fine-pitch", "--p6-off"]).is_err());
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

#[test]
fn thermal_dogbone_is_independent_of_grid_reservation() {
    assert_eq!(config(&["prog"]).thermal_dogbone, ThermalDogbone::Off);
    assert_eq!(
        config(&["prog", "--thermal-dogbone=fixed"]).thermal_dogbone,
        ThermalDogbone::Fixed
    );
    let dogbone = config(&["prog", "--thermal-dogbone"]);
    assert_eq!(dogbone.thermal_dogbone, ThermalDogbone::Expanded);
    assert_eq!(dogbone.thermal_exit_cost, 0);
    let combined = config(&["prog", "--thermal-exit-cost=80"]);
    assert_eq!(combined.thermal_dogbone, ThermalDogbone::Expanded);
    assert_eq!(combined.thermal_exit_cost, 80);
    assert!(TestCli::try_parse_from(["prog", "--p6-off", "--thermal-dogbone"]).is_err());
}

#[test]
fn early_net_requires_explicit_opt_in() {
    assert_eq!(config(&["prog"]).early_net, None);
    assert_eq!(
        config(&["prog", "--p6-early-net=/signal"])
            .early_net
            .as_deref(),
        Some("/signal")
    );
    assert!(TestCli::try_parse_from(["prog", "--p6-early-net=/signal", "--p6-off"]).is_err());
}

#[test]
fn plane_contacted_only_is_opt_in() {
    assert!(!config(&["prog"]).plane_contacted_only);
    assert!(config(&["prog", "--p6-plane-contacted-only"]).plane_contacted_only);
    assert!(TestCli::try_parse_from(["prog", "--p6-plane-contacted-only", "--p6-off"]).is_err());
}

#[test]
fn plane_reconnect_is_opt_in() {
    assert!(!config(&["prog"]).plane_reconnect);
    assert!(config(&["prog", "--p6-plane-reconnect"]).plane_reconnect);
    assert!(TestCli::try_parse_from(["prog", "--p6-plane-reconnect", "--p6-off"]).is_err());
    assert!(
        TestCli::try_parse_from(["prog", "--p6-plane-reconnect", "--no-island-stitching"]).is_err()
    );
}

#[test]
fn qfn_repair_is_a_separate_opt_in() {
    assert!(!config(&["prog"]).qfn_repair);
    assert!(config(&["prog", "--p6-qfn-repair"]).qfn_repair);
    for other in ["--p6-off", "--p6-escape-repair"] {
        assert!(TestCli::try_parse_from(["prog", "--p6-qfn-repair", other]).is_err());
    }
}
