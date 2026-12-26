use router_cpu::{AccessMode, Phase6Config};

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

#[derive(clap::Args, Debug, Clone, Default)]
pub struct Phase6Args {
    #[arg(long = "p6-access", value_enum, default_value_t = AccessArg::Off)]
    pub access: AccessArg,
    #[arg(long = "p6-reserve-cost", default_value_t = 0)]
    pub reserve_cost: u32,
    #[arg(long = "p6-evict", default_value_t = false)]
    pub evict: bool,
    #[arg(long = "p6-roi-stamp", default_value_t = false)]
    pub roi_stamp: bool,
    #[arg(long = "p6-fixed-rounds")]
    pub fixed_rounds: Option<usize>,
    #[arg(long = "p6-rows", default_value_t = false)]
    pub rows: bool,
    #[arg(long = "p6-grid-snap", default_value_t = false)]
    pub grid_snap: bool,
    #[arg(long = "p6-soft-probe", default_value_t = false)]
    pub soft_probe: bool,
    #[arg(long = "p6-spur-prune", default_value_t = false)]
    pub spur_prune: bool,
    #[arg(long = "p6-depart-layers", default_value_t = 0)]
    pub depart_layers: usize,
    #[arg(long = "p6-lanes", default_value_t = false)]
    pub lanes: bool,
    #[arg(long = "p6-site-shield", default_value_t = 0)]
    pub site_shield: u32,
    #[arg(long = "dru-hs", default_value_t = false)]
    pub dru_hs: bool,
}

impl From<&Phase6Args> for Phase6Config {
    fn from(args: &Phase6Args) -> Self {
        Self {
            access: args.access.into(),
            reserve_cost: args.reserve_cost,
            access_evict: args.evict,
            roi_stamp: args.roi_stamp,
            fixed_rounds: args.fixed_rounds,
            rows: args.rows,
            grid_snap: args.grid_snap,
            soft_probe: args.soft_probe,
            spur_prune: args.spur_prune,
            depart_layers: args.depart_layers,
            lanes: args.lanes,
            site_shield: args.site_shield,
            dru_hs: args.dru_hs,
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
    fn default_parse_yields_off_config() {
        let cfg = config(&["prog"]);
        assert_eq!(cfg.access, AccessMode::Off);
        assert_eq!(cfg.reserve_cost, 0);
        assert!(!cfg.access_evict);
        assert!(!cfg.roi_stamp);
        assert_eq!(cfg.fixed_rounds, None);
        assert!(!cfg.rows);
        assert!(!cfg.grid_snap);
        assert!(!cfg.soft_probe);
        assert!(!cfg.spur_prune);
        assert_eq!(cfg.depart_layers, 0);
        assert!(!cfg.lanes);
        assert_eq!(cfg.site_shield, 0);
        assert!(!cfg.dru_hs);
    }

    #[test]
    fn explicit_parse_yields_assigned_config() {
        let cfg = config(&[
            "prog",
            "--p6-access=assigned",
            "--p6-reserve-cost=300",
            "--p6-evict",
            "--p6-roi-stamp",
            "--p6-fixed-rounds=6",
        ]);
        assert_eq!(cfg.access, AccessMode::Assigned);
        assert_eq!(cfg.reserve_cost, 300);
        assert!(cfg.access_evict);
        assert!(cfg.roi_stamp);
        assert_eq!(cfg.fixed_rounds, Some(6));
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
    fn ports_parse_yields_ports_mode() {
        let cfg = config(&["prog", "--p6-access=ports"]);
        assert_eq!(cfg.access, AccessMode::Ports);
    }
}
