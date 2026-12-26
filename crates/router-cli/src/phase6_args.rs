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
}

impl From<&Phase6Args> for Phase6Config {
    fn from(args: &Phase6Args) -> Self {
        Self {
            access: args.access.into(),
            reserve_cost: args.reserve_cost,
            access_evict: args.evict,
            roi_stamp: args.roi_stamp,
            fixed_rounds: args.fixed_rounds,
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
    fn ports_parse_yields_ports_mode() {
        let cfg = config(&["prog", "--p6-access=ports"]);
        assert_eq!(cfg.access, AccessMode::Ports);
    }
}
