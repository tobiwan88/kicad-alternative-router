use super::FinalizeArgs;
use std::time::Instant;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum StitchStage {
    BeforeRepair,
    AfterRepair,
}

pub(super) fn stitch_stage(cfg: &crate::phase6::Phase6Config) -> Option<StitchStage> {
    if !cfg.plane_islands || cfg.skip_island_stitching {
        return None;
    }
    // A provisional stitch can occupy the only QFN exit. Explicit plane reconnect needs it first.
    if cfg.qfn_repair && cfg.plane_contacted_only && !cfg.plane_reconnect {
        Some(StitchStage::AfterRepair)
    } else {
        Some(StitchStage::BeforeRepair)
    }
}

pub(super) fn stitch_islands(args: &mut FinalizeArgs<'_, '_>, mut total: usize) -> usize {
    let start = Instant::now();
    for n in &args.board.nets {
        total += crate::plane::stitch_orphan_islands(
            args.board,
            args.drc,
            args.constraints,
            n.id,
            args.cfg.allow_via_in_pad,
        );
    }
    args.p6_stats.plane_islands_stitched = total;
    args.p6_stats.finalize_ms += start.elapsed().as_secs_f64() * 1000.0;
    total
}

#[cfg(test)]
mod tests {
    use super::{stitch_stage, StitchStage::*};
    use crate::phase6::Phase6Config;

    #[test]
    fn only_contacted_qfn_repair_can_precede_stitching() {
        let mut cfg = Phase6Config {
            plane_islands: true,
            ..Phase6Config::default()
        };
        assert_eq!(stitch_stage(&cfg), Some(BeforeRepair));
        cfg.plane_contacted_only = true;
        assert_eq!(stitch_stage(&cfg), Some(BeforeRepair));
        cfg.qfn_repair = true;
        assert_eq!(stitch_stage(&cfg), Some(AfterRepair));
        cfg.skip_island_stitching = true;
        assert_eq!(stitch_stage(&cfg), None);
        cfg.skip_island_stitching = false;
        cfg.plane_islands = false;
        assert_eq!(stitch_stage(&cfg), None);
        cfg.plane_islands = true;
        cfg.plane_reconnect = true;
        assert_eq!(stitch_stage(&cfg), Some(BeforeRepair));
        cfg.plane_reconnect = false;
        cfg.plane_contacted_only = false;
        assert_eq!(stitch_stage(&cfg), Some(BeforeRepair));
    }
}
