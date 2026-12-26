use super::Ctx;
use crate::geometry::path_to_geometry;
use crate::pipeline::dyn_stamp::{slack_for, stamp_committed_into_dyn_roi};
use crate::pipeline::ripup::{ban_static, stamp_committed_into_dyn};
use crate::search::astar_drc::{astar_soft_blocked, DynMode};
use crate::search::expand_budget::SearchFail;
use crate::search::{astar_pathfinder, remaining_via_budget, HardBlockedOpts};
use crate::transaction::{owners_of, port_owners, CopperState, OwnerSet};
use crate::types::TaskGoal;
use std::collections::HashSet;

const PER_CELL_COPPER: DynMode = DynMode::Soft {
    enter: 40,
    stay: 40,
    via: 400,
};
/// One price per blocker; `stay` only breaks ties towards short overlaps.
const PER_CROSSING_COPPER: DynMode = DynMode::Soft {
    enter: 200,
    stay: 18,
    via: 400,
};
const STATIC_RETRIES: usize = 3;
/// Last round whose A* window is finite for every goal kind.
const STAMP_ROUND: usize = 4;

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum BlockerProbe {
    Blockers(Vec<usize>),
    StaticBlocked,
    CapHit,
    NoPath,
}

pub(crate) struct ProbeParams {
    pub(crate) plane_mult: u32,
    pub(crate) slack_nm: i64,
    pub(crate) smd_pen: u32,
    pub(crate) shrink_nm: i64,
}

/// Tasks whose copper must go before `tid` can route.
pub(crate) fn find_blocking_tasks(
    ctx: &mut Ctx<'_, '_>,
    state: &CopperState,
    tid: usize,
    params: &ProbeParams,
) -> BlockerProbe {
    ctx.scratch.dead_access.clear();
    if ctx.cfg.phase6.soft_probe {
        soft_probe(ctx, state, tid, params)
    } else {
        straight_probe(ctx, state, tid, params)
    }
}

fn straight_probe(
    ctx: &mut Ctx<'_, '_>,
    state: &CopperState,
    tid: usize,
    params: &ProbeParams,
) -> BlockerProbe {
    let task = &ctx.tasks[tid];
    let Some(gpath) = astar_pathfinder(
        ctx.board,
        ctx.grid,
        task,
        ctx.tap_ports,
        ctx.scratch,
        ctx.constraints,
        0.0,
        ctx.via_cost,
        params.plane_mult,
        params.slack_nm,
        0,
        params.smd_pen,
        false,
    ) else {
        return BlockerProbe::CapHit;
    };
    let geometry = path_to_geometry(
        ctx.board,
        ctx.grid,
        task,
        &gpath,
        ctx.tap_ports,
        Some(ctx.drc),
    );
    let Some((segs, vias)) = geometry else {
        return BlockerProbe::NoPath;
    };
    match owners_of(ctx.drc, state, &segs, &vias) {
        OwnerSet::Static => BlockerProbe::StaticBlocked,
        OwnerSet::Tasks(mut blockers) => {
            blockers.truncate(12);
            BlockerProbe::Blockers(blockers)
        }
    }
}

/// Later attempts only fail because static copper was banned after the first.
fn failed_probe(fail: SearchFail, attempt: usize, crossing: bool) -> BlockerProbe {
    match (crossing, attempt, fail) {
        (true, _, SearchFail::CapHit) | (false, 0, _) => BlockerProbe::CapHit,
        (true, 0, SearchFail::NoPath) => BlockerProbe::NoPath,
        _ => BlockerProbe::StaticBlocked,
    }
}

fn soft_probe(
    ctx: &mut Ctx<'_, '_>,
    state: &CopperState,
    tid: usize,
    params: &ProbeParams,
) -> BlockerProbe {
    let task = &ctx.tasks[tid];
    let (grid, tap_ports) = (&*ctx.grid, ctx.tap_ports);
    let goal_pad = match task.goal {
        TaskGoal::Pad(dst) => Some(dst),
        TaskGoal::PlaneDrop { .. } => None,
    };
    let mut port_cells = Vec::new();
    let mut occupied = HashSet::new();
    for pid in std::iter::once(task.src_pad_id).chain(goal_pad) {
        for p in tap_ports.get(pid).into_iter().flatten() {
            let cell = grid.cell_idx(p.gx, p.gy, p.layer);
            port_cells.push(cell);
            match port_owners(ctx.drc, state, p) {
                Some(OwnerSet::Static) => drop(ctx.scratch.dead_access.insert(cell)),
                Some(OwnerSet::Tasks(ids)) if !ids.is_empty() => drop(occupied.insert(cell)),
                _ => {}
            }
        }
    }

    let (board, scratch, shrink) = (ctx.board, &mut *ctx.scratch, params.shrink_nm);
    if ctx.cfg.phase6.roi_stamp {
        stamp_committed_into_dyn_roi(
            grid,
            board,
            ctx.drc,
            task,
            scratch,
            shrink,
            STAMP_ROUND,
            &port_cells,
        );
    } else {
        stamp_committed_into_dyn(grid, board, ctx.drc, task, scratch, shrink);
    }
    let (dgen, bgen) = (scratch.dyn_gen, scratch.next_ban_gen());
    let slack_nm = if ctx.cfg.phase6.roi_stamp {
        params.slack_nm.min(slack_for(task, STAMP_ROUND))
    } else {
        params.slack_nm
    };
    let remaining_vias = remaining_via_budget(ctx.drc, ctx.constraints, task.net_id);

    let crossing = ctx.cfg.phase6.crossing_probe;
    let live_copper = if crossing {
        PER_CROSSING_COPPER
    } else {
        PER_CELL_COPPER
    };

    for attempt in 0..=STATIC_RETRIES {
        let path = astar_soft_blocked(
            board,
            grid,
            task,
            tap_ports,
            scratch,
            ctx.constraints,
            dgen,
            bgen,
            ctx.via_cost,
            params.plane_mult,
            slack_nm,
            0,
            None,
            params.smd_pen,
            None,
            HardBlockedOpts {
                enable_crosstalk_halo: false,
                extra_starts: &[],
                remaining_vias,
            },
            live_copper,
            &occupied,
            crossing,
        );
        let path = match path {
            Ok(path) => path,
            Err(fail) => return failed_probe(fail, attempt, crossing),
        };
        let geometry = path_to_geometry(board, grid, task, &path, tap_ports, Some(ctx.drc));
        let Some((segs, vias)) = geometry else {
            return BlockerProbe::NoPath;
        };
        if let OwnerSet::Tasks(blockers) = owners_of(ctx.drc, state, &segs, &vias) {
            return BlockerProbe::Blockers(blockers);
        }
        if !ban_static(grid, ctx.drc, state, scratch, bgen, &segs, &vias) {
            break;
        }
    }
    BlockerProbe::StaticBlocked
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::RouterConfig;
    use crate::phase6::Phase6Config;
    use crate::search::astar_drc::tests::wall_keepout;
    use crate::transaction::tests::{board, pad, seg, task, MM};
    use crate::transaction::RouteTxn;
    use crate::types::{AStarScratch, TapPort};
    use drc_check::DrcEngine;
    use grid_core::{BoardIR, CompiledConstraints, RoutingGrid, SegmentIR};

    /// Probes task 0 from pad 0 to pad 1; `copper[i]` belongs to task `i + 1`.
    fn probe_board(
        b: BoardIR,
        copper: &[Vec<SegmentIR>],
        fixed: Option<SegmentIR>,
        phase6: Phase6Config,
    ) -> BlockerProbe {
        let constraints = CompiledConstraints::empty(&b);
        let mut grid = RoutingGrid::build(&b, 250_000);
        let mut drc = DrcEngine::new(&b);
        let mut state = CopperState::default();
        let mut tasks = vec![task(0, 1, 0, TaskGoal::Pad(1), 14 * MM)];
        if let Some(s) = fixed {
            drc.add_segment(s);
        }
        let mut txn = RouteTxn::begin(&mut drc, &mut state, &mut grid, &b, &constraints, false);
        for (i, segs) in copper.iter().enumerate() {
            tasks.push(task(i + 1, 2, 0, TaskGoal::Pad(1), MM));
            txn.commit_task(i + 1, segs, &[], Vec::new());
        }
        txn.commit();
        let ports: Vec<Vec<TapPort>> = (b.pads.iter())
            .map(|p| grid.nm_to_cell_clamped(p.x_nm, p.y_nm))
            .map(|(gx, gy)| vec![TapPort::plain(gx, gy, 0, 0)])
            .collect();
        let cfg = RouterConfig {
            phase6,
            ..Default::default()
        };
        let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
        let mut ctx = Ctx {
            board: &b,
            grid: &mut grid,
            drc: &mut drc,
            tasks: &mut tasks,
            tap_ports: &ports,
            cfg: &cfg,
            constraints: &constraints,
            scratch: &mut scratch,
            via_cost: 100_000,
            p6_stats: &mut Default::default(),
        };
        let params = ProbeParams {
            plane_mult: 4,
            slack_nm: 10 * MM,
            smd_pen: 0,
            shrink_nm: 0,
        };
        find_blocking_tasks(&mut ctx, &state, 0, &params)
    }

    fn soft(crossing_probe: bool) -> Phase6Config {
        Phase6Config {
            soft_probe: true,
            crossing_probe,
            ..Phase6Config::off()
        }
    }

    /// Eight tracks at x = 5..=12 mm cross the straight line from A to B and are
    /// open only at y = 14..15 mm, where `plug` sits.
    fn probe(soft_probe: bool, plug: Option<(SegmentIR, bool)>) -> BlockerProbe {
        let mut b = board(10);
        b.pads = vec![pad(0, 1, 2, 10), pad(1, 1, 16, 10)];
        let mut copper: Vec<Vec<SegmentIR>> = (5..=12)
            .map(|x| vec![seg(2, 0, x, 1, x, 14), seg(2, 0, x, 15, x, 19)])
            .collect();
        let mut fixed = None;
        match plug {
            Some((s, true)) => copper.push(vec![s]),
            Some((s, false)) => fixed = Some(s),
            None => {}
        }
        let phase6 = Phase6Config {
            soft_probe,
            ..Phase6Config::off()
        };
        probe_board(b, &copper, fixed, phase6)
    }

    /// Ten full-height tracks leave a slot at y = 13..15 mm, which track 11 fills
    /// lengthwise. The pads sit at both ends of that slot.
    #[test]
    fn crossing_probe_prefers_one_long_overlap_to_ten_crossings() {
        let mut b = board(10);
        b.pads = vec![pad(0, 1, 2, 14), pad(1, 1, 17, 14)];
        let mut copper: Vec<Vec<SegmentIR>> = (4..=13)
            .map(|x| vec![seg(2, 0, x, 0, x, 13), seg(2, 0, x, 15, x, 20)])
            .collect();
        copper.push(vec![SegmentIR {
            width_nm: 600_000,
            ..seg(2, 0, 3, 14, 15, 14)
        }]);
        assert_eq!(
            probe_board(b.clone(), &copper, None, soft(true)),
            BlockerProbe::Blockers(vec![1, 11])
        );
        let per_cell = probe_board(b, &copper, None, soft(false));
        let BlockerProbe::Blockers(ids) = per_cell else {
            panic!("{per_cell:?}")
        };
        assert!((1..=10).all(|id| ids.contains(&id)), "{ids:?}");
    }

    #[test]
    fn crossing_probe_tells_no_path_from_cap_hit() {
        let mut b = board(1);
        b.pads = vec![pad(0, 1, 2, 10), pad(1, 1, 16, 10)];
        b.keepouts = vec![wall_keepout()];
        assert_eq!(
            probe_board(b.clone(), &[], None, soft(true)),
            BlockerProbe::NoPath
        );
        assert_eq!(probe_board(b, &[], None, soft(false)), BlockerProbe::CapHit);
        for attempt in 0..=STATIC_RETRIES {
            let found = failed_probe(SearchFail::CapHit, attempt, true);
            assert_eq!(found, BlockerProbe::CapHit);
        }
        let after_ban = failed_probe(SearchFail::NoPath, 1, true);
        assert_eq!(after_ban, BlockerProbe::StaticBlocked);
    }

    #[test]
    fn soft_probe_uses_the_gap_in_a_wall() {
        let plug = seg(2, 0, 8, 14, 8, 15);
        let plug = SegmentIR {
            ax_nm: 8_500_000,
            bx_nm: 8_500_000,
            ..plug
        };
        let all = BlockerProbe::Blockers((1..=8).collect());
        assert_eq!(probe(false, None), all);
        assert_eq!(probe(true, None), BlockerProbe::Blockers(vec![]));
        assert_eq!(probe(false, Some((plug.clone(), true))), all);
        assert_eq!(
            probe(true, Some((plug, true))),
            BlockerProbe::Blockers(vec![9])
        );
    }

    #[test]
    fn soft_probe_steers_around_static_copper() {
        // Fixed copper in the gap has no owner to rip, so other tracks must go.
        let plug = seg(2, 0, 8, 14, 8, 14);
        let plug = SegmentIR {
            ax_nm: 8_500_000,
            ay_nm: 14_500_000,
            bx_nm: 8_501_000,
            by_nm: 14_500_000,
            ..plug
        };
        let found = probe(true, Some((plug, false)));
        let BlockerProbe::Blockers(ids) = found else {
            panic!("{found:?}")
        };
        assert!((1..=2).contains(&ids.len()), "{ids:?}");
    }
}
