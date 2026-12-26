use super::Ctx;
use crate::geometry::path_to_geometry;
use crate::pipeline::dyn_stamp::{slack_for, stamp_committed_into_dyn_roi};
use crate::pipeline::ripup::{ban_static, stamp_committed_into_dyn};
use crate::search::astar_drc::{astar_soft_blocked, DynMode};
use crate::search::{astar_pathfinder, remaining_via_budget, HardBlockedOpts};
use crate::transaction::{owners_of, port_owners, CopperState, OwnerSet};
use crate::types::TaskGoal;
use std::collections::HashSet;

const SOFT_COPPER: DynMode = DynMode::Soft { wire: 40, via: 400 };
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
            SOFT_COPPER,
            &occupied,
        );
        let Some(path) = path else {
            return if attempt == 0 {
                BlockerProbe::CapHit
            } else {
                BlockerProbe::StaticBlocked
            };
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
    use crate::transaction::tests::{board, pad, seg, task, MM};
    use crate::transaction::RouteTxn;
    use crate::types::{AStarScratch, TapPort};
    use drc_check::DrcEngine;
    use grid_core::{CompiledConstraints, RoutingGrid, SegmentIR};

    /// Eight tracks at x = 5..=12 mm cross the straight line from A to B and are
    /// open only at y = 14..15 mm, where `plug` sits.
    fn probe(soft: bool, plug: Option<(SegmentIR, bool)>) -> BlockerProbe {
        let mut b = board(10);
        b.pads = vec![pad(0, 1, 2, 10), pad(1, 1, 16, 10)];
        let constraints = CompiledConstraints::empty(&b);
        let mut grid = RoutingGrid::build(&b, 250_000);
        let mut drc = DrcEngine::new(&b);
        let mut state = CopperState::default();
        let mut tasks = vec![task(0, 1, 0, TaskGoal::Pad(1), 14 * MM)];
        let mut copper: Vec<Vec<SegmentIR>> = (5..=12)
            .map(|x| vec![seg(2, 0, x, 1, x, 14), seg(2, 0, x, 15, x, 19)])
            .collect();
        match plug {
            Some((s, true)) => copper.push(vec![s]),
            Some((s, false)) => drop(drc.add_segment(s)),
            None => {}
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
        let mut cfg = crate::config::RouterConfig::default();
        cfg.phase6.soft_probe = soft;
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
