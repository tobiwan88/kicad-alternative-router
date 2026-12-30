use super::*;
use crate::{
    pipeline::{repair::Ctx, ripup::stamp_xtalk},
    transaction::CopperState,
    types::CommittedTask,
};

pub(crate) fn seed(ctx: &mut Ctx, state: &mut CopperState) {
    let Some(name) = ctx.cfg.phase6.early_net.as_deref() else {
        return;
    };
    ctx.p6_stats.early_result = Some("ineligible".into());
    let b = ctx.board;
    let retry = Retry {
        board: b,
        cfg: ctx.cfg,
        constraints: ctx.constraints,
        via_cost: ctx.via_cost,
    };
    let mut protected = crate::window_opt::protected_nets(ctx.constraints);
    protected.extend(crate::window_opt::inferred_sensitive(b));
    for (tid, t) in ctx.tasks.iter().enumerate() {
        let TaskGoal::Pad(dst) = t.goal else { continue };
        if b.net(t.net_id).name != name || !retry.eligible(ctx.drc, t.net_id, &protected) {
            continue;
        }
        let (start_s, start_v) = (ctx.drc.segs.len(), ctx.drc.vias.len());
        let mut outcomes = Vec::new();
        let found = [75_000, 50_000, 100_000].into_iter().any(|pitch| {
            let mut status = String::new();
            let trial = retry.route_traced(
                ctx.drc,
                t,
                dst,
                pitch,
                &mut status,
                (ctx.cfg.phase6.trace_thermals && pitch == 75_000)
                    .then_some(&mut ctx.p6_stats.early_trial),
            );
            outcomes.push(format!(
                "{pitch} {status} {}",
                trial.err().unwrap_or("seeded")
            ));
            trial.is_ok()
        });
        ctx.p6_stats.early_result = Some(outcomes.join(","));
        if !found {
            return;
        }
        let segments: Vec<_> = ctx.drc.segs[start_s..].iter().flatten().cloned().collect();
        let xtalk = ctx.xtalk();
        stamp_xtalk(ctx.grid, b, ctx.constraints, xtalk, &segments, true);
        // Fine-grid coordinates are not valid indices in the global routing grid.
        state.committed[tid] = Some(CommittedTask {
            seg_ids: (start_s..ctx.drc.segs.len()).collect(),
            via_ids: (start_v..ctx.drc.vias.len()).collect(),
            grid_path: Vec::new(),
        });

        return;
    }
}

#[test]
fn seed_records_owners_even_without_a_pathfinder_path() {
    use crate::{
        escape::tests::{ball_grid, board},
        pipeline::repair::pass1::initial_commit,
        tasks::{build_fixed_connectivity, build_tasks},
        types::AStarScratch,
    };
    use grid_core::RoutingGrid;
    let mut pads = ball_grid(2, 4_000_000, 250_000);
    pads.truncate(2);
    pads[1].net_id = 1;
    let mut b = board(2, (500_000, 250_000), pads);
    for name in ["MCLK", "data"] {
        b.nets[0].name = name.into();
        let mut cfg = RouterConfig::default();
        cfg.phase6.early_net = Some(name.into());
        let mut g = RoutingGrid::build(&b, 200_000);
        let mut sc = AStarScratch::new(g.total_cells(), g.width * g.height);
        let mut d = DrcEngine::new(&b);
        let (mut tasks, ..) = build_tasks(&b, &build_fixed_connectivity(&b), &[]);
        assert_eq!(tasks.len(), 1);
        let mut state = CopperState {
            committed: vec![None],
            ..Default::default()
        };
        let mut ctx = Ctx {
            board: &b,
            grid: &mut g,
            drc: &mut d,
            tasks: &mut tasks,
            tap_ports: &[],
            cfg: &cfg,
            constraints: &CompiledConstraints::empty(&b),
            scratch: &mut sc,
            via_cost: 500,
            p6_stats: &mut Default::default(),
        };
        let pending = initial_commit(&mut ctx, &mut state, &[None]);
        if name == "MCLK" {
            assert_eq!(pending, [0]);
            assert!(d.segs.is_empty());
        } else {
            assert!(pending.is_empty());
            let task = state.committed[0].as_ref().unwrap();
            assert!(!task.seg_ids.is_empty());
            assert!(task.seg_ids.iter().all(|&id| state.seg_to_task[id] == 0));
            assert!(task.via_ids.iter().all(|&id| state.via_owners[id] == [0]));
            assert!(task.grid_path.is_empty());
        }
    }
}
