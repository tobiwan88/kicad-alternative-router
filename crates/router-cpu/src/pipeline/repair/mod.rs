pub(crate) mod evict_memo;
pub(crate) mod fallback;
pub(crate) mod pass1;
pub(crate) mod pass2;
pub(crate) mod probe;
mod schedule;

use crate::config::RouterConfig;
use crate::escape::SiteShield;
use crate::phase6::Phase6Stats;
use crate::pipeline::ripup::stamp_xtalk;
use crate::transaction::CopperState;
use crate::types::AStarScratch;
use crate::types::CommittedTask;
use crate::types::GridPath;
use crate::types::RouteTask;
use crate::types::TapPort;
use drc_check::DrcEngine;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::RoutingGrid;
use grid_core::SegmentIR;
use grid_core::ViaIR;
use std::time::Instant;

const FIRST_STALL_ROUND: usize = 13;

pub(crate) struct RepairArgs<'a, 'd> {
    pub(crate) board: &'d BoardIR,
    pub(crate) grid: &'a mut RoutingGrid,
    pub(crate) drc: &'a mut DrcEngine<'d>,
    pub(crate) tasks: &'a mut Vec<RouteTask>,
    pub(crate) tap_ports: &'a [Vec<TapPort>],
    pub(crate) cfg: &'a RouterConfig,
    pub(crate) constraints: &'a CompiledConstraints,
    pub(crate) main_scratch: &'a mut AStarScratch,
    pub(crate) pf_paths: &'a [Option<GridPath>],
    pub(crate) dp_segs: Vec<SegmentIR>,
    pub(crate) dp_vias: Vec<ViaIR>,
    pub(crate) via_cost: u32,
    pub(crate) p6_stats: &'a mut Phase6Stats,
}

pub(crate) struct RepairOut {
    pub(crate) committed: Vec<Option<CommittedTask>>,
    pub(crate) seg_to_task: Vec<usize>,
    pub(crate) via_owners: Vec<Vec<usize>>,
    pub(crate) repair_rounds_used: usize,
    pub(crate) t_rep_start: Instant,
}

pub(crate) struct Ctx<'a, 'd> {
    pub(crate) board: &'d BoardIR,
    pub(crate) grid: &'a mut RoutingGrid,
    pub(crate) drc: &'a mut DrcEngine<'d>,
    pub(crate) tasks: &'a mut Vec<RouteTask>,
    pub(crate) tap_ports: &'a [Vec<TapPort>],
    pub(crate) cfg: &'a RouterConfig,
    pub(crate) constraints: &'a CompiledConstraints,
    pub(crate) scratch: &'a mut AStarScratch,
    pub(crate) via_cost: u32,
    pub(crate) p6_stats: &'a mut Phase6Stats,
}

impl Ctx<'_, '_> {
    pub(crate) fn xtalk(&self) -> bool {
        self.cfg.enable_crosstalk_halo
    }
    pub(crate) fn clock(&self, t: Instant) -> f64 {
        self.cfg.phase6.clock_s(t)
    }
}

pub(crate) type Routed = (Vec<SegmentIR>, Vec<ViaIR>, GridPath);

pub(crate) use pass1::route_attempt;

pub(crate) fn run_phase_c(args: RepairArgs<'_, '_>) -> RepairOut {
    use crate::search::smd_pen_for_round;

    let RepairArgs {
        board,
        grid,
        drc,
        tasks,
        tap_ports,
        cfg,
        constraints,
        main_scratch,
        pf_paths,
        dp_segs,
        dp_vias,
        via_cost,
        p6_stats,
    } = args;
    let mut ctx = Ctx {
        board,
        grid,
        drc,
        tasks,
        tap_ports,
        cfg,
        constraints,
        scratch: main_scratch,
        via_cost,
        p6_stats,
    };
    let t_rep_start = Instant::now();
    let repair_budget_s =
        (7.5 + (ctx.tasks.len().saturating_sub(250) as f64 / 150.0) * 4.5).clamp(7.5, 55.0);
    let (min_budget_round, plane_fallback_round, pass2_cap_s, max_blockers) =
        if ctx.tasks.len() >= 1_200 {
            (4usize, 2usize, 12.0f64, 6usize)
        } else if ctx.tasks.len() >= 650 {
            (6, 4, 16.0, 10)
        } else {
            (10, 8, f64::INFINITY, 12)
        };
    let fair = cfg.phase6.fair_pass2;
    let (repair_budget_s, min_budget_round, pass2_cap_s) = if fair {
        let budget =
            (18.0 + (ctx.tasks.len().saturating_sub(250) as f64 / 150.0) * 8.0).clamp(18.0, 58.0);
        let min_r = if ctx.tasks.len() >= 1_200 {
            3usize
        } else if ctx.tasks.len() >= 650 {
            4usize
        } else {
            6usize
        };
        let cap = (budget / (min_r as f64)).clamp(6.0, 12.0);
        (budget, min_r, cap)
    } else {
        (repair_budget_s, min_budget_round, pass2_cap_s)
    };
    ctx.grid.crosstalk_occ.fill(0);
    ctx.grid.crosstalk.clear();
    let xtalk = ctx.xtalk();
    ctx.drc.clear_routes();
    for s in &dp_segs {
        ctx.drc.add_segment(s.clone());
    }
    for v in &dp_vias {
        ctx.drc.add_via(v.clone());
    }
    stamp_xtalk(ctx.grid, ctx.board, ctx.constraints, xtalk, &dp_segs, true);

    let mut state = CopperState {
        committed: vec![None; ctx.tasks.len()],
        seg_to_task: Vec::new(),
        via_owners: Vec::new(),
    };
    let initial_start = fair.then(Instant::now);
    let mut pending = pass1::initial_commit(&mut ctx, &mut state, pf_paths);

    if let Some(start) = initial_start {
        ctx.p6_stats.pass1_ms += ctx.clock(start) * 1000.0;
    }
    let mut schedule = fair.then(|| schedule::Schedule::new(ctx.tasks.len()));
    let mut shield = SiteShield::for_pending(
        ctx.board,
        ctx.grid,
        ctx.tap_ports,
        ctx.tasks,
        &state.committed,
        cfg.phase6.site_shield,
    );

    let max_rounds = cfg.phase6.fixed_rounds.unwrap_or(cfg.max_repair_rounds);
    let mut repair_rounds_used = 0usize;
    let mut memo = evict_memo::EvictMemo::new(fair);
    for round in 0..max_rounds {
        if pending.is_empty() {
            break;
        }
        if round >= min_budget_round && ctx.clock(t_rep_start) > repair_budget_s {
            break;
        }
        repair_rounds_used = round + 1;
        let current_pending = std::mem::take(&mut pending);
        let cur_plane_mult = if round < 4 {
            cfg.plane_layer_mult.max(4)
        } else if round < 8 {
            4
        } else {
            2
        };
        let cur_smd_pen = smd_pen_for_round(cfg.allow_via_in_pad, round);
        let margin_shrink_nm = if round >= 4 && !cfg.phase6.stamps().margins {
            ctx.grid.pitch_nm / 3
        } else {
            0
        };
        let attempted = if fair || cfg.phase6.access_evict {
            current_pending.clone()
        } else {
            Vec::new()
        };
        let pass1_start = fair.then(Instant::now);
        let saved = (ctx.scratch.strict_boundary, ctx.scratch.exact_stamps);
        let local = cfg.phase6.final_masks && round + 1 == max_rounds.min(FIRST_STALL_ROUND);
        if local {
            ctx.p6_stats.final_mask_pending = current_pending.len();
            ctx.scratch.strict_boundary = true;
            ctx.scratch.exact_stamps = true;
        }
        let (mut next_pending, mut made_progress) = pass1::attempt_round(
            &mut ctx,
            &mut state,
            &mut shield,
            current_pending,
            round,
            cur_plane_mult,
            cur_smd_pen,
            if local { 0 } else { margin_shrink_nm },
            min_budget_round,
            repair_budget_s,
            t_rep_start,
        );
        (ctx.scratch.strict_boundary, ctx.scratch.exact_stamps) = saved;
        if let Some(start) = pass1_start {
            ctx.p6_stats.pass1_ms += ctx.clock(start) * 1000.0;
        }
        for tid in attempted {
            let areas = evict_memo::copper_areas(ctx.drc, &state, tid);
            if !areas.is_empty() {
                memo.touch(areas);
            }
        }

        fallback::convert_stalled_plane_drops(
            ctx.board,
            ctx.drc,
            ctx.tasks,
            ctx.cfg,
            &next_pending,
            round == plane_fallback_round,
        );
        if round == plane_fallback_round {
            memo.forget_plans();
        }

        if !next_pending.is_empty()
            && round >= min_budget_round
            && ctx.clock(t_rep_start) > repair_budget_s
        {
            break;
        }

        if !next_pending.is_empty() {
            let taken = std::mem::take(&mut next_pending);
            let (still, prog) = pass2::run_pass2(
                &mut ctx,
                &mut state,
                &mut memo,
                &mut shield,
                taken,
                schedule.as_mut(),
                &pass2::Pass2Params {
                    round,
                    plane_mult: cur_plane_mult,
                    smd_pen: cur_smd_pen,
                    min_budget_round,
                    repair_budget_s,
                    t_rep_start,
                    pass2_cap_s,
                    max_blockers,
                },
            );
            next_pending = still;
            made_progress |= prog;
        }

        pending = next_pending;
        if !made_progress && round + 1 >= FIRST_STALL_ROUND {
            break;
        }
    }
    RepairOut {
        committed: state.committed,
        seg_to_task: state.seg_to_task,
        via_owners: state.via_owners,
        repair_rounds_used,
        t_rep_start,
    }
}
