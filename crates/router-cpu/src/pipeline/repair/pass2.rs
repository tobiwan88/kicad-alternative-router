use super::evict_memo::copper_areas;
use super::evict_memo::Bbox;
use super::evict_memo::EvictMemo;
use super::probe::find_blocking_tasks;
use super::probe::BlockerProbe;
use super::probe::ProbeParams;
use super::route_attempt;
use super::schedule::Schedule;
use super::Ctx;
use crate::escape::SiteShield;
use crate::phase6::AccessMode;
use crate::search::smd_pen_for_round;
use crate::transaction::min_access_blockers;
use crate::transaction::prefer_freed_ports;
use crate::transaction::CopperState;
use crate::transaction::EvictPlan;
use crate::transaction::RouteTxn;
use crate::types::TapPort;
use crate::types::TaskGoal;
use grid_core::contact::pad_pad_touch;
use grid_core::contact::pad_seg_gap_nm;
use grid_core::contact::pad_via_gap_nm;
use std::time::Instant;

/// From round 5 on, `route_attempt` searches the whole board.
const MAX_FINITE_SLACK_ROUND: usize = 4;

fn pad_is_bare(ctx: &Ctx<'_, '_>, pad_id: usize) -> bool {
    let Some(pad) = ctx.board.pads.get(pad_id) else {
        return true;
    };
    let tol = 1_000.0f64;
    for s in ctx.drc.segs.iter().flatten() {
        if (pad.layer_mask & (1u64 << s.layer_idx)) != 0 && pad_seg_gap_nm(pad, s) <= tol {
            return false;
        }
    }
    for v in ctx.drc.vias.iter().flatten() {
        let nl = ctx.board.num_layers().saturating_sub(1);
        let (lo, hi) = (v.top_layer.min(nl), v.bottom_layer.min(nl));
        let shares = (lo..=hi).any(|l| (pad.layer_mask & (1u64 << l)) != 0);
        if shares && pad_via_gap_nm(pad, v) <= tol {
            return false;
        }
    }
    ctx.board
        .pads
        .iter()
        .filter(|o| o.id != pad_id)
        .all(|o| !(o.net_id != 0 && o.net_id == pad.net_id && pad_pad_touch(pad, o, tol)))
}

fn either_pad_bare(ctx: &Ctx<'_, '_>, tid: usize) -> bool {
    let task = &ctx.tasks[tid];
    if !pad_is_bare(ctx, task.src_pad_id) {
        return match &task.goal {
            TaskGoal::Pad(dst) => pad_is_bare(ctx, *dst),
            TaskGoal::PlaneDrop { .. } => false,
        };
    }
    true
}

/// Per-round bounds that keep evictions from starving ordinary rip-up.
struct EvictBudget {
    max_s: f64,
    max_attempts: usize,
    spent_s: f64,
    attempts: usize,
}

impl EvictBudget {
    fn new(pass2_cap_s: f64, n_pending: usize) -> Self {
        Self {
            max_s: pass2_cap_s * 0.25,
            max_attempts: (n_pending / 4).max(8),
            spent_s: 0.0,
            attempts: 0,
        }
    }

    fn is_spent(&self) -> bool {
        self.spent_s >= self.max_s || self.attempts >= self.max_attempts
    }
}

struct Pass2<'c, 'a, 'd> {
    ctx: &'c mut Ctx<'a, 'd>,
    state: &'c mut CopperState,
    memo: &'c mut EvictMemo,
    shield: &'c mut SiteShield,
    params: &'c Pass2Params,
    shrink_nm: i64,
    start: Instant,
}

impl Pass2<'_, '_, '_> {
    fn spent(&self) -> bool {
        let p = self.params;
        (p.round >= p.min_budget_round && self.ctx.clock(p.t_rep_start) > p.repair_budget_s)
            || self.ctx.clock(self.start) > p.pass2_cap_s
    }

    fn fair_timeout(&self) -> bool {
        self.ctx.cfg.phase6.fair_pass2 && self.spent()
    }

    fn regions(&self, tid: usize, blockers: &[usize]) -> Vec<Bbox> {
        std::iter::once(&tid)
            .chain(blockers)
            .map(|&id| self.ctx.tasks[id].bbox_nm)
            .collect()
    }

    /// Replaces the copper of `remove` with routes for `tid` and then `reroute`,
    /// or leaves everything untouched. `freed_ports` marks an access eviction,
    /// which stays fast and within a finite A* window.
    fn try_txn(
        &mut self,
        tid: usize,
        remove: &[usize],
        reroute: &[usize],
        freed_ports: Option<&[Vec<TapPort>]>,
    ) -> bool {
        let ctx = &mut *self.ctx;
        let (board, cfg, constraints) = (ctx.board, ctx.cfg, ctx.constraints);
        let round = self.params.round;
        let evicting = freed_ports.is_some();
        let max_route_round = if evicting {
            MAX_FINITE_SLACK_ROUND
        } else {
            usize::MAX
        };
        let mut areas: Vec<Bbox> = Vec::new();
        let track = cfg.phase6.access_evict || cfg.phase6.fair_pass2;
        if track {
            areas.extend(
                remove
                    .iter()
                    .flat_map(|&b| copper_areas(ctx.drc, self.state, b)),
            );
        }
        let first = (tid, freed_ports.unwrap_or(ctx.tap_ports), 4);
        let fast_first = evicting || ctx.tasks.len() >= 1_200;
        let rest = reroute.iter().map(|&b| (b, ctx.tap_ports, 3));

        let mut txn = RouteTxn::begin(
            ctx.drc,
            self.state,
            ctx.grid,
            board,
            constraints,
            cfg.enable_crosstalk_halo,
        );
        let sp = txn.savepoint();
        for &b in remove {
            txn.remove_task(b);
        }
        let mut ok = true;
        for (i, (id, ports, ahead)) in std::iter::once(first).chain(rest).enumerate() {
            let (g, e) = txn.parts();
            let route = route_attempt(
                board,
                g,
                e,
                &ctx.tasks[id],
                ports,
                ctx.scratch,
                constraints,
                cfg,
                ctx.via_cost,
                self.params.plane_mult,
                (round + ahead).min(max_route_round),
                round,
                0,
                smd_pen_for_round(cfg.allow_via_in_pad, round + ahead),
                i > 0 || fast_first,
                self.shrink_nm,
                self.shield.active(),
            );
            let Some((segs, vias, gp)) = route else {
                ok = false;
                break;
            };
            txn.commit_task(id, &segs, &vias, gp);
        }
        if !ok {
            txn.rollback_to(sp);
        }
        txn.commit();
        if ok {
            self.shield.release_task(&ctx.tasks[tid]);
        }
        if ok && track {
            for &id in std::iter::once(&tid).chain(reroute) {
                areas.extend(copper_areas(ctx.drc, self.state, id));
            }
            self.memo.touch(areas);
        }
        ok
    }

    /// Frees an access of `tid` by moving at most two tasks out of its way.
    fn try_evict(&mut self, tid: usize, budget: &mut EvictBudget) -> bool {
        let ctx = &mut *self.ctx;
        let plan = min_access_blockers(ctx.drc, self.state, ctx.tasks, ctx.tap_ports, tid, 2);
        let EvictPlan::Blocked(blockers) = plan else {
            return false;
        };
        let regions = self.regions(tid, &blockers);
        if self.memo.has_failed(tid, &blockers, &regions) {
            return false;
        }
        let ctx = &mut *self.ctx;
        ctx.p6_stats.evict_tried += 1;
        budget.attempts += 1;
        let task = &ctx.tasks[tid];
        let ports = prefer_freed_ports(ctx.drc, self.state, ctx.tap_ports, task, &blockers);
        let ok = self.try_txn(tid, &blockers, &blockers, Some(&ports));
        if ok {
            self.ctx.p6_stats.evict_ok += 1;
        } else {
            self.memo.record_failure(tid, &blockers, &regions);
        }
        ok
    }

    fn try_ripup(&mut self, tid: usize, probe: &ProbeParams) -> bool {
        let soft = self.ctx.cfg.phase6.soft_probe;
        let blockers = match find_blocking_tasks(self.ctx, self.state, tid, probe) {
            BlockerProbe::StaticBlocked => {
                self.ctx.p6_stats.p2_static_blocked += 1;
                return false;
            }
            BlockerProbe::CapHit => {
                self.ctx.p6_stats.p2_capped += 1;
                self.ctx.p6_stats.p2_cap_hit += 1;
                return false;
            }
            BlockerProbe::NoPath => {
                self.ctx.p6_stats.p2_capped += 1;
                self.ctx.p6_stats.p2_no_path += 1;
                return false;
            }
            // Only the soft probe sees live copper, so only its empty set is a clear path.
            BlockerProbe::Blockers(b) if b.is_empty() && !soft => {
                self.ctx.p6_stats.p2_capped += 1;
                return false;
            }
            BlockerProbe::Blockers(b) if b.len() > self.params.max_blockers => {
                self.ctx.p6_stats.p2_over_limit += 1;
                return false;
            }
            BlockerProbe::Blockers(b) => b,
        };

        let regions = self
            .ctx
            .cfg
            .phase6
            .fair_pass2
            .then(|| self.regions(tid, &blockers));
        if let Some(areas) = &regions {
            if self.memo.failed_ripup(tid, &blockers, areas) {
                return false;
            }
        }

        let mut reversed = blockers.clone();
        reversed.reverse();
        let mut candidates = vec![blockers.clone(), reversed];
        if blockers.len() <= 4 {
            let mut shortest_first = blockers.clone();
            shortest_first.sort_by_key(|&b| (self.ctx.tasks[b].est_dist_nm, b));
            candidates.push(shortest_first);
        }
        let mut orderings: Vec<Vec<usize>> = Vec::new();
        for o in candidates {
            if !orderings.contains(&o) {
                orderings.push(o);
            }
        }
        for ordering in orderings {
            if self.fair_timeout() {
                return false;
            }
            if self.try_txn(tid, &blockers, &ordering, None) {
                return true;
            }
        }
        if let Some(areas) = regions {
            self.memo.record_ripup_failure(tid, &blockers, &areas);
        }
        false
    }
}

pub(crate) struct Pass2Params {
    pub(crate) round: usize,
    pub(crate) plane_mult: u32,
    pub(crate) smd_pen: u32,
    pub(crate) min_budget_round: usize,
    pub(crate) repair_budget_s: f64,
    pub(crate) t_rep_start: Instant,
    pub(crate) pass2_cap_s: f64,
    pub(crate) max_blockers: usize,
}

pub(super) fn run_pass2(
    ctx: &mut Ctx<'_, '_>,
    state: &mut CopperState,
    memo: &mut EvictMemo,
    shield: &mut SiteShield,
    mut next_pending: Vec<usize>,
    mut schedule: Option<&mut Schedule>,
    params: &Pass2Params,
) -> (Vec<usize>, bool) {
    let shrink_nm = ctx.grid.pitch_nm / 3;
    let probe = ProbeParams {
        plane_mult: params.plane_mult,
        slack_nm: if params.round >= 6 {
            14_000_000
        } else {
            10_000_000
        },
        smd_pen: params.smd_pen,
        shrink_nm,
    };
    let evict_enabled = ctx.cfg.phase6.access_evict && ctx.cfg.phase6.access != AccessMode::Off;
    let mut budget = EvictBudget::new(params.pass2_cap_s, next_pending.len());
    let mut pass = Pass2 {
        ctx,
        state,
        memo,
        shield,
        params,
        shrink_nm,
        start: Instant::now(),
    };
    let is_plane = |goal: &TaskGoal| matches!(goal, TaskGoal::PlaneDrop { .. });
    if let Some(queue) = &schedule {
        queue.order(&mut next_pending, |id| is_plane(&pass.ctx.tasks[id].goal));
    }
    let mut still_pending = Vec::new();
    let mut made_progress = false;
    for (slot, tid) in next_pending.into_iter().enumerate() {
        if pass.spent() {
            pass.ctx.p6_stats.p2_budget_skipped += 1;
            still_pending.push(tid);
            continue;
        }
        if let Some(queue) = &mut schedule {
            queue.tried(tid, slot, is_plane(&pass.ctx.tasks[tid].goal));
        }
        let mut routed = false;
        if evict_enabled && !budget.is_spent() {
            let t_evict = Instant::now();
            routed = either_pad_bare(pass.ctx, tid) && pass.try_evict(tid, &mut budget);
            budget.spent_s += pass.ctx.clock(t_evict);
        }
        if routed || (!pass.fair_timeout() && pass.try_ripup(tid, &probe)) {
            made_progress = true;
        } else {
            still_pending.push(tid);
        }
    }
    pass.ctx.p6_stats.pass2_ms += pass.ctx.clock(pass.start) * 1000.0;
    pass.ctx.p6_stats.evict_ms += budget.spent_s * 1000.0;
    (still_pending, made_progress)
}
