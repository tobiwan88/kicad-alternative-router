mod axial;
pub(crate) use axial::horizontal;
#[cfg(test)]
mod axial_rank_tests;
#[cfg(test)]
mod axial_tests;
mod cage;
pub(super) mod early;
mod escape_diag;
pub(crate) mod escape_repair;
#[cfg(test)]
mod escape_repair_tests;
#[cfg(test)]
mod escape_repair_v2_tests;
#[cfg(test)]
mod escape_repair_v3_tests;
mod escape_step;
mod escape_tx;
mod joint;
pub(crate) mod mask;
mod probe;
mod roi;
pub(crate) mod route;
mod shift;
use crate::{
    config::RouterConfig,
    geometry::connectivity::{ContactMode, NetPartition},
    types::{RouteTask, TaskGoal},
};
use drc_check::DrcEngine;
use grid_core::{BoardIR, CompiledConstraints};
use std::collections::BTreeMap;

pub(super) struct Retry<'a> {
    pub board: &'a BoardIR,
    pub cfg: &'a RouterConfig,
    pub constraints: &'a CompiledConstraints,
    pub via_cost: u32,
}

impl Retry<'_> {
    pub(super) fn local_ctx(&self) -> route::LocalRouteCtx<'_> {
        route::LocalRouteCtx {
            board: self.board,
            cfg: self.cfg,
            constraints: self.constraints,
            via_cost: self.via_cost,
            main: None,
        }
    }

    fn eligible(
        &self,
        d: &DrcEngine,
        n: grid_core::NetId,
        protected: &std::collections::HashSet<grid_core::NetId>,
    ) -> bool {
        let b = self.board;
        let net = b.net(n);
        !(net.pad_ids.len() != 2
            || protected.contains(&n)
            || b.planes.iter().any(|p| p.net_id == n)
            || d.segs.iter().flatten().any(|s| s.net_id == n)
            || d.vias.iter().flatten().any(|v| v.net_id == n)
            || NetPartition::of(b, d, n, ContactMode::Exact).len() != 2)
    }
    pub fn run(
        &self,
        d: &mut DrcEngine,
        tasks: &[RouteTask],
        report: &mut BTreeMap<String, String>,
    ) -> Vec<usize> {
        let mut recovered = Vec::new();
        let mut protected = crate::window_opt::protected_nets(self.constraints);
        protected.extend(crate::window_opt::inferred_sensitive(self.board));
        for (tid, task) in tasks.iter().enumerate() {
            let n = task.net_id;
            let TaskGoal::Pad(dst) = task.goal else {
                continue;
            };
            if !self.eligible(d, n, &protected) {
                continue;
            }
            if report.len() >= 8 {
                break;
            }
            let mut attempts = Vec::new();
            let mut finest = None;
            for pitch in [75_000, 50_000] {
                let mut status = String::new();
                let result = self.route(d, task, dst, pitch, &mut status);
                if !status.is_empty() {
                    finest = Some(pitch);
                }
                attempts.push(format!(
                    "{pitch}nm {status} {}",
                    result.err().unwrap_or("connected")
                ));
                if result.is_ok() {
                    recovered.push(tid);
                    break;
                }
            }
            if recovered.last() != Some(&tid) {
                let reverse = RouteTask {
                    src_pad_id: dst,
                    goal: TaskGoal::Pad(task.src_pad_id),
                    ..task.clone()
                };
                for pitch in [75_000, 100_000] {
                    let mut status = String::new();
                    let result = self.route(d, &reverse, task.src_pad_id, pitch, &mut status);
                    if !status.is_empty() && finest.is_none() {
                        finest = Some(pitch);
                    }
                    attempts.push(format!(
                        "reverse{pitch}nm {status} {}",
                        result.err().unwrap_or("connected")
                    ));
                    if result.is_ok() {
                        recovered.push(tid);
                        break;
                    }
                }
            }
            if let Some(pitch) = finest.filter(|_| recovered.last() != Some(&tid)) {
                let mut stats = [0; 5];
                let (tries, ok) = self.shift(d, task, dst, &protected, pitch, &mut stats);
                if ok {
                    recovered.push(tid);
                }
                attempts.push(format!("sites/attached/via/trace/partition={stats:?} shift_attempts={tries} connected={ok}"));
            }
            if self.cfg.phase6.trace_thermals && recovered.last() != Some(&tid) {
                attempts.extend(self.probe(d, task, dst));
            }
            report.insert(self.board.net(n).name.clone(), attempts.join(", "));
        }
        recovered
    }

    fn route(
        &self,
        d: &mut DrcEngine,
        t: &RouteTask,
        dst: usize,
        pitch: i64,
        status: &mut String,
    ) -> Result<(), &'static str> {
        self.route_traced(d, t, dst, pitch, status, None)
    }

    fn route_traced(
        &self,
        d: &mut DrcEngine,
        t: &RouteTask,
        dst: usize,
        pitch: i64,
        status: &mut String,
        trace: Option<&mut Option<crate::plane::trial::Trial>>,
    ) -> Result<(), &'static str> {
        let ctx = self.local_ctx();
        let (segments, vias) =
            route::search_local_roi(&ctx, d, t, dst, pitch, !self.cfg.allow_via_in_pad, status)?;
        let cand = route::CommitCandidate {
            net_id: t.net_id,
            pitch,
            segments,
            vias,
        };
        route::commit_traced(&ctx, d, cand, status, trace)
    }
}

#[test]
fn joins_only_empty_unprotected_pad_pairs() {
    use crate::{
        escape::tests::{ball_grid, board},
        tasks::{build_fixed_connectivity, build_tasks},
    };
    let mut pads = ball_grid(2, 4_000_000, 250_000);
    pads.truncate(2);
    pads[1].net_id = 1;
    let mut b = board(2, (500_000, 250_000), pads);
    for sensitive in [true, false] {
        b.nets[0].name = if sensitive { "MCLK" } else { "signal" }.to_owned();
        let c = CompiledConstraints::empty(&b);
        let (tasks, ..) = build_tasks(&b, &build_fixed_connectivity(&b), &[]);
        let mut d = DrcEngine::new(&b);
        let retry = Retry {
            board: &b,
            cfg: &RouterConfig::default(),
            constraints: &c,
            via_cost: 500,
        };
        let mut report = BTreeMap::new();
        let recovered = retry.run(&mut d, &tasks, &mut report);
        assert_eq!(recovered.len(), usize::from(!sensitive), "{report:?}");
        assert_eq!(report.is_empty(), sensitive);
        assert_eq!(
            NetPartition::of(&b, &d, 1, ContactMode::Exact).len(),
            if sensitive { 2 } else { 1 },
            "{report:?}"
        );
        report.clear();
        retry.run(&mut d, &tasks, &mut report);
        assert!(report.is_empty());
    }
}
