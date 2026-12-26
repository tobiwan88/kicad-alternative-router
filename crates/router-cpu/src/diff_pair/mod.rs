//! Coupled differential-pair centerline A* + parallel offset expansion + matched via pairs.

use drc_check::DrcEngine;
use grid_core::{
    BoardIR, CompiledConstraints, CompiledDiffPair, NetId, PadIR, RoutingGrid, SegmentIR, ViaIR,
};
use serde::{Deserialize, Serialize};
use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashSet};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DiffPairResult {
    pub name: String,
    pub pos_net: String,
    pub neg_net: String,
    pub coupled: bool,
    pub width_um: f64,
    pub gap_um: f64,
    pub pos_len_mm: f64,
    pub neg_len_mm: f64,
    pub skew_mm: f64,
    pub vias_per_leg: usize,
    pub note: Option<String>,
}

type CoupledPairGeometry = (Vec<SegmentIR>, Vec<ViaIR>, Vec<SegmentIR>, Vec<ViaIR>);
mod crossover;
mod endpoints;
mod expand;
mod geometry;
mod report;
mod route;
mod search;
#[cfg(test)]
mod tests;
use std::cell::Cell;
thread_local! {static HS_PAIRS:Cell<bool>=const{Cell::new(false)};}

// Phase A.5 runs synchronously on the arm's worker, before parallel batch routing.
pub(crate) fn with_hs_pairs<T>(enabled: bool, run: impl FnOnce() -> T) -> T {
    struct Restore(bool);
    impl Drop for Restore {
        fn drop(&mut self) {
            HS_PAIRS.set(self.0)
        }
    }
    let _guard = Restore(HS_PAIRS.replace(enabled));
    run()
}

pub(crate) fn refresh(
    board: &BoardIR,
    constraints: &CompiledConstraints,
    result: &mut crate::RouteResult,
) {
    for (dp, r) in constraints
        .diff_pairs
        .iter()
        .zip(&mut result.constraint_report.diff_pairs)
    {
        let (mut measured, fraction) = report::measure(
            board,
            dp,
            board.fixed_segments.iter().chain(&result.segments),
            board.fixed_vias.iter().chain(&result.vias),
        );
        measured.coupled &= r.coupled;
        measured.note = r
            .note
            .take()
            .map(|note| format!("{note} (coupled {:.1}%)", fraction * 100.));
        *r = measured;
    }
}

pub fn route_diff_pairs(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    constraints: &CompiledConstraints,
    already_connected: impl Fn(NetId, usize, usize) -> bool,
    via_cost: u32,
) -> (Vec<DiffPairResult>, Vec<(NetId, usize, usize)>) {
    let hs = HS_PAIRS.get();
    let mut router = route::Router {
        board,
        grid,
        drc,
        constraints,
        via_cost,
        occupied: HashSet::new(),
    };
    let mut results = vec![];
    let mut joined = vec![];
    for dp in &constraints.diff_pairs {
        let hops = endpoints::hops(board, dp, hs);
        let mut note = hops
            .is_empty()
            .then(|| "endpoints not matched as 2-pin diff-pair".to_string());
        let mut routed = false;
        for choices in hops {
            let mut failure = "one leg already routed in fixed copper".to_string();
            let mut success = false;
            'search: for cross in [false, true].into_iter().take(if hs { 2 } else { 1 }) {
                for &(p, n, q, m) in &choices {
                    let pc = already_connected(dp.pos_net, p, q);
                    let nc = already_connected(dp.neg_net, n, m);
                    if pc != nc {
                        continue;
                    }
                    if !pc {
                        if let Err(err) = router.attempt(dp, (p, n, q, m), hs, cross) {
                            failure = err;
                            continue;
                        }
                        routed = true;
                    }
                    joined.extend([(dp.pos_net, p, q), (dp.neg_net, n, m)]);
                    success = true;
                    break 'search;
                }
            }
            if !success {
                note = Some(format!("fell back to uncoupled routing: {failure}"))
            }
        }
        let (mut r, _) = report::measure(
            board,
            dp,
            router.drc.segs.iter().flatten(),
            router.drc.vias.iter().flatten(),
        );
        r.coupled &= note.is_none();
        r.note = note;
        if r.note.is_none() && !routed {
            r.note = Some(
                if r.coupled {
                    "preserved from fixed copper"
                } else {
                    "preserved from fixed copper (not coupled)"
                }
                .into(),
            )
        }
        if !hs && routed {
            r.coupled = true
        }
        results.push(r)
    }
    (results, joined)
}
