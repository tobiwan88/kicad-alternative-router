use grid_core::{BoardIR, CompiledLengthGroup, NetId};
use std::collections::{BTreeMap, BTreeSet};

pub(super) const EPS_PS: f64 = 1e-6;

pub(super) type Delays = BTreeMap<NetId, f64>;

/// One skew rule restricted to the routed nets it governs.
#[derive(Debug, Clone)]
pub(super) struct SkewGroup {
    pub ids: Vec<NetId>,
    pub tol_ps: f64,
    pub target_ps: Option<f64>,
    pub wildcard_exempt: Vec<NetId>,
}

impl SkewGroup {
    pub(super) fn spread(&self, d: &Delays, repl: Option<(NetId, f64)>) -> f64 {
        let values = self.ids.iter().map(|id| match repl {
            Some((n, x)) if n == *id => x,
            _ => d[id],
        });
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for v in values.chain(self.target_ps) {
            lo = lo.min(v);
            hi = hi.max(v);
        }
        (hi - lo).max(0.0)
    }

    fn longest(&self, d: &Delays) -> f64 {
        self.ids
            .iter()
            .map(|id| d[id])
            .chain(self.target_ps)
            .fold(0.0, f64::max)
    }
}

/// Delay range in which a net satisfies every group it belongs to.
#[derive(Debug, Clone, Copy)]
pub(super) struct Window {
    pub min_ps: f64,
    pub aim_ps: f64,
    pub max_ps: f64,
}

fn pair_stem<'a>(a: &'a str, b: &str) -> Option<&'a str> {
    [("P", "N"), ("+", "-"), ("P", "M")]
        .iter()
        .find_map(|(p, n)| {
            let stem = a.strip_suffix(p)?;
            (b.strip_suffix(n) == Some(stem)).then_some(stem)
        })
}

/// The P/N pair of a `STEM*` pair-skew rule, if every member shares the pair's stem.
fn wildcard_pair(board: &BoardIR, ids: &[NetId]) -> Option<[NetId; 2]> {
    let name = |id: NetId| board.net(id).name.as_str();
    let mut pairs = ids.iter().flat_map(|&p| {
        ids.iter()
            .filter_map(move |&n| pair_stem(name(p), name(n)).map(|stem| (stem, [p, n])))
    });
    let (stem, pair) = pairs.next()?;
    (pairs.next().is_none() && ids.iter().all(|&id| name(id).starts_with(stem))).then_some(pair)
}

/// Drop open nets, and nets a `SCK*`-style pair rule catches by name only (`SCKE0`) when a
/// looser group also covers them; KiCad judges those by the looser rule.
pub(super) fn governed_groups(
    board: &BoardIR,
    groups: &[CompiledLengthGroup],
    routed: &BTreeSet<NetId>,
    to_ps: impl Fn(i64) -> f64,
) -> Vec<SkewGroup> {
    let tol: Vec<f64> = groups.iter().map(|g| to_ps(g.max_skew_nm)).collect();
    groups
        .iter()
        .enumerate()
        .map(|(gi, g)| {
            let pair = wildcard_pair(board, &g.net_ids);
            let looser_covers = |id: NetId| {
                groups
                    .iter()
                    .zip(&tol)
                    .any(|(o, &t)| t > tol[gi] + EPS_PS && o.net_ids.contains(&id))
            };
            let wildcard_exempt: Vec<NetId> = g
                .net_ids
                .iter()
                .copied()
                .filter(|&id| pair.is_some_and(|p| !p.contains(&id)) && looser_covers(id))
                .collect();
            let ids: BTreeSet<NetId> = g
                .net_ids
                .iter()
                .copied()
                .filter(|id| routed.contains(id))
                .filter(|&id| pair.is_none_or(|p| p.contains(&id) || !looser_covers(id)))
                .collect();
            SkewGroup {
                ids: ids.into_iter().collect(),
                tol_ps: tol[gi],
                target_ps: g.target_nm.map(&to_ps),
                wildcard_exempt,
            }
        })
        .collect()
}

/// Smallest delays reachable by lengthening unpinned nets that satisfy all groups.
fn least_delays(groups: &[&SkewGroup], d: &Delays, pinned: &BTreeSet<NetId>) -> Delays {
    let mut lo = d.clone();
    loop {
        let mut changed = false;
        for g in groups {
            let need = g.longest(&lo) - g.tol_ps;
            for id in g.ids.iter().filter(|id| !pinned.contains(id)) {
                if lo[id] < need - EPS_PS {
                    lo.insert(*id, need);
                    changed = true;
                }
            }
        }
        if !changed {
            return lo;
        }
    }
}

/// Largest delays that raise no group's maximum and keep every group within tolerance.
fn greatest_delays(
    groups: &[&SkewGroup],
    lo: &Delays,
    d: &Delays,
    pinned: &BTreeSet<NetId>,
) -> Delays {
    let mut hi = d.clone();
    for g in groups {
        let cap = g.longest(lo);
        for id in g.ids.iter().filter(|id| !pinned.contains(id)) {
            hi.insert(*id, hi[id].max(cap));
        }
    }
    loop {
        let mut changed = false;
        for g in groups {
            // Nets already beyond repair must not drag the rest of the group down.
            let reachable = g.longest(lo) - g.tol_ps - EPS_PS;
            let shortest = g
                .ids
                .iter()
                .map(|id| hi[id])
                .filter(|&v| v >= reachable)
                .fold(f64::INFINITY, f64::min);
            for id in g.ids.iter().filter(|id| !pinned.contains(id)) {
                if hi[id] > shortest + g.tol_ps + EPS_PS {
                    hi.insert(*id, shortest + g.tol_ps);
                    changed = true;
                }
            }
        }
        if !changed {
            return hi;
        }
    }
}

pub(super) fn window(
    groups: &[&SkewGroup],
    d: &Delays,
    pinned: &BTreeSet<NetId>,
    net: NetId,
) -> Window {
    let lo = least_delays(groups, d, pinned);
    let hi = greatest_delays(groups, &lo, d, pinned);
    let min_ps = lo[&net];
    let max_ps = hi[&net].max(min_ps);
    let tightest = groups
        .iter()
        .filter(|g| g.ids.contains(&net))
        .map(|g| g.tol_ps)
        .fold(f64::INFINITY, f64::min);
    Window {
        min_ps,
        aim_ps: min_ps + (max_ps - min_ps).min(tightest) / 2.0,
        max_ps,
    }
}
