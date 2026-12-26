//! Phase D length matching under the KiCad tuning-profile delay model (`tuning_delay`).
use super::delay::net_delay_ps;
use super::extend::{extend_net, AmpFit, DelayGoal};
use super::joint::{governed_groups, window, Delays, SkewGroup, EPS_PS};
use super::normalize::net_lengths_nm;
use super::reroute::reroute_leader;
use super::{length_entries, round_mm, LengthMatchResult};
use crate::geometry::connectivity::partition::{ContactMode, NetPartition};
use drc_check::edit::DrcTxn;
use drc_check::DrcEngine;
use grid_core::{BoardIR, CompiledLengthGroup, DelayTable, NetId};
use std::collections::{BTreeMap, BTreeSet, HashMap};

const MAX_LEADER_REROUTES: usize = 16;

struct Matcher<'a> {
    board: &'a BoardIR,
    tables: BTreeMap<NetId, DelayTable>,
    groups: Vec<SkewGroup>,
    delays: Delays,
    tuned: BTreeSet<NetId>,
}

fn is_routed(board: &BoardIR, drc: &DrcEngine, net: NetId) -> bool {
    let has_copper = drc.segs.iter().flatten().any(|s| s.net_id == net)
        || drc.vias.iter().flatten().any(|v| v.net_id == net);
    has_copper && NetPartition::of(board, drc, net, ContactMode::Exact).len() <= 1
}

pub(super) fn apply(
    board: &BoardIR,
    drc: &mut DrcEngine,
    groups: &[CompiledLengthGroup],
) -> Vec<LengthMatchResult> {
    // `max_skew_nm` was derived from the rule's picoseconds with this table and layer.
    let reference = DelayTable::from_board(board);
    let rlayer = board
        .layers
        .iter()
        .position(|l| !l.is_power_plane)
        .unwrap_or(0);
    let to_ps = |nm: i64| reference.length_nm_to_ps(rlayer, nm);
    let to_mm = |ps: f64| round_mm(reference.ps_to_nm(rlayer, ps) as f64);

    let routed: BTreeSet<NetId> = groups
        .iter()
        .flat_map(|g| g.net_ids.iter().copied())
        .collect::<BTreeSet<_>>()
        .into_iter()
        .filter(|&id| is_routed(board, drc, id))
        .collect();
    let tables: BTreeMap<NetId, DelayTable> = routed
        .iter()
        .map(|&id| (id, DelayTable::for_net(board, id)))
        .collect();
    let mut m = Matcher {
        board,
        groups: governed_groups(board, groups, &routed, to_ps),
        delays: tables
            .iter()
            .map(|(&id, t)| (id, net_delay_ps(board, drc, t, id)))
            .collect(),
        tables,
        tuned: BTreeSet::new(),
    };
    let lens0 = net_lengths_nm(drc);
    let mut order: Vec<usize> = (0..groups.len()).collect();
    order.sort_by(|&a, &b| m.groups[a].tol_ps.total_cmp(&m.groups[b].tol_ps));
    for &gi in &order {
        m.shorten_leaders(drc, gi);
    }
    let mut bumps: Vec<HashMap<NetId, usize>> = vec![HashMap::new(); groups.len()];
    for &gi in &order {
        bumps[gi] = m.tune_group(drc, gi);
    }

    let lens1 = net_lengths_nm(drc);
    groups
        .iter()
        .zip(&m.groups)
        .zip(&bumps)
        .map(|((g, sg), added)| {
            let skew_ps = sg.spread(&m.delays, None);
            let longest_ps = sg.ids.iter().map(|id| m.delays[id]).fold(0.0, f64::max);
            LengthMatchResult {
                group_name: g.name.clone(),
                target_mm: to_mm(sg.target_ps.unwrap_or(0.0).max(longest_ps)),
                max_skew_mm: round_mm(g.max_skew_nm as f64),
                achieved_skew_mm: to_mm(skew_ps),
                met: !sg.ids.is_empty()
                    && sg.ids.iter().all(|id| routed.contains(id))
                    && g.net_ids
                        .iter()
                        .all(|id| sg.ids.contains(id) || sg.wildcard_exempt.contains(id))
                    && skew_ps <= sg.tol_ps + EPS_PS,
                nets: length_entries(board, &g.net_ids, &lens0, &lens1, added),
            }
        })
        .collect()
}

impl Matcher<'_> {
    fn shorten_leaders(&mut self, drc: &mut DrcEngine, gi: usize) {
        for _ in 0..MAX_LEADER_REROUTES {
            let g = &self.groups[gi];
            let d = &self.delays;
            let before = g.spread(d, None);
            let Some(&leader) = g.ids.iter().max_by(|a, b| d[*a].total_cmp(&d[*b])) else {
                return;
            };
            if before <= g.tol_ps + EPS_PS || self.board.net(leader).pad_ids.len() != 2 {
                return;
            }
            let score = |gain: f64| {
                let repl = Some((leader, d[&leader] - gain));
                let breaks_other = self.groups.iter().enumerate().any(|(oi, o)| {
                    oi != gi
                        && o.ids.contains(&leader)
                        && o.spread(d, repl) > o.tol_ps.max(o.spread(d, None)) + EPS_PS
                });
                let after = g.spread(d, repl);
                (!breaks_other && after < before - EPS_PS).then_some(before - after)
            };
            let table = &self.tables[&leader];
            if !reroute_leader(self.board, drc, table, leader, score) {
                return;
            }
            let shortened = net_delay_ps(self.board, drc, table, leader);
            self.delays.insert(leader, shortened);
        }
    }

    /// Tune the group's untouched nets once, jointly with every overlapping group. If that
    /// misses this (tighter) group's tolerance, honour only its own rule; never worsen it.
    fn tune_group(&mut self, drc: &mut DrcEngine, gi: usize) -> HashMap<NetId, usize> {
        let g = &self.groups[gi];
        let before = g.spread(&self.delays, None);
        let all: Vec<&SkewGroup> = self.groups.iter().collect();
        let mut limits = vec![g.tol_ps, g.tol_ps.max(before)];
        limits.dedup();
        let mut accepted = HashMap::new();
        'attempts: for limit in limits {
            for scope in [&all[..], &[g]] {
                let mut txn = DrcTxn::begin(drc);
                let (delays, bumps) = self.tune_nets(&mut txn, g, scope);
                if g.spread(&delays, None) <= limit + EPS_PS {
                    txn.commit();
                    self.delays = delays;
                    accepted = bumps;
                    break 'attempts;
                }
            }
        }
        self.tuned.extend(self.groups[gi].ids.iter().copied());
        accepted
    }

    fn tune_nets(
        &self,
        txn: &mut DrcTxn,
        g: &SkewGroup,
        scope: &[&SkewGroup],
    ) -> (Delays, HashMap<NetId, usize>) {
        let mut delays = self.delays.clone();
        let mut pinned = self.tuned.clone();
        let mut bumps = HashMap::new();
        let mut pending: Vec<NetId> = g
            .ids
            .iter()
            .copied()
            .filter(|id| !pinned.contains(id))
            .collect();
        pending.sort_by(|a, b| delays[b].total_cmp(&delays[a]).then(a.cmp(b)));
        for nid in pending {
            let w = window(scope, &delays, &pinned, nid);
            if delays[&nid] < w.min_ps - EPS_PS {
                let goal = DelayGoal {
                    target_ps: w.aim_ps,
                    slack_ps: w.aim_ps - w.min_ps + EPS_PS,
                    over_ps: w.max_ps - w.aim_ps,
                    fit: AmpFit::Bisect,
                };
                let (delay_ps, added) = extend_net(
                    self.board,
                    txn,
                    &self.tables[&nid],
                    nid,
                    delays[&nid],
                    &goal,
                );
                delays.insert(nid, delay_ps);
                if added > 0 {
                    bumps.insert(nid, added);
                }
            }
            pinned.insert(nid);
        }
        (delays, bumps)
    }
}
