//! Phase D length matching in stackup picoseconds (`dru_hs` without `tuning_delay`).
use super::delay::net_delay_ps;
use super::extend::{extend_net, AmpFit, DelayGoal};
use super::normalize::net_lengths_nm;
use super::reroute::reroute_leader;
use super::{length_entries, round_mm, LengthMatchResult};
use drc_check::edit::DrcTxn;
use drc_check::DrcEngine;
use grid_core::{BoardIR, CompiledLengthGroup, DelayTable, NetId};
use std::collections::HashMap;

fn spread(d: &HashMap<NetId, f64>, ids: &[NetId], repl: Option<(NetId, f64)>) -> f64 {
    let v = |id: &NetId| match repl {
        Some((n, x)) if n == *id => x,
        _ => d.get(id).copied().unwrap_or(0.0),
    };
    let mx = ids.iter().map(v).reduce(f64::max).unwrap_or(0.0);
    let mn = ids.iter().map(v).reduce(f64::min).unwrap_or(0.0);
    (mx - mn).max(0.0)
}

pub(super) fn apply(
    board: &BoardIR,
    drc: &mut DrcEngine,
    groups: &[CompiledLengthGroup],
) -> Vec<LengthMatchResult> {
    let table = DelayTable::from_board(board);
    let rlayer = board
        .layers
        .iter()
        .position(|l| !l.is_power_plane)
        .unwrap_or(0);
    groups
        .iter()
        .map(|g| match_group(board, drc, &table, rlayer, g))
        .collect()
}

fn match_group(
    board: &BoardIR,
    drc: &mut DrcEngine,
    table: &DelayTable,
    rlayer: usize,
    g: &CompiledLengthGroup,
) -> LengthMatchResult {
    let tol = table.length_nm_to_ps(rlayer, g.max_skew_nm);
    let ids = &g.net_ids;
    let lens0 = net_lengths_nm(drc);
    let mut d: HashMap<NetId, f64> = ids
        .iter()
        .map(|&id| (id, net_delay_ps(board, drc, table, id)))
        .collect();
    let mut bumps: HashMap<NetId, usize> = HashMap::new();
    if let Some(&leader) = ids.iter().max_by(|a, b| d[*a].total_cmp(&d[*b])) {
        let before = spread(&d, ids, None);
        let score = |gain: f64| {
            let after = spread(&d, ids, Some((leader, d[&leader] - gain)));
            (after < before - 1e-9).then_some(before - after)
        };
        if before > tol
            && board.net(leader).pad_ids.len() == 2
            && reroute_leader(board, drc, table, leader, score)
        {
            d.insert(leader, net_delay_ps(board, drc, table, leader));
        }
        let longest = ids.iter().map(|id| d[id]).fold(0.0f64, f64::max);
        let goal = DelayGoal {
            target_ps: g
                .target_nm
                .map(|t| table.length_nm_to_ps(rlayer, t))
                .unwrap_or(longest)
                .max(longest),
            slack_ps: tol,
            over_ps: tol * 0.9,
            fit: AmpFit::Scaled,
        };
        let mut txn = DrcTxn::begin(drc);
        for &nid in ids {
            let (delay_ps, added) = extend_net(board, &mut txn, table, nid, d[&nid], &goal);
            d.insert(nid, delay_ps);
            if added > 0 {
                *bumps.entry(nid).or_insert(0) += added;
            }
        }
        txn.commit();
    }
    let nets = length_entries(board, ids, &lens0, &net_lengths_nm(drc), &bumps);
    let shortest = nets
        .iter()
        .map(|n| n.final_mm)
        .fold(f64::INFINITY, f64::min);
    let longest = nets.iter().map(|n| n.final_mm).fold(0.0f64, f64::max);
    let longest_ps = d.values().copied().fold(0.0, f64::max);
    LengthMatchResult {
        group_name: g.name.clone(),
        target_mm: round_mm(table.ps_to_nm(rlayer, longest_ps) as f64),
        max_skew_mm: round_mm(g.max_skew_nm as f64),
        achieved_skew_mm: ((longest - shortest).max(0.0) * 1000.0).round() / 1000.0,
        met: !nets.is_empty()
            && nets.iter().all(|n| n.final_mm > 0.0)
            && spread(&d, ids, None) <= tol + 1e-9,
        nets,
    }
}
