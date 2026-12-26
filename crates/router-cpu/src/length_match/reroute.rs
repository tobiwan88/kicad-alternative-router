use super::meander::chain_same_net_clear;
use super::seg_len_nm;
use crate::geometry::connectivity::partition::{ContactMode, NetPartition};
use drc_check::edit::DrcTxn;
use drc_check::DrcEngine;
use grid_core::{BoardIR, DelayTable, NetId, SegmentIR};

const MAX_TRIALS: usize = 24;

fn short_candidates(p: (i64, i64), q: (i64, i64)) -> Vec<Vec<(i64, i64)>> {
    let (dx, dy) = (q.0 - p.0, q.1 - p.1);
    let mut out = vec![vec![p, q], vec![p, (q.0, p.1), q], vec![p, (p.0, q.1), q]];
    if dx != 0 && dy != 0 {
        let (m, n) = if dx.abs() >= dy.abs() {
            let a = (dx.abs() - dy.abs()) / 2 * dx.signum();
            ((p.0 + a, p.1), (q.0 - a, q.1))
        } else {
            let a = (dy.abs() - dx.abs()) / 2 * dy.signum();
            ((p.0, p.1 + a), (q.0, q.1 - a))
        };
        out.push(vec![p, m, n, q]);
    }
    out
}

/// Replace one 2–4 segment detour of `leader` by a shorter legal path. `score` maps the
/// delay removed to the skew improvement, or `None` when the change is not acceptable.
pub(super) fn reroute_leader(
    board: &BoardIR,
    drc: &mut DrcEngine,
    table: &DelayTable,
    leader: NetId,
    score: impl Fn(f64) -> Option<f64>,
) -> bool {
    let sids: Vec<usize> = (drc.fixed_seg_count..drc.segs.len())
        .filter(|&sid| drc.segs[sid].as_ref().is_some_and(|s| s.net_id == leader))
        .collect();
    let clr_nm = board.pair_clearance_nm(leader, leader).max(150_000);
    let mut cands: Vec<(f64, Vec<usize>, Vec<SegmentIR>)> = Vec::new();
    for wlen in 2..=4usize {
        for win in sids.windows(wlen) {
            let segs: Vec<SegmentIR> = win
                .iter()
                .filter_map(|&sid| drc.segs[sid].clone())
                .collect();
            if !segs.iter().all(|s| s.layer_idx == segs[0].layer_idx)
                || !segs
                    .windows(2)
                    .all(|w| (w[0].bx_nm, w[0].by_nm) == (w[1].ax_nm, w[1].ay_nm))
            {
                continue;
            }
            let old_len: f64 = segs.iter().map(seg_len_nm).sum();
            let (p, q) = (
                (segs[0].ax_nm, segs[0].ay_nm),
                (segs[segs.len() - 1].bx_nm, segs[segs.len() - 1].by_nm),
            );
            for poly in short_candidates(p, q) {
                let chain: Vec<SegmentIR> = poly
                    .windows(2)
                    .filter(|w| w[0] != w[1])
                    .map(|w| SegmentIR {
                        ax_nm: w[0].0,
                        ay_nm: w[0].1,
                        bx_nm: w[1].0,
                        by_nm: w[1].1,
                        ..segs[0].clone()
                    })
                    .collect();
                let new_len: f64 = chain.iter().map(seg_len_nm).sum();
                if chain.is_empty() || new_len >= old_len - 50_000.0 {
                    continue;
                }
                let gain =
                    table.segment_delay_ps(segs[0].layer_idx, (old_len - new_len).round() as i64);
                if gain <= 0.0 {
                    continue;
                }
                if let Some(improvement) = score(gain) {
                    cands.push((improvement, win.to_vec(), chain));
                }
            }
        }
    }
    cands.sort_by(|a, b| b.0.total_cmp(&a.0));
    for (_, win_sids, chain) in cands.into_iter().take(MAX_TRIALS) {
        let part_before = NetPartition::of(board, drc, leader, ContactMode::Exact);
        let mut txn = DrcTxn::begin(drc);
        if !win_sids.iter().all(|&sid| txn.remove_segment(sid))
            || !chain.iter().all(|s| txn.query().is_segment_legal(s, None))
            || !chain_same_net_clear(txn.query(), &chain, clr_nm)
        {
            continue;
        }
        for s in &chain {
            txn.add_segment(s.clone());
        }
        let after = NetPartition::of(board, txn.query(), leader, ContactMode::Exact);
        if after.preserves(&part_before) && after.len() == part_before.len() {
            txn.commit();
            return true;
        }
    }
    false
}
