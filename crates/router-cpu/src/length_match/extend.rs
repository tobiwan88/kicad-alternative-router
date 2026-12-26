use super::delay::{is_tunable_layer, net_delay_ps};
use super::meander::{
    amp_for_gain_min_amp, build_meander_chain_min_amp, chain_same_net_clear,
    segment_has_interior_branch,
};
use super::seg_len_nm;
use drc_check::edit::DrcTxn;
use drc_check::DrcEngine;
use grid_core::{BoardIR, DelayTable, NetId, SegmentIR};

const MIN_AMP_NM: i64 = 80_000;

fn bump_width_nm(width_nm: i64, clr_nm: i64) -> i64 {
    let req = width_nm + clr_nm;
    // `hypot(0.75*bw, 0.25*bw) = 0.7906*bw` must clear `width + clr`
    // between vertical legs and opposite chamfers in `chain_same_net_clear`.
    (3 * width_nm).max(req * 13 / 10 + 10_000)
}

#[derive(Clone, Copy)]
pub(super) enum AmpFit {
    /// One proportional correction from a trial amplitude.
    Scaled,
    /// Bisection, needed when the window is narrower than the chamfer error.
    Bisect,
}

/// Raise a net to `target_ps`, stopping once within `slack_ps` below it and never
/// exceeding it by more than `over_ps`.
#[derive(Clone, Copy)]
pub(super) struct DelayGoal {
    pub target_ps: f64,
    pub slack_ps: f64,
    pub over_ps: f64,
    pub fit: AmpFit,
}

struct Trial<'a> {
    seg: &'a SegmentIR,
    old_len: f64,
    clr_nm: i64,
    deficit_ps: f64,
}

fn tunable_segments(
    drc: &DrcEngine,
    table: &DelayTable,
    nid: NetId,
    clr_nm: i64,
) -> Vec<(usize, f64)> {
    let mut cands: Vec<(usize, f64)> = (drc.fixed_seg_count..drc.segs.len())
        .filter_map(|sid| {
            let s = drc.segs[sid].as_ref()?;
            let l = seg_len_nm(s);
            let pitch = bump_width_nm(s.width_nm, clr_nm) as f64 * 2.5;
            (s.net_id == nid && l >= pitch && is_tunable_layer(table, s.layer_idx))
                .then_some((sid, l))
        })
        .collect();
    cands.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
    cands
}

fn amplitudes(t: &Trial, fit: AmpFit, k: usize, bw: i64, deficit_nm: f64) -> Vec<i64> {
    let max_amp = (2_500_000.0f64)
        .min(deficit_nm * 0.75 + 400_000.0)
        .max(200_000.0) as i64;
    match fit {
        AmpFit::Scaled => {
            let a0 = ((deficit_nm / (2.0 * k as f64)) as i64).clamp(MIN_AMP_NM, max_amp);
            let gain = build_meander_chain_min_amp(t.seg, k, a0, 1.0, bw, MIN_AMP_NM)
                .map(|c| c.iter().map(seg_len_nm).sum::<f64>() - t.old_len)
                .filter(|g| *g > 50_000.0);
            gain.map_or(Vec::new(), |g0| {
                let a1 = ((a0 as f64 * deficit_nm / g0) as i64).clamp(MIN_AMP_NM, max_amp);
                vec![a1, a1 * 4 / 5]
            })
        }
        AmpFit::Bisect => {
            let a = amp_for_gain_min_amp(t.seg, k, bw, deficit_nm, max_amp, MIN_AMP_NM);
            [a, a * 3 / 4, a / 2, a / 3]
                .iter()
                .map(|&x| x.max(MIN_AMP_NM))
                .collect()
        }
    }
}

fn best_meander(
    drc: &mut DrcEngine,
    table: &DelayTable,
    t: &Trial,
    goal: &DelayGoal,
) -> Option<(Vec<SegmentIR>, usize)> {
    let layer = t.seg.layer_idx;
    let deficit_nm = table.ps_to_nm(layer, t.deficit_ps) as f64;
    let bw = bump_width_nm(t.seg.width_nm, t.clr_nm);
    let max_k =
        ((t.old_len / (bw as f64 + 2.0 * t.seg.width_nm as f64)).floor() as usize).clamp(1, 10);
    let mut best: Option<(f64, Vec<SegmentIR>)> = None;
    for k in (1..=max_k).rev() {
        for amp in amplitudes(t, goal.fit, k, bw, deficit_nm) {
            for side in [1.0f64, -1.0] {
                let Some(chain) = build_meander_chain_min_amp(t.seg, k, amp, side, bw, MIN_AMP_NM)
                else {
                    continue;
                };
                let grown = chain.iter().map(seg_len_nm).sum::<f64>() - t.old_len;
                let gain_ps = table.segment_delay_ps(layer, grown.round() as i64);
                if gain_ps <= 0.0
                    || gain_ps > t.deficit_ps + goal.over_ps
                    || best.as_ref().is_some_and(|(g, _)| gain_ps <= *g)
                {
                    continue;
                }
                if chain.iter().all(|s| drc.is_segment_legal(s, None))
                    && chain_same_net_clear(drc, &chain, t.clr_nm)
                {
                    best = Some((gain_ps, chain));
                }
            }
        }
        if let Some((_, chain)) = best {
            return Some((chain, k));
        }
    }
    None
}

/// Meander `nid` (currently at `delay_ps`) towards `goal`; returns its new delay and bump count.
pub(super) fn extend_net(
    board: &BoardIR,
    txn: &mut DrcTxn,
    table: &DelayTable,
    nid: NetId,
    mut delay_ps: f64,
    goal: &DelayGoal,
) -> (f64, usize) {
    let clr_nm = board.pair_clearance_nm(nid, nid).max(150_000);
    let mut bumps = 0;
    for (sid, old_len) in tunable_segments(txn.query(), table, nid, clr_nm) {
        let deficit_ps = goal.target_ps - delay_ps;
        if deficit_ps <= goal.slack_ps {
            break;
        }
        let Some(seg) = txn.query().segs[sid].clone() else {
            continue;
        };
        if segment_has_interior_branch(board, txn.query(), sid, &seg) {
            continue;
        }
        txn.remove_segment(sid);
        let trial = Trial {
            seg: &seg,
            old_len,
            clr_nm,
            deficit_ps,
        };
        match best_meander(txn.query(), table, &trial, goal) {
            Some((chain, k)) => {
                for s in chain {
                    txn.add_segment(s);
                }
                bumps += k;
                delay_ps = net_delay_ps(board, txn.query(), table, nid);
            }
            None => {
                txn.add_segment(seg);
            }
        }
    }
    (delay_ps, bumps)
}
