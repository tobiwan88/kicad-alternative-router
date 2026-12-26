//! Phase D length matching in picoseconds (only when `dru_hs` is enabled).
use super::*;
use crate::geometry::connectivity::partition::{ContactMode, NetPartition};
use drc_check::edit::DrcTxn;
use grid_core::DelayTable;
pub(crate) fn net_delay_ps(drc: &DrcEngine, delay: &DelayTable, net: NetId) -> f64 {
    let mut total = 0.0;
    for s in drc.segs.iter().flatten() {
        if s.net_id == net {
            total += delay.length_nm_to_ps(s.layer_idx, seg_len_nm(s).round() as i64);
        }
    }
    total
}
fn spread(d: &HashMap<NetId, f64>, ids: &[NetId], repl: Option<(NetId, f64)>) -> f64 {
    let v = |id: &NetId| match repl {
        Some((n, x)) if n == *id => x,
        _ => d.get(id).copied().unwrap_or(0.0),
    };
    let mx = ids.iter().map(v).reduce(f64::max).unwrap_or(0.0);
    let mn = ids.iter().map(v).reduce(f64::min).unwrap_or(0.0);
    (mx - mn).max(0.0)
}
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
fn reroute_leader(
    board: &BoardIR,
    drc: &mut DrcEngine,
    delay: &DelayTable,
    leader: NetId,
    ids: &[NetId],
    d: &HashMap<NetId, f64>,
) -> bool {
    let before = spread(d, ids, None);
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
                    delay.length_nm_to_ps(segs[0].layer_idx, (old_len - new_len).round() as i64);
                let spread_new = spread(d, ids, Some((leader, d[&leader] - gain)));
                if gain > 0.0 && spread_new < before - 1e-9 {
                    cands.push((before - spread_new, win.to_vec(), chain));
                }
            }
        }
    }
    cands.sort_by(|a, b| b.0.total_cmp(&a.0));
    for (_, win_sids, chain) in cands.into_iter().take(24) {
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
type Res = Vec<LengthMatchResult>;
pub(super) fn apply(board: &BoardIR, drc: &mut DrcEngine, gs: &[CompiledLengthGroup]) -> Res {
    let delay = DelayTable::from_board(board);
    let layers = &board.layers;
    let rlayer = layers.iter().position(|l| !l.is_power_plane).unwrap_or(0);
    let mm3 = |nm: f64| (nm / 1e4).round() / 100.0;
    let mut results = Vec::new();
    for g in gs {
        let tol = delay.length_nm_to_ps(rlayer, g.max_skew_nm);
        let ids = &g.net_ids;
        let lens0 = net_lengths_nm(drc);
        let mut d: HashMap<NetId, f64> = ids
            .iter()
            .map(|&id| (id, net_delay_ps(drc, &delay, id)))
            .collect();
        let mut counts: HashMap<NetId, usize> = HashMap::new();
        let leader = ids.iter().max_by(|a, b| d[*a].total_cmp(&d[*b]));
        if let Some(&leader) = leader {
            if spread(&d, ids, None) > tol
                && board.net(leader).pad_ids.len() == 2
                && reroute_leader(board, drc, &delay, leader, ids, &d)
            {
                d.insert(leader, net_delay_ps(drc, &delay, leader));
            }
            let lp = ids.iter().map(|id| d[id]).fold(0.0f64, f64::max);
            let target_ps = g
                .target_nm
                .map(|t| delay.length_nm_to_ps(rlayer, t))
                .unwrap_or(lp)
                .max(lp);
            for &nid in ids {
                let clr_nm = board.pair_clearance_nm(nid, nid).max(150_000);
                let mut cands: Vec<(usize, f64)> = (drc.fixed_seg_count..drc.segs.len())
                    .filter_map(|sid| {
                        let s = drc.segs[sid].as_ref()?;
                        let l = seg_len_nm(s);
                        let pitch = (3 * s.width_nm).max(s.width_nm + clr_nm + 80_000) as f64 * 2.5;
                        (s.net_id == nid && l >= pitch).then_some((sid, l))
                    })
                    .collect();
                cands.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
                for (sid, old_len) in cands {
                    let deficit_ps = target_ps - d[&nid];
                    if deficit_ps <= tol {
                        break;
                    }
                    let Some(seg) = drc.segs[sid]
                        .clone()
                        .filter(|s| !segment_has_interior_branch(board, drc, sid, s))
                    else {
                        continue;
                    };
                    let deficit_nm = delay.ps_to_nm(seg.layer_idx, deficit_ps) as f64;
                    let bw = (3 * seg.width_nm).max(seg.width_nm + clr_nm + 120_000);
                    let max_k = ((old_len / (bw as f64 + 2.0 * seg.width_nm as f64)).floor()
                        as usize)
                        .clamp(1, 10);
                    let max_amp = (2_500_000.0f64)
                        .min(deficit_nm * 0.75 + 400_000.0)
                        .max(200_000.0) as i64;
                    drc.remove_segment(sid);
                    let mut best: Option<(f64, Vec<SegmentIR>, usize)> = None;
                    for k in (1..=max_k).rev() {
                        let a0 = ((deficit_nm / (2.0 * k as f64)) as i64).clamp(150_000, max_amp);
                        let Some(g0) = build_meander_chain(&seg, k, a0, 1.0, bw)
                            .map(|c| c.iter().map(seg_len_nm).sum::<f64>() - old_len)
                            .filter(|g| *g > 50_000.0)
                        else {
                            continue;
                        };
                        let a1 = ((a0 as f64 * deficit_nm / g0) as i64).clamp(150_000, max_amp);
                        for amp in [a1, a1 * 4 / 5] {
                            for side in [1.0f64, -1.0] {
                                let Some(chain) = build_meander_chain(&seg, k, amp, side, bw)
                                else {
                                    continue;
                                };
                                let gain_ps = delay.length_nm_to_ps(
                                    seg.layer_idx,
                                    (chain.iter().map(seg_len_nm).sum::<f64>() - old_len).round()
                                        as i64,
                                );
                                if gain_ps <= 0.0
                                    || gain_ps > deficit_ps + tol * 0.9
                                    || best.as_ref().is_some_and(|(x, _, _)| gain_ps <= *x)
                                {
                                    continue;
                                }
                                if chain.iter().all(|s| drc.is_segment_legal(s, None))
                                    && chain_same_net_clear(drc, &chain, clr_nm)
                                {
                                    best = Some((gain_ps, chain, k));
                                }
                            }
                        }
                        if best.is_some() {
                            break;
                        }
                    }
                    if let Some((_, chain, k)) = best {
                        for s in chain {
                            drc.add_segment(s);
                        }
                        *counts.entry(nid).or_insert(0) += k;
                        d.insert(nid, net_delay_ps(drc, &delay, nid));
                    } else {
                        drc.add_segment(seg);
                    }
                }
            }
        }
        let lens1 = net_lengths_nm(drc);
        let nets: Vec<NetLengthEntry> = ids
            .iter()
            .map(|&nid| NetLengthEntry {
                net_name: board.net(nid).name.clone(),
                initial_mm: mm3(lens0.get(&nid).copied().unwrap_or(0.0)),
                final_mm: mm3(lens1.get(&nid).copied().unwrap_or(0.0)),
                meanders_added: counts.get(&nid).copied().unwrap_or(0),
            })
            .collect();
        let (mn, mx) = (
            nets.iter()
                .map(|n| n.final_mm)
                .fold(f64::INFINITY, f64::min),
            nets.iter().map(|n| n.final_mm).fold(0.0f64, f64::max),
        );
        results.push(LengthMatchResult {
            group_name: g.name.clone(),
            target_mm: mm3(delay.ps_to_nm(rlayer, d.values().copied().fold(0.0, f64::max)) as f64),
            max_skew_mm: mm3(g.max_skew_nm as f64),
            achieved_skew_mm: ((mx - mn).max(0.0) * 1000.0).round() / 1000.0,
            met: !nets.is_empty()
                && nets.iter().all(|n| n.final_mm > 0.0)
                && spread(&d, ids, None) <= tol + 1e-9,
            nets,
        });
    }
    results
}
#[cfg(test)]
mod tests {
    use super::super::tests::row_board;
    use super::*;
    use grid_core::{LayerIR, StackupIR};
    #[rustfmt::skip]
    fn seg(net: NetId, layer: usize, a: (i64, i64), b: (i64, i64)) -> SegmentIR {
        SegmentIR { net_id: net, layer_idx: layer, width_nm: 200_000, ax_nm: a.0, ay_nm: a.1, bx_nm: b.0, by_nm: b.1 }
    }
    #[test]
    fn t34_ps_skew_matched_and_leader_rerouted() {
        let mm = |d: &DrcEngine, n: NetId| net_lengths_nm(d).get(&n).copied().unwrap_or(0.0) / 1e6;
        #[rustfmt::skip]
        let g = |delay: &DelayTable| CompiledLengthGroup { name: "g".into(), net_ids: vec![1, 2], target_nm: None, max_skew_nm: delay.ps_to_nm(0, 5.0) };
        let m = 1_000_000i64;
        // Equal 20mm: F.Cu microstrip vs In2.Cu stripline (slower per mm).
        let mut b = row_board(&[(1, "A", 22 * m, 4 * m, 0), (2, "B", 22 * m, 12 * m, 0)]);
        let l0 = b.layers[0].clone();
        b.layers.clear();
        for (i, n) in ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"].iter().enumerate() {
            #[rustfmt::skip]
            b.layers.push(LayerIR { index: i, name: n.to_string(), ..l0.clone() });
        }
        b.stackup =
            StackupIR::default_fr4(&b.layers.iter().map(|l| l.name.clone()).collect::<Vec<_>>());
        b.dominant_inner_plane_net = vec![None; 4];
        b.pads[2..].iter_mut().for_each(|p| p.layer_mask = 1 << 2);
        let mut drc = DrcEngine::new(&b);
        drc.add_segment(seg(1, 0, (2_000_000, 4_000_000), (22_000_000, 4_000_000)));
        drc.add_segment(seg(2, 2, (2_000_000, 12_000_000), (22_000_000, 12_000_000)));
        let delay = DelayTable::from_board(&b);
        assert!((mm(&drc, 1) - 20.0).abs() < 1e-9);
        assert!(net_delay_ps(&drc, &delay, 2) > net_delay_ps(&drc, &delay, 1) + 5.0);
        let _ = apply(&b, &mut drc, std::slice::from_ref(&g(&delay)));
        let spread_ps = (net_delay_ps(&drc, &delay, 2) - net_delay_ps(&drc, &delay, 1)).abs();
        assert!(spread_ps <= 5.5 && drc.check_all().is_empty());
        assert!(mm(&drc, 1) > 21.0 && mm(&drc, 2) < 21.0);
        // Leader detours 32mm; the other net is a straight 18mm.
        let b = row_board(&[(1, "A", 22 * m, 10 * m, 0), (2, "B", 20 * m, 19 * m, 0)]);
        let mut drc = DrcEngine::new(&b);
        for (a, c) in [
            ((2 * m, 10 * m), (8 * m, 10 * m)),
            ((8 * m, 10 * m), (8 * m, 16 * m)),
            ((8 * m, 16 * m), (16 * m, 16 * m)),
            ((16 * m, 16 * m), (16 * m, 10 * m)),
            ((16 * m, 10 * m), (22 * m, 10 * m)),
        ] {
            drc.add_segment(seg(1, 0, a, c));
        }
        drc.add_segment(seg(2, 0, (2_000_000, 19_000_000), (20_000_000, 19_000_000)));
        let delay = DelayTable::from_board(&b);
        let before_ps = net_delay_ps(&drc, &delay, 1);
        assert!((mm(&drc, 1) - 32.0).abs() < 1e-9);
        let _ = apply(&b, &mut drc, std::slice::from_ref(&g(&delay)));
        assert!(mm(&drc, 1) < 28.0 && net_delay_ps(&drc, &delay, 1) < before_ps);
        let spread_ps = (net_delay_ps(&drc, &delay, 1) - net_delay_ps(&drc, &delay, 2)).abs();
        assert!(spread_ps <= 5.5 && drc.check_all().is_empty());
        for nid in [1, 2] {
            assert_eq!(NetPartition::of(&b, &drc, nid, ContactMode::Exact).len(), 1);
        }
    }
    #[test]
    fn shortening_leader_makes_net1_new_leader_and_net2_meanders_to_it() {
        let m = 1_000_000i64;
        let b = row_board(&[
            (1, "A", 22 * m, 10 * m, 0),
            (2, "B", 28 * m, 4 * m, 0),
            (3, "C", 20 * m, 7 * m, 0),
        ]);
        let mut drc = DrcEngine::new(&b);
        for (a, c) in [
            ((2 * m, 10 * m), (8 * m, 10 * m)),
            ((8 * m, 10 * m), (8 * m, 16 * m)),
            ((8 * m, 16 * m), (16 * m, 16 * m)),
            ((16 * m, 16 * m), (16 * m, 10 * m)),
            ((16 * m, 10 * m), (22 * m, 10 * m)),
        ] {
            drc.add_segment(seg(1, 0, a, c));
        }
        drc.add_segment(seg(2, 0, (2 * m, 4 * m), (28 * m, 4 * m)));
        drc.add_segment(seg(3, 0, (2 * m, 7 * m), (20 * m, 7 * m)));
        let delay = DelayTable::from_board(&b);
        let g = CompiledLengthGroup {
            name: "g".into(),
            net_ids: vec![1, 2, 3],
            target_nm: None,
            max_skew_nm: delay.ps_to_nm(0, 5.0),
        };
        let d2_before = net_delay_ps(&drc, &delay, 2);
        let d3_before = net_delay_ps(&drc, &delay, 3);
        assert!(net_delay_ps(&drc, &delay, 1) > d2_before + 5.0);
        let _ = apply(&b, &mut drc, std::slice::from_ref(&g));
        let delays: Vec<f64> = [1, 2, 3]
            .iter()
            .map(|&n| net_delay_ps(&drc, &delay, n))
            .collect();
        let spread_ps = delays.iter().copied().fold(f64::MIN, f64::max)
            - delays.iter().copied().fold(f64::MAX, f64::min);
        assert!(spread_ps <= 5.5, "delays {delays:?}");
        assert!(drc.check_all().is_empty(), "{:?}", drc.check_all());
        assert!(
            delays[2] > d3_before + 20.0,
            "net3 must meander: {delays:?}"
        );
        assert!(
            (delays[2] - delays[1]).abs() <= 5.5,
            "net3 must match new leader net2: {delays:?}"
        );
        for nid in [1, 2, 3] {
            assert_eq!(NetPartition::of(&b, &drc, nid, ContactMode::Exact).len(), 1);
        }
        let _ = d2_before;
    }
}
