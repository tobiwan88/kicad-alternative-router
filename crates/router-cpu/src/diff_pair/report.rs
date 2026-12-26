use super::*;
#[inline]
pub(super) fn seg_len_nm(s: &SegmentIR) -> f64 {
    ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64)
}

/// Fraction of `pos` length lying within the per-layer threshold of a same-layer `neg` segment.
fn coupled_length_fraction(pos: &[SegmentIR], neg: &[SegmentIR], dp: &CompiledDiffPair) -> f64 {
    let total: f64 = pos.iter().map(seg_len_nm).sum();
    if total <= 0.0 || neg.is_empty() {
        return 0.0;
    }
    let mut coupled = 0.0f64;
    for s in pos {
        let thresh_nm = (dp.width_nm + dp.gap_for_layer(s.layer_idx) + 150000) as f64;
        let len = seg_len_nm(s);
        if len <= 0.0 {
            continue;
        }
        let steps = ((len / 50_000.0).ceil() as usize).clamp(1, 4096);
        let chunk = len / steps as f64;
        for i in 0..steps {
            let t = (i as f64 + 0.5) / steps as f64;
            let px = s.ax_nm as f64 + (s.bx_nm - s.ax_nm) as f64 * t;
            let py = s.ay_nm as f64 + (s.by_nm - s.ay_nm) as f64 * t;
            let hit = neg.iter().filter(|n| n.layer_idx == s.layer_idx).any(|n| {
                grid_core::geom::dist_pt_seg(
                    px.round() as i64,
                    py.round() as i64,
                    n.ax_nm,
                    n.ay_nm,
                    n.bx_nm,
                    n.by_nm,
                ) <= thresh_nm
            });
            if hit {
                coupled += chunk;
            }
        }
    }
    (coupled / total).clamp(0.0, 1.0)
}

pub(super) fn measure<'a>(
    board: &BoardIR,
    dp: &CompiledDiffPair,
    segs: impl Iterator<Item = &'a SegmentIR>,
    vias: impl Iterator<Item = &'a ViaIR>,
) -> (DiffPairResult, f64) {
    let mut pos = vec![];
    let mut neg = vec![];
    for s in segs {
        if s.net_id == dp.pos_net {
            pos.push(s.clone())
        }
        if s.net_id == dp.neg_net {
            neg.push(s.clone())
        }
    }
    let pl = pos.iter().map(seg_len_nm).sum::<f64>();
    let nl = neg.iter().map(seg_len_nm).sum::<f64>();
    let fraction =
        coupled_length_fraction(&pos, &neg, dp).min(coupled_length_fraction(&neg, &pos, dp));
    let mut counts = [0usize; 2];
    for v in vias {
        counts[0] += usize::from(v.net_id == dp.pos_net);
        counts[1] += usize::from(v.net_id == dp.neg_net);
    }
    let mm = |x: f64| (x / 1000.).round() / 1000.;
    (
        DiffPairResult {
            name: dp.name.clone(),
            pos_net: board.net(dp.pos_net).name.clone(),
            neg_net: board.net(dp.neg_net).name.clone(),
            width_um: dp.width_nm as f64 / 1000.,
            gap_um: dp.gap_nm as f64 / 1000.,
            pos_len_mm: mm(pl),
            neg_len_mm: mm(nl),
            skew_mm: mm((pl - nl).abs()),
            vias_per_leg: counts[0].max(counts[1]),
            coupled: fraction >= 0.5,
            note: None,
        },
        fraction,
    )
}
