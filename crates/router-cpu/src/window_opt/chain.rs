use super::WindowOptStats;
use drc_check::DrcEngine;
use grid_core::{geom::dist_pt_seg, BoardIR, NetId, RoutingGrid, SegmentIR};

const VERTEX_EPS_NM: f64 = 1_000.0;

#[inline]
fn same_pt(a: (i64, i64), b: (i64, i64)) -> bool {
    ((a.0 - b.0) as f64).hypot((a.1 - b.1) as f64) <= VERTEX_EPS_NM
}

pub(super) fn record_shared_vertex_diag(removed: &[SegmentIR], stats: &mut WindowOptStats) {
    let mut shared_pairs = 0usize;
    let mut same_net_multi = false;
    for (i, a) in removed.iter().enumerate() {
        for b in &removed[i + 1..] {
            if a.net_id != b.net_id {
                continue;
            }
            same_net_multi = true;
            let ea = [(a.ax_nm, a.ay_nm), (a.bx_nm, a.by_nm)];
            let eb = [(b.ax_nm, b.ay_nm), (b.bx_nm, b.by_nm)];
            if ea.iter().any(|&pa| eb.iter().any(|&pb| same_pt(pa, pb))) {
                shared_pairs += 1;
            }
        }
    }
    if same_net_multi {
        *stats
            .shove_diagnostics
            .entry("ripup_multi_seg_same_net".into())
            .or_default() += 1;
    }
    if shared_pairs > 0 {
        *stats
            .shove_diagnostics
            .entry("ripup_shared_vertex".into())
            .or_default() += shared_pairs;
    }
}

pub(super) fn record_ripup_diag(
    drc: &mut DrcEngine,
    grid: &RoutingGrid,
    orig: &SegmentIR,
    ga: (usize, usize),
    gb: (usize, usize),
    stats: &mut WindowOptStats,
) {
    let mk = |a: (i64, i64), b: (i64, i64)| SegmentIR {
        net_id: orig.net_id,
        layer_idx: orig.layer_idx,
        width_nm: orig.width_nm,
        ax_nm: a.0,
        ay_nm: a.1,
        bx_nm: b.0,
        by_nm: b.1,
    };
    let pa = (orig.ax_nm, orig.ay_nm);
    let pb = (orig.bx_nm, orig.by_nm);
    if !drc.is_segment_legal(&mk(pa, pa), None) || !drc.is_segment_legal(&mk(pb, pb), None) {
        *stats
            .shove_diagnostics
            .entry("ripup_endpoint_blocked".into())
            .or_default() += 1;
        return;
    }
    let ca = grid.cell_to_nm(ga.0, ga.1);
    let cb = grid.cell_to_nm(gb.0, gb.1);
    let snap_blocked = (pa != ca && !drc.is_segment_legal(&mk(pa, ca), None))
        || (pb != cb && !drc.is_segment_legal(&mk(pb, cb), None));
    if snap_blocked {
        *stats
            .shove_diagnostics
            .entry("ripup_snap_blocked".into())
            .or_default() += 1;
    }
}

fn is_free_interior_vertex(
    board: &BoardIR,
    drc: &DrcEngine,
    net_id: NetId,
    layer_idx: usize,
    pt: (i64, i64),
) -> bool {
    let seg_hit = drc.segs.iter().flatten().any(|s| {
        s.net_id == net_id
            && s.layer_idx == layer_idx
            && dist_pt_seg(pt.0, pt.1, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
                <= (s.width_nm / 2) as f64 + VERTEX_EPS_NM
    });
    if seg_hit {
        return false;
    }
    let via_hit = drc.vias.iter().flatten().any(|v| {
        v.net_id == net_id
            && v.top_layer.min(v.bottom_layer) <= layer_idx
            && layer_idx <= v.top_layer.max(v.bottom_layer)
            && ((pt.0 - v.x_nm) as f64).hypot((pt.1 - v.y_nm) as f64)
                <= (v.diameter_nm / 2) as f64 + VERTEX_EPS_NM
    });
    if via_hit {
        return false;
    }
    !board.pads.iter().any(|p| {
        p.net_id == net_id
            && (p.layer_mask & (1u64 << layer_idx)) != 0
            && ((pt.0 - p.x_nm) as f64).hypot((pt.1 - p.y_nm) as f64)
                <= p.bound_r_nm as f64 + VERTEX_EPS_NM
    })
}

fn endpoint_degree(spans: &[SegmentIR], net_id: NetId, layer_idx: usize, pt: (i64, i64)) -> usize {
    spans
        .iter()
        .filter(|s| s.net_id == net_id && s.layer_idx == layer_idx)
        .map(|s| {
            usize::from(same_pt((s.ax_nm, s.ay_nm), pt))
                + usize::from(same_pt((s.bx_nm, s.by_nm), pt))
        })
        .sum()
}

type Pt = (i64, i64);

fn match_shared_pair(a: &SegmentIR, b: &SegmentIR) -> Option<(Pt, Pt, Pt)> {
    let ea = [(a.ax_nm, a.ay_nm), (a.bx_nm, a.by_nm)];
    let eb = [(b.ax_nm, b.ay_nm), (b.bx_nm, b.by_nm)];
    for (ai, &sa) in ea.iter().enumerate() {
        for (bi, &sb) in eb.iter().enumerate() {
            if same_pt(sa, sb) {
                return Some((sa, ea[1 - ai], eb[1 - bi]));
            }
        }
    }
    None
}

/// Coalesces removed same-net segments across pure degree-2 interior vertices.
pub(super) fn coalesce_removed_chains(
    board: &BoardIR,
    drc: &DrcEngine,
    removed: &[SegmentIR],
) -> (Vec<SegmentIR>, usize) {
    let mut spans = removed.to_vec();
    let mut merged = 0usize;
    'outer: loop {
        for i in 0..spans.len() {
            for j in (i + 1)..spans.len() {
                if spans[i].net_id != spans[j].net_id
                    || spans[i].layer_idx != spans[j].layer_idx
                    || spans[i].width_nm != spans[j].width_nm
                {
                    continue;
                }
                let Some((pt, end_a, end_b)) = match_shared_pair(&spans[i], &spans[j]) else {
                    continue;
                };
                let (net_id, layer_idx, width_nm) =
                    (spans[i].net_id, spans[i].layer_idx, spans[i].width_nm);
                if same_pt(end_a, end_b)
                    || endpoint_degree(&spans, net_id, layer_idx, pt) != 2
                    || !is_free_interior_vertex(board, drc, net_id, layer_idx, pt)
                {
                    continue;
                }
                spans[i] = SegmentIR {
                    net_id,
                    layer_idx,
                    width_nm,
                    ax_nm: end_a.0,
                    ay_nm: end_a.1,
                    bx_nm: end_b.0,
                    by_nm: end_b.1,
                };
                spans.remove(j);
                merged += 1;
                continue 'outer;
            }
        }
        break;
    }
    (spans, merged)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::window_opt::fixtures::{mk_board, net, pad, seg};
    use grid_core::ViaIR;

    const M: i64 = 1_000_000;

    #[test]
    fn coalesce_merges_two_and_three_segment_chains() {
        let board = mk_board(
            2,
            vec![net(1, "A", vec![0, 1])],
            vec![
                pad(0, 1, M, M, 0b11, true),
                pad(1, 1, 5 * M, 5 * M, 0b11, true),
            ],
            vec![],
        );
        let drc = DrcEngine::new(&board);

        let l_bend = [
            seg(1, 0, (M, M), (5 * M, M), 200_000),
            seg(1, 0, (5 * M, M), (5 * M, 5 * M), 200_000),
        ];
        let (spans, merged) = coalesce_removed_chains(&board, &drc, &l_bend);
        assert_eq!(merged, 1);
        assert_eq!(spans.len(), 1);
        assert_eq!(
            (
                spans[0].ax_nm,
                spans[0].ay_nm,
                spans[0].bx_nm,
                spans[0].by_nm
            ),
            (M, M, 5 * M, 5 * M)
        );

        let jog = [
            seg(1, 0, (M, M), (2 * M, M), 200_000),
            seg(1, 0, (4 * M, 5 * M), (5 * M, 5 * M), 200_000),
            seg(1, 0, (2 * M, M), (4 * M, 5 * M), 200_000),
        ];
        let (spans, merged) = coalesce_removed_chains(&board, &drc, &jog);
        assert_eq!(merged, 2);
        assert_eq!(spans.len(), 1);
        assert_eq!(
            (
                spans[0].ax_nm,
                spans[0].ay_nm,
                spans[0].bx_nm,
                spans[0].by_nm
            ),
            (M, M, 5 * M, 5 * M)
        );
    }

    #[test]
    fn coalesce_blocks_on_interior_pad_via_t_branch_and_layer_mismatch() {
        let base_pair = [
            seg(1, 0, (M, 5 * M), (5 * M, 5 * M), 200_000),
            seg(1, 0, (5 * M, 5 * M), (9 * M, 5 * M), 200_000),
        ];
        let board_pad = mk_board(
            2,
            vec![net(1, "A", vec![0])],
            vec![pad(0, 1, 5 * M, 5 * M, 0b01, false)],
            vec![],
        );
        let drc_pad = DrcEngine::new(&board_pad);
        assert_eq!(
            coalesce_removed_chains(&board_pad, &drc_pad, &base_pair).1,
            0
        );

        let board = mk_board(2, vec![net(1, "A", vec![])], vec![], vec![]);
        let mut drc_via = DrcEngine::new(&board);
        drc_via.add_via(ViaIR {
            net_id: 1,
            x_nm: 5 * M,
            y_nm: 5 * M,
            diameter_nm: 600_000,
            drill_nm: 300_000,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 1,
        });
        assert_eq!(coalesce_removed_chains(&board, &drc_via, &base_pair).1, 0);

        let mut drc_branch = DrcEngine::new(&board);
        drc_branch.add_segment(seg(1, 0, (5 * M, 5 * M), (5 * M, 8 * M), 200_000));
        assert_eq!(
            coalesce_removed_chains(&board, &drc_branch, &base_pair).1,
            0
        );

        let drc_clean = DrcEngine::new(&board);
        let mut t_junction = base_pair.to_vec();
        t_junction.push(seg(1, 0, (5 * M, 5 * M), (5 * M, 8 * M), 200_000));
        assert_eq!(
            coalesce_removed_chains(&board, &drc_clean, &t_junction).1,
            0
        );

        let diff_layer = [
            base_pair[0].clone(),
            seg(1, 1, (5 * M, 5 * M), (9 * M, 5 * M), 200_000),
        ];
        assert_eq!(
            coalesce_removed_chains(&board, &drc_clean, &diff_layer).1,
            0
        );

        let diff_width = [
            base_pair[0].clone(),
            seg(1, 0, (5 * M, 5 * M), (9 * M, 5 * M), 300_000),
        ];
        assert_eq!(
            coalesce_removed_chains(&board, &drc_clean, &diff_width).1,
            0
        );
    }
}
