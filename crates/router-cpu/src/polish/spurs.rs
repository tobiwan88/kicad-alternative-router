use super::geom::{interior_touch_blocked, via_spans_layer};
use crate::geometry::connectivity::partition::{ContactMode, NetPartition};
use drc_check::edit::DrcTxn;
use drc_check::DrcEngine;
use grid_core::contact::pad_seg_gap_nm;
use grid_core::geom::{dist_pt_seg, point_in_polygon};
use grid_core::{BoardIR, SegmentIR};

const EXACT_TOL_NM: f64 = 1_000.0;
const REDUNDANT_NM: f64 = 30_000.0;
const MAX_PASSES: usize = 4;

/// Remove mutable free-end spurs and redundant near-duplicate taps.
/// Every removal is committed only when the exact pad partition of the
/// segment's net is unchanged (same groups, same count).
pub(crate) fn prune_spurs(board: &BoardIR, drc: &mut DrcEngine) -> usize {
    let fixed = drc.fixed_seg_count;
    let mut total = 0usize;
    for _pass in 0..MAX_PASSES {
        let mut removed = 0usize;
        let sids: Vec<usize> = (fixed..drc.segs.len()).collect();
        for sid in sids {
            let Some(seg) = drc.segs[sid].clone() else {
                continue;
            };
            if !is_candidate(board, drc, sid, &seg) || plane_guard_blocks(board, drc, sid, &seg) {
                continue;
            }
            if try_remove(board, drc, sid, seg.net_id) {
                removed += 1;
            }
        }
        total += removed;
        if removed == 0 {
            break;
        }
    }
    total
}

fn is_candidate(board: &BoardIR, drc: &DrcEngine, sid: usize, seg: &SegmentIR) -> bool {
    is_free_end(board, drc, sid, seg)
        || (is_redundant(drc, sid, seg) && neighbors_stay_attached(board, drc, sid, seg))
}

fn is_free_end(board: &BoardIR, drc: &DrcEngine, sid: usize, seg: &SegmentIR) -> bool {
    let a_free = endpoint_free(board, drc, sid, seg, seg.ax_nm, seg.ay_nm);
    let b_free = endpoint_free(board, drc, sid, seg, seg.bx_nm, seg.by_nm);
    if !a_free && !b_free {
        return false;
    }
    !interior_touch_blocked(
        board,
        drc,
        seg.net_id,
        seg.layer_idx,
        (seg.ax_nm, seg.ay_nm),
        (seg.bx_nm, seg.by_nm),
        seg.width_nm,
        [sid, usize::MAX],
    )
}

fn is_redundant(drc: &DrcEngine, sid: usize, seg: &SegmentIR) -> bool {
    let sdx = (seg.bx_nm - seg.ax_nm) as f64;
    let sdy = (seg.by_nm - seg.ay_nm) as f64;
    let s_len = sdx.hypot(sdy);
    if s_len < 1.0 {
        return false;
    }
    let (sux, suy) = (sdx / s_len, sdy / s_len);
    drc.segs.iter().enumerate().any(|(oid, opt)| {
        if oid == sid {
            return false;
        }
        let Some(o) = opt else { return false };
        if o.net_id != seg.net_id || o.layer_idx != seg.layer_idx {
            return false;
        }
        let odx = (o.bx_nm - o.ax_nm) as f64;
        let ody = (o.by_nm - o.ay_nm) as f64;
        let o_len = odx.hypot(ody);
        if o_len < 1.0 || s_len > o_len + EXACT_TOL_NM {
            return false;
        }
        let dot = (sux * (odx / o_len) + suy * (ody / o_len)).abs();
        if dot < 0.9 {
            return false;
        }
        let reach = REDUNDANT_NM.min((seg.width_nm.min(o.width_nm) / 2).max(2_000) as f64);
        dist_pt_seg(seg.ax_nm, seg.ay_nm, o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm) <= reach
            && dist_pt_seg(seg.bx_nm, seg.by_nm, o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm) <= reach
    })
}

fn neighbors_stay_attached(board: &BoardIR, drc: &DrcEngine, sid: usize, seg: &SegmentIR) -> bool {
    let junc_tol = 2_000.0;
    for (oid, opt) in drc.segs.iter().enumerate() {
        if oid == sid {
            continue;
        }
        let Some(o) = opt else { continue };
        if o.net_id != seg.net_id || o.layer_idx != seg.layer_idx {
            continue;
        }
        for &(ex, ey) in &[(o.ax_nm, o.ay_nm), (o.bx_nm, o.by_nm)] {
            if dist_pt_seg(ex, ey, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm) > junc_tol {
                continue;
            }
            let by_seg = drc.segs.iter().enumerate().any(|(kid, kopt)| {
                if kid == sid || kid == oid {
                    return false;
                }
                let Some(k) = kopt else { return false };
                k.net_id == seg.net_id
                    && k.layer_idx == seg.layer_idx
                    && dist_pt_seg(ex, ey, k.ax_nm, k.ay_nm, k.bx_nm, k.by_nm) <= junc_tol
            });
            let by_via = drc.vias.iter().flatten().any(|v| {
                v.net_id == seg.net_id
                    && via_spans_layer(v, seg.layer_idx)
                    && ((ex - v.x_nm) as f64).hypot((ey - v.y_nm) as f64)
                        <= (v.diameter_nm / 2) as f64 + EXACT_TOL_NM
            });
            let by_pad = pad_touches_point(board, seg, ex, ey);
            let by_plane = plane_touches_point(board, seg, ex, ey);
            if !(by_seg || by_via || by_pad || by_plane) {
                return false;
            }
        }
    }
    true
}

fn endpoint_free(
    board: &BoardIR,
    drc: &DrcEngine,
    sid: usize,
    seg: &SegmentIR,
    x: i64,
    y: i64,
) -> bool {
    !pad_touches_point(board, seg, x, y)
        && !via_touches_point(drc, seg, x, y)
        && !plane_touches_point(board, seg, x, y)
        && !seg_touches_point(drc, sid, seg, x, y)
}

fn pad_touches_point(board: &BoardIR, seg: &SegmentIR, x: i64, y: i64) -> bool {
    let pt = SegmentIR {
        net_id: seg.net_id,
        layer_idx: seg.layer_idx,
        width_nm: seg.width_nm,
        ax_nm: x,
        ay_nm: y,
        bx_nm: x,
        by_nm: y,
    };
    board.pads.iter().any(|p| {
        p.net_id == seg.net_id
            && (p.layer_mask & (1u64 << seg.layer_idx)) != 0
            && pad_seg_gap_nm(p, &pt) <= EXACT_TOL_NM
    })
}

fn via_touches_point(drc: &DrcEngine, seg: &SegmentIR, x: i64, y: i64) -> bool {
    drc.vias.iter().flatten().any(|v| {
        v.net_id == seg.net_id
            && via_spans_layer(v, seg.layer_idx)
            && ((x - v.x_nm) as f64).hypot((y - v.y_nm) as f64)
                <= (v.diameter_nm / 2 + seg.width_nm / 2) as f64 + EXACT_TOL_NM
    })
}

fn seg_touches_point(drc: &DrcEngine, sid: usize, seg: &SegmentIR, x: i64, y: i64) -> bool {
    drc.segs.iter().enumerate().any(|(oid, opt)| {
        if oid == sid {
            return false;
        }
        let Some(o) = opt else { return false };
        o.net_id == seg.net_id
            && o.layer_idx == seg.layer_idx
            && dist_pt_seg(x, y, o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm)
                <= (seg.width_nm / 2 + o.width_nm / 2) as f64 + EXACT_TOL_NM
    })
}

fn plane_index_at(board: &BoardIR, seg: &SegmentIR, x: i64, y: i64) -> Option<usize> {
    board.planes.iter().enumerate().find_map(|(i, p)| {
        (p.net_id == seg.net_id
            && p.layer_idx == seg.layer_idx
            && point_in_polygon(x, y, &p.polygon_nm))
        .then_some(i)
    })
}

fn plane_touches_point(board: &BoardIR, seg: &SegmentIR, x: i64, y: i64) -> bool {
    board.plane_owner_at(x, y, seg.layer_idx) == seg.net_id
        || plane_index_at(board, seg, x, y).is_some()
}

fn plane_guard_blocks(board: &BoardIR, drc: &DrcEngine, sid: usize, seg: &SegmentIR) -> bool {
    for &(x, y) in &[(seg.ax_nm, seg.ay_nm), (seg.bx_nm, seg.by_nm)] {
        if plane_index_at(board, seg, x, y)
            .is_some_and(|pi| !plane_reached_by_other(board, drc, sid, seg, pi))
        {
            return true;
        }
    }
    false
}

fn plane_reached_by_other(
    board: &BoardIR,
    drc: &DrcEngine,
    sid: usize,
    seg: &SegmentIR,
    plane_idx: usize,
) -> bool {
    let plane = &board.planes[plane_idx];
    let in_plane = |x: i64, y: i64| point_in_polygon(x, y, &plane.polygon_nm);
    let by_seg = drc.segs.iter().enumerate().any(|(oid, opt)| {
        if oid == sid {
            return false;
        }
        let Some(o) = opt else { return false };
        o.net_id == seg.net_id
            && o.layer_idx == plane.layer_idx
            && (in_plane(o.ax_nm, o.ay_nm)
                || in_plane(o.bx_nm, o.by_nm)
                || in_plane((o.ax_nm + o.bx_nm) / 2, (o.ay_nm + o.by_nm) / 2))
    });
    let by_via = drc.vias.iter().flatten().any(|v| {
        v.net_id == seg.net_id && via_spans_layer(v, plane.layer_idx) && in_plane(v.x_nm, v.y_nm)
    });
    let by_pad = board.pads.iter().any(|p| {
        p.net_id == seg.net_id
            && (p.layer_mask & (1u64 << plane.layer_idx)) != 0
            && in_plane(p.x_nm, p.y_nm)
    });
    by_seg || by_via || by_pad
}

fn try_remove(board: &BoardIR, drc: &mut DrcEngine, sid: usize, net_id: grid_core::NetId) -> bool {
    let before = NetPartition::of(board, drc, net_id, ContactMode::Exact);
    let mut txn = DrcTxn::begin(drc);
    if !txn.remove_segment(sid) {
        return false;
    }
    let after = NetPartition::of(board, txn.query(), net_id, ContactMode::Exact);
    if after.preserves(&before) && after.len() == before.len() {
        txn.commit();
        true
    } else {
        false // dropping the transaction rolls the removal back
    }
}
