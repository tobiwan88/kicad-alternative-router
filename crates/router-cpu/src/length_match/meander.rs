use super::seg_len_nm;
use drc_check::DrcEngine;
use grid_core::geom::{dist_pt_seg, dist_seg_seg};
use grid_core::{pad_to_point_dist, BoardIR, SegmentIR};

/// True if any same-net segment endpoint, via, or pad touches the open interior of `seg`.
pub(super) fn segment_has_interior_branch(
    board: &BoardIR,
    drc: &DrcEngine,
    sid: usize,
    seg: &SegmentIR,
) -> bool {
    let tol = seg.width_nm / 2 + 2_000;
    let at_end = |x: i64, y: i64| -> bool {
        ((x - seg.ax_nm) as f64).hypot((y - seg.ay_nm) as f64) <= tol as f64
            || ((x - seg.bx_nm) as f64).hypot((y - seg.by_nm) as f64) <= tol as f64
    };
    let on_interior = |x: i64, y: i64| -> bool {
        !at_end(x, y) && dist_pt_seg(x, y, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm) <= tol as f64
    };
    for (oid, o_opt) in drc.segs.iter().enumerate() {
        if oid == sid {
            continue;
        }
        let Some(o) = o_opt else { continue };
        if o.net_id == seg.net_id
            && o.layer_idx == seg.layer_idx
            && (on_interior(o.ax_nm, o.ay_nm) || on_interior(o.bx_nm, o.by_nm))
        {
            return true;
        }
    }
    for v_opt in &drc.vias {
        let Some(v) = v_opt else { continue };
        if v.net_id == seg.net_id
            && seg.layer_idx >= v.top_layer
            && seg.layer_idx <= v.bottom_layer
            && on_interior(v.x_nm, v.y_nm)
        {
            return true;
        }
    }
    for &pid in &board.net(seg.net_id).pad_ids {
        let p = &board.pads[pid];
        if (p.layer_mask & (1u64 << seg.layer_idx)) == 0 {
            continue;
        }
        // Exact physical pad-copper contact, not pad-center proximity: sample
        // `pad_to_point_dist` at both segment endpoints and at the closest
        // point on the segment to the pad center. A pad contacting either
        // endpoint is this segment's terminating pad (elongated SMD pads
        // grazed along the opening stretch must not block meandering); only
        // a pad whose copper touches the open interior counts as a branch.
        let at_a = pad_to_point_dist(p, seg.ax_nm, seg.ay_nm) <= tol as f64;
        let at_b = pad_to_point_dist(p, seg.bx_nm, seg.by_nm) <= tol as f64;
        if at_a || at_b {
            continue;
        }
        let dx = (seg.bx_nm - seg.ax_nm) as f64;
        let dy = (seg.by_nm - seg.ay_nm) as f64;
        let len2 = dx * dx + dy * dy;
        if len2 <= 0.0 {
            continue;
        }
        let t = (((p.x_nm - seg.ax_nm) as f64 * dx + (p.y_nm - seg.ay_nm) as f64 * dy) / len2)
            .clamp(0.0, 1.0);
        let seg_len = len2.sqrt();
        let along = t * seg_len;
        if along <= tol as f64 || along >= seg_len - tol as f64 {
            continue; // closest point is an endpoint region, not the interior
        }
        let cx = (seg.ax_nm as f64 + dx * t).round() as i64;
        let cy = (seg.ay_nm as f64 + dy * t).round() as i64;
        if pad_to_point_dist(p, cx, cy) <= tol as f64 {
            return true;
        }
    }
    false
}

/// Enforce same-net self-clearance inside the proposed meander chain and against existing same-net copper.
pub(super) fn chain_same_net_clear(drc: &DrcEngine, chain: &[SegmentIR], clr_nm: i64) -> bool {
    let ep_tol = 2_000.0f64;
    let shares_ep = |a: &SegmentIR, b: &SegmentIR| -> bool {
        let d = |x1: i64, y1: i64, x2: i64, y2: i64| ((x1 - x2) as f64).hypot((y1 - y2) as f64);
        d(a.ax_nm, a.ay_nm, b.ax_nm, b.ay_nm) <= ep_tol
            || d(a.ax_nm, a.ay_nm, b.bx_nm, b.by_nm) <= ep_tol
            || d(a.bx_nm, a.by_nm, b.ax_nm, b.ay_nm) <= ep_tol
            || d(a.bx_nm, a.by_nm, b.bx_nm, b.by_nm) <= ep_tol
    };
    // Internal chain self-clearance (skip chamfer-connected corners where the bridging chamfer
    // segment is strictly shorter than `width + clr`, while catching all real bump/wall collisions).
    for i in 0..chain.len() {
        for j in (i + 2)..chain.len() {
            if shares_ep(&chain[i], &chain[j]) {
                continue;
            }
            if j == i + 2 {
                let mid_len = seg_len_nm(&chain[i + 1]);
                let req = (chain[i].width_nm / 2 + chain[j].width_nm / 2 + clr_nm) as f64;
                if mid_len <= req * 1.4 {
                    continue;
                }
            }
            let d = dist_seg_seg(
                chain[i].ax_nm,
                chain[i].ay_nm,
                chain[i].bx_nm,
                chain[i].by_nm,
                chain[j].ax_nm,
                chain[j].ay_nm,
                chain[j].bx_nm,
                chain[j].by_nm,
            );
            if d < (chain[i].width_nm / 2 + chain[j].width_nm / 2 + clr_nm) as f64 - 0.5 {
                return false;
            }
        }
    }
    // Against existing same-net segments on the same layer
    for s in chain {
        for o in drc.segs.iter().flatten() {
            if o.net_id != s.net_id || o.layer_idx != s.layer_idx || shares_ep(s, o) {
                continue;
            }
            let d = dist_seg_seg(
                s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm, o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm,
            );
            if d < (s.width_nm / 2 + o.width_nm / 2 + clr_nm) as f64 - 0.5 {
                return false;
            }
        }
    }
    true
}

/// Generate `k` 45-degree chamfered U-shaped serpentine meanders along `seg`.
pub(super) fn build_meander_chain(
    seg: &SegmentIR,
    k: usize,
    amp_nm: i64,
    side: f64,
    bump_w_nm: i64,
) -> Option<Vec<SegmentIR>> {
    build_meander_chain_min_amp(seg, k, amp_nm, side, bump_w_nm, 100_000)
}

pub(super) fn build_meander_chain_min_amp(
    seg: &SegmentIR,
    k: usize,
    amp_nm: i64,
    side: f64,
    bump_w_nm: i64,
    min_amp_nm: i64,
) -> Option<Vec<SegmentIR>> {
    let dx = (seg.bx_nm - seg.ax_nm) as f64;
    let dy = (seg.by_nm - seg.ay_nm) as f64;
    let len = dx.hypot(dy);
    if k == 0 || amp_nm < min_amp_nm || len < 1.0 {
        return None;
    }
    let ux = dx / len;
    let uy = dy / len;
    let nx = -uy * side;
    let ny = ux * side;

    let span = len / (k as f64);
    let bw = bump_w_nm as f64;
    if span < bw + (seg.width_nm as f64) * 1.5 {
        return None;
    }
    let ch = (amp_nm as f64 * 0.25).min(bw * 0.25).max(0.0);
    let amp = amp_nm as f64;

    let pt = |t: f64, h: f64| -> (i64, i64) {
        (
            (seg.ax_nm as f64 + ux * t + nx * h).round() as i64,
            (seg.ay_nm as f64 + uy * t + ny * h).round() as i64,
        )
    };

    let mut verts = Vec::with_capacity(k * 8 + 2);
    verts.push((seg.ax_nm, seg.ay_nm));
    let margin = seg.width_nm as f64;
    for i in 0..k {
        let center = (i as f64 + 0.5) * span;
        let t0 = center - bw * 0.5;
        let t1 = center + bw * 0.5;
        if t0 <= (seg.width_nm as f64) * 0.5 || t1 >= len - (seg.width_nm as f64) * 0.5 {
            return None;
        }
        // 45-degree chamfer at the bump base (instead of a sharp 90-degree
        // bend): `(t0-ch_b,0) -> (t0,ch_b) -> (t0,amp-ch) ...`. Clamp `ch_b`
        // so the diagonal clears the neighbouring bump and the vertical legs
        // keep `amp >= 2*ch_b + 50_000`.
        let mut ch_b = ch.max(0.0);
        if amp < 2.0 * ch_b + 50_000.0 {
            ch_b = ((amp - 50_000.0) / 2.0).max(0.0);
        }
        let prev_limit = if i == 0 {
            (seg.width_nm as f64) * 0.5
        } else {
            (i as f64 - 0.5) * span + bw * 0.5 + margin // prev bump's t1 + margin
        };
        let next_limit = if i + 1 >= k {
            len - (seg.width_nm as f64) * 0.5
        } else {
            ((i + 1) as f64 + 0.5) * span - bw * 0.5 - margin // next bump's t0 - margin
        };
        ch_b = ch_b
            .min((t0 - prev_limit) * 0.5)
            .min((next_limit - t1) * 0.5);
        if ch_b < 10_000.0 {
            return None;
        }
        verts.push(pt(t0 - ch_b, 0.0));
        verts.push(pt(t0, ch_b));
        verts.push(pt(t0, amp - ch));
        verts.push(pt(t0 + ch, amp));
        verts.push(pt(t1 - ch, amp));
        verts.push(pt(t1, amp - ch));
        verts.push(pt(t1, ch_b));
        verts.push(pt(t1 + ch_b, 0.0));
    }
    verts.push((seg.bx_nm, seg.by_nm));

    let mut out = Vec::with_capacity(verts.len());
    for w in verts.windows(2) {
        if w[0] != w[1] {
            out.push(SegmentIR {
                net_id: seg.net_id,
                layer_idx: seg.layer_idx,
                width_nm: seg.width_nm,
                ax_nm: w[0].0,
                ay_nm: w[0].1,
                bx_nm: w[1].0,
                by_nm: w[1].1,
            });
        }
    }
    if out.len() < 3 {
        None
    } else {
        Some(out)
    }
}

/// Bisect the amplitude at which `k` bumps lengthen `seg` by `gain_nm`.
pub(super) fn amp_for_gain(
    seg: &SegmentIR,
    k: usize,
    bump_w_nm: i64,
    gain_nm: f64,
    max_amp_nm: i64,
) -> i64 {
    amp_for_gain_min_amp(seg, k, bump_w_nm, gain_nm, max_amp_nm, 150_000)
}

pub(super) fn amp_for_gain_min_amp(
    seg: &SegmentIR,
    k: usize,
    bump_w_nm: i64,
    gain_nm: f64,
    max_amp_nm: i64,
    min_amp_nm: i64,
) -> i64 {
    let old_len = seg_len_nm(seg);
    let mut lo = min_amp_nm;
    let mut hi = max_amp_nm;
    for _ in 0..14 {
        let mid = (lo + hi) / 2;
        let g = build_meander_chain_min_amp(seg, k, mid, 1.0, bump_w_nm, min_amp_nm)
            .map(|ch| ch.iter().map(seg_len_nm).sum::<f64>() - old_len)
            .unwrap_or(0.0);
        if g < gain_nm {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    ((lo + hi) / 2).clamp(min_amp_nm, max_amp_nm)
}
