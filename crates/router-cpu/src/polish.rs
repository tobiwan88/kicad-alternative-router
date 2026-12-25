//! Deterministic, DRC-checked post-route polish passes with atomic rollback.
//!
//! All passes operate only on mutable copper (`sid >= drc.fixed_seg_count`,
//! `vid >= drc.fixed_via_count`). Every mutation is atomic: originals are
//! removed, replacement segments/vias are legality-checked against the live
//! [`DrcEngine`], and on any failure the exact original items are re-inserted
//! so the board state is geometrically unchanged.

use std::collections::{HashMap, HashSet};

use drc_check::DrcEngine;
use grid_core::geom::{dist_pt_seg, dist_seg_obb, dist_seg_seg, point_in_polygon};
use grid_core::{
    net_tag, pad_to_point_dist, BoardIR, CompiledConstraints, NetId, PadIR, PadShape, SegmentIR,
    ViaIR,
};

// ---------------------------------------------------------------------------
// Small geometry helpers
// ---------------------------------------------------------------------------

#[inline]
fn seg_len(s: &SegmentIR) -> f64 {
    ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64)
}

#[inline]
fn pt_len(ax: i64, ay: i64, bx: i64, by: i64) -> f64 {
    ((bx - ax) as f64).hypot((by - ay) as f64)
}

/// Angle (degrees) between vectors `(ax, ay)` and `(bx, by)`.
#[inline]
fn angle_between_deg(ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
    let la = ax.hypot(ay);
    let lb = bx.hypot(by);
    if la <= 0.0 || lb <= 0.0 {
        return 0.0;
    }
    let cos = ((ax * bx + ay * by) / (la * lb)).clamp(-1.0, 1.0);
    cos.acos().to_degrees()
}

/// The endpoint of `s` opposite `pt`, or `None` if `pt` is not an endpoint
/// (or the segment is a degenerate loop at `pt`).
fn other_end(s: &SegmentIR, pt: (i64, i64)) -> Option<(i64, i64)> {
    if (s.ax_nm, s.ay_nm) == pt && (s.bx_nm, s.by_nm) != pt {
        Some((s.bx_nm, s.by_nm))
    } else if (s.bx_nm, s.by_nm) == pt && (s.ax_nm, s.ay_nm) != pt {
        Some((s.ax_nm, s.ay_nm))
    } else {
        None
    }
}

/// Physical copper-contact test: does `pad` touch the centreline segment
/// `(a)-(b)` once the segment half-width and a 2 um tolerance are included?
/// Coarse `bound_r` cull first, then exact circle distance (`dist_pt_seg`
/// minus radius, identical to the minimum of `pad_to_point_dist` over the
/// segment) or exact `dist_seg_obb` for rotated/rectangular pads.
fn pad_touches_segment(pad: &PadIR, a: (i64, i64), b: (i64, i64), seg_width_nm: i64) -> bool {
    let thresh = (seg_width_nm / 2).max(0) as f64 + 2_000.0;
    let centre_d = dist_pt_seg(pad.x_nm, pad.y_nm, a.0, a.1, b.0, b.1);
    if centre_d > pad.bound_r_nm as f64 + thresh {
        return false;
    }
    match pad.shape {
        PadShape::Circle => (centre_d - pad.hx_nm as f64).max(0.0) <= thresh,
        PadShape::Obb => {
            dist_seg_obb(
                a.0,
                a.1,
                b.0,
                b.1,
                pad.x_nm,
                pad.y_nm,
                pad.hx_nm,
                pad.hy_nm,
                pad.corner_r_nm,
                pad.angle_deg,
            ) <= thresh
        }
    }
}

/// True if `(x, y)` lies on GND plane copper on >= 2 distinct layers,
/// where the GND polygon is also the effective plane owner on that layer
/// (so an embedded smaller foreign split plane nested inside a larger GND
/// polygon on the same layer is NOT counted as GND).
fn is_gnd_plane_point(board: &BoardIR, gnd_net: NetId, x: i64, y: i64) -> bool {
    let mut layers: Vec<usize> = Vec::new();
    for p in &board.planes {
        if p.net_id == gnd_net
            && point_in_polygon(x, y, &p.polygon_nm)
            && board.plane_owner_at(x, y, p.layer_idx) == gnd_net
            && !layers.contains(&p.layer_idx)
        {
            layers.push(p.layer_idx);
        }
    }
    layers.len() >= 2
}

/// Does `via` physically span `layer_idx` (allowing either endpoint order)?
#[inline]
fn via_spans_layer(via: &ViaIR, layer_idx: usize) -> bool {
    let lo = via.top_layer.min(via.bottom_layer);
    let hi = via.top_layer.max(via.bottom_layer);
    layer_idx >= lo && layer_idx <= hi
}

#[inline]
fn make_seg(net_id: NetId, layer_idx: usize, width_nm: i64, a: (i64, i64), b: (i64, i64)) -> SegmentIR {
    SegmentIR {
        net_id,
        layer_idx,
        width_nm,
        ax_nm: a.0,
        ay_nm: a.1,
        bx_nm: b.0,
        by_nm: b.1,
    }
}

/// Endpoint of `s` opposite the endpoint lying within `tol_nm` of `p`.
fn other_end_within(s: &SegmentIR, p: (i64, i64), tol_nm: f64) -> Option<(i64, i64)> {
    let da = ((s.ax_nm - p.0) as f64).hypot((s.ay_nm - p.1) as f64);
    let db = ((s.bx_nm - p.0) as f64).hypot((s.by_nm - p.1) as f64);
    if da <= tol_nm && db > tol_nm {
        Some((s.bx_nm, s.by_nm))
    } else if db <= tol_nm && da > tol_nm {
        Some((s.ax_nm, s.ay_nm))
    } else {
        None
    }
}

/// Count acute (< 85 deg) incident segment pairs at each of `points`.
fn count_acute_pairs_at_points(segs: &[SegmentIR], points: &[(i64, i64)]) -> usize {
    let mut count = 0usize;
    for &p in points {
        let mut dirs: Vec<(f64, f64)> = Vec::new();
        for s in segs {
            if let Some(o) = other_end_within(s, p, 2_000.0) {
                dirs.push(((o.0 - p.0) as f64, (o.1 - p.1) as f64));
            }
        }
        for i in 0..dirs.len() {
            for j in (i + 1)..dirs.len() {
                let ang = angle_between_deg(dirs[i].0, dirs[i].1, dirs[j].0, dirs[j].1);
                if ang < 85.0 {
                    count += 1;
                }
            }
        }
    }
    count
}

/// True if any acute (< 85 deg) pair at `p` involves a segment whose index
/// in `segs` is in `new_idx`.
fn has_acute_pair_involving(segs: &[SegmentIR], new_idx: &HashSet<usize>, p: (i64, i64)) -> bool {
    let mut inc: Vec<(usize, (f64, f64))> = Vec::new();
    for (idx, s) in segs.iter().enumerate() {
        if let Some(o) = other_end_within(s, p, 2_000.0) {
            inc.push((idx, ((o.0 - p.0) as f64, (o.1 - p.1) as f64)));
        }
    }
    for i in 0..inc.len() {
        for j in (i + 1)..inc.len() {
            if !new_idx.contains(&inc[i].0) && !new_idx.contains(&inc[j].0) {
                continue;
            }
            let ang = angle_between_deg(inc[i].1.0, inc[i].1.1, inc[j].1.0, inc[j].1.1);
            if ang < 85.0 {
                return true;
            }
        }
    }
    false
}

#[inline]
fn proj_along_nm(px: i64, py: i64, v: (i64, i64), b: (i64, i64), len: f64) -> f64 {
    if len <= 0.0 {
        return 0.0;
    }
    (((px - v.0) as f64) * ((b.0 - v.0) as f64) + ((py - v.1) as f64) * ((b.1 - v.1) as f64)) / len
}

#[inline]
fn point_at_along(v: (i64, i64), b: (i64, i64), t: f64, len: f64) -> (f64, f64) {
    if len <= 0.0 {
        return (v.0 as f64, v.1 as f64);
    }
    (
        v.0 as f64 + (b.0 - v.0) as f64 * (t / len),
        v.1 as f64 + (b.1 - v.1) as f64 * (t / len),
    )
}

/// True if any other same-net segment / via / pad touches the open interior
/// of `v -> b` (further than `width/2 + 2 um` from both endpoints). Removing
/// `v -> b` would sever such a branch, so the candidate must be skipped.
/// Branches touching only at `v` or `b` do not block.
fn interior_touch_blocked(
    board: &BoardIR,
    drc: &DrcEngine,
    net_id: NetId,
    layer_idx: usize,
    v: (i64, i64),
    b: (i64, i64),
    width_nm: i64,
    exclude: [usize; 2],
) -> bool {
    let len = pt_len(v.0, v.1, b.0, b.1);
    if len <= 0.0 {
        return true;
    }
    let margin = (width_nm / 2).max(0) as f64 + 2_000.0;
    let interior = |t: f64| t > margin && len - t > margin;
    for (oid, opt) in drc.segs.iter().enumerate() {
        let Some(o) = opt else { continue };
        if oid == exclude[0] || oid == exclude[1] || o.net_id != net_id || o.layer_idx != layer_idx {
            continue;
        }
        let thresh = (width_nm / 2 + o.width_nm / 2 + 2_000).max(0) as f64;
        if dist_seg_seg(v.0, v.1, b.0, b.1, o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm) > thresh {
            continue;
        }
        let mut cand_ts = vec![
            proj_along_nm(o.ax_nm, o.ay_nm, v, b, len).clamp(0.0, len),
            proj_along_nm(o.bx_nm, o.by_nm, v, b, len).clamp(0.0, len),
            len / 2.0,
        ];
        cand_ts.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
        cand_ts.dedup_by(|x, y| (*x - *y).abs() <= 1.0);
        for t in cand_ts {
            if !interior(t) {
                continue;
            }
            let (qx, qy) = point_at_along(v, b, t, len);
            if dist_pt_seg(qx as i64, qy as i64, o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm) <= thresh {
                return true;
            }
        }
    }
    for opt in drc.vias.iter() {
        let Some(via) = opt else { continue };
        if via.net_id != net_id || !via_spans_layer(via, layer_idx) {
            continue;
        }
        let t = proj_along_nm(via.x_nm, via.y_nm, v, b, len);
        if !interior(t) {
            continue;
        }
        let dv = ((via.x_nm - v.0) as f64).hypot((via.y_nm - v.1) as f64);
        let db = ((via.x_nm - b.0) as f64).hypot((via.y_nm - b.1) as f64);
        if dv <= margin || db <= margin {
            continue;
        }
        let thresh = (width_nm / 2 + via.diameter_nm / 2 + 2_000).max(0) as f64;
        if dist_pt_seg(via.x_nm, via.y_nm, v.0, v.1, b.0, b.1) <= thresh {
            return true;
        }
    }
    if len > 2.0 * margin {
        let vin = (
            (v.0 as f64 + (b.0 - v.0) as f64 * (margin / len)).round() as i64,
            (v.1 as f64 + (b.1 - v.1) as f64 * (margin / len)).round() as i64,
        );
        let bin = (
            (b.0 as f64 - (b.0 - v.0) as f64 * (margin / len)).round() as i64,
            (b.1 as f64 - (b.1 - v.1) as f64 * (margin / len)).round() as i64,
        );
        for pad in &board.pads {
            if pad.net_id != net_id || (pad.layer_mask & (1u64 << layer_idx)) == 0 {
                continue;
            }
            // The fanout pad at `v` (or a pad at `b`) is expected; only a pad
            // touching the interior away from both endpoints blocks.
            if pad_to_point_dist(pad, v.0, v.1) <= 2_000.0 || pad_to_point_dist(pad, b.0, b.1) <= 2_000.0 {
                continue;
            }
            if pad_touches_segment(pad, vin, bin, width_nm) {
                return true;
            }
        }
    }
    false
}

#[inline]
fn quant_um_1(x_nm: i64) -> i64 {
    ((x_nm as f64) / 1_000.0).round() as i64
}

// ---------------------------------------------------------------------------
// 1. Acute-angle elimination (chafering)
// ---------------------------------------------------------------------------

pub fn eliminate_acute_angles(
    board: &BoardIR,
    drc: &mut DrcEngine,
    exempt_nets: &HashSet<NetId>,
) -> usize {
    let fixed = drc.fixed_seg_count;
    let mut total = 0usize;

    for _pass in 0..2 {
        // Rebuild adjacency (including fixed copper, so a degree-2 test never
        // breaks a T-junction attached to fixed copper).
        let mut vertex_map: HashMap<(NetId, usize, i64, i64), Vec<usize>> = HashMap::new();
        for (sid, opt) in drc.segs.iter().enumerate() {
            let Some(seg) = opt else { continue };
            if seg.ax_nm == seg.bx_nm && seg.ay_nm == seg.by_nm {
                continue; // skip zero-length segments
            }
            vertex_map
                .entry((seg.net_id, seg.layer_idx, seg.ax_nm, seg.ay_nm))
                .or_default()
                .push(sid);
            vertex_map
                .entry((seg.net_id, seg.layer_idx, seg.bx_nm, seg.by_nm))
                .or_default()
                .push(sid);
        }
        let mut vertices: Vec<(NetId, usize, i64, i64)> = vertex_map.keys().copied().collect();
        vertices.sort_unstable();

        let mut touched: HashSet<usize> = HashSet::new();
        let mut pass_count = 0usize;

        for key in vertices {
            let ids = &vertex_map[&key];
            if ids.len() != 2 {
                continue; // degree exactly 2 only: no T-junctions / endpoints
            }
            let (sid_a, sid_b) = (ids[0], ids[1]);
            if sid_a == sid_b || touched.contains(&sid_a) || touched.contains(&sid_b) {
                continue;
            }
            if sid_a < fixed || sid_b < fixed {
                continue; // both incident segments must be mutable
            }
            let (net_id, layer_idx, vx, vy) = key;
            if exempt_nets.contains(&net_id) {
                continue;
            }
            let (Some(seg_a), Some(seg_b)) = (drc.segs[sid_a].clone(), drc.segs[sid_b].clone()) else {
                continue;
            };
            if seg_a.width_nm != seg_b.width_nm {
                continue;
            }
            let v = (vx, vy);
            let (Some(outer_a), Some(outer_b)) = (other_end(&seg_a, v), other_end(&seg_b, v)) else {
                continue;
            };
            let len_a = pt_len(vx, vy, outer_a.0, outer_a.1);
            let len_b = pt_len(vx, vy, outer_b.0, outer_b.1);
            if len_a <= 0.0 || len_b <= 0.0 {
                continue;
            }
            // Never chamfer a vertex sitting in pad copper or on a same-net via.
            let mut blocked = false;
            for pad in &board.pads {
                if pad.net_id == net_id
                    && (pad.layer_mask & (1u64 << layer_idx)) != 0
                    && pad_to_point_dist(pad, vx, vy) <= 2_000.0
                {
                    blocked = true;
                    break;
                }
            }
            if blocked {
                continue;
            }
            for opt in drc.vias.iter() {
                let Some(via) = opt else { continue };
                if via.net_id == net_id
                    && ((vx - via.x_nm) as f64).hypot((vy - via.y_nm) as f64) <= 2_000.0
                {
                    blocked = true;
                    break;
                }
            }
            if blocked {
                continue;
            }

            let va = ((outer_a.0 - vx) as f64, (outer_a.1 - vy) as f64);
            let vb = ((outer_b.0 - vx) as f64, (outer_b.1 - vy) as f64);
            let angle = angle_between_deg(va.0, va.1, vb.0, vb.1);
            if !(angle > 1.0 && angle < 88.0) {
                continue;
            }

            let min_len = len_a.min(len_b);
            let w = seg_a.width_nm as f64;
            if w <= 0.0 {
                continue;
            }
            // Never clamp `d` up to `0.8 * w`: on short grid segments that
            // exceeds `0.49 * min_len` (e.g. min_len 175 um, w 300 um) and
            // silently skipped every short 45-degree corner.
            let d = (min_len * 0.45).min(3.0 * w);
            if d < 15_000.0 || d > min_len * 0.48 {
                continue; // segment too short to pull back safely
            }
            let pa = (
                (vx as f64 + va.0 / len_a * d).round() as i64,
                (vy as f64 + va.1 / len_a * d).round() as i64,
            );
            let pb = (
                (vx as f64 + vb.0 / len_b * d).round() as i64,
                (vy as f64 + vb.1 / len_b * d).round() as i64,
            );
            if pa == v || pb == v || pa == outer_a || pb == outer_b || pa == pb {
                continue;
            }
            // Both resulting corner angles must be >= 88 degrees.
            let ang_a = angle_between_deg(
                (outer_a.0 - pa.0) as f64,
                (outer_a.1 - pa.1) as f64,
                (pb.0 - pa.0) as f64,
                (pb.1 - pa.1) as f64,
            );
            let ang_b = angle_between_deg(
                (pa.0 - pb.0) as f64,
                (pa.1 - pb.1) as f64,
                (outer_b.0 - pb.0) as f64,
                (outer_b.1 - pb.1) as f64,
            );
            if ang_a < 88.0 || ang_b < 88.0 {
                continue;
            }
            if pt_len(pa.0, pa.1, pb.0, pb.1) <= 1_000.0 {
                continue;
            }

            // Physical-contact guard: retracting the corner deletes the stub
            // subsegments `v->pa` / `v->pb`. Any same-net copper that touches
            // those stubs (a near-coincident branch, a T-junction anywhere
            // along the retracted 3W stubs, a fixed/mutable via, or a pad)
            // would be severed by the chamfer, so skip this corner entirely.
            // Exact-coordinate checks alone have blind spots here.
            let stubs: [((i64, i64), (i64, i64)); 2] = [(v, pa), (v, pb)];
            let mut stub_blocked = false;
            for (oid, opt) in drc.segs.iter().enumerate() {
                let Some(o) = opt else { continue };
                if oid == sid_a || oid == sid_b || o.net_id != net_id || o.layer_idx != layer_idx {
                    continue;
                }
                let thresh = (seg_a.width_nm / 2 + o.width_nm / 2 + 2_000) as f64;
                for &(s0, s1) in &stubs {
                    if dist_seg_seg(s0.0, s0.1, s1.0, s1.1, o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm)
                        <= thresh
                    {
                        stub_blocked = true;
                        break;
                    }
                }
                if stub_blocked {
                    break;
                }
            }
            if !stub_blocked {
                for opt in drc.vias.iter() {
                    let Some(via) = opt else { continue };
                    if via.net_id != net_id || !via_spans_layer(via, layer_idx) {
                        continue;
                    }
                    let thresh = (seg_a.width_nm / 2 + via.diameter_nm / 2 + 2_000) as f64;
                    for &(s0, s1) in &stubs {
                        if dist_pt_seg(via.x_nm, via.y_nm, s0.0, s0.1, s1.0, s1.1) <= thresh {
                            stub_blocked = true;
                            break;
                        }
                    }
                    if stub_blocked {
                        break;
                    }
                }
            }
            if !stub_blocked {
                for pad in &board.pads {
                    if pad.net_id != net_id || (pad.layer_mask & (1u64 << layer_idx)) == 0 {
                        continue;
                    }
                    for (stub_i, &(s0, s1)) in stubs.iter().enumerate() {
                        // Own-pad exception: if the pad already touches the
                        // remaining shortened leg (`outer_* -> p_*`), that leg
                        // keeps full connection to the pad, so a stub touching
                        // the same pad does not block the chamfer.
                        let (outer, _kept_end) = if stub_i == 0 {
                            (outer_a, pa)
                        } else {
                            (outer_b, pb)
                        };
                        // Authorize only on true zero-gap pad contact at the
                        // kept leg's outer endpoint (not the 2 um tolerance
                        // inside pad_touches_segment): a near-miss pad must
                        // not justify deleting the stub that feeds it.
                        if pad_to_point_dist(pad, outer.0, outer.1) <= 0.5 {
                            continue;
                        }
                        if pad_touches_segment(pad, s0, s1, seg_a.width_nm) {
                            stub_blocked = true;
                            break;
                        }
                    }
                    if stub_blocked {
                        break;
                    }
                }
            }
            if stub_blocked {
                continue;
            }

            let new_segs = [
                make_seg(net_id, layer_idx, seg_a.width_nm, outer_a, pa),
                make_seg(net_id, layer_idx, seg_a.width_nm, pa, pb),
                make_seg(net_id, layer_idx, seg_a.width_nm, pb, outer_b),
            ];

            // Atomic chamfer: remove originals, legality-check replacements,
            // restore the exact originals on any failure.
            drc.remove_segment(sid_a);
            drc.remove_segment(sid_b);
            touched.insert(sid_a);
            touched.insert(sid_b);
            let mut ok = true;
            for ns in &new_segs {
                if !drc.is_segment_legal(ns, None) {
                    ok = false;
                    break;
                }
            }
            if ok {
                for ns in new_segs {
                    drc.add_segment(ns);
                }
                pass_count += 1;
            } else {
                drc.add_segment(seg_a);
                drc.add_segment(seg_b);
            }
        }
        total += pass_count;
        if pass_count == 0 {
            break;
        }
    }

    // Phase 2: pad-fanout acute eliminator. ~90% of acute angles occur at pad
    // centres where >= 2 MST tasks start at the same pad and exit to adjacent
    // tap ports at 6-78 deg; Phase 1 cannot touch those (pad at the vertex,
    // degree != 2). Restricted to pad-centre vertices with degree >= 2 so
    // genuine non-pad T-junctions stay untouched. Per pair: keep the short
    // leg, re-route the long leg via a perpendicular T-split on the short
    // leg (Candidate 1) or a direct obtuse bridge from the short leg's far
    // end (Candidate 2), only on a strict acute-pair decrease with no new
    // acute at M / A, an unbranched interior on the long leg, and clean DRC.
    for _pass in 0..3 {
        let mut vertex_map: HashMap<(NetId, usize, i64, i64), Vec<usize>> = HashMap::new();
        for (sid, opt) in drc.segs.iter().enumerate() {
            let Some(seg) = opt else { continue };
            if seg.ax_nm == seg.bx_nm && seg.ay_nm == seg.by_nm {
                continue;
            }
            for &(ex, ey) in &[(seg.ax_nm, seg.ay_nm), (seg.bx_nm, seg.by_nm)] {
                let e = vertex_map
                    .entry((seg.net_id, seg.layer_idx, quant_um_1(ex), quant_um_1(ey)))
                    .or_default();
                if !e.contains(&sid) {
                    e.push(sid);
                }
            }
        }
        let mut vertices: Vec<(NetId, usize, i64, i64)> = vertex_map.keys().copied().collect();
        vertices.sort_unstable();
        let mut touched: HashSet<usize> = HashSet::new();
        let mut pass_count = 0usize;

        for key in vertices {
            let ids = vertex_map[&key].clone();
            if ids.len() < 2 {
                continue;
            }
            let (net_id, layer_idx, qx, qy) = key;
            if exempt_nets.contains(&net_id) {
                continue;
            }
            // Canonical vertex + pad-centre gate: a same-net pad on this
            // layer must cover (within 2 um) an endpoint in this bucket.
            let mut v_rep: Option<(i64, i64)> = None;
            let mut at_pad = false;
            for &sid in &ids {
                let Some(seg) = &drc.segs[sid] else { continue };
                for &(ex, ey) in &[(seg.ax_nm, seg.ay_nm), (seg.bx_nm, seg.by_nm)] {
                    if quant_um_1(ex) != qx || quant_um_1(ey) != qy {
                        continue;
                    }
                    if v_rep.is_none() {
                        v_rep = Some((ex, ey));
                    }
                    if !at_pad
                        && board.pads.iter().any(|pad| {
                            pad.net_id == net_id
                                && (pad.layer_mask & (1u64 << layer_idx)) != 0
                                && pad_to_point_dist(pad, ex, ey) <= 2_000.0
                        })
                    {
                        at_pad = true;
                    }
                }
            }
            let Some(v) = v_rep else { continue };
            if !at_pad {
                continue;
            }

            let mut fixed_at_vertex = false;
            for ii in 0..ids.len() {
                if fixed_at_vertex {
                    break;
                }
                for jj in (ii + 1)..ids.len() {
                    let (sid_1, sid_2) = (ids[ii], ids[jj]);
                    if sid_1 == sid_2 || touched.contains(&sid_1) || touched.contains(&sid_2) {
                        continue;
                    }
                    if sid_1 < fixed || sid_2 < fixed {
                        continue; // both legs must be mutable
                    }
                    let (Some(seg_1), Some(seg_2)) =
                        (drc.segs[sid_1].clone(), drc.segs[sid_2].clone())
                    else {
                        continue;
                    };
                    if seg_1.width_nm != seg_2.width_nm || seg_1.width_nm <= 0 {
                        continue;
                    }
                    let (Some(end_1), Some(end_2)) = (
                        other_end_within(&seg_1, v, 2_000.0),
                        other_end_within(&seg_2, v, 2_000.0),
                    ) else {
                        continue;
                    };
                    let len_1 = pt_len(v.0, v.1, end_1.0, end_1.1);
                    let len_2 = pt_len(v.0, v.1, end_2.0, end_2.1);
                    if len_1 <= 0.0 || len_2 <= 0.0 {
                        continue;
                    }
                    // Short leg = sid_s (v -> A), long leg = sid_l (v -> B).
                    let (sid_s, seg_s, a_pt, len_s, sid_l, seg_l, b_pt, _len_l) =
                        if len_1 <= len_2 {
                            (sid_1, seg_1.clone(), end_1, len_1, sid_2, seg_2.clone(), end_2, len_2)
                        } else {
                            (sid_2, seg_2.clone(), end_2, len_2, sid_1, seg_1.clone(), end_1, len_1)
                        };
                    let width_nm = seg_s.width_nm;
                    if len_s < 20_000.0 {
                        continue;
                    }
                    let va = ((a_pt.0 - v.0) as f64, (a_pt.1 - v.1) as f64);
                    let vb = ((b_pt.0 - v.0) as f64, (b_pt.1 - v.1) as f64);
                    let angle = angle_between_deg(va.0, va.1, vb.0, vb.1);
                    if !(angle > 0.5 && angle < 85.0) {
                        continue;
                    }
                    // No other same-net branch may tap the open interior of
                    // the long leg being removed. (Splitting the short leg
                    // keeps its exact copper, so branches on it stay intact.)
                    if interior_touch_blocked(board, drc, net_id, layer_idx, v, b_pt, width_nm, [sid_s, sid_l]) {
                        continue;
                    }
                    let u_s = (va.0 / len_s, va.1 / len_s);
                    let t = (vb.0 * va.0 + vb.1 * va.1) / len_s;

                    // Candidate list: (replacements, remove_ids, m_if_tsplit)
                    let mut candidates: Vec<(Vec<SegmentIR>, Vec<usize>, Option<(i64, i64)>)> = Vec::new();
                    if t >= 0.18 * len_s && t <= 0.88 * len_s {
                        let m = (
                            (v.0 as f64 + u_s.0 * t).round() as i64,
                            (v.1 as f64 + u_s.1 * t).round() as i64,
                        );
                        if m != v && m != a_pt {
                            let mut repl = Vec::new();
                            for &(p, q) in &[(v, m), (m, a_pt), (m, b_pt)] {
                                if p != q {
                                    repl.push(make_seg(net_id, layer_idx, width_nm, p, q));
                                }
                            }
                            if !repl.is_empty() {
                                candidates.push((repl, vec![sid_s, sid_l], Some(m)));
                            }
                        }
                    }
                    candidates.push((
                        vec![make_seg(net_id, layer_idx, width_nm, a_pt, b_pt)],
                        vec![sid_l],
                        None,
                    ));

                    let base_segs: Vec<SegmentIR> = drc
                        .segs
                        .iter()
                        .filter_map(|o| o.clone())
                        .filter(|s| s.net_id == net_id && s.layer_idx == layer_idx)
                        .collect();

                    let orig_sid_s = sid_s;
                    let orig_sid_l = sid_l;
                    let mut live_sid_s = sid_s;
                    let mut live_sid_l = sid_l;
                    for (new_segs, remove_ids, m_pt) in candidates {
                        // Refresh stale ids: a Candidate-1 rollback re-inserts
                        // originals under NEW segment ids.
                        let eff_remove_ids: Vec<usize> = remove_ids
                            .iter()
                            .map(|&rid| {
                                if rid == orig_sid_s {
                                    live_sid_s
                                } else if rid == orig_sid_l {
                                    live_sid_l
                                } else {
                                    rid
                                }
                            })
                            .collect();
                        let mut points: Vec<(i64, i64)> = vec![v, a_pt, b_pt];
                        if let Some(m) = m_pt {
                            points.push(m);
                        }
                        let before_acutes = count_acute_pairs_at_points(&base_segs, &points);
                        let mut after_segs: Vec<SegmentIR> = base_segs.clone();
                        // Remove originals from the virtual list by matching
                        // the exact original geometries.
                        let orig_to_remove: Vec<SegmentIR> = eff_remove_ids
                            .iter()
                            .map(|&rid| {
                                if rid == live_sid_s {
                                    seg_s.clone()
                                } else {
                                    seg_l.clone()
                                }
                            })
                            .collect();
                        for orig in &orig_to_remove {
                            if let Some(pos) = after_segs.iter().position(|s| {
                                s.ax_nm == orig.ax_nm
                                    && s.ay_nm == orig.ay_nm
                                    && s.bx_nm == orig.bx_nm
                                    && s.by_nm == orig.by_nm
                            }) {
                                after_segs.remove(pos);
                            }
                        }
                        let new_start = after_segs.len();
                        after_segs.extend(new_segs.iter().cloned());
                        let new_idx: HashSet<usize> =
                            (new_start..after_segs.len()).collect();
                        let after_acutes = count_acute_pairs_at_points(&after_segs, &points);
                        if !(after_acutes < before_acutes) {
                            continue;
                        }
                        // No NEW acute pair involving a new segment at M
                        // (T-split) or at A (direct bridge).
                        if let Some(m) = m_pt {
                            if has_acute_pair_involving(&after_segs, &new_idx, m) {
                                continue;
                            }
                        } else if has_acute_pair_involving(&after_segs, &new_idx, a_pt) {
                            continue;
                        }

                        // Atomic commit with DRC rollback.
                        touched.insert(live_sid_s);
                        touched.insert(live_sid_l);
                        for &rid in &eff_remove_ids {
                            drc.remove_segment(rid);
                        }
                        let mut ok = true;
                        for ns in &new_segs {
                            if !drc.is_segment_legal(ns, None) {
                                ok = false;
                                break;
                            }
                        }
                        if ok {
                            for ns in new_segs {
                                drc.add_segment(ns);
                            }
                            pass_count += 1;
                            fixed_at_vertex = true;
                            break; // next vertex; remaining pairs next pass
                        }
                        for (rid, orig) in eff_remove_ids.iter().zip(orig_to_remove.iter()) {
                            let new_id = drc.add_segment(orig.clone());
                            if *rid == live_sid_s {
                                live_sid_s = new_id;
                            } else if *rid == live_sid_l {
                                live_sid_l = new_id;
                            }
                        }
                    }
                }
            }
        }
        total += pass_count;
        if pass_count == 0 {
            break;
        }
    }
    total
}

// ---------------------------------------------------------------------------
// 2. Short-hop via pruning (multilayer)
// ---------------------------------------------------------------------------

fn bridge_candidates(
    net_id: NetId,
    layer_idx: usize,
    width_nm: i64,
    p: (i64, i64),
    q: (i64, i64),
) -> Vec<Vec<SegmentIR>> {
    let mut out: Vec<Vec<SegmentIR>> = Vec::new();
    let push = |pts: &[(i64, i64)], out: &mut Vec<Vec<SegmentIR>>| {
        let mut segs = Vec::new();
        for w in pts.windows(2) {
            if w[0] != w[1] {
                segs.push(make_seg(net_id, layer_idx, width_nm, w[0], w[1]));
            }
        }
        if !segs.is_empty() {
            out.push(segs);
        }
    };
    // Direct.
    push(&[p, q], &mut out);
    let dx = q.0 - p.0;
    let dy = q.1 - p.1;
    let sx = dx.signum();
    let sy = dy.signum();
    // Both 45-degree octilinear doglegs (diagonal first from either end).
    if dx.abs() >= dy.abs() && dy != 0 {
        let a = (p.0 + sx * dy.abs(), p.1 + sy * dy.abs());
        push(&[p, a, q], &mut out);
        let b = (q.0 - sx * dy.abs(), q.1 - sy * dy.abs());
        push(&[p, b, q], &mut out);
    } else if dx != 0 {
        let a = (p.0 + sx * dx.abs(), p.1 + sy * dx.abs());
        push(&[p, a, q], &mut out);
        let b = (q.0 - sx * dx.abs(), q.1 - sy * dx.abs());
        push(&[p, b, q], &mut out);
    }
    // Both L corners as a final fallback.
    push(&[p, (q.0, p.1), q], &mut out);
    push(&[p, (p.0, q.1), q], &mut out);
    out
}

struct HopCandidate {
    via_ids_to_remove: Vec<usize>,
    orig_vias: Vec<ViaIR>,
    orig_chain: Vec<SegmentIR>,
    chain_ids: Vec<usize>,
    bridges: Vec<Vec<SegmentIR>>,
}

pub fn prune_short_hop_vias_ml(
    board: &BoardIR,
    drc: &mut DrcEngine,
    constraints: &CompiledConstraints,
    exempt_nets: &HashSet<NetId>,
) -> usize {
    if board.num_layers() < 3 {
        return 0;
    }
    let fixed_seg = drc.fixed_seg_count;
    let fixed_via = drc.fixed_via_count;

    // Snapshot adjacency from active copper.
    let mut vertex_segs: HashMap<(NetId, usize, i64, i64), Vec<usize>> = HashMap::new();
    for (sid, opt) in drc.segs.iter().enumerate() {
        let Some(seg) = opt else { continue };
        if seg.ax_nm == seg.bx_nm && seg.ay_nm == seg.by_nm {
            continue;
        }
        vertex_segs
            .entry((seg.net_id, seg.layer_idx, seg.ax_nm, seg.ay_nm))
            .or_default()
            .push(sid);
        vertex_segs
            .entry((seg.net_id, seg.layer_idx, seg.bx_nm, seg.by_nm))
            .or_default()
            .push(sid);
    }
    let mutable_vias: Vec<usize> = (fixed_via..drc.vias.len())
        .filter(|&vid| drc.vias[vid].is_some())
        .collect();
    // All active vias (fixed included) for intermediate/nearby detection: a
    // fixed via sitting on the hop chain must block pruning even though only
    // mutable v1/v2 may ever be removed.
    let all_vias: Vec<usize> = (0..drc.vias.len())
        .filter(|&vid| drc.vias[vid].is_some())
        .collect();

    let seg_at = |vertex_segs: &HashMap<(NetId, usize, i64, i64), Vec<usize>>,
                  drc: &DrcEngine,
                  net: NetId,
                  layer: usize,
                  x: i64,
                  y: i64|
     -> Vec<usize> {
        vertex_segs
            .get(&(net, layer, x, y))
            .map(|ids| {
                ids.iter()
                    .copied()
                    .filter(|&sid| drc.segs[sid].is_some())
                    .collect()
            })
            .unwrap_or_default()
    };

    // Layers on which `via` sits inside a same-net copper plane polygon,
    // across every layer spanned by the via. Such a plane connection must
    // never be severed by pruning the via.
    let plane_layers = |via: &ViaIR| -> HashSet<usize> {
        let mut layers = HashSet::new();
        let lo = via.top_layer.min(via.bottom_layer);
        let hi = via.top_layer.max(via.bottom_layer).min(board.num_layers().saturating_sub(1));
        for l in lo..=hi {
            if board.plane_owner_at(via.x_nm, via.y_nm, l) == via.net_id
                || board.planes.iter().any(|p| {
                    p.layer_idx == l
                        && p.net_id == via.net_id
                        && point_in_polygon(via.x_nm, via.y_nm, &p.polygon_nm)
                })
            {
                layers.insert(l);
            }
        }
        layers
    };

    let layers_touched = |drc: &DrcEngine, via: &ViaIR| -> HashSet<usize> {
        let mut layers = HashSet::new();
        for layer in 0..board.num_layers() {
            if !seg_at(&vertex_segs, drc, via.net_id, layer, via.x_nm, via.y_nm).is_empty() {
                layers.insert(layer);
                continue;
            }
            // Physical overlap, not just exact endpoint coincidence: a segment
            // passing within via/segment half-widths (+2 um) of the via centre
            // on this layer is connected to the via.
            let phys = drc.segs.iter().filter_map(|s| s.as_ref()).any(|s| {
                s.net_id == via.net_id
                    && s.layer_idx == layer
                    && dist_pt_seg(via.x_nm, via.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
                        <= (via.diameter_nm / 2 + s.width_nm / 2 + 2_000) as f64
            });
            if phys {
                layers.insert(layer);
            }
        }
        // Same-net plane copper under the via on any spanned layer counts as
        // a connection on that layer.
        layers.extend(plane_layers(via));
        for pad in &board.pads {
            if pad.net_id == via.net_id && pad_to_point_dist(pad, via.x_nm, via.y_nm) <= 2_000.0 {
                for layer in 0..board.num_layers() {
                    if (pad.layer_mask & (1u64 << layer)) != 0 {
                        layers.insert(layer);
                    }
                }
            }
        }
        layers
    };

    let pad_on_layer = |via: &ViaIR, layer: usize| -> bool {
        board.pads.iter().any(|pad| {
            pad.net_id == via.net_id
                && (pad.layer_mask & (1u64 << layer)) != 0
                && pad_to_point_dist(pad, via.x_nm, via.y_nm) <= 2_000.0
        })
    };

    let mut candidates: Vec<HopCandidate> = Vec::new();
    let mut claimed_segs: HashSet<usize> = HashSet::new();
    let mut claimed_vias: HashSet<usize> = HashSet::new();

    for &v1_id in &mutable_vias {
        if claimed_vias.contains(&v1_id) {
            continue;
        }
        let Some(v1) = drc.vias[v1_id].clone() else { continue };
        let net_id = v1.net_id;
        if exempt_nets.contains(&net_id) {
            continue;
        }
        // Candidate hop layers: layers with exactly one incident mutable segment.
        let mut hop_layers: Vec<usize> = Vec::new();
        for layer in 0..board.num_layers() {
            let ids = seg_at(&vertex_segs, drc, net_id, layer, v1.x_nm, v1.y_nm);
            if ids.len() == 1 && ids[0] >= fixed_seg {
                hop_layers.push(layer);
            }
        }
        hop_layers.sort_unstable();

        for l_hop in hop_layers {
            if claimed_vias.contains(&v1_id) {
                break;
            }
            // Walk the chain: 1..=3 mutable segments on l_hop, v1 -> ... -> v2.
            let mut chain_ids: Vec<usize> = Vec::new();
            let mut total_len = 0.0f64;
            let mut cur: (i64, i64) = (v1.x_nm, v1.y_nm);
            let mut prev_seg: Option<usize> = None;
            let mut v2_id: Option<usize> = None;
            let mut walk_ok = true;
            for _step in 0..3 {
                let incident = seg_at(&vertex_segs, drc, net_id, l_hop, cur.0, cur.1);
                let next_id = match prev_seg {
                    None => {
                        if incident.len() == 1 {
                            Some(incident[0])
                        } else {
                            None
                        }
                    }
                    Some(prev) => {
                        // Intermediate vertices must have degree exactly 2.
                        if incident.len() == 2 {
                            incident.iter().copied().find(|&s| s != prev)
                        } else {
                            None
                        }
                    }
                };
                let Some(next_id) = next_id else {
                    walk_ok = false;
                    break;
                };
                if next_id < fixed_seg || claimed_segs.contains(&next_id) {
                    walk_ok = false;
                    break;
                }
                let Some(seg) = drc.segs[next_id].clone() else {
                    walk_ok = false;
                    break;
                };
                if seg_len(&seg) <= 0.0 {
                    walk_ok = false;
                    break;
                }
                let Some(other) = other_end(&seg, cur) else {
                    walk_ok = false;
                    break;
                };
                total_len += seg_len(&seg);
                if total_len > 3_500_000.0 {
                    walk_ok = false;
                    break;
                }
                chain_ids.push(next_id);
                // A mutable same-net via at `other` (other than v1) ends the hop.
                let end_via = mutable_vias.iter().copied().find(|&vid| {
                    vid != v1_id
                        && drc.vias[vid]
                            .as_ref()
                            .map_or(false, |v| v.net_id == net_id && v.x_nm == other.0 && v.y_nm == other.1)
                });
                if let Some(ev) = end_via {
                    v2_id = Some(ev);
                    break;
                }
                // Intermediate vertex: no same-net pad or any other same-net via on it.
                let pad_block = board.pads.iter().any(|pad| {
                    pad.net_id == net_id && pad_to_point_dist(pad, other.0, other.1) <= 2_000.0
                });
                let via_block = all_vias.iter().any(|&vid| {
                    vid != v1_id
                        && drc.vias[vid].as_ref().map_or(false, |v| {
                            v.net_id == net_id
                                && dist_pt_seg(v.x_nm, v.y_nm, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm)
                                    <= (seg.width_nm / 2 + v.diameter_nm / 2 + 2_000) as f64
                        })
                });
                if pad_block || via_block {
                    walk_ok = false;
                    break;
                }
                prev_seg = Some(next_id);
                cur = other;
            }
            if !walk_ok {
                continue;
            }
            let Some(v2_id) = v2_id else { continue };
            if claimed_vias.contains(&v2_id) {
                continue;
            }
            let Some(v2) = drc.vias[v2_id].clone() else { continue };
            if seg_at(&vertex_segs, drc, net_id, l_hop, v2.x_nm, v2.y_nm).len() != 1 {
                continue; // a branch on l_hop at v2 would be disconnected
            }
            // Common host layer: both vias touch it, neither touches a third layer.
            let touched1 = layers_touched(drc, &v1);
            let touched2 = layers_touched(drc, &v2);
            let mut host: Option<usize> = None;
            let mut host_options: Vec<usize> = touched1
                .iter()
                .copied()
                .filter(|&l| l != l_hop && touched2.contains(&l))
                .collect();
            host_options.sort_unstable();
            for l_host in host_options {
                if !constraints.is_layer_allowed(net_id, l_host) {
                    continue;
                }
                let ok1 = touched1.iter().all(|&l| l == l_hop || l == l_host);
                let ok2 = touched2.iter().all(|&l| l == l_hop || l == l_host);
                if ok1 && ok2 {
                    host = Some(l_host);
                    break;
                }
            }
            let Some(l_host) = host else { continue };

            // Plane guard (P1#1): if either via connects to a same-net plane
            // on l_hop or on any layer other than l_host, the via is required
            // for that plane connection — skip pruning this hop entirely.
            let via_required_for_plane = plane_layers(&v1)
                .iter()
                .chain(plane_layers(&v2).iter())
                .any(|&l| l != l_host);
            if via_required_for_plane {
                continue;
            }

            // Physical-contact guard over the whole hop chain (P1#2): no
            // other same-net segment on l_hop, no other same-net via
            // (fixed vias included), and no same-net pad on l_hop may touch
            // a chain segment. Pads already keeping a via on l_hop
            // (pad_to_point_dist <= 2 um at v1/v2) are handled by keep_v1/
            // keep_v2 below, so they do not block here.
            let mut chain_blocked = false;
            for &sid in &chain_ids {
                let Some(s) = drc.segs[sid].clone() else {
                    chain_blocked = true;
                    break;
                };
                for (oid, opt) in drc.segs.iter().enumerate() {
                    let Some(o) = opt else { continue };
                    if chain_ids.contains(&oid)
                        || o.net_id != net_id
                        || o.layer_idx != l_hop
                    {
                        continue;
                    }
                    if dist_seg_seg(s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm, o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm)
                        <= (s.width_nm / 2 + o.width_nm / 2 + 2_000) as f64
                    {
                        chain_blocked = true;
                        break;
                    }
                }
                if chain_blocked {
                    break;
                }
                for &vid in &all_vias {
                    if vid == v1_id || vid == v2_id {
                        continue;
                    }
                    let Some(v) = drc.vias[vid].as_ref() else { continue };
                    if v.net_id != net_id {
                        continue;
                    }
                    if dist_pt_seg(v.x_nm, v.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
                        <= (s.width_nm / 2 + v.diameter_nm / 2 + 2_000) as f64
                    {
                        chain_blocked = true;
                        break;
                    }
                }
                if chain_blocked {
                    break;
                }
                for pad in &board.pads {
                    if pad.net_id != net_id || (pad.layer_mask & (1u64 << l_hop)) == 0 {
                        continue;
                    }
                    if !pad_touches_segment(pad, (s.ax_nm, s.ay_nm), (s.bx_nm, s.by_nm), s.width_nm) {
                        continue;
                    }
                    let keeps_endpoint = pad_to_point_dist(pad, v1.x_nm, v1.y_nm) <= 2_000.0
                        || pad_to_point_dist(pad, v2.x_nm, v2.y_nm) <= 2_000.0;
                    if !keeps_endpoint {
                        chain_blocked = true;
                        break;
                    }
                }
                if chain_blocked {
                    break;
                }
            }
            if chain_blocked {
                continue;
            }

            // Keep a via that sits on a pad on l_hop (that pad still needs it);
            // otherwise the via is redundant once the host bridge lands.
            let keep_v1 = pad_on_layer(&v1, l_hop);
            let keep_v2 = pad_on_layer(&v2, l_hop);

            let width_nm = chain_ids
                .iter()
                .filter_map(|&sid| drc.segs[sid].as_ref().map(|s| s.width_nm))
                .max()
                .unwrap_or_else(|| {
                    if net_id > 0 && (net_id as usize) <= board.nets.len() {
                        board.net(net_id).width_nm
                    } else {
                        0
                    }
                });
            if width_nm <= 0 {
                continue;
            }
            let bridges = bridge_candidates(net_id, l_host, width_nm, (v1.x_nm, v1.y_nm), (v2.x_nm, v2.y_nm));
            if bridges.is_empty() {
                continue;
            }
            let mut orig_chain = Vec::new();
            let mut orig_vias = Vec::new();
            let mut via_ids_to_remove = Vec::new();
            for &sid in &chain_ids {
                orig_chain.push(drc.segs[sid].clone().expect("chain seg present"));
            }
            if !keep_v1 {
                via_ids_to_remove.push(v1_id);
                orig_vias.push(v1.clone());
            }
            if !keep_v2 {
                via_ids_to_remove.push(v2_id);
                orig_vias.push(v2.clone());
            }
            for &sid in &chain_ids {
                claimed_segs.insert(sid);
            }
            claimed_vias.insert(v1_id);
            claimed_vias.insert(v2_id);
            candidates.push(HopCandidate {
                via_ids_to_remove,
                orig_vias,
                orig_chain,
                chain_ids,
                bridges,
            });
        }
    }

    // Apply candidates atomically, one at a time against the live DRC state.
    let mut removed_vias = 0usize;
    for cand in candidates {
        for &sid in &cand.chain_ids {
            drc.remove_segment(sid);
        }
        for &vid in &cand.via_ids_to_remove {
            drc.remove_via(vid);
        }
        let mut committed = false;
        for bridge in &cand.bridges {
            if bridge.iter().all(|s| drc.is_segment_legal(s, None)) {
                for s in bridge {
                    drc.add_segment(s.clone());
                }
                committed = true;
                break;
            }
        }
        if committed {
            removed_vias += cand.via_ids_to_remove.len();
        } else {
            // Roll back: re-insert the exact original vias and chain segments.
            for v in &cand.orig_vias {
                drc.add_via(v.clone());
            }
            for s in &cand.orig_chain {
                drc.add_segment(s.clone());
            }
        }
    }
    removed_vias
}

// ---------------------------------------------------------------------------
// 3. Return-path via insertion (inner GND plane stitching)
// ---------------------------------------------------------------------------

pub const MAX_RETURN_VIAS: usize = 48;

pub fn insert_return_path_vias(
    board: &BoardIR,
    drc: &mut DrcEngine,
    constraints: &CompiledConstraints,
) -> usize {
    let num_layers = board.num_layers();
    if num_layers < 4 {
        return 0;
    }
    // Dominant inner GND plane net + its (inner) layer.
    let mut gnd: Option<(NetId, usize)> = None;
    for (layer_idx, dom) in board.dominant_inner_plane_net.iter().enumerate() {
        if layer_idx == 0 || layer_idx + 1 >= num_layers {
            continue; // inner layers only
        }
        let Some(net_id) = *dom else { continue };
        if net_id == 0 || (net_id as usize) > board.nets.len() {
            continue;
        }
        if net_tag(&board.net(net_id).name) == "ground" {
            gnd = Some((net_id, layer_idx));
            break;
        }
    }
    let Some((gnd_net, gnd_layer)) = gnd else {
        return 0;
    };
    if !constraints.is_layer_allowed(gnd_net, gnd_layer) {
        return 0;
    }
    // Respect the GND net's `max_vias` budget: existing active mutable GND
    // vias count against it, and additions are capped at
    // `48.min(max_vias - existing)`. No budget left -> insert nothing.
    let max_return_vias = constraints
        .for_net(gnd_net)
        .and_then(|nc| nc.max_vias)
        .map(|mv| {
            let existing_gnd_vias = (drc.fixed_via_count..drc.vias.len())
                .filter(|&vid| {
                    drc.vias[vid]
                        .as_ref()
                        .map_or(false, |v| v.net_id == gnd_net)
                })
                .count();
            MAX_RETURN_VIAS.min(mv.saturating_sub(existing_gnd_vias))
        })
        .unwrap_or(MAX_RETURN_VIAS);
    if max_return_vias == 0 {
        return 0;
    }
    // Via definition: the GND net's def, else the smallest available def,
    // else synthesized from design rules (skip only if that is impossible).
    let (via_def_idx, via_dia, via_drill) = if board.via_defs.is_empty() {
        let dia = board.rules.min_via_diameter_nm;
        if dia <= 0 {
            return 0;
        }
        (0usize, dia, board.rules.min_via_drill_nm.max(0))
    } else {
        let net_via_idx = board.net(gnd_net).via_def_idx;
        let idx = if net_via_idx < board.via_defs.len() {
            net_via_idx
        } else {
            board
                .via_defs
                .iter()
                .enumerate()
                .min_by_key(|(_, vd)| vd.diameter_nm)
                .map(|(i, _)| i)
                .unwrap_or(0)
        };
        let vd = &board.via_defs[idx];
        let dia = if vd.diameter_nm > 0 {
            vd.diameter_nm
        } else {
            board.rules.min_via_diameter_nm
        };
        if dia <= 0 {
            return 0;
        }
        let drill = if vd.drill_nm > 0 {
            vd.drill_nm
        } else {
            board.rules.min_via_drill_nm.max(0)
        };
        (idx, dia, drill)
    };

    // Require >= 2 distinct GND copper layers at the candidate point so
    // every inserted return via stitches at least two reference layers.
    let is_gnd_plane_point = |x: i64, y: i64| -> bool {
        is_gnd_plane_point(board, gnd_net, x, y)
    };
    let gnd_via_or_pth_pad_near = |drc: &DrcEngine, x: i64, y: i64| -> bool {
        for opt in drc.vias.iter() {
            let Some(v) = opt else { continue };
            if v.net_id == gnd_net
                && ((x - v.x_nm) as f64).hypot((y - v.y_nm) as f64) <= 1_800_000.0
            {
                return true;
            }
        }
        board.pads.iter().any(|pad| {
            pad.net_id == gnd_net
                && pad.is_through_hole
                && ((x - pad.x_nm) as f64).hypot((y - pad.y_nm) as f64) <= 1_800_000.0
        })
    };

    let signal_vias: Vec<usize> = (drc.fixed_via_count..drc.vias.len())
        .filter(|&vid| {
            let Some(v) = &drc.vias[vid] else { return false };
            if v.net_id == 0 || v.net_id == gnd_net {
                return false;
            }
            if (v.net_id as usize) > board.nets.len() {
                return false;
            }
            net_tag(&board.net(v.net_id).name) != "ground"
        })
        .collect();
    // Priority order: clock / diff-pair / SW/USB/SPI/CLK/TX/RX/PWM nets first,
    // tie-break by via id (deterministic).
    let mut signal_vias = signal_vias;
    signal_vias.sort_by_key(|&vid| {
        let prio = drc.vias[vid].as_ref().map_or(1u8, |v| {
            if (v.net_id as usize) > board.nets.len() || v.net_id == 0 {
                1
            } else {
                let name = &board.net(v.net_id).name;
                let tag = net_tag(name);
                let upper = name.to_ascii_uppercase();
                if tag == "clock"
                    || tag == "diff_pair"
                    || ["SW", "USB", "SPI", "CLK", "TX", "RX", "PWM"]
                        .iter()
                        .any(|k| upper.contains(k))
                {
                    0
                } else {
                    1
                }
            }
        });
        (prio, vid)
    });

    let rings = [750_000i64, 1_050_000, 1_350_000, 1_650_000];
    let mut added = 0usize;
    // Live DRC scan (drc.vias includes newly added return vias) prevents clustering.
    for vid in signal_vias {
        if added >= max_return_vias {
            break;
        }
        let Some(sig) = drc.vias.get(vid).and_then(|o| o.clone()) else {
            continue;
        };
        if gnd_via_or_pth_pad_near(drc, sig.x_nm, sig.y_nm) {
            continue;
        }
        let mut placed = false;
        for &radius in &rings {
            if placed {
                break;
            }
            for k in 0..12 {
                let ang = (k as f64) * 30.0f64.to_radians();
                let cx = sig.x_nm + (radius as f64 * ang.cos()).round() as i64;
                let cy = sig.y_nm + (radius as f64 * ang.sin()).round() as i64;
                if !is_gnd_plane_point(cx, cy) {
                    continue;
                }
                let smd_block = board.pads.iter().any(|pad| {
                    !pad.is_through_hole
                        && pad.hx_nm.min(pad.hy_nm) < 1_000_000
                        && pad_to_point_dist(pad, cx, cy)
                            <= (via_dia / 2).min(100_000) as f64
                });
                if smd_block {
                    continue;
                }
                let cand = ViaIR {
                    net_id: gnd_net,
                    x_nm: cx,
                    y_nm: cy,
                    diameter_nm: via_dia,
                    drill_nm: via_drill,
                    via_def_idx,
                    top_layer: 0,
                    bottom_layer: num_layers - 1,
                };
                if drc.is_via_legal(&cand, None) {
                    drc.add_via(cand);
                    added += 1;
                    placed = true;
                    break;
                }
            }
        }
    }
    added
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use drc_check::DrcEngine;
    use grid_core::{LayerIR, NetClassIR, NetIR, PadIR, PadShape, PlaneIR};
    use dsn_ses_io::dsn::DsnViaDef;

    const W: i64 = 200_000;

    fn seg(net: NetId, layer: usize, a: (i64, i64), b: (i64, i64)) -> SegmentIR {
        SegmentIR {
            net_id: net,
            layer_idx: layer,
            width_nm: W,
            ax_nm: a.0,
            ay_nm: a.1,
            bx_nm: b.0,
            by_nm: b.1,
        }
    }

    fn via(net: NetId, x: i64, y: i64, nl: usize) -> ViaIR {
        ViaIR {
            net_id: net,
            x_nm: x,
            y_nm: y,
            diameter_nm: 600_000,
            drill_nm: 300_000,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: nl - 1,
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn pad(
        id: usize,
        net: NetId,
        x: i64,
        y: i64,
        layer_mask: u64,
        radius: i64,
        through: bool,
        drill: i64,
    ) -> PadIR {
        PadIR {
            id,
            reference: format!("P{id}"),
            pad_num: "1".into(),
            net_id: net,
            x_nm: x,
            y_nm: y,
            layer_mask,
            shape: PadShape::Circle,
            hx_nm: radius,
            hy_nm: radius,
            corner_r_nm: radius,
            angle_deg: 0.0,
            is_through_hole: through,
            drill_nm: drill,
            bound_r_nm: radius.max(drill / 2),
        }
    }

    fn test_board(num_layers: usize, size_nm: i64) -> BoardIR {
        let names = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"];
        let layer_names: Vec<String> =
            names[..num_layers].iter().map(|s| s.to_string()).collect();
        let layers: Vec<LayerIR> = (0..num_layers)
            .map(|i| LayerIR {
                index: i,
                name: names[i].into(),
                is_power_plane: false,
            })
            .collect();
        BoardIR {
            name: "polish_test".into(),
            layers,
            outline_nm: vec![(0, 0), (size_nm, 0), (size_nm, size_nm), (0, size_nm)],
            bbox_nm: (0, 0, size_nm, size_nm),
            rules: grid_core::DesignRules::default(),
            netclasses: vec![NetClassIR {
                id: 0,
                name: "Default".into(),
                width_nm: W,
                clearance_nm: 200_000,
                via_def_idx: 0,
            }],
            nets: vec![
                NetIR { id: 1, name: "SIG".into(), class_id: 0, width_nm: W, clearance_nm: 200_000, via_def_idx: 0, pad_ids: vec![] },
                NetIR { id: 2, name: "/GND".into(), class_id: 0, width_nm: W, clearance_nm: 200_000, via_def_idx: 0, pad_ids: vec![] },
            ],
            pads: vec![],
            keepouts: vec![],
            planes: vec![],
            via_defs: vec![DsnViaDef {
                name: "V".into(),
                diameter_nm: 600_000,
                drill_nm: 300_000,
                layers: names[..num_layers].iter().map(|s| s.to_string()).collect(),
            }],
            dominant_inner_plane_net: vec![None; num_layers],
            ref_pad_pair_clearance_nm: Default::default(),
            stackup: grid_core::StackupIR::default_fr4(&layer_names),
            fixed_segments: vec![],
            fixed_vias: vec![],
        }
    }

    fn active_segs(drc: &DrcEngine) -> Vec<(NetId, usize, i64, i64, i64, i64)> {
        let mut v: Vec<_> = drc
            .segs
            .iter()
            .filter_map(|s| s.as_ref().map(|s| (s.net_id, s.layer_idx, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)))
            .collect();
        v.sort_unstable();
        v
    }

    // ---- eliminate_acute_angles ----

    fn acute_pair() -> (SegmentIR, SegmentIR, (i64, i64)) {
        let v = (5_000_000, 5_000_000);
        let a = seg(1, 0, (1_000_000, 5_000_000), v);
        let b = seg(1, 0, v, (4_133_975, 5_500_000)); // ~30 deg hairpin
        (a, b, v)
    }

    fn endpoint_graph_reaches(drc: &DrcEngine, from: (i64, i64), targets: &[(i64, i64)]) -> bool {
        let mut adj: HashMap<(i64, i64), Vec<(i64, i64)>> = HashMap::new();
        for s in drc.segs.iter().filter_map(|o| o.as_ref()) {
            adj.entry((s.ax_nm, s.ay_nm)).or_default().push((s.bx_nm, s.by_nm));
            adj.entry((s.bx_nm, s.by_nm)).or_default().push((s.ax_nm, s.ay_nm));
        }
        let mut seen: HashSet<(i64, i64)> = HashSet::from([from]);
        let mut stack = vec![from];
        while let Some(p) = stack.pop() {
            if let Some(ns) = adj.get(&p) {
                for &n in ns {
                    if seen.insert(n) {
                        stack.push(n);
                    }
                }
            }
        }
        targets.iter().all(|t| seen.contains(t))
    }

    fn acute_pairs_at(drc: &DrcEngine, net: NetId, layer: usize, p: (i64, i64)) -> usize {
        let mut dirs: Vec<(f64, f64)> = Vec::new();
        for s in drc.segs.iter().filter_map(|o| o.as_ref()) {
            if s.net_id != net || s.layer_idx != layer {
                continue;
            }
            if let Some(o) = other_end_within(s, p, 2_000.0) {
                dirs.push(((o.0 - p.0) as f64, (o.1 - p.1) as f64));
            }
        }
        let mut n = 0;
        for i in 0..dirs.len() {
            for j in (i + 1)..dirs.len() {
                if angle_between_deg(dirs[i].0, dirs[i].1, dirs[j].0, dirs[j].1) < 85.0 {
                    n += 1;
                }
            }
        }
        n
    }

    #[test]
    fn chamfers_acute_corner_to_obtuse() {
        let board = test_board(2, 20_000_000);
        let (a, b, v) = acute_pair();
        let mut drc = DrcEngine::new(&board);
        drc.add_segment(a);
        drc.add_segment(b);
        assert_eq!(eliminate_acute_angles(&board, &mut drc, &HashSet::new()), 1);
        let segs: Vec<SegmentIR> = drc.segs.iter().filter_map(|s| s.clone()).collect();
        assert_eq!(segs.len(), 3);
        // No segment still touches the original acute vertex.
        for s in &segs {
            assert_ne!((s.ax_nm, s.ay_nm), v);
            assert_ne!((s.bx_nm, s.by_nm), v);
        }
        // Chamfer segment exists and both corner angles are >= 88 deg.
        let chamfer = segs
            .iter()
            .find(|s| {
                (s.ax_nm, s.ay_nm) != (1_000_000, 5_000_000)
                    && (s.bx_nm, s.by_nm) != (4_133_975, 5_500_000)
                    && (s.ax_nm, s.ay_nm) != (4_133_975, 5_500_000)
                    && (s.bx_nm, s.by_nm) != (1_000_000, 5_000_000)
            })
            .expect("chamfer segment");
        assert!(pt_len(chamfer.ax_nm, chamfer.ay_nm, chamfer.bx_nm, chamfer.by_nm) > 1_000.0);
        assert!(drc.check_all().is_empty());
    }

    #[test]
    fn t_junction_is_untouched() {
        let board = test_board(2, 20_000_000);
        let (a, b, v) = acute_pair();
        let mut drc = DrcEngine::new(&board);
        drc.add_segment(a);
        drc.add_segment(b);
        drc.add_segment(seg(1, 0, v, (5_000_000, 9_000_000))); // third branch -> degree 3
        let before = active_segs(&drc);
        assert_eq!(eliminate_acute_angles(&board, &mut drc, &HashSet::new()), 0);
        assert_eq!(active_segs(&drc), before);
    }

    #[test]
    fn acute_corner_with_branch_on_retracted_stub_is_skipped() {
        let board = test_board(2, 20_000_000);
        let (a, b, _v) = acute_pair();
        let mut drc = DrcEngine::new(&board);
        drc.add_segment(a);
        drc.add_segment(b);
        // Same-net branch whose endpoint lands on the interior of the
        // retracted stub `v -> p_a` (0.1 mm west of the corner, well inside
        // the ~0.35 mm pull-back). Chamfering would sever this branch, even
        // though the vertex at `v` itself still has degree exactly 2.
        drc.add_segment(seg(1, 0, (4_900_000, 5_000_000), (4_900_000, 7_000_000)));
        let before = active_segs(&drc);
        assert_eq!(eliminate_acute_angles(&board, &mut drc, &HashSet::new()), 0);
        assert_eq!(active_segs(&drc), before);
    }

    #[test]
    fn obstacle_blocked_chamfer_rolls_back() {
        let mut board = test_board(2, 20_000_000);
        // Foreign pad sitting on the would-be chamfer midpoint.
        board.pads.push(pad(0, 2, 4_673_000, 5_087_000, 0b11, 300_000, true, 400_000));
        let (a, b, _v) = acute_pair();
        let mut drc = DrcEngine::new(&board);
        drc.add_segment(a);
        drc.add_segment(b);
        let before = active_segs(&drc);
        assert_eq!(eliminate_acute_angles(&board, &mut drc, &HashSet::new()), 0);
        assert_eq!(active_segs(&drc), before);
    }

    #[test]
    fn fixed_copper_is_never_chamfered() {
        let mut board = test_board(2, 20_000_000);
        let (a, b, _v) = acute_pair();
        board.fixed_segments = vec![a.clone(), b.clone()];
        let mut drc = DrcEngine::new(&board);
        assert_eq!(drc.fixed_seg_count, 2);
        assert_eq!(eliminate_acute_angles(&board, &mut drc, &HashSet::new()), 0);
        let tup = |s: &SegmentIR| (s.net_id, s.layer_idx, s.width_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm);
        assert_eq!(drc.segs[0].as_ref().map(tup), Some(tup(&a)));
        assert_eq!(drc.segs[1].as_ref().map(tup), Some(tup(&b)));
    }

    #[test]
    fn short_segment_45deg_corner_with_wide_track_is_chamfered() {
        // min_len = 175 um, w = 300 um: old `d.max(0.8*w)` = 240 um exceeded
        // 0.49*min_len and skipped the corner; new `d` = 78.75 um must chamfer.
        let board = test_board(2, 20_000_000);
        let v = (10_000_000, 10_000_000);
        let a = (9_825_000, 10_000_000); // 175 um west leg
        let b = (8_585_786, 11_414_214); // 2 mm at 135 deg -> 45 deg corner
        let wide = |s: SegmentIR| SegmentIR { width_nm: 300_000, ..s };
        let mut drc = DrcEngine::new(&board);
        drc.add_segment(wide(seg(1, 0, a, v)));
        drc.add_segment(wide(seg(1, 0, v, b)));
        assert_eq!(eliminate_acute_angles(&board, &mut drc, &HashSet::new()), 1);
        let segs: Vec<SegmentIR> = drc.segs.iter().filter_map(|s| s.clone()).collect();
        assert_eq!(segs.len(), 3);
        for s in &segs {
            assert_ne!((s.ax_nm, s.ay_nm), v);
            assert_ne!((s.bx_nm, s.by_nm), v);
        }
        assert!(endpoint_graph_reaches(&drc, a, &[a, b]));
        assert!(drc.check_all().is_empty());
    }

    #[test]
    fn pad_fanout_20deg_deg2_eliminates_acute_and_keeps_connectivity() {
        let mut board = test_board(2, 20_000_000);
        let v = (10_000_000, 10_000_000);
        board.pads.push(pad(0, 1, v.0, v.1, 0b11, 400_000, false, 0));
        let a = (12_000_000, 10_000_000); // short leg, 2 mm east
        let b = (13_758_770, 11_368_081); // long leg, 4 mm at 20 deg
        let mut drc = DrcEngine::new(&board);
        drc.add_segment(seg(1, 0, v, a));
        drc.add_segment(seg(1, 0, v, b));
        assert_eq!(acute_pairs_at(&drc, 1, 0, v), 1);
        assert_eq!(eliminate_acute_angles(&board, &mut drc, &HashSet::new()), 1);
        assert_eq!(acute_pairs_at(&drc, 1, 0, v), 0);
        assert!(endpoint_graph_reaches(&drc, v, &[a, b]));
        assert!(drc.check_all().is_empty());
    }

    #[test]
    fn pad_fanout_65deg_deg3_eliminates_acute_and_keeps_connectivity() {
        let mut board = test_board(2, 20_000_000);
        let v = (10_000_000, 10_000_000);
        board.pads.push(pad(0, 1, v.0, v.1, 0b11, 400_000, false, 0));
        let a = (12_000_000, 10_000_000); // short leg, 2 mm east
        let b = (11_690_473, 13_625_231); // long leg, 4 mm at 65 deg
        let c = (7_000_000, 10_000_000); // third branch, 3 mm west (deg 3)
        let mut drc = DrcEngine::new(&board);
        drc.add_segment(seg(1, 0, v, a));
        drc.add_segment(seg(1, 0, v, b));
        drc.add_segment(seg(1, 0, v, c));
        assert_eq!(acute_pairs_at(&drc, 1, 0, v), 1);
        assert_eq!(eliminate_acute_angles(&board, &mut drc, &HashSet::new()), 1);
        assert_eq!(acute_pairs_at(&drc, 1, 0, v), 0);
        assert!(endpoint_graph_reaches(&drc, v, &[a, b, c]));
        assert!(drc.check_all().is_empty());
    }

    // ---- prune_short_hop_vias_ml ----

    fn build_hop_board() -> BoardIR {
        test_board(4, 20_000_000)
    }

    fn add_hop(drc: &mut DrcEngine) -> (usize, usize, usize) {
        // Host segs on layer 0, hop chain on layer 1, vias at (4mm,5mm)/(6mm,5mm).
        drc.add_segment(seg(1, 0, (2_000_000, 5_000_000), (4_000_000, 5_000_000)));
        drc.add_segment(seg(1, 0, (6_000_000, 5_000_000), (8_000_000, 5_000_000)));
        let chain = drc.add_segment(seg(1, 1, (4_000_000, 5_000_000), (6_000_000, 5_000_000)));
        let v1 = drc.add_via(via(1, 4_000_000, 5_000_000, 4));
        let v2 = drc.add_via(via(1, 6_000_000, 5_000_000, 4));
        (chain, v1, v2)
    }

    #[test]
    fn prunes_short_hop_and_bridges_on_host_layer() {
        let board = build_hop_board();
        let mut drc = DrcEngine::new(&board);
        let constraints = CompiledConstraints::empty(&board);
        let (chain, v1, v2) = add_hop(&mut drc);
        assert_eq!(prune_short_hop_vias_ml(&board, &mut drc, &constraints, &HashSet::new()), 2);
        assert!(drc.vias[v1].is_none());
        assert!(drc.vias[v2].is_none());
        assert!(drc.segs[chain].is_none());
        // Direct bridge on host layer 0 between the via positions.
        let bridged = drc.segs.iter().filter_map(|s| s.as_ref()).any(|s| {
            s.net_id == 1
                && s.layer_idx == 0
                && ((s.ax_nm, s.ay_nm) == (4_000_000, 5_000_000) && (s.bx_nm, s.by_nm) == (6_000_000, 5_000_000)
                    || (s.bx_nm, s.by_nm) == (4_000_000, 5_000_000) && (s.ax_nm, s.ay_nm) == (6_000_000, 5_000_000))
        });
        assert!(bridged);
        assert!(drc.check_all().is_empty());
    }

    #[test]
    fn third_layer_branch_preserves_hop() {
        let board = build_hop_board();
        let mut drc = DrcEngine::new(&board);
        let constraints = CompiledConstraints::empty(&board);
        let (chain, v1, v2) = add_hop(&mut drc);
        drc.add_segment(seg(1, 2, (4_000_000, 5_000_000), (4_000_000, 7_000_000)));
        let before = active_segs(&drc);
        assert_eq!(prune_short_hop_vias_ml(&board, &mut drc, &constraints, &HashSet::new()), 0);
        assert!(drc.vias[v1].is_some() && drc.vias[v2].is_some());
        assert!(drc.segs[chain].is_some());
        assert_eq!(active_segs(&drc), before);
    }

    #[test]
    fn pad_on_hop_layer_keeps_via_but_prunes_chain() {
        let mut board = build_hop_board();
        // Same-net pad on layer 1 only, exactly at v1.
        board.pads.push(pad(0, 1, 4_000_000, 5_000_000, 1 << 1, 400_000, false, 0));
        let mut drc = DrcEngine::new(&board);
        let constraints = CompiledConstraints::empty(&board);
        let (chain, v1, v2) = add_hop(&mut drc);
        let n = prune_short_hop_vias_ml(&board, &mut drc, &constraints, &HashSet::new());
        assert_eq!(n, 1); // only v2 removed
        assert!(drc.vias[v1].is_some()); // preserved for the l_hop pad
        assert!(drc.vias[v2].is_none());
        assert!(drc.segs[chain].is_none());
    }

    #[test]
    fn plane_connected_hop_via_is_preserved() {
        let mut board = build_hop_board();
        // Same-net (SIG) inner plane on In1.Cu (layer 1 = l_hop) covering both
        // hop vias. Removing either via would disconnect the plane.
        board.planes.push(PlaneIR {
            id: 0,
            net_id: 1,
            layer_idx: 1,
            polygon_nm: vec![
                (1_000_000, 1_000_000),
                (19_000_000, 1_000_000),
                (19_000_000, 19_000_000),
                (1_000_000, 19_000_000),
            ],
            bbox_nm: (1_000_000, 1_000_000, 19_000_000, 19_000_000),
            area_nm2: 1e12,
            clearance_nm: 200_000,
            is_inner: true,
        });
        let mut drc = DrcEngine::new(&board);
        let constraints = CompiledConstraints::empty(&board);
        let (chain, v1, v2) = add_hop(&mut drc);
        assert_eq!(prune_short_hop_vias_ml(&board, &mut drc, &constraints, &HashSet::new()), 0);
        assert!(drc.vias[v1].is_some(), "plane-connected v1 must be preserved");
        assert!(drc.vias[v2].is_some(), "plane-connected v2 must be preserved");
        assert!(drc.segs[chain].is_some());
    }

    #[test]
    fn fixed_intermediate_via_on_hop_chain_skips_pruning() {
        let mut board = build_hop_board();
        // Fixed same-net via in the middle of the hop chain (4mm..6mm).
        board.fixed_vias = vec![via(1, 5_000_000, 5_000_000, 4)];
        let mut drc = DrcEngine::new(&board);
        assert_eq!(drc.fixed_via_count, 1);
        let constraints = CompiledConstraints::empty(&board);
        let (chain, v1, v2) = add_hop(&mut drc);
        assert_eq!(prune_short_hop_vias_ml(&board, &mut drc, &constraints, &HashSet::new()), 0);
        assert!(drc.vias[v1].is_some() && drc.vias[v2].is_some());
        assert!(drc.segs[chain].is_some());
    }

    #[test]
    fn branch_tapping_hop_chain_interior_skips_pruning() {
        let board = build_hop_board();
        let mut drc = DrcEngine::new(&board);
        let constraints = CompiledConstraints::empty(&board);
        let (chain, v1, v2) = add_hop(&mut drc);
        // Same-net branch on l_hop tapping the chain interior at (5mm, 5mm).
        drc.add_segment(seg(1, 1, (5_000_000, 5_000_000), (5_000_000, 7_000_000)));
        let before = active_segs(&drc);
        assert_eq!(prune_short_hop_vias_ml(&board, &mut drc, &constraints, &HashSet::new()), 0);
        assert!(drc.vias[v1].is_some() && drc.vias[v2].is_some());
        assert!(drc.segs[chain].is_some());
        assert_eq!(active_segs(&drc), before);
    }

    #[test]
    fn strict_layer_disallowed_rolls_back() {
        let board = build_hop_board();
        let mut drc = DrcEngine::new(&board);
        let mut constraints = CompiledConstraints::empty(&board);
        constraints.strict_no_foreign[0] = true;
        constraints.layer_ref_net[0] = Some(2); // layer 0 belongs to GND only
        let (chain, v1, v2) = add_hop(&mut drc);
        let before = active_segs(&drc);
        assert_eq!(prune_short_hop_vias_ml(&board, &mut drc, &constraints, &HashSet::new()), 0);
        assert!(drc.vias[v1].is_some() && drc.vias[v2].is_some());
        assert!(drc.segs[chain].is_some());
        assert_eq!(active_segs(&drc), before);
    }

    // ---- insert_return_path_vias ----

    fn gnd_plane_board(size_nm: i64) -> BoardIR {
        let mut board = test_board(4, size_nm);
        board.dominant_inner_plane_net = vec![None, Some(2), None, None];
        board.planes.push(PlaneIR {
            id: 0,
            net_id: 2,
            layer_idx: 1,
            polygon_nm: vec![
                (1_000_000, 1_000_000),
                (size_nm - 1_000_000, 1_000_000),
                (size_nm - 1_000_000, size_nm - 1_000_000),
                (1_000_000, size_nm - 1_000_000),
            ],
            bbox_nm: (1_000_000, 1_000_000, size_nm - 1_000_000, size_nm - 1_000_000),
            area_nm2: 1e12,
            clearance_nm: 200_000,
            is_inner: true,
        });
        // Second GND inner plane (layer 2) so return vias stitch >= 2 layers.
        board.planes.push(PlaneIR {
            id: 1,
            net_id: 2,
            layer_idx: 2,
            polygon_nm: vec![
                (1_000_000, 1_000_000),
                (size_nm - 1_000_000, 1_000_000),
                (size_nm - 1_000_000, size_nm - 1_000_000),
                (1_000_000, size_nm - 1_000_000),
            ],
            bbox_nm: (1_000_000, 1_000_000, size_nm - 1_000_000, size_nm - 1_000_000),
            area_nm2: 1e12,
            clearance_nm: 200_000,
            is_inner: true,
        });
        board
    }

    #[test]
    fn inserts_return_via_near_signal_via_off_smd_pads() {
        let mut board = gnd_plane_board(20_000_000);
        // SMD pad of another net exactly at the first (0 deg, 750 um) ring candidate.
        board.pads.push(pad(0, 1, 10_750_000, 10_000_000, 1, 200_000, false, 0));
        let mut drc = DrcEngine::new(&board);
        let constraints = CompiledConstraints::empty(&board);
        drc.add_via(via(1, 10_000_000, 10_000_000, 4));
        assert_eq!(insert_return_path_vias(&board, &mut drc, &constraints), 1);
        let gnd_vias: Vec<&ViaIR> = drc.vias.iter().filter_map(|v| v.as_ref()).filter(|v| v.net_id == 2).collect();
        assert_eq!(gnd_vias.len(), 1);
        let gv = gnd_vias[0];
        // Must not be the pad-blocked first candidate, and must be off the SMD pad.
        assert_ne!((gv.x_nm, gv.y_nm), (10_750_000, 10_000_000));
        let smd = &board.pads[0];
        assert!(pad_to_point_dist(smd, gv.x_nm, gv.y_nm) > 100_000.0);
        let dist = ((gv.x_nm - 10_000_000) as f64).hypot((gv.y_nm - 10_000_000) as f64);
        assert!(dist <= 1_800_000.0 && dist >= 700_000.0);
        assert!(drc.check_all().is_empty());
    }

    #[test]
    fn skips_when_gnd_via_already_within_1p8mm() {
        let board = gnd_plane_board(20_000_000);
        let mut drc = DrcEngine::new(&board);
        let constraints = CompiledConstraints::empty(&board);
        drc.add_via(via(1, 10_000_000, 10_000_000, 4));
        drc.add_via(via(2, 10_500_000, 10_000_000, 4)); // 0.5 mm away
        assert_eq!(insert_return_path_vias(&board, &mut drc, &constraints), 0);
        assert_eq!(drc.vias.iter().filter_map(|v| v.as_ref()).filter(|v| v.net_id == 2).count(), 1);
    }

    #[test]
    fn return_vias_respect_48_cap() {
        let board = gnd_plane_board(40_000_000);
        let mut drc = DrcEngine::new(&board);
        let constraints = CompiledConstraints::empty(&board);
        // 8x8 grid of signal vias spaced 4 mm (> 1.8 mm isolation incl. returns).
        for ix in 0..8 {
            for iy in 0..8 {
                drc.add_via(via(1, 2_000_000 + ix * 4_000_000, 2_000_000 + iy * 4_000_000, 4));
            }
        }
        assert_eq!(insert_return_path_vias(&board, &mut drc, &constraints), 48);
        assert_eq!(drc.vias.iter().filter_map(|v| v.as_ref()).filter(|v| v.net_id == 2).count(), 48);
        assert!(drc.check_all().is_empty());
    }

    #[test]
    fn return_vias_respect_net_max_vias_budget() {
        let board = gnd_plane_board(20_000_000);
        let mut drc = DrcEngine::new(&board);
        let mut constraints = CompiledConstraints::empty(&board);
        // GND (net 2, index 1): max_vias=2 with one mutable GND via already
        // present (far from both signal vias) leaves room for exactly one
        // return-via addition.
        constraints.net_constraints[1].max_vias = Some(2);
        drc.add_via(via(2, 1_500_000, 1_500_000, 4));
        drc.add_via(via(1, 10_000_000, 10_000_000, 4));
        drc.add_via(via(1, 10_000_000, 16_000_000, 4));
        assert_eq!(insert_return_path_vias(&board, &mut drc, &constraints), 1);
        assert_eq!(drc.vias.iter().filter_map(|v| v.as_ref()).filter(|v| v.net_id == 2).count(), 2);
        assert!(drc.check_all().is_empty());
    }

    #[test]
    fn return_via_skips_single_layer_gnd_plane() {
        // Only ONE GND plane layer present: no candidate stitches >= 2 layers.
        let mut board = test_board(4, 20_000_000);
        board.dominant_inner_plane_net = vec![None, Some(2), None, None];
        board.planes.push(PlaneIR {
            id: 0,
            net_id: 2,
            layer_idx: 1,
            polygon_nm: vec![
                (1_000_000, 1_000_000),
                (19_000_000, 1_000_000),
                (19_000_000, 19_000_000),
                (1_000_000, 19_000_000),
            ],
            bbox_nm: (1_000_000, 1_000_000, 19_000_000, 19_000_000),
            area_nm2: 1e12,
            clearance_nm: 200_000,
            is_inner: true,
        });
        let mut drc = DrcEngine::new(&board);
        let constraints = CompiledConstraints::empty(&board);
        drc.add_via(via(1, 10_000_000, 10_000_000, 4));
        assert_eq!(insert_return_path_vias(&board, &mut drc, &constraints), 0);
        assert_eq!(
            drc.vias
                .iter()
                .filter_map(|v| v.as_ref())
                .filter(|v| v.net_id == 2)
                .count(),
            0
        );
    }

    #[test]
    fn is_gnd_plane_point_rejects_embedded_foreign_split_plane() {
        let mut board = gnd_plane_board(20_000_000);
        // Smaller foreign (net 1) plane nested inside the GND polygon on
        // layer 1, listed first so plane_owner_at resolves to net 1 there.
        board.planes.insert(
            0,
            PlaneIR {
                id: 99,
                net_id: 1,
                layer_idx: 1,
                polygon_nm: vec![
                    (9_000_000, 9_000_000),
                    (11_000_000, 9_000_000),
                    (11_000_000, 11_000_000),
                    (9_000_000, 11_000_000),
                ],
                bbox_nm: (9_000_000, 9_000_000, 11_000_000, 11_000_000),
                area_nm2: 4e12,
                clearance_nm: 200_000,
                is_inner: true,
            },
        );
        // Inside the foreign split: only layer 2 remains GND (< 2) -> false.
        assert!(!is_gnd_plane_point(&board, 2, 10_000_000, 10_000_000));
        // Outside the foreign split but inside both GND planes -> true.
        assert!(is_gnd_plane_point(&board, 2, 5_000_000, 5_000_000));
    }

    #[test]
    fn phase2_candidate1_rollback_then_candidate2_uses_refreshed_ids() {
        let mut board = test_board(2, 20_000_000);
        let v = (10_000_000, 10_000_000);
        board.pads.push(pad(0, 1, v.0, v.1, 0b11, 400_000, false, 0));
        let a = (14_000_000, 10_000_000); // short leg, 4 mm east
        let b = (13_500_000, 18_000_000); // long leg at ~66 deg, B almost due north of A
        // Foreign pad on the Candidate-1 T-split bridge M->B (x = 13.5 mm):
        // M = (13_500_000, 10_000_000), so (13_500_000, 11_000_000) blocks it,
        // forcing Candidate 1 to fail DRC and roll back, then Candidate 2
        // (direct A->B, ~86 deg at A, clear of the small pad) must remove the
        // REFRESHED long-leg id.
        board.pads.push(pad(1, 2, 13_500_000, 11_000_000, 0b11, 100_000, false, 0));
        let mut drc = DrcEngine::new(&board);
        drc.add_segment(seg(1, 0, v, a));
        drc.add_segment(seg(1, 0, v, b));
        assert_eq!(acute_pairs_at(&drc, 1, 0, v), 1);
        assert_eq!(
            eliminate_acute_angles(&board, &mut drc, &HashSet::new()),
            1
        );
        assert_eq!(acute_pairs_at(&drc, 1, 0, v), 0);
        assert!(endpoint_graph_reaches(&drc, v, &[a, b]));
        let segs: Vec<SegmentIR> = drc.segs.iter().filter_map(|s| s.clone()).collect();
        // Exactly short leg + direct bridge; the rolled-back long leg must
        // have been removed via its refreshed id (no duplicate V->B).
        assert_eq!(segs.len(), 2, "segs: {segs:?}");
        assert!(!segs.iter().any(|s| {
            (s.ax_nm, s.ay_nm) == v && (s.bx_nm, s.by_nm) == b
                || (s.bx_nm, s.by_nm) == v && (s.ax_nm, s.ay_nm) == b
        }));
    }

    #[test]
    fn exempt_diff_net_is_not_pruned() {
        let board = build_hop_board();
        let mut drc = DrcEngine::new(&board);
        let constraints = CompiledConstraints::empty(&board);
        let (chain, v1, v2) = add_hop(&mut drc);
        let exempt: HashSet<NetId> = HashSet::from([1]);
        assert_eq!(
            prune_short_hop_vias_ml(&board, &mut drc, &constraints, &exempt),
            0
        );
        assert!(drc.vias[v1].is_some() && drc.vias[v2].is_some());
        assert!(drc.segs[chain].is_some());
    }
}
