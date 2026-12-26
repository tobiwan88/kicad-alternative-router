//! Coupled differential-pair centerline A* + parallel offset expansion + matched via pairs.

use drc_check::DrcEngine;
use grid_core::{
    BoardIR, CompiledConstraints, CompiledDiffPair, NetId, PadIR, RoutingGrid, SegmentIR, ViaIR,
};
use serde::{Deserialize, Serialize};
use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashSet};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DiffPairResult {
    pub name: String,
    pub pos_net: String,
    pub neg_net: String,
    pub coupled: bool,
    pub width_um: f64,
    pub gap_um: f64,
    pub pos_len_mm: f64,
    pub neg_len_mm: f64,
    pub skew_mm: f64,
    pub vias_per_leg: usize,
    pub note: Option<String>,
}

#[derive(Copy, Clone, Eq, PartialEq)]
struct Entry {
    f: u32,
    g: u32,
    idx: usize,
    dir: u8,
}

impl Ord for Entry {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f
            .cmp(&self.f)
            .then_with(|| other.g.cmp(&self.g))
            .then_with(|| self.idx.cmp(&other.idx))
    }
}

impl PartialOrd for Entry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

const DIRS_8: [(i32, i32, u32); 8] = [
    (1, 0, 10),
    (-1, 0, 10),
    (0, 1, 10),
    (0, -1, 10),
    (1, 1, 14),
    (1, -1, 14),
    (-1, 1, 14),
    (-1, -1, 14),
];

#[inline]
fn octile(x: usize, y: usize, tx: usize, ty: usize) -> u32 {
    let dx = x.abs_diff(tx) as u32;
    let dy = y.abs_diff(ty) as u32;
    let (mn, mx) = if dx < dy { (dx, dy) } else { (dy, dx) };
    mn * 14 + (mx - mn) * 10
}

#[inline]
fn seg_len_nm(s: &SegmentIR) -> f64 {
    ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64)
}

/// Complete-board segments for one net from the live DRC state (which ingests
/// `board.fixed_segments` at construction), falling back to `fixed_segments`.
fn net_segments_complete(board: &BoardIR, drc: &DrcEngine, net: NetId) -> Vec<SegmentIR> {
    let mut v: Vec<SegmentIR> = drc
        .segs
        .iter()
        .flatten()
        .filter(|s| s.net_id == net)
        .cloned()
        .collect();
    if v.is_empty() {
        v = board
            .fixed_segments
            .iter()
            .filter(|s| s.net_id == net)
            .cloned()
            .collect();
    }
    v
}

/// Fraction of `pos` length lying within `thresh_nm` of a same-layer `neg` segment.
fn coupled_length_fraction(pos: &[SegmentIR], neg: &[SegmentIR], thresh_nm: f64) -> f64 {
    let total: f64 = pos.iter().map(seg_len_nm).sum();
    if total <= 0.0 || neg.is_empty() {
        return 0.0;
    }
    let mut coupled = 0.0f64;
    for s in pos {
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

/// Find best matching `(p_src, n_src, p_dst, n_dst)` pad quadruple for a 2-pin differential pair.
fn match_pair_endpoints(
    board: &BoardIR,
    dp: &CompiledDiffPair,
) -> Option<(usize, usize, usize, usize)> {
    let p_pads = &board.net(dp.pos_net).pad_ids;
    let n_pads = &board.net(dp.neg_net).pad_ids;
    if p_pads.len() < 2 || n_pads.len() < 2 {
        return None;
    }
    // Pair each pos pad with its nearest distinct neg pad.
    let mut best_pairs: Vec<(usize, usize, f64)> = Vec::new();
    let mut used_n: HashSet<usize> = HashSet::new();
    for &pp in p_pads {
        let pa = &board.pads[pp];
        if let Some((&np, dist)) = n_pads
            .iter()
            .filter(|np| !used_n.contains(np))
            .map(|np| {
                let pb = &board.pads[*np];
                (
                    np,
                    ((pa.x_nm - pb.x_nm) as f64).hypot((pa.y_nm - pb.y_nm) as f64),
                )
            })
            .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(Ordering::Equal))
        {
            if dist <= 5_000_000.0 {
                used_n.insert(np);
                best_pairs.push((pp, np, dist));
            }
        }
    }
    if best_pairs.len() < 2 {
        return None;
    }
    // Take the two farthest matched ends (start & end of the differential channel).
    let mut far = (0usize, 1usize, -1.0f64);
    for i in 0..best_pairs.len() {
        let pa = &board.pads[best_pairs[i].0];
        for j in (i + 1)..best_pairs.len() {
            let pb = &board.pads[best_pairs[j].0];
            let d = ((pa.x_nm - pb.x_nm) as f64).hypot((pa.y_nm - pb.y_nm) as f64);
            if d > far.2 {
                far = (i, j, d);
            }
        }
    }
    let (p_src, n_src, _) = best_pairs[far.0];
    let (p_dst, n_dst, _) = best_pairs[far.1];
    Some((p_src, n_src, p_dst, n_dst))
}

fn simplify_collinear_grid(path: &[(usize, usize, usize)]) -> Vec<(usize, usize, usize)> {
    if path.len() <= 2 {
        return path.to_vec();
    }
    let mut out = Vec::with_capacity(path.len());
    out.push(path[0]);
    for i in 1..(path.len() - 1) {
        let a = *out.last().unwrap();
        let b = path[i];
        let c = path[i + 1];
        if a.2 == b.2 && b.2 == c.2 {
            let d1x = b.0 as isize - a.0 as isize;
            let d1y = b.1 as isize - a.1 as isize;
            let d2x = c.0 as isize - b.0 as isize;
            let d2y = c.1 as isize - b.1 as isize;
            if d1x * d2y == d1y * d2x {
                continue;
            }
        }
        out.push(b);
    }
    out.push(*path.last().unwrap());
    out
}

fn offset_polyline_leg(pts: &[(f64, f64)], signed_offset: f64, max_miter: f64) -> Vec<(i64, i64)> {
    let n = pts.len();
    if n < 2 {
        return Vec::new();
    }
    let mut dirs = Vec::with_capacity(n - 1);
    let mut norms = Vec::with_capacity(n - 1);
    for w in pts.windows(2) {
        let dx = w[1].0 - w[0].0;
        let dy = w[1].1 - w[0].1;
        let len = dx.hypot(dy).max(1.0);
        let ux = dx / len;
        let uy = dy / len;
        dirs.push((ux, uy));
        norms.push((-uy, ux)); // left-hand unit normal
    }

    let mut out = Vec::with_capacity(n);
    out.push((
        (pts[0].0 + norms[0].0 * signed_offset).round() as i64,
        (pts[0].1 + norms[0].1 * signed_offset).round() as i64,
    ));
    for i in 1..(n - 1) {
        let n1 = norms[i - 1];
        let n2 = norms[i];
        let mx = n1.0 + n2.0;
        let my = n1.1 + n2.1;
        let mlen = mx.hypot(my);
        if mlen < 1e-4 {
            out.push((
                (pts[i].0 + n2.0 * signed_offset).round() as i64,
                (pts[i].1 + n2.1 * signed_offset).round() as i64,
            ));
        } else {
            let bx = mx / mlen;
            let by = my / mlen;
            let denom = (bx * n1.0 + by * n1.1).abs().max(0.35);
            let scale = (signed_offset / denom).clamp(-max_miter, max_miter);
            out.push((
                (pts[i].0 + bx * scale).round() as i64,
                (pts[i].1 + by * scale).round() as i64,
            ));
        }
    }
    let last_n = norms[n - 2];
    out.push((
        (pts[n - 1].0 + last_n.0 * signed_offset).round() as i64,
        (pts[n - 1].1 + last_n.1 * signed_offset).round() as i64,
    ));
    out
}

/// Check pad-to-pad electrical connectivity of one generated leg `(segs, vias)`.
fn leg_connects_pads(segs: &[SegmentIR], vias: &[ViaIR], src_pad: &PadIR, dst_pad: &PadIR) -> bool {
    let n_s = segs.len();
    let n_v = vias.len();
    let total = 2 + n_s + n_v;
    let mut parent: Vec<usize> = (0..total).collect();
    fn find(p: &mut [usize], mut x: usize) -> usize {
        while p[x] != x {
            p[x] = p[p[x]];
            x = p[x];
        }
        x
    }
    fn unite(p: &mut [usize], a: usize, b: usize) {
        let ra = find(p, a);
        let rb = find(p, b);
        if ra != rb {
            p[ra] = rb;
        }
    }
    let tol = 2_000.0f64;
    let pad_pt_touch = |pad: &PadIR, layer: usize, x: i64, y: i64, r: i64| -> bool {
        if (pad.layer_mask & (1u64 << layer)) == 0 {
            return false;
        }
        grid_core::geom::dist_pt_obb(
            x,
            y,
            pad.x_nm,
            pad.y_nm,
            pad.hx_nm,
            pad.hy_nm,
            pad.corner_r_nm,
            pad.angle_deg,
        ) <= r as f64 + tol
    };
    for (pi, pad) in [src_pad, dst_pad].iter().enumerate() {
        for (si, s) in segs.iter().enumerate() {
            if pad_pt_touch(pad, s.layer_idx, s.ax_nm, s.ay_nm, s.width_nm / 2)
                || pad_pt_touch(pad, s.layer_idx, s.bx_nm, s.by_nm, s.width_nm / 2)
            {
                unite(&mut parent, pi, 2 + si);
            }
        }
        for (vi, v) in vias.iter().enumerate() {
            let max_l = v.bottom_layer.min(63);
            if (v.top_layer..=max_l).any(|l| (pad.layer_mask & (1u64 << l)) != 0) {
                let d = ((v.x_nm - pad.x_nm) as f64).hypot((v.y_nm - pad.y_nm) as f64);
                if d <= (pad.bound_r_nm + v.diameter_nm / 2) as f64 + tol {
                    unite(&mut parent, pi, 2 + n_s + vi);
                }
            }
        }
    }
    for i in 0..n_s {
        for j in (i + 1)..n_s {
            if segs[i].layer_idx != segs[j].layer_idx {
                continue;
            }
            let d = grid_core::geom::dist_seg_seg(
                segs[i].ax_nm,
                segs[i].ay_nm,
                segs[i].bx_nm,
                segs[i].by_nm,
                segs[j].ax_nm,
                segs[j].ay_nm,
                segs[j].bx_nm,
                segs[j].by_nm,
            );
            if d <= ((segs[i].width_nm + segs[j].width_nm) / 2) as f64 + tol {
                unite(&mut parent, 2 + i, 2 + j);
            }
        }
    }
    for (vi, v) in vias.iter().enumerate() {
        for (si, s) in segs.iter().enumerate() {
            if s.layer_idx < v.top_layer || s.layer_idx > v.bottom_layer {
                continue;
            }
            let d =
                grid_core::geom::dist_pt_seg(v.x_nm, v.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm);
            if d <= (v.diameter_nm / 2 + s.width_nm / 2) as f64 + tol {
                unite(&mut parent, 2 + n_s + vi, 2 + si);
            }
        }
    }
    find(&mut parent, 0) == find(&mut parent, 1)
}

type CoupledPairGeometry = (Vec<SegmentIR>, Vec<ViaIR>, Vec<SegmentIR>, Vec<ViaIR>);

/// Expand a simplified 3D centerline into matched parallel `P` and `N` segments & vias.
/// Preserves EVERY layer transition including start-pad and end-pad boundary vias!
#[allow(clippy::too_many_arguments)]
fn expand_centerline_to_pair(
    board: &BoardIR,
    grid: &RoutingGrid,
    dp: &CompiledDiffPair,
    raw_path: &[(usize, usize, usize)],
    p_src: &PadIR,
    n_src: &PadIR,
    p_dst: &PadIR,
    n_dst: &PadIR,
) -> Option<CoupledPairGeometry> {
    let simp = simplify_collinear_grid(raw_path);
    if simp.len() < 2 {
        return None;
    }

    // Split simplified centerline into same-layer runs separated by layer transitions.
    let mut runs: Vec<(usize, Vec<(f64, f64)>)> = Vec::new();
    let mut cur_layer = simp[0].2;
    let (fx, fy) = grid.cell_to_nm(simp[0].0, simp[0].1);
    let mut cur_pts = vec![(fx as f64, fy as f64)];
    for &node in &simp[1..] {
        let (x, y) = grid.cell_to_nm(node.0, node.1);
        if node.2 != cur_layer {
            runs.push((cur_layer, cur_pts));
            cur_layer = node.2;
            cur_pts = vec![(x as f64, y as f64)];
        } else {
            cur_pts.push((x as f64, y as f64));
        }
    }
    runs.push((cur_layer, cur_pts));

    // Only keep multi-point runs for parallel offset geometry, remembering start/end layers explicitly.
    let multi_runs: Vec<(usize, Vec<(f64, f64)>)> =
        runs.into_iter().filter(|(_, pts)| pts.len() >= 2).collect();
    if multi_runs.is_empty() {
        return None;
    }

    let first_run = &multi_runs[0];
    let dx0 = first_run.1[1].0 - first_run.1[0].0;
    let dy0 = first_run.1[1].1 - first_run.1[0].1;
    let len0 = dx0.hypot(dy0).max(1.0);
    let n0 = (-dy0 / len0, dx0 / len0);
    let dot_start =
        (p_src.x_nm - n_src.x_nm) as f64 * n0.0 + (p_src.y_nm - n_src.y_nm) as f64 * n0.1;
    let polarity = if dot_start >= 0.0 { 1.0 } else { -1.0 };

    let last_run = multi_runs.last()?;
    let lpts = &last_run.1;
    let dxe = lpts[lpts.len() - 1].0 - lpts[lpts.len() - 2].0;
    let dye = lpts[lpts.len() - 1].1 - lpts[lpts.len() - 2].1;
    let lene = dxe.hypot(dye).max(1.0);
    let ne = (-dye / lene, dxe / lene);
    let dot_end = (p_dst.x_nm - n_dst.x_nm) as f64 * ne.0 * polarity
        + (p_dst.y_nm - n_dst.y_nm) as f64 * ne.1 * polarity;
    if dot_end < 0.0 {
        // Reversed pin polarity at destination: let single-ended fallback avoid a P/N crossing.
        return None;
    }

    let max_gap = dp
        .layer_gaps_nm
        .iter()
        .map(|&(_, g)| g)
        .fold(dp.gap_nm, i64::max);
    let via_half_pitch = ((dp.width_nm + max_gap) as f64) * 0.5;

    let vd_p = &board.via_defs[board
        .net(dp.pos_net)
        .via_def_idx
        .min(board.via_defs.len() - 1)];
    let vd_n = &board.via_defs[board
        .net(dp.neg_net)
        .via_def_idx
        .min(board.via_defs.len() - 1)];
    let via_clr = board.pair_clearance_nm(dp.pos_net, dp.neg_net);
    let via_hh = board.rules.min_hole_to_hole_nm;
    let via_offset = ((vd_p.diameter_nm / 2 + vd_n.diameter_nm / 2 + via_clr)
        .max(vd_p.drill_nm / 2 + vd_n.drill_nm / 2 + via_hh) as f64
        * 0.5
        + 30_000.0)
        .max(via_half_pitch);
    let max_layer = board.num_layers().saturating_sub(1);

    let emit_via_pair = |p_vias: &mut Vec<ViaIR>,
                         n_vias: &mut Vec<ViaIR>,
                         vp_ref: (i64, i64),
                         vn_ref: (i64, i64)|
     -> ((i64, i64), (i64, i64)) {
        let vx = (vp_ref.0 + vn_ref.0) as f64 * 0.5;
        let vy = (vp_ref.1 + vn_ref.1) as f64 * 0.5;
        let dx = (vp_ref.0 - vn_ref.0) as f64;
        let dy = (vp_ref.1 - vn_ref.1) as f64;
        let d = dx.hypot(dy).max(1.0);
        let ux = dx / d;
        let uy = dy / d;
        let vp = (
            (vx + ux * via_offset).round() as i64,
            (vy + uy * via_offset).round() as i64,
        );
        let vn = (
            (vx - ux * via_offset).round() as i64,
            (vy - uy * via_offset).round() as i64,
        );
        p_vias.push(ViaIR {
            net_id: dp.pos_net,
            x_nm: vp.0,
            y_nm: vp.1,
            diameter_nm: vd_p.diameter_nm,
            drill_nm: vd_p.drill_nm,
            via_def_idx: board.net(dp.pos_net).via_def_idx,
            top_layer: 0,
            bottom_layer: max_layer,
        });
        n_vias.push(ViaIR {
            net_id: dp.neg_net,
            x_nm: vn.0,
            y_nm: vn.1,
            diameter_nm: vd_n.diameter_nm,
            drill_nm: vd_n.drill_nm,
            via_def_idx: board.net(dp.neg_net).via_def_idx,
            top_layer: 0,
            bottom_layer: max_layer,
        });
        (vp, vn)
    };

    let start_pad_mask = p_src.layer_mask & n_src.layer_mask;
    let end_pad_mask = p_dst.layer_mask & n_dst.layer_mask;
    let first_common_layer = |mask: u64, pref: usize| -> Option<usize> {
        if (mask & (1u64 << pref)) != 0 {
            return Some(pref);
        }
        (0..board.num_layers()).find(|&l| (mask & (1u64 << l)) != 0)
    };
    let start_pad_layer = first_common_layer(start_pad_mask, first_run.0)?;
    let end_pad_layer = first_common_layer(end_pad_mask, last_run.0)?;

    let mut p_segs = Vec::new();
    let mut n_segs = Vec::new();
    let mut p_vias = Vec::new();
    let mut n_vias = Vec::new();

    let mut prev_p_end: Option<(i64, i64)> = None;
    let mut prev_n_end: Option<(i64, i64)> = None;

    for (ri, (layer, pts)) in multi_runs.iter().enumerate() {
        let run_half_pitch = ((dp.width_nm + dp.gap_for_layer(*layer)) as f64) * 0.5;
        let run_max_miter = run_half_pitch * 2.0;
        let p_pts = offset_polyline_leg(pts, polarity * run_half_pitch, run_max_miter);
        let n_pts = offset_polyline_leg(pts, -polarity * run_half_pitch, run_max_miter);

        if ri == 0 {
            if *layer != start_pad_layer {
                // Boundary via pair at start pad transition (e.g. F.Cu SMD pads routed on B.Cu).
                let (vp, vn) = emit_via_pair(&mut p_vias, &mut n_vias, p_pts[0], n_pts[0]);
                p_segs.push(SegmentIR {
                    net_id: dp.pos_net,
                    layer_idx: start_pad_layer,
                    width_nm: dp.width_nm,
                    ax_nm: p_src.x_nm,
                    ay_nm: p_src.y_nm,
                    bx_nm: vp.0,
                    by_nm: vp.1,
                });
                n_segs.push(SegmentIR {
                    net_id: dp.neg_net,
                    layer_idx: start_pad_layer,
                    width_nm: dp.width_nm,
                    ax_nm: n_src.x_nm,
                    ay_nm: n_src.y_nm,
                    bx_nm: vn.0,
                    by_nm: vn.1,
                });
                p_segs.push(SegmentIR {
                    net_id: dp.pos_net,
                    layer_idx: *layer,
                    width_nm: dp.width_nm,
                    ax_nm: vp.0,
                    ay_nm: vp.1,
                    bx_nm: p_pts[0].0,
                    by_nm: p_pts[0].1,
                });
                n_segs.push(SegmentIR {
                    net_id: dp.neg_net,
                    layer_idx: *layer,
                    width_nm: dp.width_nm,
                    ax_nm: vn.0,
                    ay_nm: vn.1,
                    bx_nm: n_pts[0].0,
                    by_nm: n_pts[0].1,
                });
            } else {
                p_segs.push(SegmentIR {
                    net_id: dp.pos_net,
                    layer_idx: *layer,
                    width_nm: dp.width_nm,
                    ax_nm: p_src.x_nm,
                    ay_nm: p_src.y_nm,
                    bx_nm: p_pts[0].0,
                    by_nm: p_pts[0].1,
                });
                n_segs.push(SegmentIR {
                    net_id: dp.neg_net,
                    layer_idx: *layer,
                    width_nm: dp.width_nm,
                    ax_nm: n_src.x_nm,
                    ay_nm: n_src.y_nm,
                    bx_nm: n_pts[0].0,
                    by_nm: n_pts[0].1,
                });
            }
        } else {
            let (vp, vn) = emit_via_pair(&mut p_vias, &mut n_vias, p_pts[0], n_pts[0]);
            let prev_layer = multi_runs[ri - 1].0;
            let (ppe_x, ppe_y) = prev_p_end.unwrap();
            let (pne_x, pne_y) = prev_n_end.unwrap();
            p_segs.push(SegmentIR {
                net_id: dp.pos_net,
                layer_idx: prev_layer,
                width_nm: dp.width_nm,
                ax_nm: ppe_x,
                ay_nm: ppe_y,
                bx_nm: vp.0,
                by_nm: vp.1,
            });
            n_segs.push(SegmentIR {
                net_id: dp.neg_net,
                layer_idx: prev_layer,
                width_nm: dp.width_nm,
                ax_nm: pne_x,
                ay_nm: pne_y,
                bx_nm: vn.0,
                by_nm: vn.1,
            });
            p_segs.push(SegmentIR {
                net_id: dp.pos_net,
                layer_idx: *layer,
                width_nm: dp.width_nm,
                ax_nm: vp.0,
                ay_nm: vp.1,
                bx_nm: p_pts[0].0,
                by_nm: p_pts[0].1,
            });
            n_segs.push(SegmentIR {
                net_id: dp.neg_net,
                layer_idx: *layer,
                width_nm: dp.width_nm,
                ax_nm: vn.0,
                ay_nm: vn.1,
                bx_nm: n_pts[0].0,
                by_nm: n_pts[0].1,
            });
        }

        for w in p_pts.windows(2) {
            if w[0] != w[1] {
                p_segs.push(SegmentIR {
                    net_id: dp.pos_net,
                    layer_idx: *layer,
                    width_nm: dp.width_nm,
                    ax_nm: w[0].0,
                    ay_nm: w[0].1,
                    bx_nm: w[1].0,
                    by_nm: w[1].1,
                });
            }
        }
        for w in n_pts.windows(2) {
            if w[0] != w[1] {
                n_segs.push(SegmentIR {
                    net_id: dp.neg_net,
                    layer_idx: *layer,
                    width_nm: dp.width_nm,
                    ax_nm: w[0].0,
                    ay_nm: w[0].1,
                    bx_nm: w[1].0,
                    by_nm: w[1].1,
                });
            }
        }
        prev_p_end = Some(*p_pts.last().unwrap());
        prev_n_end = Some(*n_pts.last().unwrap());
    }

    let end_route_layer = last_run.0;
    let (pe_x, pe_y) = prev_p_end?;
    let (ne_x, ne_y) = prev_n_end?;
    if end_route_layer != end_pad_layer {
        // Boundary via pair at end pad transition!
        let (vp, vn) = emit_via_pair(&mut p_vias, &mut n_vias, (pe_x, pe_y), (ne_x, ne_y));
        p_segs.push(SegmentIR {
            net_id: dp.pos_net,
            layer_idx: end_route_layer,
            width_nm: dp.width_nm,
            ax_nm: pe_x,
            ay_nm: pe_y,
            bx_nm: vp.0,
            by_nm: vp.1,
        });
        n_segs.push(SegmentIR {
            net_id: dp.neg_net,
            layer_idx: end_route_layer,
            width_nm: dp.width_nm,
            ax_nm: ne_x,
            ay_nm: ne_y,
            bx_nm: vn.0,
            by_nm: vn.1,
        });
        p_segs.push(SegmentIR {
            net_id: dp.pos_net,
            layer_idx: end_pad_layer,
            width_nm: dp.width_nm,
            ax_nm: vp.0,
            ay_nm: vp.1,
            bx_nm: p_dst.x_nm,
            by_nm: p_dst.y_nm,
        });
        n_segs.push(SegmentIR {
            net_id: dp.neg_net,
            layer_idx: end_pad_layer,
            width_nm: dp.width_nm,
            ax_nm: vn.0,
            ay_nm: vn.1,
            bx_nm: n_dst.x_nm,
            by_nm: n_dst.y_nm,
        });
    } else {
        p_segs.push(SegmentIR {
            net_id: dp.pos_net,
            layer_idx: end_route_layer,
            width_nm: dp.width_nm,
            ax_nm: pe_x,
            ay_nm: pe_y,
            bx_nm: p_dst.x_nm,
            by_nm: p_dst.y_nm,
        });
        n_segs.push(SegmentIR {
            net_id: dp.neg_net,
            layer_idx: end_route_layer,
            width_nm: dp.width_nm,
            ax_nm: ne_x,
            ay_nm: ne_y,
            bx_nm: n_dst.x_nm,
            by_nm: n_dst.y_nm,
        });
    }

    p_segs.retain(|s| s.ax_nm != s.bx_nm || s.ay_nm != s.by_nm);
    n_segs.retain(|s| s.ax_nm != s.bx_nm || s.ay_nm != s.by_nm);
    if !leg_connects_pads(&p_segs, &p_vias, p_src, p_dst)
        || !leg_connects_pads(&n_segs, &n_vias, n_src, n_dst)
    {
        return None;
    }
    Some((p_segs, p_vias, n_segs, n_vias))
}

#[allow(clippy::too_many_arguments)]
fn astar_centerline(
    board: &BoardIR,
    grid: &RoutingGrid,
    dp: &CompiledDiffPair,
    constraints: &CompiledConstraints,
    start_nm: (i64, i64),
    goal_nm: (i64, i64),
    start_layer_mask: u64,
    goal_layer_mask: u64,
    banned: &HashSet<(usize, usize, usize)>,
    pair_occ: &HashSet<(usize, usize, usize)>,
    via_cost: u32,
) -> Option<Vec<(usize, usize, usize)>> {
    let (sx, sy) = grid.nm_to_cell_clamped(start_nm.0, start_nm.1);
    let (tx, ty) = grid.nm_to_cell_clamped(goal_nm.0, goal_nm.1);
    let w = grid.width;
    let h = grid.height;
    let plane_sz = w * h;
    let total = grid.total_cells();

    let mut g_score = vec![u32::MAX; total];
    let mut parent = vec![u32::MAX; total];
    let mut closed = vec![false; total];
    let mut heap = BinaryHeap::with_capacity(2048);

    // `dp.allowed_layer_mask` forbids mid-span routing on other layers, but a
    // stripline pair must still *start* on its (outer) pad layer and escape via
    // a boundary via at the exact start/goal cell onto an allowed layer.
    let dp_allowed_mask = if dp.allowed_layer_mask == 0 {
        u64::MAX
    } else {
        dp.allowed_layer_mask
    };
    let dp_layer_allowed = |l: usize| (dp_allowed_mask & (1u64 << l)) != 0;
    let endpoint_layer_at = |l: usize, x: usize, y: usize| -> bool {
        ((start_layer_mask & (1u64 << l)) != 0 && x == sx && y == sy)
            || ((goal_layer_mask & (1u64 << l)) != 0 && x == tx && y == ty)
    };

    for l in 0..grid.layers {
        if (start_layer_mask & (1u64 << l)) == 0 {
            continue;
        }
        // Endpoint (pad-layer) seeds are exempt from the dp/net allowed-layer
        // restriction: they exist only so the search can via onto an allowed
        // layer at the start cell (see via-transition guard below).
        if !endpoint_layer_at(l, sx, sy)
            && (!constraints.is_layer_allowed(dp.pos_net, l)
                || !constraints.is_layer_allowed(dp.neg_net, l))
        {
            continue;
        }
        let idx = grid.cell_idx(sx, sy, l);
        g_score[idx] = 0;
        heap.push(Entry {
            f: octile(sx, sy, tx, ty),
            g: 0,
            idx,
            dir: 255,
        });
    }
    if heap.is_empty() {
        return None;
    }

    let mut expanded = 0usize;
    let pi_p = grid.net_to_profile[(dp.pos_net as usize - 1).min(grid.net_to_profile.len() - 1)];
    let pi_n = grid.net_to_profile[(dp.neg_net as usize - 1).min(grid.net_to_profile.len() - 1)];
    let pad_owner_p = &grid.profile_pad_owner[pi_p];
    let pad_owner_n = &grid.profile_pad_owner[pi_n];

    let cell_ok = |x: usize, y: usize, l: usize| -> bool {
        let extra_cells = ((dp.width_nm + dp.gap_for_layer(l) / 2 + grid.pitch_nm - 1)
            / grid.pitch_nm)
            .max(1) as usize;
        if grid.is_blocked(x, y, l) || banned.contains(&(x, y, l)) || pair_occ.contains(&(x, y, l))
        {
            return false;
        }
        let dist_start = x.abs_diff(sx).max(y.abs_diff(sy));
        let dist_goal = x.abs_diff(tx).max(y.abs_diff(ty));
        if dist_start <= extra_cells + 3 || dist_goal <= extra_cells + 3 {
            // Endpoint cells exempt only this pair's own pads from the bundle
            // radius check; foreign pads (or blocked-for-all cells) still fail.
            let idx = grid.cell_idx(x, y, l);
            let po_p = pad_owner_p[idx];
            let po_n = pad_owner_n[idx];
            if (po_p != 0 && po_p != dp.pos_net && po_p != dp.neg_net)
                || (po_n != 0 && po_n != dp.pos_net && po_n != dp.neg_net)
            {
                return false;
            }
            return true;
        }
        let idx = grid.cell_idx(x, y, l);
        let po_p = pad_owner_p[idx];
        let po_n = pad_owner_n[idx];
        if (po_p != 0 && po_p != dp.pos_net && po_p != dp.neg_net)
            || (po_n != 0 && po_n != dp.pos_net && po_n != dp.neg_net)
        {
            return false;
        }
        // Check full bundle-half radius around centerline so wider pairs avoid congested corridors.
        let r = extra_cells.min(3) as i32;
        for oy in -r..=r {
            for ox in -r..=r {
                if ox == 0 && oy == 0 {
                    continue;
                }
                let nx = x as i32 + ox;
                let ny = y as i32 + oy;
                if nx < 0 || ny < 0 || nx >= w as i32 || ny >= h as i32 {
                    return false;
                }
                let (nxu, nyu) = (nx as usize, ny as usize);
                if grid.is_blocked(nxu, nyu, l) || pair_occ.contains(&(nxu, nyu, l)) {
                    return false;
                }
                let nidx = grid.cell_idx(nxu, nyu, l);
                let p2 = pad_owner_p[nidx];
                let n2 = pad_owner_n[nidx];
                if (p2 != 0 && p2 != dp.pos_net && p2 != dp.neg_net)
                    || (n2 != 0 && n2 != dp.pos_net && n2 != dp.neg_net)
                {
                    return false;
                }
            }
        }
        true
    };

    while let Some(cur) = heap.pop() {
        if closed[cur.idx] {
            continue;
        }
        closed[cur.idx] = true;
        expanded += 1;
        if expanded > 120_000 {
            return None;
        }
        let l = cur.idx / plane_sz;
        let rem = cur.idx % plane_sz;
        let y = rem / w;
        let x = rem % w;

        if x == tx && y == ty && (goal_layer_mask & (1u64 << l)) != 0 {
            let mut rev = Vec::new();
            let mut ci = cur.idx;
            while ci != u32::MAX as usize {
                let cl = ci / plane_sz;
                let crem = ci % plane_sz;
                rev.push((crem % w, crem / w, cl));
                let p = parent[ci];
                if p == u32::MAX {
                    break;
                }
                ci = p as usize;
            }
            rev.reverse();
            return Some(rev);
        }

        // Mid-span routing on a layer outside `dp.allowed_layer_mask` is
        // forbidden: endpoint (pad) layers may only be entered/left by a via
        // at the exact start/goal cell, never trodden in-plane. Break out on
        // the first step, leaving the via expansion below unaffected.
        for (dir_i, &(dx, dy, base_step)) in DIRS_8.iter().enumerate() {
            if !dp_layer_allowed(l) {
                break;
            }
            let nx = x as i32 + dx;
            let ny = y as i32 + dy;
            if nx < 0 || ny < 0 || nx >= w as i32 || ny >= h as i32 {
                continue;
            }
            let (nxu, nyu) = (nx as usize, ny as usize);
            let nidx = grid.cell_idx(nxu, nyu, l);
            if closed[nidx] {
                continue;
            }
            if !cell_ok(nxu, nyu, l) {
                continue;
            }
            let mut step = base_step;
            if cur.dir != 255 && cur.dir != dir_i as u8 {
                step += 3;
            }
            if (dp.preferred_layer_mask & (1u64 << l)) == 0 {
                step += 28;
            }
            let p_owner = grid.plane_net[nidx];
            if p_owner != 0
                && p_owner != dp.pos_net
                && p_owner != dp.neg_net
                && board.layers[l].is_power_plane
            {
                step += base_step * constraints.layer_foreign_mult[l].max(6);
            }
            let ng = cur.g.saturating_add(step);
            if ng < g_score[nidx] {
                g_score[nidx] = ng;
                parent[nidx] = cur.idx as u32;
                heap.push(Entry {
                    f: ng.saturating_add(octile(nxu, nyu, tx, ty)),
                    g: ng,
                    idx: nidx,
                    dir: dir_i as u8,
                });
            }
        }

        // Strongly penalize vias to keep diff-pairs on preferred layers.
        if !grid.is_via_blocked(x, y) {
            let v_step = via_cost.saturating_mul(3);
            for nl in 0..grid.layers {
                if nl == l {
                    continue;
                }
                // Entering a non-allowed (pad) layer is only the boundary-via
                // escape/return at the exact start/goal cell; entering an
                // allowed layer from the pad layer there is the stripline
                // transition. Mid-span vias onto disallowed layers are barred.
                let at_endpoint = endpoint_layer_at(nl, x, y);
                if !dp_layer_allowed(nl) && !at_endpoint {
                    continue;
                }
                if !at_endpoint
                    && (!constraints.is_layer_allowed(dp.pos_net, nl)
                        || !constraints.is_layer_allowed(dp.neg_net, nl))
                {
                    continue;
                }
                let nidx = grid.cell_idx(x, y, nl);
                if closed[nidx] || !cell_ok(x, y, nl) {
                    continue;
                }
                let ng = cur.g.saturating_add(v_step);
                if ng < g_score[nidx] {
                    g_score[nidx] = ng;
                    parent[nidx] = cur.idx as u32;
                    heap.push(Entry {
                        f: ng.saturating_add(octile(x, y, tx, ty)),
                        g: ng,
                        idx: nidx,
                        dir: 255,
                    });
                }
            }
        }
    }
    None
}

/// Phase A.5: route all configured differential pairs as coupled parallel traces before Phase B.
/// Returns `(results, joined_pad_pairs)` so Phase B/C skips ONLY the exact coupled pad edges
/// and still routes any additional pads (e.g. USB-C A6/B6 or ESD arrays).
pub fn route_diff_pairs(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    constraints: &CompiledConstraints,
    already_connected: impl Fn(NetId, usize, usize) -> bool,
    via_cost: u32,
) -> (Vec<DiffPairResult>, Vec<(NetId, usize, usize)>) {
    let mut results = Vec::new();
    let mut joined_edges: Vec<(NetId, usize, usize)> = Vec::new();
    let mut pair_occ: HashSet<(usize, usize, usize)> = HashSet::new();

    for dp in &constraints.diff_pairs {
        let pos_name = board.net(dp.pos_net).name.clone();
        let neg_name = board.net(dp.neg_net).name.clone();
        let Some((p_src_id, n_src_id, p_dst_id, n_dst_id)) = match_pair_endpoints(board, dp) else {
            results.push(DiffPairResult {
                name: dp.name.clone(),
                pos_net: pos_name,
                neg_net: neg_name,
                coupled: false,
                width_um: dp.width_nm as f64 / 1000.0,
                gap_um: dp.gap_nm as f64 / 1000.0,
                pos_len_mm: 0.0,
                neg_len_mm: 0.0,
                skew_mm: 0.0,
                vias_per_leg: 0,
                note: Some("endpoints not matched as 2-pin diff-pair".into()),
            });
            continue;
        };
        let p_conn = already_connected(dp.pos_net, p_src_id, p_dst_id);
        let n_conn = already_connected(dp.neg_net, n_src_id, n_dst_id);
        if p_conn && n_conn {
            joined_edges.push((dp.pos_net, p_src_id, p_dst_id));
            joined_edges.push((dp.neg_net, n_src_id, n_dst_id));
            // Honest reporting for preserved fixed copper: real complete-board
            // lengths, real skew, and coupling measured on same-layer segments
            // (never equating mere connectivity with a coupled pair).
            let pos_segs = net_segments_complete(board, drc, dp.pos_net);
            let neg_segs = net_segments_complete(board, drc, dp.neg_net);
            let plen_nm: f64 = pos_segs.iter().map(seg_len_nm).sum();
            let nlen_nm: f64 = neg_segs.iter().map(seg_len_nm).sum();
            let thresh_nm = (dp.width_nm + dp.gap_nm + 150_000) as f64;
            let coupled = coupled_length_fraction(&pos_segs, &neg_segs, thresh_nm)
                .min(coupled_length_fraction(&neg_segs, &pos_segs, thresh_nm))
                >= 0.5;
            let mut vias_per_leg = drc
                .vias
                .iter()
                .flatten()
                .filter(|v| v.net_id == dp.pos_net)
                .count();
            if vias_per_leg == 0 {
                vias_per_leg = board
                    .fixed_vias
                    .iter()
                    .filter(|v| v.net_id == dp.pos_net)
                    .count();
            }
            results.push(DiffPairResult {
                name: dp.name.clone(),
                pos_net: pos_name,
                neg_net: neg_name,
                coupled,
                width_um: dp.width_nm as f64 / 1000.0,
                gap_um: dp.gap_nm as f64 / 1000.0,
                pos_len_mm: ((plen_nm / 1e6) * 1000.0).round() / 1000.0,
                neg_len_mm: ((nlen_nm / 1e6) * 1000.0).round() / 1000.0,
                skew_mm: (((plen_nm - nlen_nm).abs() / 1e6) * 1000.0).round() / 1000.0,
                vias_per_leg,
                note: Some(if coupled {
                    "preserved from fixed copper".into()
                } else {
                    "preserved from fixed copper (not coupled)".into()
                }),
            });
            continue;
        }
        if p_conn != n_conn {
            results.push(DiffPairResult {
                name: dp.name.clone(),
                pos_net: pos_name,
                neg_net: neg_name,
                coupled: false,
                width_um: dp.width_nm as f64 / 1000.0,
                gap_um: dp.gap_nm as f64 / 1000.0,
                pos_len_mm: 0.0,
                neg_len_mm: 0.0,
                skew_mm: 0.0,
                vias_per_leg: 0,
                note: Some(
                    "one leg already routed in fixed copper; routing remaining leg single-ended"
                        .into(),
                ),
            });
            continue;
        }

        let p_src = &board.pads[p_src_id];
        let n_src = &board.pads[n_src_id];
        let p_dst = &board.pads[p_dst_id];
        let n_dst = &board.pads[n_dst_id];

        let s_mid = ((p_src.x_nm + n_src.x_nm) / 2, (p_src.y_nm + n_src.y_nm) / 2);
        let t_mid = ((p_dst.x_nm + n_dst.x_nm) / 2, (p_dst.y_nm + n_dst.y_nm) / 2);
        // Stripline pairs: pads on outer copper, routing restricted to inner
        // layers. Fall back to the pad mask so A* can start/goal on the pad
        // layer and the expansion emits coupled boundary vias onto the
        // allowed layer(s); mid-span routing stays on allowed layers.
        let start_pad_mask = p_src.layer_mask & n_src.layer_mask;
        let goal_pad_mask = p_dst.layer_mask & n_dst.layer_mask;
        let mut start_mask = start_pad_mask & dp.allowed_layer_mask;
        if start_mask == 0 {
            start_mask = start_pad_mask;
        }
        let mut goal_mask = goal_pad_mask & dp.allowed_layer_mask;
        if goal_mask == 0 {
            goal_mask = goal_pad_mask;
        }

        // Inset start/goal slightly along channel direction so offset expansion stays cleanly outside pad pairs.
        let chx = (t_mid.0 - s_mid.0) as f64;
        let chy = (t_mid.1 - s_mid.1) as f64;
        let chlen = chx.hypot(chy).max(1.0);
        let ux = chx / chlen;
        let uy = chy / chlen;

        let mut committed_ok = false;
        let mut last_note = "no legal coupled corridor found".to_string();
        let mut best_metrics = (0.0, 0.0, 0usize);

        let offsets = [500_000.0, 1_000_000.0, 0.0];
        let mut banned: HashSet<(usize, usize, usize)> = HashSet::new();

        'attempt: for &off in &offsets {
            let s_try = (
                (s_mid.0 as f64 + ux * off).round() as i64,
                (s_mid.1 as f64 + uy * off).round() as i64,
            );
            let t_try = (
                (t_mid.0 as f64 - ux * off).round() as i64,
                (t_mid.1 as f64 - uy * off).round() as i64,
            );
            for _retry in 0..4 {
                let Some(centerline) = astar_centerline(
                    board,
                    grid,
                    dp,
                    constraints,
                    s_try,
                    t_try,
                    start_mask,
                    goal_mask,
                    &banned,
                    &pair_occ,
                    via_cost,
                ) else {
                    break;
                };
                let Some((p_segs, p_vias, n_segs, n_vias)) = expand_centerline_to_pair(
                    board,
                    grid,
                    dp,
                    &centerline,
                    p_src,
                    n_src,
                    p_dst,
                    n_dst,
                ) else {
                    last_note = "pin polarity mismatch or degenerate centerline".into();
                    break;
                };

                // Stage P leg, verify P vs board + fixed copper, then verify N vs board + fixed + P.
                let mut added_s = Vec::new();
                let mut added_v = Vec::new();
                let mut ok = true;
                let mut fail_pt: Option<(i64, i64, Option<usize>)> = None;

                for s in &p_segs {
                    if !drc.is_segment_legal(s, None) {
                        ok = false;
                        fail_pt = Some((
                            (s.ax_nm + s.bx_nm) / 2,
                            (s.ay_nm + s.by_nm) / 2,
                            Some(s.layer_idx),
                        ));
                        break;
                    }
                    added_s.push(drc.add_segment(s.clone()));
                }
                if ok {
                    for v in &p_vias {
                        if !drc.is_via_legal(v, None) {
                            ok = false;
                            fail_pt = Some((v.x_nm, v.y_nm, None));
                            break;
                        }
                        added_v.push(drc.add_via(v.clone()));
                    }
                }
                if ok {
                    for s in &n_segs {
                        if !drc.is_segment_legal(s, None) {
                            ok = false;
                            fail_pt = Some((
                                (s.ax_nm + s.bx_nm) / 2,
                                (s.ay_nm + s.by_nm) / 2,
                                Some(s.layer_idx),
                            ));
                            break;
                        }
                        added_s.push(drc.add_segment(s.clone()));
                    }
                }
                if ok {
                    for v in &n_vias {
                        if !drc.is_via_legal(v, None) {
                            ok = false;
                            fail_pt = Some((v.x_nm, v.y_nm, None));
                            break;
                        }
                        added_v.push(drc.add_via(v.clone()));
                    }
                }

                if ok {
                    for &(cx, cy, cl) in &centerline {
                        pair_occ.insert((cx, cy, cl));
                    }
                    let plen: f64 = p_segs.iter().map(seg_len_nm).sum::<f64>() / 1e6;
                    let nlen: f64 = n_segs.iter().map(seg_len_nm).sum::<f64>() / 1e6;
                    best_metrics = (plen, nlen, p_vias.len());
                    committed_ok = true;
                    break 'attempt;
                } else {
                    for sid in added_s {
                        drc.remove_segment(sid);
                    }
                    for vid in added_v {
                        drc.remove_via(vid);
                    }
                    if let Some((fx, fy, fl_opt)) = fail_pt {
                        let (cx, cy) = grid.nm_to_cell_clamped(fx, fy);
                        if let Some(fl) = fl_opt {
                            banned.insert((cx, cy, fl));
                        } else {
                            for l in 0..grid.layers {
                                banned.insert((cx, cy, l));
                            }
                        }
                        last_note = format!(
                            "DRC blocked near ({:.2}, {:.2}) mm",
                            fx as f64 / 1e6,
                            fy as f64 / 1e6
                        );
                    } else {
                        break;
                    }
                }
            }
        }

        if committed_ok {
            joined_edges.push((dp.pos_net, p_src_id, p_dst_id));
            joined_edges.push((dp.neg_net, n_src_id, n_dst_id));
            let (pl, nl, vp) = best_metrics;
            results.push(DiffPairResult {
                name: dp.name.clone(),
                pos_net: pos_name,
                neg_net: neg_name,
                coupled: true,
                width_um: dp.width_nm as f64 / 1000.0,
                gap_um: dp.gap_nm as f64 / 1000.0,
                pos_len_mm: (pl * 1000.0).round() / 1000.0,
                neg_len_mm: (nl * 1000.0).round() / 1000.0,
                skew_mm: ((pl - nl).abs() * 1000.0).round() / 1000.0,
                vias_per_leg: vp,
                note: None,
            });
        } else {
            results.push(DiffPairResult {
                name: dp.name.clone(),
                pos_net: pos_name,
                neg_net: neg_name,
                coupled: false,
                width_um: dp.width_nm as f64 / 1000.0,
                gap_um: dp.gap_nm as f64 / 1000.0,
                pos_len_mm: 0.0,
                neg_len_mm: 0.0,
                skew_mm: 0.0,
                vias_per_leg: 0,
                note: Some(format!("fell back to uncoupled routing: {last_note}")),
            });
        }
    }

    (results, joined_edges)
}
#[cfg(test)]
mod tests {
    use super::*;
    use dsn_ses_io::dsn::DsnViaDef;
    use grid_core::{DesignRules, LayerIR, NetClassIR, NetIR, PadShape, StackupIR};
    use std::collections::HashMap;

    #[test]
    fn stripline_pair_from_outer_smd_pads_routes_coupled_on_inner_layer() {
        let layer_names = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"];
        let mk_pad = |id: usize, net_id: NetId, x_nm: i64, y_nm: i64| PadIR {
            id,
            reference: "U1".into(),
            pad_num: format!("{}", id),
            net_id,
            x_nm,
            y_nm,
            layer_mask: 1, // F.Cu SMD only
            shape: PadShape::Circle,
            hx_nm: 300_000,
            hy_nm: 300_000,
            corner_r_nm: 300_000,
            angle_deg: 0.0,
            is_through_hole: false,
            drill_nm: 0,
            bound_r_nm: 300_000,
            local_clearance_nm: 0,
        };
        let board = BoardIR {
            name: "stripline_test".into(),
            layers: layer_names
                .iter()
                .enumerate()
                .map(|(index, &name)| LayerIR {
                    index,
                    name: name.into(),
                    is_power_plane: false,
                })
                .collect(),
            outline_nm: vec![
                (0, 0),
                (30_000_000, 0),
                (30_000_000, 20_000_000),
                (0, 20_000_000),
            ],
            bbox_nm: (0, 0, 30_000_000, 20_000_000),
            rules: DesignRules {
                default_track_width_nm: 150_000,
                min_track_width_nm: 150_000,
                min_clearance_nm: 150_000,
                min_copper_edge_clearance_nm: 300_000,
                ..Default::default()
            },
            netclasses: vec![NetClassIR {
                id: 0,
                name: "Default".into(),
                width_nm: 150_000,
                clearance_nm: 150_000,
                via_def_idx: 0,
            }],
            nets: vec![
                NetIR {
                    id: 1,
                    name: "USB_DP".into(),
                    class_id: 0,
                    width_nm: 150_000,
                    clearance_nm: 150_000,
                    via_def_idx: 0,
                    pad_ids: vec![0, 2],
                },
                NetIR {
                    id: 2,
                    name: "USB_DN".into(),
                    class_id: 0,
                    width_nm: 150_000,
                    clearance_nm: 150_000,
                    via_def_idx: 0,
                    pad_ids: vec![1, 3],
                },
            ],
            pads: vec![
                mk_pad(0, 1, 2_000_000, 10_750_000),
                mk_pad(1, 2, 2_000_000, 9_250_000),
                mk_pad(2, 1, 18_000_000, 10_750_000),
                mk_pad(3, 2, 18_000_000, 9_250_000),
            ],
            keepouts: vec![],
            planes: vec![],
            via_defs: vec![DsnViaDef {
                name: "V".into(),
                diameter_nm: 500_000,
                drill_nm: 300_000,
                layers: layer_names.iter().map(|s| s.to_string()).collect(),
            }],
            dominant_inner_plane_net: vec![None; 4],
            ref_pad_pair_clearance_nm: HashMap::new(),
            stackup: StackupIR::default_fr4(
                &layer_names
                    .iter()
                    .map(|s| s.to_string())
                    .collect::<Vec<_>>(),
            ),
            fixed_segments: vec![],
            fixed_vias: vec![],
            tuning_profiles: Default::default(),
        };
        let grid = RoutingGrid::build(&board, 125_000);
        let mut constraints = CompiledConstraints::empty(&board);
        constraints.active = true;
        constraints.diff_pairs = vec![CompiledDiffPair {
            name: "USB".into(),
            pos_net: 1,
            neg_net: 2,
            width_nm: 150_000,
            gap_nm: 150_000,
            layer_gaps_nm: Vec::new(),
            max_skew_nm: 250_000,
            allowed_layer_mask: 1u64 << 2, // In2.Cu stripline only
            preferred_layer_mask: 1u64 << 2,
        }];
        let mut drc = DrcEngine::new(&board);
        let (results, joined) =
            route_diff_pairs(&board, &grid, &mut drc, &constraints, |_, _, _| false, 100);
        assert_eq!(results.len(), 1, "results: {:?}", results);
        let r = &results[0];
        assert!(r.coupled, "stripline pair must route coupled: {:?}", r);
        assert!(
            r.pos_len_mm > 10.0 && r.neg_len_mm > 10.0,
            "valid lengths expected: {:?}",
            r
        );
        assert!(r.skew_mm <= 0.25, "skew must be within limit: {:?}", r);
        assert!(
            r.vias_per_leg >= 2,
            "boundary via pair at each end expected: {:?}",
            r
        );
        assert_eq!(joined.len(), 2, "both pad edges joined: {:?}", joined);
        // The bulk of each leg must sit on In2.Cu (layer 2), with only short
        // F.Cu stubs from the SMD pads to the boundary vias.
        for net in [1u32, 2u32] {
            let in2_len: f64 = drc
                .segs
                .iter()
                .flatten()
                .filter(|s| s.net_id == net && s.layer_idx == 2)
                .map(seg_len_nm)
                .sum();
            assert!(
                in2_len > 10_000_000.0,
                "net {} In2.Cu length {} nm too short",
                net,
                in2_len
            );
        }
        let viols = drc.check_all();
        assert!(
            viols.is_empty(),
            "stripline routing must be DRC clean: {:?}",
            viols
        );
    }

    #[test]
    fn asymmetric_fixed_pair_is_not_coupled() {
        let mk_pad = |id: usize, net_id: NetId, x_nm: i64, y_nm: i64| PadIR {
            id,
            reference: "U1".into(),
            pad_num: format!("{id}"),
            net_id,
            x_nm,
            y_nm,
            layer_mask: 0b11,
            shape: PadShape::Circle,
            hx_nm: 300_000,
            hy_nm: 300_000,
            corner_r_nm: 300_000,
            angle_deg: 0.0,
            is_through_hole: true,
            drill_nm: 300_000,
            bound_r_nm: 300_000,
            local_clearance_nm: 0,
        };
        let mk_seg = |net_id: NetId, a: (i64, i64), b: (i64, i64)| SegmentIR {
            net_id,
            layer_idx: 0,
            width_nm: 150_000,
            ax_nm: a.0,
            ay_nm: a.1,
            bx_nm: b.0,
            by_nm: b.1,
        };
        let board = BoardIR {
            name: "asym_dp".into(),
            layers: (0..2)
                .map(|i| LayerIR {
                    index: i,
                    name: if i == 0 { "F.Cu".into() } else { "B.Cu".into() },
                    is_power_plane: false,
                })
                .collect(),
            outline_nm: vec![
                (0, 0),
                (30_000_000, 0),
                (30_000_000, 20_000_000),
                (0, 20_000_000),
            ],
            bbox_nm: (0, 0, 30_000_000, 20_000_000),
            rules: DesignRules::default(),
            netclasses: vec![NetClassIR {
                id: 0,
                name: "Default".into(),
                width_nm: 150_000,
                clearance_nm: 150_000,
                via_def_idx: 0,
            }],
            nets: vec![
                NetIR {
                    id: 1,
                    name: "DP".into(),
                    class_id: 0,
                    width_nm: 150_000,
                    clearance_nm: 150_000,
                    via_def_idx: 0,
                    pad_ids: vec![0, 2],
                },
                NetIR {
                    id: 2,
                    name: "DN".into(),
                    class_id: 0,
                    width_nm: 150_000,
                    clearance_nm: 150_000,
                    via_def_idx: 0,
                    pad_ids: vec![1, 3],
                },
            ],
            pads: vec![
                mk_pad(0, 1, 2_000_000, 10_000_000),
                mk_pad(1, 2, 2_000_000, 9_700_000),
                mk_pad(2, 1, 18_000_000, 10_000_000),
                mk_pad(3, 2, 18_000_000, 9_700_000),
            ],
            keepouts: vec![],
            planes: vec![],
            via_defs: vec![DsnViaDef {
                name: "V".into(),
                diameter_nm: 500_000,
                drill_nm: 300_000,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
            }],
            dominant_inner_plane_net: vec![None, None],
            ref_pad_pair_clearance_nm: HashMap::new(),
            stackup: StackupIR::default_fr4(&["F.Cu".into(), "B.Cu".into()]),
            fixed_segments: vec![
                mk_seg(1, (2_000_000, 10_000_000), (4_000_000, 10_000_000)),
                mk_seg(2, (2_000_000, 9_700_000), (4_000_000, 9_700_000)),
                mk_seg(2, (4_000_000, 5_000_000), (14_000_000, 5_000_000)),
            ],
            fixed_vias: vec![],
            tuning_profiles: Default::default(),
        };
        let grid = RoutingGrid::build(&board, 125_000);
        let mut constraints = CompiledConstraints::empty(&board);
        constraints.diff_pairs = vec![CompiledDiffPair {
            name: "DP".into(),
            pos_net: 1,
            neg_net: 2,
            width_nm: 150_000,
            gap_nm: 150_000,
            layer_gaps_nm: Vec::new(),
            max_skew_nm: 250_000,
            allowed_layer_mask: 0b11,
            preferred_layer_mask: 0b11,
        }];
        let mut drc = DrcEngine::new(&board);
        let (results, _) =
            route_diff_pairs(&board, &grid, &mut drc, &constraints, |_, _, _| true, 100);
        assert_eq!(results.len(), 1, "{results:?}");
        assert!(!results[0].coupled, "asymmetric pair: {:?}", results[0]);
    }
}
