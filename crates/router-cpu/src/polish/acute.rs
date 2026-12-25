use super::geom::{
    angle_between_deg, make_seg, other_end, pad_touches_segment, pt_len, via_spans_layer,
};
use drc_check::DrcEngine;
use grid_core::BoardIR;
use grid_core::NetId;
use std::collections::HashSet;
pub(crate) fn eliminate_degree2(
    board: &BoardIR,
    drc: &mut DrcEngine,
    exempt_nets: &HashSet<NetId>,
    fixed: usize,
) -> usize {
    let mut total = 0usize;
    use grid_core::geom::dist_pt_seg;
    use grid_core::geom::dist_seg_seg;
    use grid_core::pad_to_point_dist;
    use grid_core::NetId;
    use std::collections::HashMap;
    use std::collections::HashSet;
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
            let (Some(seg_a), Some(seg_b)) = (drc.segs[sid_a].clone(), drc.segs[sid_b].clone())
            else {
                continue;
            };
            if seg_a.width_nm != seg_b.width_nm {
                continue;
            }
            let v = (vx, vy);
            let (Some(outer_a), Some(outer_b)) = (other_end(&seg_a, v), other_end(&seg_b, v))
            else {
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
    total
}
