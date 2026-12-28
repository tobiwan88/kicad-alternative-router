use super::geom::{bridge_candidates, other_end, pad_touches_segment, seg_len};
use drc_check::DrcEngine;
use grid_core::geom::dist_pt_seg;
use grid_core::geom::dist_seg_seg;
use grid_core::geom::point_in_polygon;
use grid_core::pad_to_point_dist;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::NetId;
use grid_core::SegmentIR;
use grid_core::ViaIR;
use std::collections::HashMap;
use std::collections::HashSet;
pub(crate) struct HopCandidate {
    pub(crate) via_ids_to_remove: Vec<usize>,
    pub(crate) orig_vias: Vec<ViaIR>,
    pub(crate) orig_chain: Vec<SegmentIR>,
    pub(crate) chain_ids: Vec<usize>,
    pub(crate) bridges: Vec<Vec<SegmentIR>>,
}

pub fn prune_short_hop_vias_ml(
    board: &BoardIR,
    drc: &mut DrcEngine,
    constraints: &CompiledConstraints,
    exempt_nets: &HashSet<NetId>,
) -> usize {
    if board.num_layers() < 2 {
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
        let hi = via
            .top_layer
            .max(via.bottom_layer)
            .min(board.num_layers().saturating_sub(1));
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
        let Some(v1) = drc.vias[v1_id].clone() else {
            continue;
        };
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
                        && drc.vias[vid].as_ref().is_some_and(|v| {
                            v.net_id == net_id && v.x_nm == other.0 && v.y_nm == other.1
                        })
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
                        && drc.vias[vid].as_ref().is_some_and(|v| {
                            v.net_id == net_id
                                && dist_pt_seg(
                                    v.x_nm, v.y_nm, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm,
                                ) <= (seg.width_nm / 2 + v.diameter_nm / 2 + 2_000) as f64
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
            let Some(v2) = drc.vias[v2_id].clone() else {
                continue;
            };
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
                    if chain_ids.contains(&oid) || o.net_id != net_id || o.layer_idx != l_hop {
                        continue;
                    }
                    if dist_seg_seg(
                        s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm, o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm,
                    ) <= (s.width_nm / 2 + o.width_nm / 2 + 2_000) as f64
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
                    let Some(v) = drc.vias[vid].as_ref() else {
                        continue;
                    };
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
                    if !pad_touches_segment(pad, (s.ax_nm, s.ay_nm), (s.bx_nm, s.by_nm), s.width_nm)
                    {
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
            let bridges = bridge_candidates(
                net_id,
                l_host,
                width_nm,
                (v1.x_nm, v1.y_nm),
                (v2.x_nm, v2.y_nm),
            );
            if !bridges
                .iter()
                .any(|b| b.iter().all(|s| drc.is_segment_legal(s, None)))
            {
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
