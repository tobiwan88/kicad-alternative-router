use drc_check::DrcEngine;
use grid_core::{contact::pad_seg_gap_nm, pad_to_point_dist, BoardIR, CompiledConstraints, NetId};
use std::collections::{BTreeMap, HashSet};

const ESCAPE_RADIUS_NM: i64 = 1_250_000;
const MAX_BLOCKER_PADS: usize = 6;

pub(super) struct BlockerSeed {
    pub net_id: NetId,
    pub pad_id: usize,
    pub min_dist_nm: i64,
    pub seg_ids: Vec<usize>,
    pub via_ids: HashSet<usize>,
}

pub(super) fn net_width(b: &BoardIR, c: &CompiledConstraints, n: NetId) -> Option<i64> {
    let w = c
        .for_net(n)
        .and_then(|nc| nc.width_nm_override)
        .unwrap_or_else(|| b.net(n).width_nm);
    (w > 0 && w >= b.rules.min_track_width_nm).then_some(w)
}

fn blocker_eligible(
    b: &BoardIR,
    c: &CompiledConstraints,
    target: NetId,
    bn: NetId,
    protected: &HashSet<NetId>,
) -> bool {
    bn != 0
        && bn != target
        && !protected.contains(&bn)
        && !b.planes.iter().any(|p| p.net_id == bn)
        && (2..=MAX_BLOCKER_PADS).contains(&b.net(bn).pad_ids.len())
        && c.for_net(bn)
            .is_none_or(|nc| nc.clearance_nm_override.is_none())
        && net_width(b, c, bn).is_some()
}

pub(super) fn collect_cage_blockers(
    b: &BoardIR,
    d: &DrcEngine,
    c: &CompiledConstraints,
    target: NetId,
    endpoints: [usize; 2],
    protected: &HashSet<NetId>,
) -> Vec<BlockerSeed> {
    let mut by_net: BTreeMap<NetId, BlockerSeed> = BTreeMap::new();
    let max_d = ESCAPE_RADIUS_NM as f64;
    for pid in endpoints {
        let p = &b.pads[pid];
        for (sid, slot) in d.segs.iter().enumerate().skip(d.fixed_seg_count) {
            let Some(s) = slot.as_ref() else { continue };
            if !blocker_eligible(b, c, target, s.net_id, protected)
                || s.layer_idx >= u64::BITS as usize
                || (p.layer_mask & (1u64 << s.layer_idx)) == 0
            {
                continue;
            }
            let dist = pad_seg_gap_nm(p, s);
            if dist <= max_d {
                let d_nm = dist.max(0.0) as i64;
                let entry = by_net.entry(s.net_id).or_insert_with(|| BlockerSeed {
                    net_id: s.net_id,
                    pad_id: pid,
                    min_dist_nm: d_nm,
                    seg_ids: Vec::new(),
                    via_ids: HashSet::new(),
                });
                if d_nm < entry.min_dist_nm {
                    entry.min_dist_nm = d_nm;
                    entry.pad_id = pid;
                }
                if !entry.seg_ids.contains(&sid) {
                    entry.seg_ids.push(sid);
                }
            }
        }
        for (vid, slot) in d.vias.iter().enumerate().skip(d.fixed_via_count) {
            let Some(v) = slot.as_ref() else { continue };
            if !blocker_eligible(b, c, target, v.net_id, protected) {
                continue;
            }
            let dist = pad_to_point_dist(p, v.x_nm, v.y_nm);
            if dist <= max_d {
                let d_nm = dist.max(0.0) as i64;
                let entry = by_net.entry(v.net_id).or_insert_with(|| BlockerSeed {
                    net_id: v.net_id,
                    pad_id: pid,
                    min_dist_nm: d_nm,
                    seg_ids: Vec::new(),
                    via_ids: HashSet::new(),
                });
                if d_nm < entry.min_dist_nm {
                    entry.min_dist_nm = d_nm;
                    entry.pad_id = pid;
                }
                entry.via_ids.insert(vid);
            }
        }
    }
    let mut seeds: Vec<BlockerSeed> = by_net.into_values().collect();
    seeds.sort_by_key(|s| {
        (
            s.min_dist_nm,
            s.seg_ids.len() + 2 * s.via_ids.len(),
            s.net_id,
        )
    });
    seeds
}

pub(super) fn build_blocker_trials(seeds: &[BlockerSeed]) -> Vec<(usize, Vec<&BlockerSeed>)> {
    let mut out: Vec<(usize, Vec<&BlockerSeed>)> =
        seeds.iter().take(4).map(|s| (s.pad_id, vec![s])).collect();
    let lim = seeds.len().min(5);
    let mut pairs = 0usize;
    for i in 0..lim {
        for j in (i + 1)..lim {
            if pairs >= 2 {
                return out;
            }
            if seeds[i].pad_id == seeds[j].pad_id {
                out.push((seeds[i].pad_id, vec![&seeds[i], &seeds[j]]));
                pairs += 1;
            }
        }
    }
    out
}
