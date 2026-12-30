use super::{
    anchor::{isolated_sites, Site},
    GuardMode, Islands, PlaneGuard,
};
use crate::types::Dsu;
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{contact::pad_seg_gap_nm, BoardIR, CompiledConstraints, SegmentIR};
use std::collections::BTreeSet;

const RADIUS: i64 = 4_000_000;
const LIMIT: i64 = 1_500_000;
const DIRECTIONS: [(i64, i64); 8] = [
    (1, 0),
    (1, 1),
    (0, 1),
    (-1, 1),
    (-1, 0),
    (-1, -1),
    (0, -1),
    (1, -1),
];

fn candidates(b: &BoardIR, map: &Islands, groups: &mut Dsu, site: &Site) -> Vec<SegmentIR> {
    let (pi, pid) = site.key;
    let plane = &b.planes[pi];
    let layer = plane.layer_idx;
    let pad = &b.pads[pid];
    let mut paths = BTreeSet::new();
    for (_, r) in map.pours.iter().filter(|(l, _)| *l == layer) {
        for (i, &label) in r.cells.iter().enumerate() {
            if label == 0 || !site.orphan.contains(&groups.find(label - 1)) {
                continue;
            }
            let (x, y) = r.point(i);
            let near = x.abs_diff(pad.x_nm).max(y.abs_diff(pad.y_nm));
            if near > RADIUS as u64 {
                continue;
            }
            for (dx, dy) in DIRECTIONS {
                let max_steps = if dx != 0 && dy != 0 {
                    LIMIT * 707 / 1000
                } else {
                    LIMIT
                } / r.pitch;
                for k in 1..=max_steps {
                    let step = k * r.pitch;
                    let (Some(a), Some(c)) = (x.checked_add(dx * step), y.checked_add(dy * step))
                    else {
                        break;
                    };
                    if r.at(a, c)
                        .is_some_and(|id| site.orphan.contains(&groups.find(id)))
                    {
                        break;
                    }
                    if map
                        .at(a, c, layer, layer)
                        .any(|id| site.anchored.contains(&groups.find(id)))
                    {
                        let length_squared = (dx * dx + dy * dy) * step * step;
                        paths.insert((length_squared, near, x, y, a, c));
                        if paths.len() > 4096 {
                            paths.pop_last();
                        }
                        break;
                    }
                }
            }
        }
    }
    paths
        .into_iter()
        .map(|(_, _, ax_nm, ay_nm, bx_nm, by_nm)| SegmentIR {
            net_id: plane.net_id,
            layer_idx: layer,
            width_nm: b.net(plane.net_id).width_nm,
            ax_nm,
            ay_nm,
            bx_nm,
            by_nm,
        })
        .collect()
}

// Same-net DRC permits crossing a pad. Such a shortcut would bypass its thermal gap.
fn clears_pads(b: &BoardIR, s: &SegmentIR) -> bool {
    b.net(s.net_id).pad_ids.iter().all(|&pid| {
        let p = &b.pads[pid];
        if p.layer_mask & (1u64 << s.layer_idx) == 0 {
            return true;
        }
        let gap = pad_seg_gap_nm(p, s);
        gap > 0.0
            && b.planes
                .iter()
                .filter(|z| z.layer_idx == s.layer_idx && z.net_id == s.net_id)
                .all(|z| gap >= super::thermal_gap_nm(b, p, z) as f64)
    })
}

pub(crate) fn bridge_isolated(
    b: &BoardIR,
    d: &mut DrcEngine,
    c: &CompiledConstraints,
    mode: GuardMode,
) -> usize {
    let protected = super::protected_copper(b, c);
    let mut budget = 8;
    let mut guard = None;
    for net in &b.nets {
        let n = net.id;
        if protected.contains(&n)
            || net.width_nm <= 0
            || net.width_nm < b.rules.min_track_width_nm
            || !b.planes.iter().any(|p| p.net_id == n && !p.is_inner)
            || c.for_net(n).is_none_or(|nc| {
                nc.width_nm_override.is_some() || nc.clearance_nm_override.is_some()
            })
        {
            continue;
        }
        let (map, mut groups, sites) = isolated_sites(b, d, n);
        for site in sites {
            let layer = b.planes[site.key.0].layer_idx;
            if !c.is_layer_allowed(n, layer) {
                continue;
            }
            for s in candidates(b, &map, &mut groups, &site) {
                if !d.is_segment_legal(&s, None) || !clears_pads(b, &s) {
                    continue;
                }
                let before = guard.get_or_insert_with(|| PlaneGuard::capture_with(b, d, mode));
                let mut tx = DrcTxn::begin(d);
                tx.add_segment(s);
                if !Islands::build(b, tx.query(), n)
                    .starved_sites
                    .contains(&site.key)
                    && before.preserved(b, tx.query())
                {
                    tx.commit();
                    return 1;
                }
                budget -= 1;
                if budget == 0 {
                    return 0;
                }
            }
        }
    }
    0
}
