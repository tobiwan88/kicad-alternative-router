use super::{support::copper_groups, Islands};
use drc_check::DrcEngine;
use grid_core::{BoardIR, NetId, ViaIR};
use std::collections::{BTreeMap, BTreeSet};

pub(super) type Key = (usize, usize);

pub(super) struct Site {
    pub key: Key,
    pub anchored: BTreeSet<usize>,
    pub orphan: BTreeSet<usize>,
}

pub(super) fn rejection(b: &BoardIR, d: &mut DrcEngine, map: &Islands, via: &ViaIR) -> String {
    let mut blockers = BTreeSet::new();
    if map.overlaps_spoke(via) {
        blockers.insert("spoke".to_owned());
    }
    if crate::post::stitch::touches_own_pad(b, via) {
        blockers.insert("own_pad".to_owned());
    }
    for (segment, other_via, kind) in d.find_all_via_conflicts(via, None) {
        let blocker = match (segment, other_via) {
            (Some(i), _) if i >= d.fixed_seg_count => format!("segment_{i}"),
            (Some(_), _) => "fixed_segment".to_owned(),
            (_, Some(_)) => "via".to_owned(),
            _ => format!("{kind:?}"),
        };
        blockers.insert(blocker);
    }
    if blockers.is_empty() {
        return "unclassified".into();
    }
    blockers.into_iter().collect::<Vec<_>>().join("+")
}

// A new through drill cannot reuse a blind or fixed via's center.
pub(crate) fn coincident(d: &DrcEngine, v: &ViaIR) -> bool {
    d.vias.iter().flatten().any(|o| {
        o.net_id == v.net_id
            && (v.x_nm.abs_diff(o.x_nm) as f64).hypot(v.y_nm.abs_diff(o.y_nm) as f64) <= 1_000.0
    })
}

pub(super) fn isolated_sites(
    b: &BoardIR,
    d: &DrcEngine,
    n: NetId,
) -> (Islands, crate::types::Dsu, Vec<Site>) {
    let mut spokes = BTreeMap::new();
    let map = Islands::observe(b, d, n, |pi, pid, site| {
        if b.pads[pid].is_through_hole
            && !b.planes[pi].is_inner
            && site.spokes.len() == site.minimum
        {
            spokes.insert(
                (pi, pid),
                site.spokes.iter().map(|s| s.0).collect::<Vec<_>>(),
            );
        }
    });
    let mut groups = copper_groups(&map, d, n);
    let mut sites = Vec::new();
    for (key, ids) in spokes {
        if !map.starved_sites.contains(&key) {
            continue;
        }
        let (_, pid) = key;
        let anchored: BTreeSet<_> = map
            .contacts
            .iter()
            .filter(|(i, _)| b.net(n).pad_ids[*i] != pid)
            .map(|&(_, id)| groups.find(id))
            .collect();
        let orphan: BTreeSet<_> = ids
            .into_iter()
            .map(|id| groups.find(id))
            .filter(|root| !anchored.contains(root))
            .collect();
        if orphan.is_empty() || anchored.is_empty() {
            continue;
        }

        sites.push(Site {
            key,
            anchored,
            orphan,
        });
    }
    (map, groups, sites)
}
