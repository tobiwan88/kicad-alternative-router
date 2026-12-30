use crate::{plane::Islands, types::Dsu};
use drc_check::DrcEngine;
use grid_core::{BoardIR, NetId};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Clone)]
pub(super) struct ContactCluster {
    pub vias: Vec<usize>,
    pub segs: Vec<usize>,
    pub pads: Vec<usize>,
}

pub(super) struct ContactSnapshot {
    pub contacted_groups: usize,
    pub via_roots: BTreeMap<usize, usize>,
    pub seg_roots: BTreeMap<usize, usize>,
    pub root_pads: BTreeMap<usize, BTreeSet<usize>>,
    pub clusters: Vec<ContactCluster>,
}

pub(super) fn contact_snapshot(
    board: &BoardIR,
    map: &Islands,
    drc: &DrcEngine,
    net: NetId,
) -> ContactSnapshot {
    let mut groups: Dsu = super::super::copper::CopperGraph::build(board, map, drc, net).into_dsu();
    let mut contacted = BTreeSet::new();
    let mut root_pads: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
    let mut root_vias: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    let mut root_segs: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    let mut via_roots = BTreeMap::new();
    let mut seg_roots = BTreeMap::new();

    for &(pad_i, id) in &map.contacts {
        let root = groups.find(id);
        contacted.insert(root);
        root_pads.entry(root).or_default().insert(pad_i);
    }
    for (vi, via) in drc.vias.iter().enumerate() {
        let Some(v) = via.as_ref().filter(|v| v.net_id == net) else {
            continue;
        };
        let lo = v.top_layer.min(v.bottom_layer);
        let hi = v.top_layer.max(v.bottom_layer);
        if let Some(id) = map.at(v.x_nm, v.y_nm, lo, hi).next() {
            let root = groups.find(id);
            contacted.insert(root);
            via_roots.insert(vi, root);
            root_vias.entry(root).or_default().push(vi);
        }
    }
    for (si, seg) in drc.segs.iter().enumerate() {
        let Some(s) = seg.as_ref().filter(|s| s.net_id == net) else {
            continue;
        };
        let mut first = None;
        map.along(s, |id| {
            first.get_or_insert(id);
        });
        if let Some(id) = first {
            let root = groups.find(id);
            contacted.insert(root);
            seg_roots.insert(si, root);
            root_segs.entry(root).or_default().push(si);
        }
    }
    let clusters = contacted
        .iter()
        .filter_map(|&root| {
            let vias = root_vias.remove(&root).unwrap_or_default();
            let segs = root_segs.remove(&root).unwrap_or_default();
            if vias.is_empty() && segs.is_empty() {
                return None;
            }
            let pads = root_pads
                .get(&root)
                .map(|s| s.iter().copied().collect())
                .unwrap_or_default();
            Some(ContactCluster { vias, segs, pads })
        })
        .collect();
    ContactSnapshot {
        contacted_groups: contacted.len(),
        via_roots,
        seg_roots,
        root_pads,
        clusters,
    }
}

pub(super) fn clusters_preserved(
    drc: &DrcEngine,
    net: NetId,
    name: &str,
    clusters: &[ContactCluster],
    after: &ContactSnapshot,
) -> Option<String> {
    for cluster in clusters {
        let mut expected = None;
        for &vi in &cluster.vias {
            if !drc
                .vias
                .get(vi)
                .and_then(Option::as_ref)
                .is_some_and(|v| v.net_id == net)
            {
                continue;
            }
            let Some(&r) = after.via_roots.get(&vi) else {
                return Some(format!("copper_lost {name}"));
            };
            if expected.is_some_and(|prev| prev != r) {
                return Some(format!("copper_group {name}"));
            }
            expected = Some(r);
        }
        for &si in &cluster.segs {
            if !drc
                .segs
                .get(si)
                .and_then(Option::as_ref)
                .is_some_and(|s| s.net_id == net)
            {
                continue;
            }
            let Some(&r) = after.seg_roots.get(&si) else {
                return Some(format!("copper_lost {name}"));
            };
            if expected.is_some_and(|prev| prev != r) {
                return Some(format!("copper_group {name}"));
            }
            expected = Some(r);
        }
        if let Some(r_after) = expected {
            let pads = after.root_pads.get(&r_after);
            if cluster
                .pads
                .iter()
                .any(|pad_i| !pads.is_some_and(|s| s.contains(pad_i)))
            {
                return Some(format!("copper_pad {name}"));
            }
        }
    }
    None
}
