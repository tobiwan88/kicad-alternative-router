use super::{thermal::ThermalSite, Islands};
use crate::types::Dsu;
use drc_check::DrcEngine;
use grid_core::NetId;
use std::ops::Range;

struct SupportedSite {
    contacts: Range<usize>,
    minimum: usize,
    key: (usize, usize),
}

#[derive(Default)]
pub(super) struct ThermalSupport {
    sites: Vec<SupportedSite>,
    completed: usize,
}

impl ThermalSupport {
    pub fn record(&mut self, start: usize, site: &ThermalSite, key: (usize, usize)) {
        self.sites.push(SupportedSite {
            contacts: start..start + site.spokes.len(),
            minimum: site.minimum,
            key,
        });
    }

    pub fn finish_pour(&mut self, contacts: &[(usize, usize)]) {
        // A single-pad pour gives no independent reference for a split.
        if contacts.windows(2).all(|pair| pair[0].0 == pair[1].0) {
            self.sites.truncate(self.completed);
        }
        self.completed = self.sites.len();
    }

    pub fn isolated_sites(self, map: &Islands, d: &DrcEngine, n: NetId) -> Vec<(usize, usize)> {
        if self.sites.is_empty() {
            return Vec::new();
        }
        let mut groups = copper_groups(map, d, n);
        let mut supported = vec![false; map.len()];
        let mut owner = vec![None; map.len()];
        for &(pad, id) in &map.contacts {
            let root = groups.find(id);
            if *owner[root].get_or_insert(pad) != pad {
                supported[root] = true;
            }
        }
        self.sites
            .into_iter()
            .filter(|site| {
                map.contacts[site.contacts.clone()]
                    .iter()
                    .filter(|&&(_, id)| supported[groups.find(id)])
                    .count()
                    < site.minimum
            })
            .map(|site| site.key)
            .collect()
    }
}

pub(super) fn copper_groups(map: &Islands, d: &DrcEngine, n: NetId) -> Dsu {
    // Merging through the tested pad itself would make its own spokes self-supporting.
    let mut groups = Dsu::new(map.len());
    for &(a, b) in &map.overlaps {
        groups.union(a, b);
    }
    // A via or trace can bridge islands, but a dangling end is not a second anchor.
    for via in d.vias.iter().flatten().filter(|v| v.net_id == n) {
        let lo = via.top_layer.min(via.bottom_layer);
        let hi = via.top_layer.max(via.bottom_layer);
        let mut ids = map.at(via.x_nm, via.y_nm, lo, hi);
        if let Some(first) = ids.next() {
            for id in ids {
                groups.union(first, id);
            }
        }
    }
    for seg in d.segs.iter().flatten().filter(|s| s.net_id == n) {
        let mut first = None;
        map.along(seg, |id| {
            groups.union(*first.get_or_insert(id), id);
        });
    }
    groups
}
