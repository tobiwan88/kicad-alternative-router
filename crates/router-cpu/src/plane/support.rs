use super::{copper::CopperGraph, thermal::ThermalSite, Islands};
use drc_check::DrcEngine;
use grid_core::{BoardIR, NetId};
use std::ops::Range;

struct SupportedSite {
    contacts: Range<usize>,
    pour_islands: Range<usize>,
    pad_i: usize,
    minimum: usize,
    key: (usize, usize),
}

#[derive(Default)]
pub(super) struct ThermalSupport {
    sites: Vec<SupportedSite>,
}

impl ThermalSupport {
    pub fn record(
        &mut self,
        contacts: Range<usize>,
        pour_islands: Range<usize>,
        pad_i: usize,
        site: &ThermalSite,
        key: (usize, usize),
    ) {
        self.sites.push(SupportedSite {
            contacts,
            pour_islands,
            pad_i,
            minimum: site.minimum,
            key,
        });
    }

    pub fn isolated_sites(
        self,
        b: &BoardIR,
        map: &Islands,
        d: &DrcEngine,
        n: NetId,
    ) -> Vec<(usize, usize)> {
        if self.sites.is_empty() {
            return Vec::new();
        }
        let mut graph = CopperGraph::build(b, map, d, n);
        self.sites
            .into_iter()
            .filter(|site| {
                // Defer single-pad pour exemption until cross-layer copper groups exist.
                if !site
                    .pour_islands
                    .clone()
                    .any(|id| graph.has_other_pad(id, site.pad_i))
                {
                    return false;
                }
                map.contacts[site.contacts.clone()]
                    .iter()
                    .filter(|&&(_, id)| graph.has_other_pad(id, site.pad_i))
                    .count()
                    < site.minimum
            })
            .map(|site| site.key)
            .collect()
    }
}
