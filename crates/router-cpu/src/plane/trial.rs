use super::{copper::CopperGraph, Islands};
use drc_check::DrcEngine;
use grid_core::{BoardIR, SegmentIR, ViaIR};
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Trial {
    pub net: String,
    pub pitch_nm: i64,
    pub reason: String,
    pub segments: Vec<Track>,
    pub vias: Vec<ViaIR>,
    pub before: Vec<Fragment>,
    pub after: Vec<Fragment>,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Track {
    pub layer: String,
    #[serde(flatten)]
    pub segment: SegmentIR,
}
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Fragment {
    pub net: String,
    pub layer: String,
    pub area_mm2: f64,
    pub pads: BTreeSet<usize>,
    pub vias: BTreeSet<usize>,
    pub tracks: BTreeSet<usize>,
    pub group: usize,
}

pub(crate) fn snapshot(b: &BoardIR, d: &DrcEngine) -> Vec<Fragment> {
    let mut out = Vec::new();
    for n in b
        .planes
        .iter()
        .map(|p| p.net_id)
        .filter(|&n| n != 0 && n as usize <= b.nets.len())
        .collect::<BTreeSet<_>>()
    {
        let map = Islands::build(b, d, n);
        let mut groups = CopperGraph::build(b, &map, d, n).into_dsu();
        let mut parts: Vec<_> = map
            .parts
            .iter()
            .enumerate()
            .map(|(i, p)| Fragment {
                net: b.net(n).name.clone(),
                area_mm2: p.area / 1e12,
                group: groups.find(i),
                ..Default::default()
            })
            .collect();
        for (layer, r) in &map.pours {
            for &label in &r.cells {
                if label != 0 && parts[label - 1].layer.is_empty() {
                    parts[label - 1].layer = b.layers[*layer].name.clone();
                }
            }
        }
        for &(pad, id) in &map.contacts {
            parts[id].pads.insert(b.net(n).pad_ids[pad]);
        }
        for (i, v) in d.vias.iter().enumerate() {
            let Some(v) = v.as_ref().filter(|v| v.net_id == n) else {
                continue;
            };
            for id in map.at(
                v.x_nm,
                v.y_nm,
                v.top_layer.min(v.bottom_layer),
                v.top_layer.max(v.bottom_layer),
            ) {
                parts[id].vias.insert(i);
            }
        }
        for (i, s) in d.segs.iter().enumerate() {
            if let Some(s) = s.as_ref().filter(|s| s.net_id == n) {
                map.along(s, |id| {
                    parts[id].tracks.insert(i);
                });
            }
        }
        out.extend(parts);
    }
    out
}
