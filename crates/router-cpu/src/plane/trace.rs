use super::Islands;
use crate::RouteResult;
use drc_check::DrcEngine;
use grid_core::BoardIR;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ThermalObservation {
    pub reference: String,
    pub pad: String,
    pub net: String,
    pub layer: String,
    pub priority: i32,
    pub plane_index: usize,
    pub pad_index: usize,
    pub x_nm: i64,
    pub y_nm: i64,
    pub minimum: usize,
    pub before: Spokes,
    pub after: Spokes,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Spokes {
    pub available: usize,
    pub isolated: bool,
}

type Key = (usize, usize);

fn snapshot(board: &BoardIR, drc: &DrcEngine) -> BTreeMap<Key, (usize, Spokes)> {
    let mut sites = BTreeMap::new();
    let nets: BTreeSet<_> = board
        .planes
        .iter()
        .map(|p| p.net_id)
        .filter(|&n| n > 0 && n as usize <= board.nets.len())
        .collect();
    for net in nets {
        let map = Islands::observe(board, drc, net, |plane, pad, site| {
            sites.insert(
                (plane, pad),
                (
                    site.minimum,
                    Spokes {
                        available: site.spokes.len(),
                        isolated: false,
                    },
                ),
            );
        });
        for key in map.starved_sites {
            if let Some((minimum, state)) = sites.get_mut(&key) {
                state.isolated = state.available >= *minimum;
            }
        }
    }
    sites
}

pub(crate) fn compare(board: &BoardIR, result: &RouteResult) -> Vec<ThermalObservation> {
    let mut drc = DrcEngine::new(board);
    let mut initial = snapshot(board, &drc);
    for seg in &result.segments {
        drc.add_segment(seg.clone());
    }
    for via in &result.vias {
        drc.add_via(via.clone());
    }
    snapshot(board, &drc)
        .into_iter()
        .filter_map(|((plane_index, pad_index), (minimum, after))| {
            let (_, before) = initial.remove(&(plane_index, pad_index))?;
            let p = &board.planes[plane_index];
            let pad = &board.pads[pad_index];
            Some(ThermalObservation {
                reference: pad.reference.clone(),
                pad: pad.pad_num.clone(),
                net: board.net(p.net_id).name.clone(),
                layer: board.layers[p.layer_idx].name.clone(),
                priority: p.priority,
                plane_index,
                pad_index,
                x_nm: pad.x_nm,
                y_nm: pad.y_nm,
                minimum,
                before,
                after,
            })
        })
        .collect()
}
