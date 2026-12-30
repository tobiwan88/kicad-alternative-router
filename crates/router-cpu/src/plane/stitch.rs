use super::Islands;
use crate::{
    geometry::connectivity::partition::island_roots,
    post::via_guard::{is_through_via_def, remaining_plane_vias, validate_new_through_via},
    types::Dsu,
};
use drc_check::DrcEngine;
use grid_core::{BoardIR, CompiledConstraints, NetId, ViaIR};
use std::collections::BTreeMap;

pub(crate) fn stitch_orphan_islands(
    b: &BoardIR,
    d: &mut DrcEngine,
    c: &CompiledConstraints,
    n: NetId,
    allow_via_in_pad: bool,
) -> usize {
    if b.num_layers() == 0
        || !c.is_via_allowed(n)
        || b.planes.iter().filter(|p| p.net_id == n).count() < 2
    {
        return 0;
    }
    let idx = b.net(n).via_def_idx;
    if !is_through_via_def(b, idx) {
        return 0;
    }
    let Some(vd) = b.via_defs.get(idx) else {
        return 0;
    };
    let limit = remaining_plane_vias(d, c, n);
    if limit == 0 {
        return 0;
    }
    let map = Islands::build(b, d, n);
    let roots = island_roots(b, d, n, &map);
    let mut groups = Dsu::new(map.len());
    let mut areas = BTreeMap::new();
    for (i, part) in map.parts.iter().enumerate() {
        let (first, area) = areas.entry(roots[i]).or_insert((i, 0.0));
        groups.union(i, *first);
        *area += part.area;
    }
    let Some(&(main, _)) = areas.values().max_by(|a, b| a.1.total_cmp(&b.1)) else {
        return 0;
    };
    if groups_complete(&mut groups, main, map.len()) {
        return 0;
    }
    let mut added = 0;
    let mut allow_spoke_overlap = false;
    loop {
        let before = added;
        for (layer, r) in &map.pours {
            for (index, &label) in r.cells.iter().enumerate() {
                if label == 0 || groups.find(label - 1) == groups.find(main) {
                    continue;
                }
                let (x, y) = r.point(index);
                if !map.pours.iter().any(|(l, t)| {
                    l != layer
                        && t.at(x, y)
                            .is_some_and(|j| groups.find(j) == groups.find(main))
                }) {
                    continue;
                }
                let via = ViaIR {
                    net_id: n,
                    x_nm: x,
                    y_nm: y,
                    diameter_nm: vd.diameter_nm,
                    drill_nm: vd.drill_nm,
                    via_def_idx: idx,
                    top_layer: 0,
                    bottom_layer: b.num_layers() - 1,
                };
                if validate_new_through_via(b, c, d, &via, allow_via_in_pad).is_err() {
                    continue;
                }
                if !allow_spoke_overlap && map.overlaps_spoke(&via) {
                    continue;
                }
                d.add_via(via);
                for id in map.at(x, y, 0, b.num_layers() - 1) {
                    groups.union(main, id);
                }
                added += 1;
                if added == limit {
                    return added;
                }
            }
        }
        if groups_complete(&mut groups, main, map.len()) || (added == before && allow_spoke_overlap)
        {
            return added;
        }
        allow_spoke_overlap |= added == before;
    }
}
fn groups_complete(groups: &mut Dsu, main: usize, count: usize) -> bool {
    (0..count).all(|i| groups.find(i) == groups.find(main))
}

impl Islands {
    pub(super) fn overlaps_spoke(&self, via: &ViaIR) -> bool {
        self.envelopes.iter().any(|s| {
            grid_core::geom::dist_pt_seg(via.x_nm, via.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
                < (s.width_nm as f64 + via.diameter_nm as f64) / 2.0
        })
    }
}
