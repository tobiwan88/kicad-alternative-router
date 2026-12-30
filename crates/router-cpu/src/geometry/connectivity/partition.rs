#[cfg(test)]
use super::graph::net_pad_components;
use crate::plane::Islands;
use crate::types::Dsu;
use drc_check::DrcEngine;
use grid_core::contact::{pad_pad_touch, pad_seg_gap_nm, pad_via_gap_nm};
use grid_core::geom::{dist_pt_seg, dist_seg_seg, point_in_polygon};
use grid_core::{BoardIR, NetId, SegmentIR, ViaIR};
use std::collections::HashMap;

const EXACT_TOL_NM: f64 = 1_000.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ContactMode {
    #[cfg(test)]
    Legacy,
    Exact,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct NetPartition {
    groups: Vec<Vec<usize>>,
}

impl NetPartition {
    pub(crate) fn new(groups: Vec<Vec<usize>>) -> Self {
        Self {
            groups: canonical(groups),
        }
    }

    pub(crate) fn of(board: &BoardIR, drc: &DrcEngine, net: NetId, mode: ContactMode) -> Self {
        match mode {
            #[cfg(test)]
            ContactMode::Legacy => Self::new(net_pad_components(board, drc, net)),
            ContactMode::Exact => Self::new(exact_groups(board, drc, net, None).0),
        }
    }

    pub(crate) fn of_with_islands(
        board: &BoardIR,
        drc: &DrcEngine,
        net: NetId,
        islands: &Islands,
    ) -> Self {
        Self::new(exact_groups(board, drc, net, Some(islands)).0)
    }

    pub(crate) fn preserves(&self, before: &Self) -> bool {
        let mut owner: HashMap<usize, usize> = HashMap::new();
        for (gi, g) in self.groups.iter().enumerate() {
            for &p in g {
                owner.insert(p, gi);
            }
        }
        before.groups.iter().all(|g| {
            let mut it = g.iter();
            match it.next() {
                None => true,
                Some(&first) => match owner.get(&first) {
                    Some(&gi) => it.all(|p| owner.get(p) == Some(&gi)),
                    None => false,
                },
            }
        })
    }

    pub(crate) fn len(&self) -> usize {
        self.groups.len()
    }

    #[cfg(test)]
    pub(crate) fn is_empty(&self) -> bool {
        self.groups.is_empty()
    }

    pub(crate) fn groups(&self) -> &[Vec<usize>] {
        &self.groups
    }
}

fn canonical(mut groups: Vec<Vec<usize>>) -> Vec<Vec<usize>> {
    groups.retain(|g| !g.is_empty());
    for g in &mut groups {
        g.sort_unstable();
    }
    groups.sort_by(|a, b| a.first().cmp(&b.first()));
    groups
}

pub(crate) fn snapshot_partitions(
    board: &BoardIR,
    drc: &DrcEngine,
    nets: &[NetId],
) -> Vec<(NetId, NetPartition)> {
    nets.iter()
        .map(|&n| (n, NetPartition::of(board, drc, n, ContactMode::Exact)))
        .collect()
}

pub(crate) fn displaced_nets_preserved(
    board: &BoardIR,
    drc: &DrcEngine,
    before: &[(NetId, NetPartition)],
) -> bool {
    before
        .iter()
        .all(|&(n, ref b)| NetPartition::of(board, drc, n, ContactMode::Exact).preserves(b))
}

pub(crate) fn island_roots(
    board: &BoardIR,
    drc: &DrcEngine,
    net: NetId,
    islands: &Islands,
) -> Vec<usize> {
    exact_groups(board, drc, net, Some(islands)).1
}

fn exact_groups(
    board: &BoardIR,
    drc: &DrcEngine,
    net_id: NetId,
    islands: Option<&Islands>,
) -> (Vec<Vec<usize>>, Vec<usize>) {
    let net = board.net(net_id);
    let pad_ids = net.pad_ids.clone();
    let np = pad_ids.len();
    if np < 2 && islands.is_none() {
        return (Vec::new(), Vec::new());
    }
    let planes: Vec<usize> = board
        .planes
        .iter()
        .enumerate()
        .filter(|(_, p)| islands.is_none() && p.net_id == net_id)
        .map(|(i, _)| i)
        .collect();
    let segs: Vec<&SegmentIR> = drc
        .segs
        .iter()
        .flatten()
        .filter(|s| s.net_id == net_id)
        .collect();
    let vias: Vec<&ViaIR> = drc
        .vias
        .iter()
        .flatten()
        .filter(|v| v.net_id == net_id)
        .collect();
    let (npl, ns, nv) = (
        islands.map_or(planes.len(), Islands::len),
        segs.len(),
        vias.len(),
    );
    let (off_pl, off_seg, off_via) = (np, np + npl, np + npl + ns);
    let mut dsu = Dsu::new(np + npl + ns + nv);
    if let Some(map) = islands {
        for &(i, j) in &map.overlaps {
            dsu.union(off_pl + i, off_pl + j);
        }
        for &(i, id) in &map.contacts {
            dsu.union(i, off_pl + id);
        }
        for (i, s) in segs.iter().enumerate() {
            map.along(s, |id| {
                dsu.union(off_seg + i, off_pl + id);
            });
        }
        for (i, v) in vias.iter().enumerate() {
            for id in map.at(
                v.x_nm,
                v.y_nm,
                v.top_layer.min(v.bottom_layer),
                v.top_layer.max(v.bottom_layer),
            ) {
                dsu.union(off_via + i, off_pl + id);
            }
        }
    }
    let tol = EXACT_TOL_NM;
    let nl = board.num_layers();
    for i in 0..np {
        let pa = &board.pads[pad_ids[i]];
        for j in (i + 1)..np {
            let pb = &board.pads[pad_ids[j]];
            if (pa.layer_mask & pb.layer_mask) != 0 && pad_pad_touch(pa, pb, tol) {
                dsu.union(i, j);
            }
        }
    }
    for (pi, &pid) in pad_ids.iter().enumerate() {
        let pad = &board.pads[pid];
        for (li, &pl) in planes.iter().enumerate() {
            let p = &board.planes[pl];
            if (pad.layer_mask & (1u64 << p.layer_idx)) != 0
                && point_in_polygon(pad.x_nm, pad.y_nm, &p.polygon_nm)
            {
                dsu.union(pi, off_pl + li);
            }
        }
        for (si, s) in segs.iter().enumerate() {
            if (pad.layer_mask & (1u64 << s.layer_idx)) != 0 && pad_seg_gap_nm(pad, s) <= tol {
                dsu.union(pi, off_seg + si);
            }
        }
        for (vi, v) in vias.iter().enumerate() {
            let max_l = nl.saturating_sub(1);
            let lo = v.top_layer.min(v.bottom_layer).min(max_l);
            let hi = v.top_layer.max(v.bottom_layer).min(max_l);
            let shares = nl > 0 && (lo..=hi).any(|l| (pad.layer_mask & (1u64 << l)) != 0);
            if shares && pad_via_gap_nm(pad, v) <= tol {
                dsu.union(pi, off_via + vi);
            }
        }
    }
    for (si, s) in segs.iter().enumerate() {
        for (li, &pl) in planes.iter().enumerate() {
            let p = &board.planes[pl];
            if p.layer_idx == s.layer_idx
                && (point_in_polygon(s.ax_nm, s.ay_nm, &p.polygon_nm)
                    || point_in_polygon(s.bx_nm, s.by_nm, &p.polygon_nm)
                    || point_in_polygon(
                        (s.ax_nm + s.bx_nm) / 2,
                        (s.ay_nm + s.by_nm) / 2,
                        &p.polygon_nm,
                    ))
            {
                dsu.union(off_seg + si, off_pl + li);
            }
        }
        for (sj, o) in segs.iter().enumerate().skip(si + 1) {
            if o.layer_idx != s.layer_idx {
                continue;
            }
            // Require real copper overlap (not a tangential end-cap kiss at dist == width,
            // which KiCad DRC treats as disconnected).
            let reach = ((s.width_nm + o.width_nm) / 4).max(2_000) as f64;
            let margin = reach as i64;
            if s.ax_nm.min(s.bx_nm) - margin > o.ax_nm.max(o.bx_nm)
                || o.ax_nm.min(o.bx_nm) - margin > s.ax_nm.max(s.bx_nm)
                || s.ay_nm.min(s.by_nm) - margin > o.ay_nm.max(o.by_nm)
                || o.ay_nm.min(o.by_nm) - margin > s.ay_nm.max(s.by_nm)
            {
                continue;
            }
            if dist_seg_seg(
                s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm, o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm,
            ) <= reach
            {
                dsu.union(off_seg + si, off_seg + sj);
            }
        }
        for (vi, v) in vias.iter().enumerate() {
            let (lo, hi) = (
                v.top_layer.min(v.bottom_layer),
                v.top_layer.max(v.bottom_layer),
            );
            if s.layer_idx < lo || s.layer_idx > hi {
                continue;
            }
            if dist_pt_seg(v.x_nm, v.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
                <= (v.diameter_nm / 2) as f64 + tol
            {
                dsu.union(off_seg + si, off_via + vi);
            }
        }
    }
    for (vi, v) in vias.iter().enumerate() {
        let (lo, hi) = (
            v.top_layer.min(v.bottom_layer),
            v.top_layer.max(v.bottom_layer),
        );
        for (li, &pl) in planes.iter().enumerate() {
            let p = &board.planes[pl];
            if p.layer_idx >= lo
                && p.layer_idx <= hi
                && point_in_polygon(v.x_nm, v.y_nm, &p.polygon_nm)
            {
                dsu.union(off_via + vi, off_pl + li);
            }
        }
        for (vj, o) in vias.iter().enumerate().skip(vi + 1) {
            let (olo, ohi) = (
                o.top_layer.min(o.bottom_layer),
                o.top_layer.max(o.bottom_layer),
            );
            if hi < olo || ohi < lo {
                continue;
            }
            let d = ((v.x_nm - o.x_nm) as f64).hypot((v.y_nm - o.y_nm) as f64);
            if d <= ((v.diameter_nm + o.diameter_nm) / 2) as f64 + tol {
                dsu.union(off_via + vi, off_via + vj);
            }
        }
    }
    let mut groups: Vec<Vec<usize>> = Vec::new();
    let mut roots: Vec<usize> = Vec::new();
    for (pi, &pid) in pad_ids.iter().enumerate() {
        let root = dsu.find(pi);
        match roots.iter().position(|&r| r == root) {
            Some(gi) => groups[gi].push(pid),
            None => {
                roots.push(root);
                groups.push(vec![pid]);
            }
        }
    }
    let island_roots = (0..islands.map_or(0, Islands::len))
        .map(|i| dsu.find(off_pl + i))
        .collect();
    (groups, island_roots)
}
