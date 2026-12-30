use super::Islands;
use crate::types::Dsu;
use drc_check::DrcEngine;
use grid_core::{
    contact::{pad_seg_gap_nm, pad_via_gap_nm},
    geom::{dist_pt_seg, dist_seg_seg},
    BoardIR, NetId, SegmentIR, ViaIR,
};
use std::collections::{BTreeMap, BTreeSet};

const TOL_NM: f64 = 1_000.0;

pub(super) struct CopperGraph {
    dsu: Dsu,
    root_pads: BTreeMap<usize, BTreeSet<usize>>,
}

struct RawCopper<'a> {
    dsu: Dsu,
    segs: Vec<&'a SegmentIR>,
    vias: Vec<&'a ViaIR>,
    off_seg: usize,
    off_via: usize,
}

impl CopperGraph {
    pub fn build(b: &BoardIR, map: &Islands, d: &DrcEngine, n: NetId) -> Self {
        let segs: Vec<&SegmentIR> = d.segs.iter().flatten().filter(|s| s.net_id == n).collect();
        let vias: Vec<&ViaIR> = d.vias.iter().flatten().filter(|v| v.net_id == n).collect();
        let (npl, ns, nv) = (map.len(), segs.len(), vias.len());
        let mut raw = RawCopper {
            dsu: Dsu::new(npl + ns + nv),
            segs,
            vias,
            off_seg: npl,
            off_via: npl + ns,
        };
        // Pads are never unioned here so a tested pad cannot bridge its own spokes.
        for &(a, c) in &map.overlaps {
            raw.dsu.union(a, c);
        }
        for (i, s) in raw.segs.iter().enumerate() {
            map.along(s, |id| {
                raw.dsu.union(raw.off_seg + i, id);
            });
        }
        for (i, v) in raw.vias.iter().enumerate() {
            let (lo, hi) = (
                v.top_layer.min(v.bottom_layer),
                v.top_layer.max(v.bottom_layer),
            );
            for id in map.at(v.x_nm, v.y_nm, lo, hi) {
                raw.dsu.union(raw.off_via + i, id);
            }
        }
        raw.union_copper();
        let root_pads = raw.collect_root_pads(b, map, n);
        Self {
            dsu: raw.dsu,
            root_pads,
        }
    }

    pub fn island_root(&mut self, id: usize) -> usize {
        self.dsu.find(id)
    }

    pub fn has_other_pad(&mut self, id: usize, pad_i: usize) -> bool {
        let root = self.dsu.find(id);
        self.root_pads
            .get(&root)
            .is_some_and(|pads| pads.iter().any(|&p| p != pad_i))
    }

    pub fn roots_with_other_pad(&self, pad_i: usize) -> impl Iterator<Item = usize> + '_ {
        self.root_pads
            .iter()
            .filter_map(move |(&root, pads)| pads.iter().any(|&p| p != pad_i).then_some(root))
    }

    pub fn into_dsu(self) -> Dsu {
        self.dsu
    }
}

impl RawCopper<'_> {
    fn union_copper(&mut self) {
        let (off_s, off_v) = (self.off_seg, self.off_via);
        for (si, s) in self.segs.iter().enumerate() {
            for (sj, o) in self.segs.iter().enumerate().skip(si + 1) {
                if o.layer_idx != s.layer_idx {
                    continue;
                }
                let reach = ((s.width_nm + o.width_nm) / 4).max(2_000) as f64;
                let m = reach as i64;
                if s.ax_nm.min(s.bx_nm) - m > o.ax_nm.max(o.bx_nm)
                    || o.ax_nm.min(o.bx_nm) - m > s.ax_nm.max(s.bx_nm)
                    || s.ay_nm.min(s.by_nm) - m > o.ay_nm.max(o.by_nm)
                    || o.ay_nm.min(o.by_nm) - m > s.ay_nm.max(s.by_nm)
                {
                    continue;
                }
                if dist_seg_seg(
                    s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm, o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm,
                ) <= reach
                {
                    self.dsu.union(off_s + si, off_s + sj);
                }
            }
            for (vi, v) in self.vias.iter().enumerate() {
                let (lo, hi) = (
                    v.top_layer.min(v.bottom_layer),
                    v.top_layer.max(v.bottom_layer),
                );
                if (lo..=hi).contains(&s.layer_idx)
                    && dist_pt_seg(v.x_nm, v.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
                        <= (v.diameter_nm / 2) as f64 + TOL_NM
                {
                    self.dsu.union(off_s + si, off_v + vi);
                }
            }
        }
        for (vi, v) in self.vias.iter().enumerate() {
            let (lo, hi) = (
                v.top_layer.min(v.bottom_layer),
                v.top_layer.max(v.bottom_layer),
            );
            for (vj, o) in self.vias.iter().enumerate().skip(vi + 1) {
                let (olo, ohi) = (
                    o.top_layer.min(o.bottom_layer),
                    o.top_layer.max(o.bottom_layer),
                );
                if hi >= olo
                    && ohi >= lo
                    && ((v.x_nm - o.x_nm) as f64).hypot((v.y_nm - o.y_nm) as f64)
                        <= ((v.diameter_nm + o.diameter_nm) / 2) as f64 + TOL_NM
                {
                    self.dsu.union(off_v + vi, off_v + vj);
                }
            }
        }
    }

    fn collect_root_pads(
        &mut self,
        b: &BoardIR,
        map: &Islands,
        n: NetId,
    ) -> BTreeMap<usize, BTreeSet<usize>> {
        let mut root_pads: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
        for &(pi, id) in &map.contacts {
            root_pads.entry(self.dsu.find(id)).or_default().insert(pi);
        }
        let max_layers = b.num_layers().min(u64::BITS as usize);
        for (pi, &pid) in b.net(n).pad_ids.iter().enumerate() {
            let pad = &b.pads[pid];
            for (si, s) in self.segs.iter().enumerate() {
                if s.layer_idx < max_layers
                    && (pad.layer_mask & (1u64 << s.layer_idx)) != 0
                    && pad_seg_gap_nm(pad, s) <= TOL_NM
                {
                    root_pads
                        .entry(self.dsu.find(self.off_seg + si))
                        .or_default()
                        .insert(pi);
                }
            }
            for (vi, v) in self.vias.iter().enumerate() {
                let lo = v.top_layer.min(v.bottom_layer).min(max_layers);
                let hi = v
                    .top_layer
                    .max(v.bottom_layer)
                    .min(max_layers.saturating_sub(1));
                if max_layers > 0
                    && lo <= hi
                    && (lo..=hi).any(|l| (pad.layer_mask & (1u64 << l)) != 0)
                    && pad_via_gap_nm(pad, v) <= TOL_NM
                {
                    root_pads
                        .entry(self.dsu.find(self.off_via + vi))
                        .or_default()
                        .insert(pi);
                }
            }
        }
        root_pads
    }
}
