use super::{
    raster::{Raster, COPPER},
    raster_static::{max_via_drill_excess, StaticRaster},
    support::ThermalSupport,
    thermal::ThermalSite,
};
use drc_check::DrcEngine;
use grid_core::{geom::point_in_polygon, BoardIR, NetId, SegmentIR, ZoneConnection};
use std::collections::HashMap;

#[derive(Default)]
pub(super) struct RasterCache(HashMap<usize, Option<StaticRaster>>);

pub(super) struct PlaneIsland {
    pub area: f64,
}
#[derive(Default)]
pub(crate) struct Islands {
    pub(super) pours: Vec<(usize, Raster)>,
    pub(super) parts: Vec<PlaneIsland>,
    pub contacts: Vec<(usize, usize)>,
    pub overlaps: Vec<(usize, usize)>,
    pub(super) envelopes: Vec<SegmentIR>,
    // Plane index disambiguates different pours touching the same through pad.
    pub starved_sites: std::collections::BTreeSet<(usize, usize)>,
}
impl Islands {
    pub fn len(&self) -> usize {
        self.parts.len()
    }
    pub fn build(b: &BoardIR, d: &DrcEngine, n: NetId) -> Self {
        Self::observe_with(b, d, n, None, |_, _, _| {})
    }

    pub(super) fn build_cached(
        b: &BoardIR,
        d: &DrcEngine,
        n: NetId,
        cache: &mut RasterCache,
    ) -> Self {
        Self::observe_with(b, d, n, Some(cache), |_, _, _| {})
    }

    pub(super) fn observe(
        b: &BoardIR,
        d: &DrcEngine,
        n: NetId,
        record: impl FnMut(usize, usize, &ThermalSite),
    ) -> Self {
        Self::observe_with(b, d, n, None, record)
    }

    fn observe_with(
        b: &BoardIR,
        d: &DrcEngine,
        n: NetId,
        mut cache: Option<&mut RasterCache>,
        mut record: impl FnMut(usize, usize, &ThermalSite),
    ) -> Self {
        let mut out = Self::default();
        let mut support = ThermalSupport::default();
        let drill_excess = max_via_drill_excess(d);
        let mut ids = Vec::new();
        for (plane_idx, p) in b.planes.iter().enumerate().filter(|(_, p)| p.net_id == n) {
            let local_static;
            let base = match cache.as_deref_mut() {
                Some(c) => {
                    c.0.entry(plane_idx)
                        .or_insert_with(|| StaticRaster::new(b, p))
                        .as_ref()
                }
                None => {
                    local_static = StaticRaster::new(b, p);
                    local_static.as_ref()
                }
            };
            let Some(base) = base else {
                continue;
            };
            let mut r = Raster::from_static(base, b, d, p, drill_excess, &mut ids);
            let first_part = out.parts.len();
            out.label(&mut r);
            let part_range = first_part..out.parts.len();
            for (pi, &pid) in b.net(n).pad_ids.iter().enumerate() {
                let pad = &b.pads[pid];
                if pad.layer_mask & (1 << p.layer_idx) == 0
                    || !point_in_polygon(pad.x_nm, pad.y_nm, &p.polygon_nm)
                {
                    continue;
                }
                match b.effective_zone_connection(pad, p) {
                    ZoneConnection::None => {}
                    ZoneConnection::Solid => {
                        if let Some(id) = r.at(pad.x_nm, pad.y_nm) {
                            out.contacts.push((pi, id));
                        }
                    }
                    _ => {
                        let site =
                            ThermalSite::new_indexed(b, d, p, pad, &r, base.max_clr, &mut ids);
                        record(plane_idx, pid, &site);
                        if site.starved() {
                            out.starved_sites.insert((plane_idx, pid));
                        } else {
                            let start = out.contacts.len();
                            support.record(
                                start..start + site.spokes.len(),
                                part_range.clone(),
                                pi,
                                &site,
                                (plane_idx, pid),
                            );
                        }
                        for (id, ray) in site.spokes {
                            out.contacts.push((pi, id));
                            out.envelopes.push(ray);
                        }
                    }
                }
            }
            for (l, other) in &out.pours {
                if *l != p.layer_idx {
                    continue;
                }
                let mut seen = std::collections::BTreeSet::new();
                for (i, &label) in r.cells.iter().enumerate() {
                    if label == 0 {
                        continue;
                    }
                    let (x, y) = r.point(i);
                    if let Some(id) = other.at(x, y) {
                        seen.insert((label - 1, id));
                    }
                }
                if other.pitch < r.pitch {
                    for (i, &label) in other.cells.iter().enumerate() {
                        if label == 0 || label == COPPER {
                            continue;
                        }
                        let (x, y) = other.point(i);
                        if let Some(id) = r.at(x, y) {
                            seen.insert((id, label - 1));
                        }
                    }
                }
                out.overlaps.extend(seen);
            }
            out.pours.push((p.layer_idx, r));
        }
        let isolated = support.isolated_sites(b, &out, d, n);
        out.starved_sites.extend(isolated);
        out
    }
    fn label(&mut self, r: &mut Raster) {
        let w = r.width;
        let len = r.cells.len();
        let mut stack = Vec::new();
        for seed in 0..r.cells.len() {
            if r.cells[seed] != COPPER {
                continue;
            }
            let label = self.parts.len() + 1;
            let mut count = 0;
            stack.push(seed);
            r.cells[seed] = label;
            while let Some(i) = stack.pop() {
                count += 1;
                let mut visit = |j| {
                    if r.cells[j] == COPPER {
                        r.cells[j] = label;
                        stack.push(j)
                    }
                };
                if i >= w {
                    visit(i - w)
                }
                if i + w < len {
                    visit(i + w)
                }
                if i % w != 0 {
                    visit(i - 1)
                }
                if i % w + 1 < w {
                    visit(i + 1)
                }
            }
            self.parts.push(PlaneIsland {
                area: count as f64 * (r.pitch as f64).powi(2),
            });
        }
    }
    pub fn at(&self, x: i64, y: i64, lo: usize, hi: usize) -> impl Iterator<Item = usize> + '_ {
        self.pours.iter().filter_map(move |(l, r)| {
            if (lo..=hi).contains(l) {
                r.at(x, y)
            } else {
                None
            }
        })
    }
    pub fn along(&self, s: &SegmentIR, mut join: impl FnMut(usize)) {
        for (l, r) in &self.pours {
            if *l != s.layer_idx {
                continue;
            }
            let (dx, dy) = (s.bx_nm - s.ax_nm, s.by_nm - s.ay_nm);
            let steps = (dx.abs().max(dy.abs()) / (r.pitch / 2) + 1).min(2_097_152);
            for k in 0..=steps {
                let offset = |d: i64| (d as i128 * k as i128 / steps as i128) as i64;
                if let Some(id) = r.at(s.ax_nm + offset(dx), s.ay_nm + offset(dy)) {
                    join(id)
                }
            }
        }
    }
}
