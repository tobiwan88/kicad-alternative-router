#[cfg(test)]
mod tests;
use super::*;
use crate::{
    plane::PlaneGuard,
    post::stitch::legal_stitch,
    shove::via::{attached, follow, untracked_contacts},
};
use drc_check::edit::DrcTxn;
use grid_core::{NetId, ViaIR};
use std::collections::HashSet;

impl Retry<'_> {
    pub(super) fn shift(
        &self,
        d: &mut DrcEngine,
        t: &RouteTask,
        dst: usize,
        protected: &HashSet<NetId>,
        pitch: i64,
        stats: &mut [usize; 5],
    ) -> (usize, bool) {
        let b = self.board;
        let mut sites = Vec::new();
        for (i, v) in d.vias.iter().enumerate().skip(d.fixed_via_count) {
            let Some(v) = v else { continue };
            let n = v.net_id;
            if n == 0
                || n == t.net_id
                || protected.contains(&n)
                || !self.constraints.is_via_allowed(n)
                || self.constraints.for_net(n).is_none_or(|nc| {
                    nc.width_nm_override.is_some() || nc.clearance_nm_override.is_some()
                })
                || b.planes.iter().any(|p| p.net_id == n)
            {
                continue;
            }
            for pid in [t.src_pad_id, dst] {
                let p = &b.pads[pid];
                if p.is_through_hole {
                    continue;
                }
                let dist = grid_core::pad_to_point_dist(p, v.x_nm, v.y_nm);
                if dist <= (v.diameter_nm / 2 + 650_000) as f64 {
                    sites.push((dist as u64, i, pid));
                }
            }
        }
        stats[0] = sites.len();
        sites.sort_unstable();
        let mut tries = 0;
        if sites.is_empty() {
            return (0, false);
        }
        let guard = PlaneGuard::capture_with(b, d, self.cfg.phase6.plane_guard_mode());
        for (_, i, pid) in sites.into_iter().take(6) {
            let Some(v) = d.vias[i].clone() else { continue };
            let Ok(ends) = attached(d, &v) else { continue };
            if b.net(v.net_id).pad_ids.len() < 2
                || untracked_contacts(d, &v, &ends).next().is_some()
                || ends.is_empty()
                || ends.len() > 3
                || ends
                    .iter()
                    .any(|(_, s, _)| !self.constraints.is_layer_allowed(v.net_id, s.layer_idx))
            {
                continue;
            }
            let p = &b.pads[pid];
            let before = NetPartition::of(b, d, v.net_id, ContactMode::Exact);
            if before.len() != 1 {
                continue;
            }
            stats[1] += 1;
            for (dx, dy) in [
                (50_000, 0),
                (0, 50_000),
                (25_000, 25_000),
                (50_000, 50_000),
                (100_000, 0),
                (0, 100_000),
                (150_000, 50_000),
                (200_000, 50_000),
                (200_000, 0),
                (0, 200_000),
                (200_000, 100_000),
                (100_000, 200_000),
                (300_000, 0),
                (0, 300_000),
            ] {
                let next = ViaIR {
                    x_nm: v.x_nm.saturating_add(dx * (v.x_nm - p.x_nm).signum()),
                    y_nm: v.y_nm.saturating_add(dy * (v.y_nm - p.y_nm).signum()),
                    ..v.clone()
                };
                if grid_core::pad_to_point_dist(p, next.x_nm, next.y_nm)
                    <= grid_core::pad_to_point_dist(p, v.x_nm, v.y_nm)
                {
                    continue;
                }
                let mut seen = HashSet::new();
                for axial in [false, true] {
                    let mut tx = DrcTxn::begin(d);
                    if !tx.remove_via(i)
                        || !crate::post::via_guard::via_def_covers_span(b, &next)
                        || !legal_stitch(b, tx.query(), &next, false)
                        || crate::plane::coincident(tx.query(), &next)
                    {
                        continue;
                    }
                    stats[2] += 1;
                    tx.add_via(next.clone());
                    let parts: Vec<_> = ends
                        .iter()
                        .flat_map(|(_, s, a)| follow(b, s, *a, &next, axial))
                        .collect();
                    if !seen.insert(
                        parts
                            .iter()
                            .map(|s| (s.layer_idx, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm))
                            .collect::<Vec<_>>(),
                    ) {
                        continue;
                    }
                    if !crate::geometry::try_commit_geometry(tx.query(), &parts, &[]) {
                        continue;
                    }
                    stats[3] += 1;
                    if !ends.iter().all(|(idx, _, _)| tx.remove_segment(*idx)) {
                        continue;
                    }
                    for s in parts {
                        tx.add_segment(s);
                    }
                    if !NetPartition::of(b, tx.query(), v.net_id, ContactMode::Exact)
                        .preserves(&before)
                    {
                        continue;
                    }
                    stats[4] += 1;
                    if !guard.preserved(b, tx.query()) {
                        continue;
                    }
                    tries += 1;
                    if self
                        .route(tx.query(), t, dst, pitch, &mut String::new())
                        .is_ok()
                    {
                        tx.commit();
                        return (tries, true);
                    }
                    if tries >= 4 {
                        return (tries, false);
                    }
                }
            }
        }
        (tries, false)
    }
}
