use super::{GuardMode, Islands, PlaneGuard};
use crate::geometry::{
    connectivity::{ContactMode, NetPartition},
    try_commit_geometry,
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{geom::dist_pt_seg, BoardIR, CompiledConstraints, SegmentIR};

pub(super) fn detour(
    s: &SegmentIR,
    center: (i64, i64),
    radius: i64,
    offset: i64,
    lead: i64,
) -> Option<Vec<SegmentIR>> {
    let (dx, dy) = (s.bx_nm - s.ax_nm, s.by_nm - s.ay_nm);
    if (dx == 0 && dy == 0) || (dx != 0 && dy != 0 && dx.abs() != dy.abs()) {
        return None;
    }
    let (u, v) = (dx.signum(), dy.signum());
    let len = dx.abs().max(dy.abs());
    let (x, y) = (center.0 - s.ax_nm, center.1 - s.ay_nm);
    let at = (u * x + v * y) / (u * u + v * v);
    let side = (v * x - u * y).signum();

    if side == 0 || at <= offset + lead || at >= len - offset - lead {
        return None;
    }
    let point = |t, h| {
        (
            s.ax_nm + u * t - v * side * h,
            s.ay_nm + v * t + u * side * h,
        )
    };
    let start = lead.max(at - radius - offset);
    let end = (len - lead).min(at + radius + offset);
    let pts = [
        point(0, 0),
        point(start, 0),
        point(start + offset, offset),
        point(end - offset, offset),
        point(end, 0),
        point(len, 0),
    ];
    Some(
        pts.windows(2)
            .filter(|p| p[0] != p[1])
            .map(|p| SegmentIR {
                ax_nm: p[0].0,
                ay_nm: p[0].1,
                bx_nm: p[1].0,
                by_nm: p[1].1,
                ..s.clone()
            })
            .collect(),
    )
}

pub(crate) fn repair(
    b: &BoardIR,
    d: &mut DrcEngine,
    c: &CompiledConstraints,
    mode: GuardMode,
    rejects: &mut std::collections::BTreeMap<String, usize>,
) -> usize {
    let mut reject = |kind: &str| *rejects.entry(kind.into()).or_default() += 1;
    let protected = super::protected_copper(b, c);
    let fixed = DrcEngine::new(b);
    let mut budget = 12;
    let mut saved = 0;
    for n in &b.nets {
        if !n.pad_ids.iter().any(|&i| b.pads[i].is_through_hole)
            || !b.planes.iter().any(|p| p.net_id == n.id && !p.is_inner)
        {
            continue;
        }
        let current = Islands::build(b, d, n.id);
        let baseline = Islands::build(b, &fixed, n.id);
        'site: for &(pi, pid) in current.starved_sites.difference(&baseline.starved_sites) {
            let pad = &b.pads[pid];
            let plane = &b.planes[pi];
            if !pad.is_through_hole || plane.is_inner {
                continue;
            }
            if saved > 0
                && !Islands::build(b, d, n.id)
                    .starved_sites
                    .contains(&(pi, pid))
            {
                continue;
            }
            let mut guard = None;
            for id in d.fixed_seg_count..d.segs.len() {
                let Some(s) = d.segs[id].clone() else {
                    continue;
                };
                if (s.ax_nm != s.bx_nm && s.ay_nm != s.by_nm)
                    || s.layer_idx != plane.layer_idx
                    || s.net_id == n.id
                    || protected.contains(&s.net_id)
                    || s.net_id == 0
                    || c.for_net(s.net_id).is_none_or(|nc| {
                        nc.width_nm_override.is_some() || nc.clearance_nm_override.is_some()
                    })
                    || !c.is_layer_allowed(s.net_id, s.layer_idx)
                    || dist_pt_seg(pad.x_nm, pad.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
                        > (pad.bound_r_nm + 1_000_000) as f64
                {
                    continue;
                }
                for offset in [100_000, 150_000, 250_000, 400_000, 550_000, 700_000] {
                    let Some(parts) =
                        detour(&s, (pad.x_nm, pad.y_nm), pad.bound_r_nm, offset, 100_000)
                    else {
                        continue;
                    };
                    if !try_commit_geometry(d, &parts, &[]) {
                        reject("clearance");
                        continue;
                    }
                    if budget == 0 {
                        reject("budget");
                        return saved;
                    }
                    budget -= 1;
                    let before = NetPartition::of(b, d, s.net_id, ContactMode::Exact);
                    let planes = guard.get_or_insert_with(|| PlaneGuard::capture_with(b, d, mode));
                    let mut tx = DrcTxn::begin(d);
                    if !tx.remove_segment(id) {
                        continue;
                    }
                    for seg in parts {
                        tx.add_segment(seg);
                    }
                    if !NetPartition::of(b, tx.query(), s.net_id, ContactMode::Exact)
                        .preserves(&before)
                    {
                        reject("partition");
                        continue;
                    }
                    if Islands::build(b, tx.query(), n.id)
                        .starved_sites
                        .contains(&(pi, pid))
                    {
                        reject("still_starved");
                        continue;
                    }
                    if !planes.preserved(b, tx.query()) {
                        reject("plane_regression");
                        continue;
                    }
                    tx.commit();
                    saved += 1;
                    continue 'site;
                }
            }
        }
    }
    saved
}
