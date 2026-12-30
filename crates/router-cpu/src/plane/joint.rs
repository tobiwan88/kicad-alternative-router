use super::{relief::detour, Islands, PlaneGuard};
use crate::geometry::connectivity::{ContactMode, NetPartition};
use crate::geometry::try_commit_geometry;
use crate::post::{stitch::legal_stitch, via_guard::validate_new_through_via};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{BoardIR, CompiledConstraints, ViaIR};

pub(super) fn single_blocker(d: &mut DrcEngine, via: &ViaIR) -> Option<usize> {
    let conflicts = d.find_all_via_conflicts(via, None);
    let id = conflicts.first()?.0?;
    (id >= d.fixed_seg_count
        && conflicts
            .iter()
            .all(|&(i, v, _)| i == Some(id) && v.is_none()))
    .then_some(id)
}

pub(super) fn attempt(
    b: &BoardIR,
    d: &mut DrcEngine,
    c: &CompiledConstraints,
    guard: &PlaneGuard,
    target: (usize, usize),
    via: &ViaIR,
    id: usize,
) -> Result<(), &'static str> {
    let s = d
        .segs
        .get(id)
        .and_then(Option::as_ref)
        .ok_or("missing")?
        .clone();
    let n = s.net_id;
    if id < d.fixed_seg_count
        || n == 0
        || n == via.net_id
        || crate::window_opt::protected_nets(c).contains(&n)
        || crate::window_opt::inferred_sensitive(b).contains(&n)
        || c.for_net(n)
            .is_none_or(|nc| nc.width_nm_override.is_some() || nc.clearance_nm_override.is_some())
        || !c.is_layer_allowed(n, s.layer_idx)
    {
        return Err("protected");
    }
    let mut obstruction = None;
    let mut failure = 0;
    let mut partition = None;

    for offset in (25_000..=700_000).step_by(25_000) {
        let Some(parts) = detour(&s, (via.x_nm, via.y_nm), via.diameter_nm / 2, offset, 0) else {
            continue;
        };
        if !try_commit_geometry(d, &parts, &[]) {
            if obstruction.is_none() {
                obstruction = clearing_obstruction(d, via, &parts);
            }
            failure = failure.max(1);
            continue;
        }
        let before = partition.get_or_insert_with(|| NetPartition::of(b, d, n, ContactMode::Exact));
        let mut tx = DrcTxn::begin(d);
        if !tx.remove_segment(id) {
            return Err("fixed");
        }
        for part in parts {
            tx.add_segment(part);
        }
        if validate_new_through_via(b, c, tx.query(), via, false).is_err() {
            failure = failure.max(2);
            continue;
        }
        let displaced = Islands::build(b, tx.query(), via.net_id);
        if displaced.overlaps_spoke(via) || !displaced.starved_sites.contains(&target) {
            failure = failure.max(3);
            continue;
        }
        tx.add_via(via.clone());
        if !NetPartition::of(b, tx.query(), n, ContactMode::Exact).preserves(before) {
            failure = failure.max(4);
            continue;
        }
        if Islands::build(b, tx.query(), via.net_id)
            .starved_sites
            .contains(&target)
            || !guard.preserved(b, tx.query())
        {
            failure = failure.max(5);
            continue;
        }
        tx.commit();
        return Ok(());
    }
    if failure <= 2 {
        if let Some(reason) = obstruction {
            return Err(reason);
        }
    }
    Err([
        "shape",
        "trace_clearance",
        "via_clearance",
        "changed_site",
        "partition",
        "plane",
    ][failure])
}

// Keep the same island labels on every layer. The DRC engine checks the exact coordinates.
pub(super) fn refine(
    b: &BoardIR,
    d: &mut DrcEngine,
    map: &Islands,
    via: &ViaIR,
    id: usize,
) -> ViaIR {
    let Some(s) = d.segs[id].clone() else {
        return via.clone();
    };
    let gap = |v: &ViaIR| {
        grid_core::geom::dist_pt_seg(v.x_nm, v.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
    };
    let mut best = via.clone();
    let step = map
        .pours
        .iter()
        .filter(|(_, r)| r.at(via.x_nm, via.y_nm).is_some())
        .map(|(_, r)| r.pitch / 5)
        .min()
        .unwrap_or(0);
    if step == 0 {
        return best;
    }
    for dx in -2..=2 {
        for dy in -2..=2 {
            let Some(x_nm) = via.x_nm.checked_add(dx * step) else {
                continue;
            };
            let Some(y_nm) = via.y_nm.checked_add(dy * step) else {
                continue;
            };
            let v = ViaIR {
                x_nm,
                y_nm,
                ..via.clone()
            };
            if gap(&v) <= gap(&best)
                || map
                    .pours
                    .iter()
                    .any(|(_, r)| r.at(x_nm, y_nm) != r.at(via.x_nm, via.y_nm))
                || map.overlaps_spoke(&v)
                || super::anchor::coincident(d, &v)
                || crate::post::stitch::touches_own_pad(b, &v)
            {
                continue;
            }
            if legal_stitch(b, d, &v, false) {
                return v;
            }
            if single_blocker(d, &v) == Some(id) {
                best = v;
            }
        }
    }
    best
}

// Classify the first rejected path that clears the proposed drill and annulus.
pub(super) fn clearing_obstruction(
    d: &mut DrcEngine,
    via: &ViaIR,
    parts: &[grid_core::SegmentIR],
) -> Option<&'static str> {
    let mut tx = DrcTxn::begin(d);
    let new_id = tx.add_via(via.clone());
    let mut blockers = std::collections::BTreeSet::new();
    for part in parts {
        for (seg, v, _) in tx.query().find_all_segment_conflicts(part, None) {
            if v == Some(new_id) {
                return None;
            }
            blockers.insert((seg, v));
        }
    }
    match blockers.first()? {
        _ if blockers.len() > 1 => Some("multiple_obstacles"),
        (None, None) => Some("static_obstacle"),
        (Some(i), _) if *i < tx.query().fixed_seg_count => Some("fixed_trace"),
        (Some(_), _) => Some("other_trace"),
        (_, Some(i)) if *i < tx.query().fixed_via_count => Some("fixed_via"),
        (_, Some(i))
            if tx.query().vias[*i]
                .as_ref()
                .is_some_and(|o| o.net_id == via.net_id) =>
        {
            Some("anchor_net_via")
        }
        (_, Some(_)) => Some("foreign_via"),
    }
}
