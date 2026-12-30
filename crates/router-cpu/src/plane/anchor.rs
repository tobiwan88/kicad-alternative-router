pub(super) use super::anchor_sites::{coincident, isolated_sites, rejection, Key, Site};
use super::{GuardMode, Islands, PlaneGuard};
use crate::post::stitch::legal_stitch;
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{BoardIR, CompiledConstraints, NetId, ViaIR};
use std::collections::{BTreeMap, BTreeSet};

type Reasons = BTreeMap<String, usize>;

fn candidates(
    b: &BoardIR,
    d: &mut DrcEngine,
    n: NetId,
    protected: &std::collections::HashSet<NetId>,
    mut reasons: Option<&mut Reasons>,
) -> Vec<(Key, ViaIR, Option<usize>)> {
    let idx = b.net(n).via_def_idx;
    let Some(def) = b.via_defs.get(idx) else {
        return vec![];
    };
    if !b.layers.iter().all(|l| def.layers.contains(&l.name)) {
        return vec![];
    }
    let (map, mut groups, sites) = isolated_sites(b, d, n);
    let mut out = Vec::new();
    let mut blocked = Vec::new();
    for Site {
        key,
        anchored,
        orphan,
    } in sites
    {
        let (pi, pid) = key;
        let p = &b.pads[pid];
        let layer = b.planes[pi].layer_idx;
        let mut points = BTreeSet::new();
        for (_, r) in map.pours.iter().filter(|(l, _)| *l == layer) {
            for (i, &label) in r.cells.iter().enumerate() {
                if label == 0 || !orphan.contains(&groups.find(label - 1)) {
                    continue;
                }
                let (x, y) = r.point(i);
                let dist = (x.abs_diff(p.x_nm) as f64).hypot(y.abs_diff(p.y_nm) as f64);
                if dist > 8_000_000.0
                    || !map.pours.iter().any(|(l, t)| {
                        *l != layer
                            && t.at(x, y)
                                .is_some_and(|id| anchored.contains(&groups.find(id)))
                    })
                {
                    continue;
                }
                points.insert((dist as u64, x, y));
            }
        }
        let mut chosen: Vec<ViaIR> = Vec::new();
        for (_, x, y) in points {
            if chosen
                .iter()
                .any(|v| x.abs_diff(v.x_nm) < 250_000 && y.abs_diff(v.y_nm) < 250_000)
            {
                continue;
            }
            let via = ViaIR {
                net_id: n,
                x_nm: x,
                y_nm: y,
                diameter_nm: def.diameter_nm,
                drill_nm: def.drill_nm,
                via_def_idx: idx,
                top_layer: 0,
                bottom_layer: b.num_layers() - 1,
            };
            if coincident(d, &via) {
                if let Some(counts) = reasons.as_deref_mut() {
                    *counts
                        .entry(format!("{pi}/{pid}/existing_via"))
                        .or_default() += 1;
                }
                continue;
            }
            if !map.overlaps_spoke(&via) && legal_stitch(b, d, &via, false) {
                chosen.push(via);
                if chosen.len() == 4 {
                    break;
                }
            } else {
                if let Some(counts) = reasons.as_deref_mut() {
                    let reason = rejection(b, d, &map, &via);
                    *counts.entry(format!("{pi}/{pid}/{reason}")).or_default() += 1;
                }
                if blocked.len() < 8
                    && !map.overlaps_spoke(&via)
                    && !crate::post::stitch::touches_own_pad(b, &via)
                {
                    if let Some(id) = super::joint::single_blocker(d, &via) {
                        let refined = super::joint::refine(b, d, &map, &via, id);
                        if legal_stitch(b, d, &refined, false) {
                            chosen.push(refined);
                            if chosen.len() == 4 {
                                break;
                            }
                        } else if d.segs[id]
                            .as_ref()
                            .is_some_and(|s| !protected.contains(&s.net_id))
                        {
                            blocked.push((key, refined, Some(id)));
                        }
                    }
                }
            }
        }
        out.extend(chosen.into_iter().map(|v| (key, v, None)));
    }
    out.extend(blocked);
    out
}

pub(crate) fn anchor_isolated(
    b: &BoardIR,
    d: &mut DrcEngine,
    c: &CompiledConstraints,
    mode: GuardMode,
    mut reasons: Option<(&mut Reasons, &mut Reasons)>,
) -> usize {
    let protected = super::protected_copper(b, c);
    let mut attempts = 0;
    for net in &b.nets {
        let n = net.id;
        if !c.is_via_allowed(n)
            || b.num_layers() > u64::BITS as usize
            || (0..b.num_layers()).any(|l| !c.is_layer_allowed(n, l))
            || c.for_net(n)
                .is_some_and(|nc| nc.clearance_nm_override.is_some())
            || !b.planes.iter().any(|p| p.net_id == n && !p.is_inner)
            || b.planes.iter().filter(|p| p.net_id == n).count() < 2
            || protected.contains(&n)
            || c.for_net(n)
                .and_then(|nc| nc.max_vias)
                .is_some_and(|limit| {
                    d.vias.iter().flatten().filter(|v| v.net_id == n).count() >= limit
                })
        {
            continue;
        }
        let mut guard = None;
        for (target, via, blocker) in candidates(
            b,
            d,
            n,
            &protected,
            reasons.as_mut().map(|(counts, _)| &mut **counts),
        ) {
            if attempts >= 8 {
                return 0;
            }
            attempts += 1;
            let before = guard.get_or_insert_with(|| PlaneGuard::capture_with(b, d, mode));
            if let Some(id) = blocker {
                match super::joint::attempt(b, d, c, before, target, &via, id) {
                    Ok(()) => return 1,
                    Err(reason) => {
                        if let Some((_, counts)) = reasons.as_mut() {
                            *counts
                                .entry(format!("{}/{}/{reason}", target.0, target.1))
                                .or_default() += 1;
                        }
                    }
                }
            } else if try_anchor(b, d, before, target, via) {
                return 1;
            }
        }
    }
    0
}

pub(super) fn try_anchor(
    b: &BoardIR,
    d: &mut DrcEngine,
    before: &PlaneGuard,
    target: Key,
    via: ViaIR,
) -> bool {
    let n = via.net_id;
    let mut txn = DrcTxn::begin(d);
    txn.add_via(via);
    if Islands::build(b, txn.query(), n)
        .starved_sites
        .contains(&target)
        || !before.preserved(b, txn.query())
    {
        return false;
    }
    txn.commit();
    true
}
