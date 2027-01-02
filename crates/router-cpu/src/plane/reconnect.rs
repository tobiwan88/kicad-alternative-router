use super::{
    reconnect_task::{make_task, ordered_open_pairs},
    GuardMode, Islands, PlaneGuard,
};
use crate::{
    config::RouterConfig,
    geometry::connectivity::NetPartition,
    pipeline::retry::route::{search_local_roi, LocalRouteCtx},
    post::via_guard::{
        is_through_via_def, validate_candidate_copper, CandidatePolicy, PadViaPolicy,
    },
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{
    contact::pad_seg_gap_nm, BoardIR, CompiledConstraints, NetId, SegmentIR, ViaIR, ZoneConnection,
};
use std::collections::BTreeSet;

const MAX_ATTEMPTS: usize = 8;

pub(crate) struct ReconnectCtx<'a> {
    pub board: &'a BoardIR,
    pub cfg: &'a RouterConfig,
    pub constraints: &'a CompiledConstraints,
    pub via_cost: u32,
    pub mode: GuardMode,
}

pub(super) fn clears_other_thermal_pads(b: &BoardIR, s: &SegmentIR, pa: usize, pb: usize) -> bool {
    if s.layer_idx >= b.num_layers().min(u64::BITS as usize) {
        return false;
    }
    let mask = 1u64 << s.layer_idx;
    b.net(s.net_id).pad_ids.iter().all(|&pid| {
        let p = &b.pads[pid];
        pid == pa
            || pid == pb
            || p.layer_mask & mask == 0
            || b.planes
                .iter()
                .filter(|z| z.layer_idx == s.layer_idx && z.net_id == s.net_id)
                .all(|z| match b.effective_zone_connection(p, z) {
                    ZoneConnection::Solid | ZoneConnection::None => true,
                    _ => pad_seg_gap_nm(p, s) >= super::thermal_gap_nm(b, p, z) as f64,
                })
    })
}

fn actionable_starved(part: &NetPartition, map: &Islands) -> BTreeSet<(usize, usize)> {
    let multi: BTreeSet<usize> = part
        .groups()
        .iter()
        .filter(|g| g.len() >= 2)
        .flatten()
        .copied()
        .collect();
    map.starved_sites
        .iter()
        .copied()
        .filter(|&(_, pid)| multi.contains(&pid))
        .collect()
}

pub(super) fn commit_reconnect(
    ctx: &ReconnectCtx<'_>,
    d: &mut DrcEngine,
    net_id: NetId,
    pair: (usize, usize),
    before_part: &NetPartition,
    segments: Vec<SegmentIR>,
    vias: Vec<ViaIR>,
) -> Option<NetPartition> {
    let b = ctx.board;
    let before_map = Islands::build(b, d, net_id);
    let before_act = actionable_starved(before_part, &before_map);
    let guard = PlaneGuard::capture_with(b, d, ctx.mode);
    let policy = CandidatePolicy {
        pad_via: if ctx.cfg.allow_via_in_pad {
            PadViaPolicy::Allow
        } else {
            PadViaPolicy::ForbidOwnPad
        },
        allow_existing_via_reuse: false,
        count_fixed_vias_in_budget: true,
    };
    let mut tx = DrcTxn::begin(d);
    if validate_candidate_copper(
        b,
        ctx.constraints,
        tx.query(),
        net_id,
        &segments,
        &vias,
        policy,
    )
    .is_err()
        || vias.iter().any(|v| !is_through_via_def(b, v.via_def_idx))
        || segments
            .iter()
            .any(|s| !clears_other_thermal_pads(b, s, pair.0, pair.1))
    {
        return None;
    }
    for s in segments {
        tx.add_segment(s);
    }
    for v in vias {
        tx.add_via(v);
    }
    let after_map = Islands::build(b, tx.query(), net_id);
    let after_part = NetPartition::of_with_islands(b, tx.query(), net_id, &after_map);
    let after_act = actionable_starved(&after_part, &after_map);
    if after_part.len() >= before_part.len()
        || !after_part.preserves(before_part)
        || after_act.difference(&before_act).next().is_some()
        || !guard.preserved(b, tx.query())
    {
        return None;
    }
    tx.commit();
    Some(after_part)
}

pub(crate) fn reconnect_split_planes(
    ctx: &ReconnectCtx<'_>,
    d: &mut DrcEngine,
    pending: &BTreeSet<usize>,
) -> usize {
    let b = ctx.board;
    let protected = super::protected_copper(b, ctx.constraints);
    let route_ctx = LocalRouteCtx {
        board: b,
        cfg: ctx.cfg,
        constraints: ctx.constraints,
        via_cost: ctx.via_cost.max(2_000),
        main: None,
    };
    let (mut attempts, mut reconnected) = (0, 0);
    let mut nets: Vec<_> = b
        .nets
        .iter()
        .filter(|n| b.planes.iter().any(|p| p.net_id == n.id))
        .collect();
    // A speculative split on an earlier pour can consume the entire repair budget.
    nets.sort_by_key(|net| !net.pad_ids.iter().any(|id| pending.contains(id)));
    for net in nets {
        if attempts >= MAX_ATTEMPTS {
            break;
        }
        let n = net.id;
        let width_nm = ctx
            .constraints
            .for_net(n)
            .and_then(|nc| nc.width_nm_override)
            .unwrap_or(net.width_nm);
        if protected.contains(&n) || width_nm <= 0 || width_nm < b.rules.min_track_width_nm {
            continue;
        }
        let mut before_part = NetPartition::of_with_islands(b, d, n, &Islands::build(b, d, n));
        while before_part.len() > 1 && attempts < MAX_ATTEMPTS {
            let pairs = ordered_open_pairs(b, &before_part, MAX_ATTEMPTS - attempts, pending);
            let mut progressed = false;
            for (pa, pb, dist) in pairs {
                attempts += 1;
                let task = make_task(b, n, width_nm, (pa, pb, dist));
                if let Some(after) = [100_000, 75_000].into_iter().find_map(|pitch| {
                    let mut status = String::new();
                    let (segs, vias) = search_local_roi(
                        &route_ctx,
                        d,
                        &task,
                        pb,
                        pitch,
                        !ctx.cfg.allow_via_in_pad,
                        &mut status,
                    )
                    .ok()?;
                    commit_reconnect(ctx, d, n, (pa, pb), &before_part, segs, vias)
                }) {
                    before_part = after;
                    reconnected += 1;
                    progressed = true;
                    break;
                }
                // End this pass after one via move. Further inferred splits can be spurious.
                if ctx.cfg.phase6.shove_depth > 0
                    && pending.contains(&pa)
                    && super::exit::try_exit(ctx, d, &task, pb, &before_part, &protected)
                {
                    return reconnected + 1;
                }
            }
            if !progressed {
                break;
            }
        }
    }
    reconnected
}
