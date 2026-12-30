use super::{GuardMode, Islands, PlaneGuard};
use crate::{
    config::RouterConfig,
    geometry::connectivity::NetPartition,
    pipeline::retry::route::{search_local_roi, LocalRouteCtx},
    post::stitch::touches_own_pad,
    types::{RouteTask, TaskGoal},
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{
    contact::pad_seg_gap_nm, BoardIR, CompiledConstraints, NetId, SegmentIR, ViaIR, ZoneConnection,
};

const MAX_ATTEMPTS: usize = 8;

pub(crate) struct ReconnectCtx<'a> {
    pub board: &'a BoardIR,
    pub cfg: &'a RouterConfig,
    pub constraints: &'a CompiledConstraints,
    pub via_cost: u32,
    pub mode: GuardMode,
}

fn closest_open_pair(board: &BoardIR, part: &NetPartition) -> Option<(usize, usize, i64)> {
    let groups = part.groups();
    let mut best: Option<(u128, usize, usize)> = None;
    for (gi, ga) in groups.iter().enumerate() {
        for gb in &groups[gi + 1..] {
            for &pa in ga {
                for &pb in gb {
                    let (a, b) = (&board.pads[pa], &board.pads[pb]);
                    let d2 = (a.x_nm.abs_diff(b.x_nm) as u128).pow(2)
                        + (a.y_nm.abs_diff(b.y_nm) as u128).pow(2);
                    if best.is_none_or(|(bd, ..)| d2 < bd) {
                        best = Some((d2, pa, pb));
                    }
                }
            }
        }
    }
    best.map(|(d2, pa, pb)| (pa, pb, (d2 as f64).sqrt() as i64))
}

fn make_task(
    board: &BoardIR,
    net_id: NetId,
    width_nm: i64,
    pair: (usize, usize, i64),
) -> RouteTask {
    let (pa, pb, dist) = pair;
    let net = board.net(net_id);
    let (via_dia_nm, via_drill_nm, via_def_idx) = board
        .via_defs
        .get(net.via_def_idx)
        .map_or((0, 0, 0), |v| (v.diameter_nm, v.drill_nm, net.via_def_idx));
    let (a, b) = (&board.pads[pa], &board.pads[pb]);
    RouteTask {
        id: 0,
        net_id,
        class_id: net.class_id,
        width_nm,
        via_dia_nm,
        via_drill_nm,
        via_def_idx,
        src_pad_id: pa,
        goal: TaskGoal::Pad(pb),
        est_dist_nm: dist,
        bbox_nm: (
            a.x_nm.min(b.x_nm),
            a.y_nm.min(b.y_nm),
            a.x_nm.max(b.x_nm),
            a.y_nm.max(b.y_nm),
        ),
    }
}

pub(super) fn clears_other_thermal_pads(b: &BoardIR, s: &SegmentIR, pa: usize, pb: usize) -> bool {
    if s.layer_idx >= b.num_layers().min(u64::BITS as usize) {
        return false;
    }
    let mask = 1u64 << s.layer_idx;
    b.net(s.net_id).pad_ids.iter().all(|&pid| {
        if pid == pa || pid == pb {
            return true;
        }
        let p = &b.pads[pid];
        if p.layer_mask & mask == 0 {
            return true;
        }
        b.planes
            .iter()
            .filter(|z| z.layer_idx == s.layer_idx && z.net_id == s.net_id)
            .all(|z| match b.effective_zone_connection(p, z) {
                ZoneConnection::Solid | ZoneConnection::None => true,
                _ => pad_seg_gap_nm(p, s) >= super::thermal_gap_nm(b, p, z) as f64,
            })
    })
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
    let guard = PlaneGuard::capture_with(b, d, ctx.mode);
    let mut tx = DrcTxn::begin(d);
    for s in segments {
        if !ctx.constraints.is_layer_allowed(net_id, s.layer_idx)
            || !tx.query().is_segment_legal(&s, None)
            || !clears_other_thermal_pads(b, &s, pair.0, pair.1)
        {
            return None;
        }
        tx.add_segment(s);
    }
    for v in vias {
        if !ctx.constraints.is_via_allowed(net_id)
            || !b
                .via_defs
                .get(v.via_def_idx)
                .is_some_and(|def| b.layers.iter().all(|l| def.layers.contains(&l.name)))
            || (!ctx.cfg.allow_via_in_pad && touches_own_pad(b, &v))
            || !tx.query().is_via_legal(&v, None)
            || super::coincident(tx.query(), &v)
        {
            return None;
        }
        tx.add_via(v);
    }
    let after_map = Islands::build(b, tx.query(), net_id);
    let after_part = NetPartition::of_with_islands(b, tx.query(), net_id, &after_map);
    if after_part.len() >= before_part.len()
        || !after_part.preserves(before_part)
        || !guard.preserved(b, tx.query())
    {
        return None;
    }
    tx.commit();
    Some(after_part)
}

pub(crate) fn reconnect_split_planes(ctx: &ReconnectCtx<'_>, d: &mut DrcEngine) -> usize {
    let b = ctx.board;
    let route_ctx = LocalRouteCtx {
        board: b,
        cfg: ctx.cfg,
        constraints: ctx.constraints,
        via_cost: ctx.via_cost.max(2_000),
    };
    let (mut attempts, mut reconnected) = (0, 0);
    for net in &b.nets {
        let n = net.id;
        if super::protected_copper(b, ctx.constraints).contains(&n)
            || !b.planes.iter().any(|p| p.net_id == n)
        {
            continue;
        }
        let width_nm = ctx
            .constraints
            .for_net(n)
            .and_then(|nc| nc.width_nm_override)
            .unwrap_or(net.width_nm);
        if width_nm <= 0 || width_nm < b.rules.min_track_width_nm {
            continue;
        }
        let mut before_part = NetPartition::of_with_islands(b, d, n, &Islands::build(b, d, n));
        while before_part.len() > 1 && attempts < MAX_ATTEMPTS {
            let Some((pa, pb, dist)) = closest_open_pair(b, &before_part) else {
                break;
            };
            attempts += 1;
            let task = make_task(b, n, width_nm, (pa, pb, dist));
            let Some(after) = [100_000, 75_000].into_iter().find_map(|pitch| {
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
            }) else {
                break;
            };
            before_part = after;
            reconnected += 1;
        }
    }
    reconnected
}
