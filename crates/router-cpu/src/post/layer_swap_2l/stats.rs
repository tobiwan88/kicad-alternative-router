use crate::geometry::connectivity::{ContactMode, NetPartition};
use crate::plane::PlaneGuard;
use crate::post::via_guard::{
    add_unique_vias, is_through_via_def, validate_candidate_copper, CandidatePolicy, PadViaPolicy,
};
use crate::types::TapPort;
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{BoardIR, CompiledConstraints, NetId, RoutingGrid, SegmentIR, ViaIR};
use std::collections::HashSet;

pub(crate) struct Swap2lCtx<'a> {
    pub(crate) board: &'a BoardIR,
    pub(crate) grid: &'a RoutingGrid,
    pub(crate) tap_ports: &'a [Vec<TapPort>],
    pub(crate) constraints: &'a CompiledConstraints,
    pub(crate) exempt_nets: &'a HashSet<NetId>,
    pub(crate) smd_via_pen: u32,
    pub(crate) allow_via_in_pad: bool,
}

pub(super) fn net_stats(drc: &DrcEngine, net_id: NetId) -> (usize, f64) {
    let mut uniq_vias: HashSet<(i64, i64)> = HashSet::new();
    for v in drc.vias[drc.fixed_via_count..].iter().flatten() {
        if v.net_id == net_id {
            uniq_vias.insert(((v.x_nm + 500) / 1_000, (v.y_nm + 500) / 1_000));
        }
    }
    let wl: f64 = drc.segs[drc.fixed_seg_count..]
        .iter()
        .flatten()
        .filter(|s| s.net_id == net_id)
        .map(|s| ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64))
        .sum();
    (uniq_vias.len(), wl)
}

pub(super) fn group_stats(drc: &DrcEngine, nets: &[NetId]) -> (usize, f64) {
    nets.iter().fold((0usize, 0.0f64), |(v, w), &n| {
        let (nv, nw) = net_stats(drc, n);
        (v + nv, w + nw)
    })
}

pub(super) struct Snapshot {
    nets: Vec<(NetId, NetPartition)>,
    planes: PlaneGuard,
}

pub(super) fn snapshot_group(board: &BoardIR, drc: &DrcEngine, nets: &[NetId]) -> Snapshot {
    Snapshot {
        planes: PlaneGuard::capture(board, drc),
        nets: nets
            .iter()
            .map(|&n| (n, NetPartition::of(board, drc, n, ContactMode::Exact)))
            .collect(),
    }
}

pub(super) fn group_preserved(board: &BoardIR, drc: &DrcEngine, snap: &Snapshot) -> bool {
    snap.nets
        .iter()
        .all(|(n, before)| NetPartition::of(board, drc, *n, ContactMode::Exact).preserves(before))
        && snap.planes.preserved(board, drc)
}

pub(super) fn swap_policy(allow_via_in_pad: bool) -> CandidatePolicy {
    CandidatePolicy {
        pad_via: if allow_via_in_pad {
            PadViaPolicy::Allow
        } else {
            PadViaPolicy::ForbidSmd
        },
        allow_existing_via_reuse: true,
        count_fixed_vias_in_budget: false,
    }
}

pub(super) fn validate_swap_copper(
    ctx: &Swap2lCtx<'_>,
    drc: &mut DrcEngine,
    net_id: NetId,
    segs: &[SegmentIR],
    vias: &[ViaIR],
) -> bool {
    vias.iter()
        .all(|v| is_through_via_def(ctx.board, v.via_def_idx))
        && validate_candidate_copper(
            ctx.board,
            ctx.constraints,
            drc,
            net_id,
            segs,
            vias,
            swap_policy(ctx.allow_via_in_pad),
        )
        .is_ok()
}

pub(super) fn add_swap_copper(
    ctx: &Swap2lCtx<'_>,
    txn: &mut DrcTxn<'_, '_>,
    net_id: NetId,
    segs: &[SegmentIR],
    vias: &[ViaIR],
) -> bool {
    if !validate_swap_copper(ctx, txn.query(), net_id, segs, vias) {
        return false;
    }
    for s in segs {
        txn.add_segment(s.clone());
    }
    add_unique_vias(txn, vias);
    true
}

pub(super) fn count_new_unique_vias(drc: &DrcEngine, net_id: NetId, vias: &[ViaIR]) -> usize {
    let mut added: HashSet<(i64, i64)> = HashSet::new();
    for v in vias {
        let exists = drc.vias.iter().flatten().any(|o| {
            o.net_id == net_id
                && (o.x_nm.abs_diff(v.x_nm) as f64).hypot(o.y_nm.abs_diff(v.y_nm) as f64) <= 1_000.0
        });
        if !exists {
            added.insert(((v.x_nm + 500) / 1_000, (v.y_nm + 500) / 1_000));
        }
    }
    added.len()
}
