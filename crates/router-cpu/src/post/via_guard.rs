use crate::{
    geometry::try_commit_geometry,
    post::{is_via_in_smd_pad, stitch::touches_own_pad},
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::{BoardIR, CompiledConstraints, NetId, SegmentIR, ViaIR};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PadViaPolicy {
    Allow,
    ForbidSmd,
    ForbidOwnPad,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct CandidatePolicy {
    pub pad_via: PadViaPolicy,
    pub allow_existing_via_reuse: bool,
    pub count_fixed_vias_in_budget: bool,
}

fn within_coincidence(ax: i64, ay: i64, bx: i64, by: i64) -> bool {
    (ax.abs_diff(bx) as f64).hypot(ay.abs_diff(by) as f64) <= 1_000.0
}

fn via_span(via: &ViaIR) -> (usize, usize) {
    (
        via.top_layer.min(via.bottom_layer),
        via.top_layer.max(via.bottom_layer),
    )
}

pub(crate) fn via_spans_layer(via: &ViaIR, layer: usize) -> bool {
    let (lo, hi) = via_span(via);
    (lo..=hi).contains(&layer)
}

pub(crate) fn is_through_via_def(board: &BoardIR, via_def_idx: usize) -> bool {
    !board.layers.is_empty()
        && board
            .via_defs
            .get(via_def_idx)
            .is_some_and(|def| board.layers.iter().all(|l| def.layers.contains(&l.name)))
}

pub(crate) fn via_def_covers_span(board: &BoardIR, via: &ViaIR) -> bool {
    let (lo, hi) = via_span(via);
    hi < board.layers.len()
        && board
            .via_defs
            .get(via.via_def_idx)
            .is_some_and(|def| (lo..=hi).all(|l| def.layers.contains(&board.layers[l].name)))
}

pub(crate) fn coincident_same_net_via(drc: &DrcEngine, via: &ViaIR) -> bool {
    via.net_id != 0
        && drc.vias.iter().flatten().any(|o| {
            o.net_id == via.net_id && within_coincidence(via.x_nm, via.y_nm, o.x_nm, o.y_nm)
        })
}

pub(crate) fn covered_by_existing_via(drc: &DrcEngine, via: &ViaIR) -> bool {
    let (lo, hi) = via_span(via);
    via.net_id != 0
        && drc.vias.iter().flatten().any(|o| {
            let (olo, ohi) = via_span(o);
            o.net_id == via.net_id
                && within_coincidence(via.x_nm, via.y_nm, o.x_nm, o.y_nm)
                && olo <= lo
                && ohi >= hi
        })
}

pub(crate) fn remaining_via_budget_with(
    drc: &DrcEngine,
    constraints: &CompiledConstraints,
    net_id: NetId,
    count_fixed: bool,
) -> Option<usize> {
    if !constraints.is_via_allowed(net_id) {
        return Some(0);
    }
    let max_vias = constraints.for_net(net_id).and_then(|nc| nc.max_vias)?;
    let start = if count_fixed { 0 } else { drc.fixed_via_count };
    let used = drc.vias[start..]
        .iter()
        .flatten()
        .filter(|v| v.net_id == net_id)
        .count();
    Some(max_vias.saturating_sub(used))
}

pub(crate) fn remaining_plane_vias(
    drc: &DrcEngine,
    constraints: &CompiledConstraints,
    net_id: NetId,
) -> usize {
    remaining_via_budget_with(drc, constraints, net_id, true).unwrap_or(usize::MAX)
}

pub(crate) fn validate_new_through_via(
    board: &BoardIR,
    constraints: &CompiledConstraints,
    drc: &mut DrcEngine,
    via: &ViaIR,
    allow_via_in_pad: bool,
) -> Result<(), &'static str> {
    if !constraints.is_via_allowed(via.net_id) {
        return Err("via_forbidden");
    }
    if !is_through_via_def(board, via.via_def_idx) {
        return Err("span");
    }
    if !allow_via_in_pad && touches_own_pad(board, via) {
        return Err("pad_overlap");
    }
    if !drc.is_via_legal(via, None) || coincident_same_net_via(drc, via) {
        return Err("drill");
    }
    Ok(())
}

pub(crate) fn validate_candidate_copper(
    board: &BoardIR,
    constraints: &CompiledConstraints,
    drc: &mut DrcEngine,
    net_id: NetId,
    segs: &[SegmentIR],
    vias: &[ViaIR],
    policy: CandidatePolicy,
) -> Result<(), &'static str> {
    if segs
        .iter()
        .any(|s| s.net_id != net_id || !constraints.is_layer_allowed(net_id, s.layer_idx))
    {
        return Err("layer");
    }
    if !try_commit_geometry(drc, segs, vias) {
        return Err("drc");
    }
    let budget =
        remaining_via_budget_with(drc, constraints, net_id, policy.count_fixed_vias_in_budget);
    let mut fresh: Vec<(i64, i64, usize, usize)> = Vec::new();
    for v in vias {
        if v.net_id != net_id {
            return Err("net");
        }
        let (lo, hi) = via_span(v);
        if coincident_same_net_via(drc, v) {
            if policy.allow_existing_via_reuse && covered_by_existing_via(drc, v) {
                continue;
            }
            return Err("drill");
        }
        if let Some(&(_, _, flo, fhi)) = fresh
            .iter()
            .find(|&&(x, y, _, _)| within_coincidence(v.x_nm, v.y_nm, x, y))
        {
            if policy.allow_existing_via_reuse && flo <= lo && fhi >= hi {
                continue;
            }
            return Err("drill");
        }
        if !constraints.is_via_allowed(net_id) {
            return Err("via_forbidden");
        }
        if !via_def_covers_span(board, v) {
            return Err("span");
        }
        let pad_blocked = match policy.pad_via {
            PadViaPolicy::Allow => false,
            PadViaPolicy::ForbidSmd => is_via_in_smd_pad(board, v.x_nm, v.y_nm, v.diameter_nm),
            PadViaPolicy::ForbidOwnPad => touches_own_pad(board, v),
        };
        if pad_blocked {
            return Err("pad_overlap");
        }
        fresh.push((v.x_nm, v.y_nm, lo, hi));
        if budget.is_some_and(|rem| fresh.len() > rem) {
            return Err("via_budget");
        }
    }
    Ok(())
}

pub(crate) fn add_unique_vias(txn: &mut DrcTxn<'_, '_>, vias: &[ViaIR]) {
    for v in vias {
        if !covered_by_existing_via(txn.query(), v) {
            txn.add_via(v.clone());
        }
    }
}
