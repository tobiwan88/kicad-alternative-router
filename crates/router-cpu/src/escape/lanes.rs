use super::layer_plan::nearest_exit;
use super::layer_plan::EscapePlan;
use super::AccessGeom;
use super::AugmentCtx;
use crate::capacity::Axis;
use crate::capacity::ChannelGraph;
use crate::types::TapPort;
use drc_check::edit::DrcTxn;
use drc_check::DrcEngine;
use grid_core::PadIR;
use grid_core::SegmentIR;
use std::collections::HashSet;
use std::sync::Arc;

/// Session files store 100 nm units, so a finer lane position would not survive.
const LANE_STEP_NM: i64 = 100;

struct LaneRun {
    axis: Axis,
    lane: i64,
    /// Where the 45 degree jog meets the lane, and where the lane leaves the array.
    enter: i64,
    exit: i64,
    len_nm: i64,
}

/// Lane runs from `at` to every array edge through the channels beside it.
fn lane_runs(g: &ChannelGraph, at: (i64, i64), layer: usize) -> Vec<LaneRun> {
    let (x0, y0, x1, y1) = g.bounds_nm;
    let mut out = Vec::new();
    let usable =
        |across: i64, axis: Axis, line: i32| (i64::from(line) - across).abs() <= g.row_pitch(axis);
    for c in g.channels.iter().filter(|c| c.layer == layer && c.cap > 0) {
        let (along, across) = c.axis.split(at);
        if !usable(across, c.axis, c.line) {
            continue;
        }
        let edges = [
            (c.axis.split((x0, y0)).0, -1),
            (c.axis.split((x1, y1)).0, 1),
        ];
        for lane in g.lanes(c) {
            let lane = lane.div_euclid(LANE_STEP_NM) * LANE_STEP_NM;
            let jog = (lane - across).abs();
            for (exit, dir) in edges {
                let enter = along + dir * jog;
                if (exit - enter) * dir > 0 {
                    let diagonal = (jog as f64 * std::f64::consts::SQRT_2).round() as i64;
                    out.push(LaneRun {
                        axis: c.axis,
                        lane,
                        enter,
                        exit,
                        len_nm: diagonal + (exit - enter).abs(),
                    });
                }
            }
        }
    }
    out.sort_by_key(|r| (r.len_nm, r.axis, r.lane, r.exit));
    out
}

/// Shortest legal lane on `layer` from the access via to the array boundary: a
/// 45 degree jog into a channel lane, then straight out.
pub(crate) fn escape_lane(
    drc: &mut DrcEngine,
    g: &ChannelGraph,
    geom: &AccessGeom,
    layer: usize,
    width_nm: i64,
) -> Option<Vec<SegmentIR>> {
    let via = (geom.via.x_nm, geom.via.y_nm);
    lane_runs(g, via, layer).into_iter().find_map(|run| {
        let points = [
            via,
            run.axis.join(run.enter, run.lane),
            run.axis.join(run.exit, run.lane),
        ];
        let segs: Vec<SegmentIR> = points
            .windows(2)
            .filter(|w| w[0] != w[1])
            .map(|w| SegmentIR {
                net_id: geom.via.net_id,
                layer_idx: layer,
                width_nm,
                ax_nm: w[0].0,
                ay_nm: w[0].1,
                bx_nm: w[1].0,
                by_nm: w[1].1,
            })
            .collect();
        segs.iter()
            .all(|s| drc.is_segment_legal(s, None))
            .then_some(segs)
    })
}

/// Gives each assigned site one lane port, on the first planned layer that has a
/// free lane. Lanes are legal together with all assigned sites and each other.
/// Returns the number of ports added.
pub(super) fn add_lane_ports(
    ctx: &AugmentCtx<'_>,
    drc: &mut DrcEngine<'_>,
    plan: &EscapePlan,
    slots: &[&PadIR],
    plain_cols: &[HashSet<(usize, usize)>],
    added: &mut [Vec<TapPort>],
) -> usize {
    let mut txn = DrcTxn::begin(drc);
    let winner_geom = |ports: &[TapPort]| {
        let first = ports.first()?;
        let access = first.access.as_ref().filter(|a| a.assigned)?;
        Some((
            Arc::clone(&access.geom),
            first.tap_dist_nm - access.stub_len_nm(),
        ))
    };
    for (geom, _) in added.iter().filter_map(|p| winner_geom(p)) {
        txn.add_via(geom.via.clone());
        for s in &geom.segs {
            txn.add_segment(s.clone());
        }
    }
    let mut count = 0;
    for (arr, graph, base) in plan.arrays() {
        let mut order: Vec<usize> = (0..arr.cells.len()).collect();
        order.sort_by_key(|&s| (nearest_exit(arr, s).0, s));
        for slot in order.into_iter().map(|s| base + s) {
            let Some((geom, base_nm)) = winner_geom(&added[slot]) else {
                continue;
            };
            if ctx.goal_plane(&geom.via).is_some() {
                continue;
            }
            let taken: HashSet<_> = added[slot].iter().map(|p| (p.gx, p.gy, p.layer)).collect();
            let port = plan.layers(slot).iter().find_map(|&layer| {
                if !ctx.layer_usable(&geom.via, layer) {
                    return None;
                }
                let width_nm = geom
                    .segs
                    .first()
                    .map_or_else(|| ctx.board.net(geom.via.net_id).width_nm, |s| s.width_nm);
                let mut stub = escape_lane(txn.query(), graph, &geom, layer, width_nm)?;
                let end = stub.last().map(|s| (s.bx_nm, s.by_nm))?;
                let net_id = slots[slot].net_id;
                let (gx, gy, tail) =
                    ctx.landing(txn.query(), net_id, end, layer, &taken, &plain_cols[slot])?;
                stub.extend(tail);
                Some(ctx.port((gx, gy, layer), &geom, stub, true, base_nm))
            });
            if let Some(port) = port {
                for s in port.access.iter().flat_map(|a| &a.stub) {
                    txn.add_segment(s.clone());
                }
                let assigned = |p: &TapPort| p.access.as_ref().is_some_and(|a| a.assigned);
                let at = added[slot].iter().take_while(|p| assigned(p)).count();
                added[slot].insert(at, port);
                count += 1;
            }
        }
    }
    count
}
