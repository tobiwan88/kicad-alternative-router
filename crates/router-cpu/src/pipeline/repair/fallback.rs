use crate::config::RouterConfig;
use crate::geometry::connectivity::ContactMode;
use crate::geometry::connectivity::NetPartition;
use crate::phase6::AccessMode;
use crate::types::RouteTask;
use crate::types::TaskGoal;
use drc_check::DrcEngine;
use grid_core::BoardIR;

pub(crate) fn convert_stalled_plane_drops(
    board: &BoardIR,
    drc: &DrcEngine,
    tasks: &mut [RouteTask],
    cfg: &RouterConfig,
    pending: &[usize],
    active: bool,
) {
    if !active {
        return;
    }
    for &tid in pending {
        if !matches!(tasks[tid].goal, TaskGoal::PlaneDrop { .. }) {
            continue;
        }
        let src_id = tasks[tid].src_pad_id;
        let net_id = tasks[tid].net_id;
        let src_pad = &board.pads[src_id];
        let dist = |pid: usize| {
            let p = &board.pads[pid];
            ((p.x_nm - src_pad.x_nm) as f64).hypot((p.y_nm - src_pad.y_nm) as f64) as i64
        };
        let dst_id = if cfg.phase6.access == AccessMode::Off {
            board
                .net(net_id)
                .pad_ids
                .iter()
                .copied()
                .filter(|&pid| pid != src_id)
                .min_by_key(|&pid| dist(pid))
        } else {
            let part = NetPartition::of(board, drc, net_id, ContactMode::Exact);
            let src_group: Vec<usize> = part
                .groups()
                .iter()
                .find(|g| g.contains(&src_id))
                .cloned()
                .unwrap_or_default();
            board
                .net(net_id)
                .pad_ids
                .iter()
                .copied()
                .filter(|&pid| pid != src_id && !src_group.contains(&pid))
                .min_by_key(|&pid| dist(pid))
        };
        if let Some(dst_id) = dst_id {
            let dst_pad = &board.pads[dst_id];
            let d = dist(dst_id);
            tasks[tid].goal = TaskGoal::Pad(dst_id);
            tasks[tid].est_dist_nm = d;
            tasks[tid].bbox_nm = (
                src_pad.x_nm.min(dst_pad.x_nm),
                src_pad.y_nm.min(dst_pad.y_nm),
                src_pad.x_nm.max(dst_pad.x_nm),
                src_pad.y_nm.max(dst_pad.y_nm),
            );
        }
    }
}
