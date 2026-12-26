use super::AccessGeom;
use super::AccessPort;
use crate::types::AStarScratch;
use crate::types::RouteTask;
use crate::types::TapPort;
use crate::types::TaskGoal;
use drc_check::DrcEngine;
use grid_core::RoutingGrid;
use std::sync::Arc;

fn geom_is_live(drc: &mut DrcEngine, geom: &AccessGeom) -> bool {
    drc.is_via_legal(&geom.via, None) && geom.segs.iter().all(|s| drc.is_segment_legal(s, None))
}

fn stub_is_live(drc: &mut DrcEngine, port: &AccessPort) -> bool {
    port.stub
        .as_ref()
        .is_none_or(|s| drc.is_segment_legal(s, None))
}

/// Adds the landing cell of every access port of the task's pads that collides
/// with the copper now in `drc`. Callers clear `sc.dead_access` between tasks.
pub(crate) fn mark_dead_access(
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    task: &RouteTask,
    ports: &[Vec<TapPort>],
    sc: &mut AStarScratch,
) {
    let goal_pad = match task.goal {
        TaskGoal::Pad(dst) => Some(dst),
        TaskGoal::PlaneDrop { .. } => None,
    };
    for pad_id in std::iter::once(task.src_pad_id).chain(goal_pad) {
        // Ports of one site are contiguous, so its shared part is checked once.
        let mut last: Option<(&Arc<AccessGeom>, bool)> = None;
        for p in ports.get(pad_id).into_iter().flatten() {
            let Some(access) = p.access.as_deref() else {
                continue;
            };
            let live = match last {
                Some((g, live)) if Arc::ptr_eq(g, &access.geom) => live,
                _ => geom_is_live(drc, &access.geom),
            };
            last = Some((&access.geom, live));
            if !live || !stub_is_live(drc, access) {
                sc.dead_access.insert(grid.cell_idx(p.gx, p.gy, p.layer));
            }
        }
    }
}
