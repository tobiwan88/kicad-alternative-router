use super::access::pad_layer;
use super::access::pad_on_layer;
use super::AccessPort;
use crate::types::GridPath;
use crate::types::RouteTask;
use crate::types::TapPort;
use crate::types::TaskGoal;
use grid_core::BoardIR;
use grid_core::PadIR;
use grid_core::RoutingGrid;

type Cell = (usize, usize, usize);

fn access_landing<'p>(pad: &PadIR, ports: &'p [TapPort], cell: Cell) -> Option<&'p AccessPort> {
    if pad_on_layer(pad, cell.2) {
        return None;
    }
    ports
        .iter()
        .filter(|p| (p.gx, p.gy, p.layer) == cell)
        .find_map(|p| p.access.as_deref())
}

/// Matches a spliced path end against the pad's access ports. `end` runs from
/// the pad outwards, so callers reverse it at the goal. Returns the port and
/// how many leading layer changes of `end` its geometry replaces.
pub(crate) fn access_at<'p>(
    pad: &PadIR,
    ports: &'p [TapPort],
    end: &[Cell],
) -> Option<(&'p AccessPort, usize)> {
    let &[on_pad, landing, ..] = end else {
        return None;
    };
    if (on_pad.0, on_pad.1) != (landing.0, landing.1) || !pad_on_layer(pad, on_pad.2) {
        return None;
    }
    access_landing(pad, ports, landing).map(|a| (a, 1))
}

/// Makes the access via visible in the path as a layer change at its landing
/// cell. Idempotent: a spliced end already starts on a pad layer.
pub(crate) fn splice_access(
    mut path: GridPath,
    board: &BoardIR,
    task: &RouteTask,
    ports: &[Vec<TapPort>],
) -> GridPath {
    let pad_cell = |pad_id: usize, cell: Cell| -> Option<Cell> {
        let pad = board.pads.get(pad_id)?;
        access_landing(pad, ports.get(pad_id)?, cell)?;
        Some((cell.0, cell.1, pad_layer(pad)))
    };
    let (Some(&first), Some(&last)) = (path.first(), path.last()) else {
        return path;
    };
    if let TaskGoal::Pad(dst) = task.goal {
        path.extend(pad_cell(dst, last));
    }
    if let Some(cell) = pad_cell(task.src_pad_id, first) {
        path.insert(0, cell);
    }
    path
}

/// Shortest access of the source pad that lands directly in the target plane,
/// as an already spliced path.
pub(crate) fn plane_drop_path(
    grid: &RoutingGrid,
    task: &RouteTask,
    ports: &[Vec<TapPort>],
    usable: impl Fn(&TapPort) -> bool,
) -> Option<GridPath> {
    let TaskGoal::PlaneDrop { layer_idx } = task.goal else {
        return None;
    };
    let in_plane = |x: usize, y: usize| grid.plane_at(x, y, layer_idx) == task.net_id;
    ports
        .get(task.src_pad_id)?
        .iter()
        .filter(|p| p.layer == layer_idx && in_plane(p.gx, p.gy))
        .filter_map(|p| Some((p, p.access.as_deref()?)))
        .filter(|(p, a)| {
            let (vx, vy) = grid.nm_to_cell_clamped(a.geom.via.x_nm, a.geom.via.y_nm);
            in_plane(vx, vy) && usable(p)
        })
        .min_by_key(|(p, _)| (p.tap_dist_nm, p.gx, p.gy))
        .and_then(|(p, a)| {
            let from = a.geom.segs.first()?.layer_idx;
            Some(vec![(p.gx, p.gy, from), (p.gx, p.gy, p.layer)])
        })
}
