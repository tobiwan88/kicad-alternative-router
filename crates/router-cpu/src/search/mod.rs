use crate::types::RouteTask;
use crate::types::TaskGoal;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::ViaIR;
pub(crate) const DIRS_8: [(i32, i32, u32); 8] = [
    (1, 0, 10),
    (-1, 0, 10),
    (0, 1, 10),
    (0, -1, 10),
    (1, 1, 14),
    (1, -1, 14),
    (-1, 1, 14),
    (-1, -1, 14),
];

/// First index `j > i` of a candidate via drill-overlapping an earlier
/// candidate via in the same path (coincident same-net `<= 1 um` exempt).
pub(crate) fn intra_path_bad_via(vias: &[ViaIR], min_hole_to_hole_nm: i64) -> Option<usize> {
    for i in 0..vias.len() {
        for j in (i + 1)..vias.len() {
            let v = &vias[i];
            let o = &vias[j];
            let dc = ((v.x_nm - o.x_nm) as f64).hypot((v.y_nm - o.y_nm) as f64);
            if v.net_id == o.net_id && v.net_id != 0 && dc <= 1_000.0 {
                continue;
            }
            if v.drill_nm > 0 && o.drill_nm > 0 {
                let req = (v.drill_nm / 2 + o.drill_nm / 2 + min_hole_to_hole_nm) as f64;
                if dc < req - 0.5 {
                    return Some(j);
                }
            }
        }
    }
    None
}

pub(crate) fn net_crosstalk_weight(
    board: &BoardIR,
    task: &RouteTask,
    constraints: &CompiledConstraints,
) -> u16 {
    if matches!(task.goal, TaskGoal::PlaneDrop { .. }) {
        return 0;
    }
    let net = board.net(task.net_id);
    let tag = grid_core::net_tag(&net.name);
    if tag == "clock" || tag == "diff_pair" {
        return 2;
    }
    let upper = net.name.to_ascii_uppercase();
    if [
        "SW", "BUCK", "BOOST", "MOSI", "MISO", "SCK", "USB", "PWM", "TX", "RX",
    ]
    .iter()
    .any(|k| upper.contains(k))
    {
        return 2;
    }
    if constraints
        .diff_pairs
        .iter()
        .any(|dp| dp.pos_net == task.net_id || dp.neg_net == task.net_id)
    {
        return 2;
    }
    1
}

#[inline]
pub(crate) fn octile_heuristic(x: usize, y: usize, tx: usize, ty: usize) -> u32 {
    let dx = x.abs_diff(tx) as u32;
    let dy = y.abs_diff(ty) as u32;
    let (mn, mx) = if dx < dy { (dx, dy) } else { (dy, dx) };
    mn * 14 + (mx - mn) * 10
}

pub(crate) fn reconstruct_path(
    mut idx: usize,
    w: usize,
    h: usize,
    parent: &[u32],
) -> Vec<(usize, usize, usize)> {
    let plane_sz = w * h;
    let mut rev = Vec::new();
    while idx != u32::MAX as usize {
        let l = idx / plane_sz;
        let rem = idx % plane_sz;
        let y = rem / w;
        let x = rem % w;
        rev.push((x, y, l));
        let p = parent[idx];
        if p == u32::MAX {
            break;
        }
        idx = p as usize;
    }
    rev.reverse();
    rev
}

pub(crate) fn smd_pen_for_round(allow_via_in_pad: bool, round: usize) -> u32 {
    if allow_via_in_pad {
        0
    } else if round < 6 {
        750
    } else {
        180
    }
}

pub(crate) mod astar_drc;
pub(crate) mod astar_pf;
pub(crate) use astar_drc::astar_hard_blocked;
pub(crate) use astar_pf::astar_pathfinder;
