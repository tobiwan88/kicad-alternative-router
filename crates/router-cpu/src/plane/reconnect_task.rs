use crate::{
    geometry::connectivity::NetPartition,
    types::{RouteTask, TaskGoal},
};
use grid_core::{BoardIR, NetId};

pub(super) fn ordered_open_pairs(
    board: &BoardIR,
    part: &NetPartition,
    limit: usize,
) -> Vec<(usize, usize, i64)> {
    let groups = part.groups();
    let mut pairs: Vec<(u128, usize, usize)> = Vec::new();
    for (gi, ga) in groups.iter().enumerate() {
        for gb in &groups[gi + 1..] {
            for &pa in ga {
                for &pb in gb {
                    let (a, b) = (&board.pads[pa], &board.pads[pb]);
                    let d2 = (a.x_nm.abs_diff(b.x_nm) as u128).pow(2)
                        + (a.y_nm.abs_diff(b.y_nm) as u128).pow(2);
                    pairs.push((d2, pa, pb));
                }
            }
        }
    }
    pairs.sort_unstable();
    pairs.truncate(limit);
    pairs
        .into_iter()
        .map(|(d2, pa, pb)| (pa, pb, (d2 as f64).sqrt() as i64))
        .collect()
}

pub(super) fn make_task(
    b: &BoardIR,
    n: NetId,
    w: i64,
    (pa, pb, dist): (usize, usize, i64),
) -> RouteTask {
    let net = b.net(n);
    let idx = net.via_def_idx;
    let (via_dia_nm, via_drill_nm, via_def_idx) = b
        .via_defs
        .get(idx)
        .map_or((0, 0, 0), |v| (v.diameter_nm, v.drill_nm, idx));
    let (p0, p1) = (&b.pads[pa], &b.pads[pb]);
    let bbox_nm = (
        p0.x_nm.min(p1.x_nm),
        p0.y_nm.min(p1.y_nm),
        p0.x_nm.max(p1.x_nm),
        p0.y_nm.max(p1.y_nm),
    );
    RouteTask {
        id: 0,
        net_id: n,
        class_id: net.class_id,
        width_nm: w,
        via_dia_nm,
        via_drill_nm,
        via_def_idx,
        src_pad_id: pa,
        goal: TaskGoal::Pad(pb),
        est_dist_nm: dist,
        bbox_nm,
    }
}
