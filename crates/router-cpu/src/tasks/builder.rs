use crate::tasks::FixedConnectivity;
use crate::types::Dsu;
use crate::types::RouteTask;
use crate::types::TaskGoal;
use grid_core::geom::dist_pt_polygon_boundary;
use grid_core::geom::point_in_polygon;
use grid_core::BoardIR;
use grid_core::NetId;
use std::collections::HashMap;
pub(crate) fn build_tasks(
    board: &BoardIR,
    fixed_conn: &FixedConnectivity,
    joined_edges: &[(NetId, usize, usize)],
) -> (Vec<RouteTask>, usize, usize, usize) {
    let mut tasks = Vec::new();
    let mut plane_drop_count = 0usize;
    let mut mst_count = 0usize;
    let mut skipped_count = 0usize;

    let mut inner_planes_by_net: HashMap<NetId, Vec<usize>> = HashMap::new();
    for p in &board.planes {
        if p.is_inner {
            inner_planes_by_net.entry(p.net_id).or_default().push(p.id);
        }
    }

    for net in &board.nets {
        if net.pad_ids.len() < 2 {
            continue;
        }
        let vd = &board.via_defs[net.via_def_idx.min(board.via_defs.len() - 1)];

        let mut plane_group_rep: HashMap<usize, Vec<usize>> = HashMap::new();
        if let Some(pids) = inner_planes_by_net.get(&net.id) {
            for &pad_id in &net.pad_ids {
                let pad = &board.pads[pad_id];
                let mut matched_plane: Option<(usize, usize)> = None;
                for &plane_id in pids {
                    let p = &board.planes[plane_id];
                    if pad.x_nm < p.bbox_nm.0
                        || pad.x_nm > p.bbox_nm.2
                        || pad.y_nm < p.bbox_nm.1
                        || pad.y_nm > p.bbox_nm.3
                    {
                        continue;
                    }
                    if board.plane_owner_at(pad.x_nm, pad.y_nm, p.layer_idx) == net.id
                        && point_in_polygon(pad.x_nm, pad.y_nm, &p.polygon_nm)
                        && dist_pt_polygon_boundary(pad.x_nm, pad.y_nm, &p.polygon_nm) > 250_000.0
                    {
                        matched_plane = Some((plane_id, p.layer_idx));
                        break;
                    }
                }
                if let Some((plane_id, layer_idx)) = matched_plane {
                    let already_on_layer = (pad.layer_mask & (1u64 << layer_idx)) != 0
                        || fixed_conn.pad_connected_to_plane(net.id, pad_id, layer_idx);
                    if !already_on_layer {
                        let margin = 2_500_000i64;
                        tasks.push(RouteTask {
                            id: tasks.len(),
                            net_id: net.id,
                            class_id: net.class_id,
                            width_nm: net.width_nm,
                            via_dia_nm: vd.diameter_nm,
                            via_drill_nm: vd.drill_nm,
                            via_def_idx: net.via_def_idx,
                            src_pad_id: pad_id,
                            goal: TaskGoal::PlaneDrop { layer_idx },
                            est_dist_nm: 300_000,
                            bbox_nm: (
                                pad.x_nm - margin,
                                pad.y_nm - margin,
                                pad.x_nm + margin,
                                pad.y_nm + margin,
                            ),
                        });
                        plane_drop_count += 1;
                    } else if (pad.layer_mask & (1u64 << layer_idx)) == 0 {
                        skipped_count += 1;
                    }
                    plane_group_rep.entry(plane_id).or_default().push(pad_id);
                }
            }
        }

        let n = net.pad_ids.len();
        let mut dsu = Dsu::new(n);
        let pad_pos_to_local: HashMap<usize, usize> = net
            .pad_ids
            .iter()
            .enumerate()
            .map(|(li, &pid)| (pid, li))
            .collect();
        for group in plane_group_rep.values() {
            if group.len() >= 2 {
                let first = pad_pos_to_local[&group[0]];
                for &pid in &group[1..] {
                    dsu.union(first, pad_pos_to_local[&pid]);
                }
            }
        }
        // Union pads already connected by fixed/locked copper or coupled diff-pair edges.
        for &(jn, pa, pb) in joined_edges {
            if jn == net.id {
                if let (Some(&la), Some(&lb)) =
                    (pad_pos_to_local.get(&pa), pad_pos_to_local.get(&pb))
                {
                    dsu.union(la, lb);
                }
            }
        }
        for i in 0..n {
            for j in (i + 1)..n {
                if fixed_conn.pads_connected(net.id, net.pad_ids[i], net.pad_ids[j])
                    && dsu.union(i, j)
                {
                    skipped_count += 1;
                }
            }
        }
        let mut edges: Vec<(i64, usize, usize)> = Vec::new();
        for i in 0..n {
            let pa = &board.pads[net.pad_ids[i]];
            for j in (i + 1)..n {
                if dsu.find(i) == dsu.find(j) {
                    continue;
                }
                let pb = &board.pads[net.pad_ids[j]];
                let d = ((pb.x_nm - pa.x_nm) as f64).hypot((pb.y_nm - pa.y_nm) as f64) as i64;
                edges.push((d, i, j));
            }
        }
        edges.sort_by_key(|e| e.0);
        for (d, i, j) in edges {
            if dsu.union(i, j) {
                let pa_id = net.pad_ids[i];
                let pb_id = net.pad_ids[j];
                let pa = &board.pads[pa_id];
                let pb = &board.pads[pb_id];
                tasks.push(RouteTask {
                    id: tasks.len(),
                    net_id: net.id,
                    class_id: net.class_id,
                    width_nm: net.width_nm,
                    via_dia_nm: vd.diameter_nm,
                    via_drill_nm: vd.drill_nm,
                    via_def_idx: net.via_def_idx,
                    src_pad_id: pa_id,
                    goal: TaskGoal::Pad(pb_id),
                    est_dist_nm: d,
                    bbox_nm: (
                        pa.x_nm.min(pb.x_nm),
                        pa.y_nm.min(pb.y_nm),
                        pa.x_nm.max(pb.x_nm),
                        pa.y_nm.max(pb.y_nm),
                    ),
                });
                mst_count += 1;
            }
        }
    }

    (tasks, plane_drop_count, mst_count, skipped_count)
}
