use crate::types::Dsu;
use grid_core::contact::pad_pad_touch;
use grid_core::geom::dist_pt_seg;
use grid_core::geom::dist_seg_seg;
use grid_core::pad_to_point_dist;
use grid_core::BoardIR;
use grid_core::NetId;
use grid_core::SegmentIR;
use grid_core::ViaIR;
use std::collections::HashMap;
use std::collections::HashSet;
/// Precomputed electrical connectivity graph from preserved fixed/locked copper.
pub(crate) struct FixedConnectivity {
    pub(crate) pad_to_cluster: HashMap<(NetId, usize), usize>,
    pub(crate) plane_connected: HashSet<(NetId, usize, usize)>, // (net_id, pad_id, layer_idx)
}

impl FixedConnectivity {
    pub(crate) fn pads_connected(&self, net_id: NetId, a: usize, b: usize) -> bool {
        match (
            self.pad_to_cluster.get(&(net_id, a)),
            self.pad_to_cluster.get(&(net_id, b)),
        ) {
            (Some(ca), Some(cb)) => ca == cb,
            _ => false,
        }
    }

    pub(crate) fn pad_connected_to_plane(
        &self,
        net_id: NetId,
        pad_id: usize,
        layer_idx: usize,
    ) -> bool {
        self.plane_connected.contains(&(net_id, pad_id, layer_idx))
    }
}

pub(crate) fn build_fixed_connectivity(board: &BoardIR) -> FixedConnectivity {
    let mut pad_to_cluster = HashMap::new();
    let mut plane_connected = HashSet::new();
    if board.fixed_segments.is_empty() && board.fixed_vias.is_empty() {
        return FixedConnectivity {
            pad_to_cluster,
            plane_connected,
        };
    }

    let tol_nm = 1_500.0f64;
    let mut segs_by_net: HashMap<NetId, Vec<&SegmentIR>> = HashMap::new();
    let mut vias_by_net: HashMap<NetId, Vec<&ViaIR>> = HashMap::new();
    for s in &board.fixed_segments {
        if s.net_id > 0 {
            segs_by_net.entry(s.net_id).or_default().push(s);
        }
    }
    for v in &board.fixed_vias {
        if v.net_id > 0 {
            vias_by_net.entry(v.net_id).or_default().push(v);
        }
    }

    for net in &board.nets {
        let n_segs = segs_by_net
            .get(&net.id)
            .map(|v| v.as_slice())
            .unwrap_or(&[]);
        let n_vias = vias_by_net
            .get(&net.id)
            .map(|v| v.as_slice())
            .unwrap_or(&[]);
        if n_segs.is_empty() && n_vias.is_empty() {
            continue;
        }
        let n_pads = net.pad_ids.len();
        let off_seg = n_pads;
        let off_via = n_pads + n_segs.len();
        let mut dsu = Dsu::new(n_pads + n_segs.len() + n_vias.len());

        // Pad <-> pad direct overlap (same net, shared copper layer)
        for i in 0..n_pads {
            let pa = &board.pads[net.pad_ids[i]];
            for j in (i + 1)..n_pads {
                let pb = &board.pads[net.pad_ids[j]];
                if (pa.layer_mask & pb.layer_mask) == 0 {
                    continue;
                }
                let reach = pa.bound_r_nm as f64 + pb.bound_r_nm as f64 + tol_nm;
                if (pa.x_nm.abs_diff(pb.x_nm) as f64) <= reach
                    && (pa.y_nm.abs_diff(pb.y_nm) as f64) <= reach
                    && pad_pad_touch(pa, pb, tol_nm)
                {
                    dsu.union(i, j);
                }
            }
        }
        // Pad <-> fixed segment
        for (pi, &pid) in net.pad_ids.iter().enumerate() {
            let pad = &board.pads[pid];
            for (si, s) in n_segs.iter().enumerate() {
                if (pad.layer_mask & (1u64 << s.layer_idx)) == 0 {
                    continue;
                }
                let d = dist_pt_seg(pad.x_nm, pad.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm);
                if d <= (pad.bound_r_nm + s.width_nm / 2) as f64 + tol_nm
                    && grid_core::geom::dist_seg_obb(
                        s.ax_nm,
                        s.ay_nm,
                        s.bx_nm,
                        s.by_nm,
                        pad.x_nm,
                        pad.y_nm,
                        pad.hx_nm,
                        pad.hy_nm,
                        pad.corner_r_nm,
                        pad.angle_deg,
                    ) <= (s.width_nm / 2) as f64 + tol_nm
                {
                    dsu.union(pi, off_seg + si);
                }
            }
            for (vi, v) in n_vias.iter().enumerate() {
                let max_l = v.bottom_layer.min(board.num_layers().saturating_sub(1));
                let shares_layer =
                    (v.top_layer..=max_l).any(|l| (pad.layer_mask & (1u64 << l)) != 0);
                if shares_layer
                    && pad_to_point_dist(pad, v.x_nm, v.y_nm) <= (v.diameter_nm / 2) as f64 + tol_nm
                {
                    dsu.union(pi, off_via + vi);
                }
            }
        }
        // Fixed segment <-> fixed segment (same layer)
        for i in 0..n_segs.len() {
            let a = n_segs[i];
            for (j, b) in n_segs.iter().enumerate().skip(i + 1) {
                let b = *b;
                if a.layer_idx != b.layer_idx {
                    continue;
                }
                if dist_seg_seg(
                    a.ax_nm, a.ay_nm, a.bx_nm, a.by_nm, b.ax_nm, b.ay_nm, b.bx_nm, b.by_nm,
                ) <= ((a.width_nm + b.width_nm) / 2) as f64 + tol_nm
                {
                    dsu.union(off_seg + i, off_seg + j);
                }
            }
        }
        // Fixed via <-> fixed segment (respecting via layer span!) & via <-> via
        for (vi, v) in n_vias.iter().enumerate() {
            let tl = v.top_layer.min(board.num_layers().saturating_sub(1));
            let bl = v.bottom_layer.min(board.num_layers().saturating_sub(1));
            for (si, s) in n_segs.iter().enumerate() {
                if s.layer_idx < tl || s.layer_idx > bl {
                    continue;
                }
                let d = dist_pt_seg(v.x_nm, v.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm);
                if d <= (v.diameter_nm / 2 + s.width_nm / 2) as f64 + tol_nm {
                    dsu.union(off_via + vi, off_seg + si);
                }
            }
            for (vj, o) in n_vias.iter().enumerate().skip(vi + 1) {
                let o = *o;
                let otl = o.top_layer.min(board.num_layers().saturating_sub(1));
                let obl = o.bottom_layer.min(board.num_layers().saturating_sub(1));
                if bl < otl || obl < tl {
                    continue;
                }
                let d = ((v.x_nm - o.x_nm) as f64).hypot((v.y_nm - o.y_nm) as f64);
                if d <= ((v.diameter_nm + o.diameter_nm) / 2) as f64 + tol_nm {
                    dsu.union(off_via + vi, off_via + vj);
                }
            }
        }

        // Record pad clusters and which inner plane layers each cluster already hits via a fixed via.
        let mut cluster_layers: HashMap<usize, HashSet<usize>> = HashMap::new();
        for (vi, v) in n_vias.iter().enumerate() {
            let root = dsu.find(off_via + vi);
            let tl = v.top_layer.max(1);
            let bl = v.bottom_layer.min(board.num_layers().saturating_sub(2));
            if tl <= bl {
                for l in tl..=bl {
                    if board.plane_owner_at(v.x_nm, v.y_nm, l) == net.id {
                        cluster_layers.entry(root).or_default().insert(l);
                    }
                }
            }
        }
        for (pi, &pid) in net.pad_ids.iter().enumerate() {
            let root = dsu.find(pi);
            pad_to_cluster.insert((net.id, pid), root);
            if let Some(ls) = cluster_layers.get(&root) {
                for &l in ls {
                    plane_connected.insert((net.id, pid, l));
                }
            }
        }
    }

    FixedConnectivity {
        pad_to_cluster,
        plane_connected,
    }
}

#[cfg(test)]
mod tests;
