use crate::types::Dsu;
use drc_check::DrcEngine;
use grid_core::geom::dist_pt_seg;
use grid_core::geom::dist_seg_seg;
use grid_core::geom::point_in_polygon;
use grid_core::pad_to_point_dist;
use grid_core::BoardIR;
use grid_core::NetId;
use grid_core::SegmentIR;
use grid_core::ViaIR;
/// Pad-component groups for one net over pads, planes, and active copper
/// (1.5 um / half-width tolerance, matching `build_fixed_connectivity`).
pub(crate) fn net_pad_components(
    board: &BoardIR,
    drc: &DrcEngine,
    net_id: NetId,
) -> Vec<Vec<usize>> {
    let net = board.net(net_id);
    let pad_ids = net.pad_ids.clone();
    let np = pad_ids.len();
    if np < 2 {
        return Vec::new();
    }
    let planes: Vec<usize> = board
        .planes
        .iter()
        .enumerate()
        .filter(|(_, p)| p.net_id == net_id)
        .map(|(i, _)| i)
        .collect();
    let segs: Vec<&SegmentIR> = drc
        .segs
        .iter()
        .flatten()
        .filter(|s| s.net_id == net_id)
        .collect();
    let vias: Vec<&ViaIR> = drc
        .vias
        .iter()
        .flatten()
        .filter(|v| v.net_id == net_id)
        .collect();
    let npl = planes.len();
    let ns = segs.len();
    let nv = vias.len();
    let off_pl = np;
    let off_seg = np + npl;
    let off_via = off_seg + ns;
    let mut dsu = Dsu::new(np + npl + ns + nv);
    let tol = 1_500.0f64;
    let nl = board.num_layers();
    // Pad <-> pad
    for i in 0..np {
        let pa = &board.pads[pad_ids[i]];
        for j in (i + 1)..np {
            let pb = &board.pads[pad_ids[j]];
            if (pa.layer_mask & pb.layer_mask) == 0 {
                continue;
            }
            if pad_to_point_dist(pa, pb.x_nm, pb.y_nm) - pb.bound_r_nm as f64 <= tol {
                dsu.union(i, j);
            }
        }
    }
    // Pad <-> plane / seg / via
    for (pi, &pid) in pad_ids.iter().enumerate() {
        let pad = &board.pads[pid];
        for (li, &pl) in planes.iter().enumerate() {
            let p = &board.planes[pl];
            if (pad.layer_mask & (1u64 << p.layer_idx)) != 0
                && point_in_polygon(pad.x_nm, pad.y_nm, &p.polygon_nm)
            {
                dsu.union(pi, off_pl + li);
            }
        }
        for (si, s) in segs.iter().enumerate() {
            if (pad.layer_mask & (1u64 << s.layer_idx)) == 0 {
                continue;
            }
            if dist_pt_seg(pad.x_nm, pad.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
                <= (pad.bound_r_nm + s.width_nm / 2) as f64 + tol
            {
                dsu.union(pi, off_seg + si);
            }
        }
        for (vi, v) in vias.iter().enumerate() {
            let lo = v.top_layer.min(nl.saturating_sub(1));
            let hi = v.bottom_layer.min(nl.saturating_sub(1));
            let shares = (lo..=hi).any(|l| (pad.layer_mask & (1u64 << l)) != 0);
            if shares && pad_to_point_dist(pad, v.x_nm, v.y_nm) <= (v.diameter_nm / 2) as f64 + tol
            {
                dsu.union(pi, off_via + vi);
            }
        }
    }
    // Seg <-> plane, seg <-> seg, seg <-> via
    for (si, s) in segs.iter().enumerate() {
        for (li, &pl) in planes.iter().enumerate() {
            let p = &board.planes[pl];
            if p.layer_idx != s.layer_idx {
                continue;
            }
            if point_in_polygon(s.ax_nm, s.ay_nm, &p.polygon_nm)
                || point_in_polygon(s.bx_nm, s.by_nm, &p.polygon_nm)
                || point_in_polygon(
                    (s.ax_nm + s.bx_nm) / 2,
                    (s.ay_nm + s.by_nm) / 2,
                    &p.polygon_nm,
                )
            {
                dsu.union(off_seg + si, off_pl + li);
            }
        }
        for (sj, o) in segs.iter().enumerate().skip(si + 1) {
            if o.layer_idx != s.layer_idx {
                continue;
            }
            let reach = ((s.width_nm + o.width_nm) / 2) as f64 + tol;
            let margin = reach as i64;
            if s.ax_nm.min(s.bx_nm) - margin > o.ax_nm.max(o.bx_nm)
                || o.ax_nm.min(o.bx_nm) - margin > s.ax_nm.max(s.bx_nm)
                || s.ay_nm.min(s.by_nm) - margin > o.ay_nm.max(o.by_nm)
                || o.ay_nm.min(o.by_nm) - margin > s.ay_nm.max(s.by_nm)
            {
                continue;
            }
            if dist_seg_seg(
                s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm, o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm,
            ) <= reach
            {
                dsu.union(off_seg + si, off_seg + sj);
            }
        }
        for (vi, v) in vias.iter().enumerate() {
            let lo = v.top_layer.min(v.bottom_layer);
            let hi = v.top_layer.max(v.bottom_layer);
            if s.layer_idx < lo || s.layer_idx > hi {
                continue;
            }
            if dist_pt_seg(v.x_nm, v.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
                <= (v.diameter_nm / 2 + s.width_nm / 2) as f64 + tol
            {
                dsu.union(off_seg + si, off_via + vi);
            }
        }
    }
    // Via <-> plane, via <-> via
    for (vi, v) in vias.iter().enumerate() {
        let lo = v.top_layer.min(v.bottom_layer);
        let hi = v.top_layer.max(v.bottom_layer);
        for (li, &pl) in planes.iter().enumerate() {
            let p = &board.planes[pl];
            if p.layer_idx >= lo
                && p.layer_idx <= hi
                && point_in_polygon(v.x_nm, v.y_nm, &p.polygon_nm)
            {
                dsu.union(off_via + vi, off_pl + li);
            }
        }
        for (vj, o) in vias.iter().enumerate().skip(vi + 1) {
            let olo = o.top_layer.min(o.bottom_layer);
            let ohi = o.top_layer.max(o.bottom_layer);
            if hi < olo || ohi < lo {
                continue;
            }
            let d = ((v.x_nm - o.x_nm) as f64).hypot((v.y_nm - o.y_nm) as f64);
            if d <= ((v.diameter_nm + o.diameter_nm) / 2) as f64 + tol {
                dsu.union(off_via + vi, off_via + vj);
            }
        }
    }
    let mut groups: Vec<Vec<usize>> = Vec::new();
    let mut roots: Vec<usize> = Vec::new();
    for (pi, &pid) in pad_ids.iter().enumerate() {
        let root = dsu.find(pi);
        match roots.iter().position(|&r| r == root) {
            Some(gi) => groups[gi].push(pid),
            None => {
                roots.push(root);
                groups.push(vec![pid]);
            }
        }
    }
    groups
}
