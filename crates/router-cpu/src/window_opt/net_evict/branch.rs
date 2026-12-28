use drc_check::DrcEngine;
use grid_core::{
    geom::{dist_pt_seg, dist_seg_seg, point_in_polygon},
    BoardIR, NetId, SegmentIR, ViaIR,
};
use std::collections::{BTreeSet, HashSet, VecDeque};

pub(super) const MAX_BRANCH_SEGS: usize = 24;
pub(super) const MAX_BRANCH_VIAS: usize = 8;

#[derive(Clone, Copy)]
enum BranchNode {
    Seg(usize),
    Via(usize),
}

fn segs_touch(a: &SegmentIR, b: &SegmentIR) -> bool {
    if a.layer_idx != b.layer_idx {
        return false;
    }
    let reach = ((a.width_nm + b.width_nm) / 4).max(2_000) as f64;
    let m = reach as i64;
    if a.ax_nm.min(a.bx_nm) - m > b.ax_nm.max(b.bx_nm)
        || b.ax_nm.min(b.bx_nm) - m > a.ax_nm.max(a.bx_nm)
        || a.ay_nm.min(a.by_nm) - m > b.ay_nm.max(b.by_nm)
        || b.ay_nm.min(b.by_nm) - m > a.ay_nm.max(a.by_nm)
    {
        return false;
    }
    dist_seg_seg(
        a.ax_nm, a.ay_nm, a.bx_nm, a.by_nm, b.ax_nm, b.ay_nm, b.bx_nm, b.by_nm,
    ) <= reach
}

fn seg_touches_via(s: &SegmentIR, v: &ViaIR) -> bool {
    let lo = v.top_layer.min(v.bottom_layer);
    let hi = v.top_layer.max(v.bottom_layer);
    (lo..=hi).contains(&s.layer_idx)
        && dist_pt_seg(v.x_nm, v.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
            <= (v.diameter_nm / 2 + 1_000) as f64
}

fn vias_touch(a: &ViaIR, b: &ViaIR) -> bool {
    let (alo, ahi) = (
        a.top_layer.min(a.bottom_layer),
        a.top_layer.max(a.bottom_layer),
    );
    let (blo, bhi) = (
        b.top_layer.min(b.bottom_layer),
        b.top_layer.max(b.bottom_layer),
    );
    ahi >= blo
        && bhi >= alo
        && ((a.x_nm - b.x_nm) as f64).hypot((a.y_nm - b.y_nm) as f64)
            <= ((a.diameter_nm + b.diameter_nm) / 2 + 1_000) as f64
}

pub(super) fn connected_mutable_branch(
    drc: &DrcEngine,
    blocker_net: NetId,
    seed_sids: &[usize],
    seed_vids: &HashSet<usize>,
) -> (Vec<usize>, Vec<usize>) {
    let all_sids: Vec<usize> = (drc.fixed_seg_count..drc.segs.len())
        .filter(|&sid| {
            drc.segs[sid]
                .as_ref()
                .is_some_and(|s| s.net_id == blocker_net)
        })
        .collect();
    let all_vids: Vec<usize> = (drc.fixed_via_count..drc.vias.len())
        .filter(|&vid| {
            drc.vias[vid]
                .as_ref()
                .is_some_and(|v| v.net_id == blocker_net)
        })
        .collect();
    let mut vis_s = BTreeSet::new();
    let mut vis_v = BTreeSet::new();
    let mut q = VecDeque::new();
    for &sid in seed_sids {
        if sid >= drc.fixed_seg_count
            && drc
                .segs
                .get(sid)
                .and_then(Option::as_ref)
                .is_some_and(|s| s.net_id == blocker_net)
            && vis_s.insert(sid)
        {
            q.push_back(BranchNode::Seg(sid));
        }
    }
    for &vid in seed_vids {
        if vid >= drc.fixed_via_count
            && drc
                .vias
                .get(vid)
                .and_then(Option::as_ref)
                .is_some_and(|v| v.net_id == blocker_net)
            && vis_v.insert(vid)
        {
            q.push_back(BranchNode::Via(vid));
        }
    }
    while let Some(node) = q.pop_front() {
        if vis_s.len() > MAX_BRANCH_SEGS || vis_v.len() > MAX_BRANCH_VIAS {
            break;
        }
        match node {
            BranchNode::Seg(sid) => {
                let Some(s) = drc.segs[sid].as_ref() else {
                    continue;
                };
                for &oid in &all_sids {
                    if !vis_s.contains(&oid)
                        && drc.segs[oid].as_ref().is_some_and(|o| segs_touch(s, o))
                        && vis_s.insert(oid)
                    {
                        q.push_back(BranchNode::Seg(oid));
                    }
                }
                for &vid in &all_vids {
                    if !vis_v.contains(&vid)
                        && drc.vias[vid]
                            .as_ref()
                            .is_some_and(|v| seg_touches_via(s, v))
                        && vis_v.insert(vid)
                    {
                        q.push_back(BranchNode::Via(vid));
                    }
                }
            }
            BranchNode::Via(vid) => {
                let Some(v) = drc.vias[vid].as_ref() else {
                    continue;
                };
                for &sid in &all_sids {
                    if !vis_s.contains(&sid)
                        && drc.segs[sid]
                            .as_ref()
                            .is_some_and(|s| seg_touches_via(s, v))
                        && vis_s.insert(sid)
                    {
                        q.push_back(BranchNode::Seg(sid));
                    }
                }
                for &oid in &all_vids {
                    if !vis_v.contains(&oid)
                        && drc.vias[oid].as_ref().is_some_and(|o| vias_touch(v, o))
                        && vis_v.insert(oid)
                    {
                        q.push_back(BranchNode::Via(oid));
                    }
                }
            }
        }
    }
    (vis_s.into_iter().collect(), vis_v.into_iter().collect())
}

pub(super) fn touched_inner_plane_nets(
    board: &BoardIR,
    segs_a: &[SegmentIR],
    segs_b: &[SegmentIR],
) -> BTreeSet<NetId> {
    let mut out = BTreeSet::new();
    for s in segs_a.iter().chain(segs_b.iter()) {
        let (mx, my) = ((s.ax_nm + s.bx_nm) / 2, (s.ay_nm + s.by_nm) / 2);
        for p in &board.planes {
            if p.is_inner
                && p.layer_idx == s.layer_idx
                && p.net_id != s.net_id
                && mx >= p.bbox_nm.0
                && mx <= p.bbox_nm.2
                && my >= p.bbox_nm.1
                && my <= p.bbox_nm.3
                && point_in_polygon(mx, my, &p.polygon_nm)
            {
                out.insert(p.net_id);
            }
        }
    }
    out
}
