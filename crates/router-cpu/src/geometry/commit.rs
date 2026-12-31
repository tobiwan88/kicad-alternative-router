use drc_check::DrcEngine;
use grid_core::SegmentIR;
use grid_core::ViaIR;
pub(crate) fn record_owner(
    seg_to_task: &mut Vec<usize>,
    via_owners: &mut Vec<Vec<usize>>,
    seg_ids: &[usize],
    via_ids: &[usize],
    tid: usize,
) {
    for &sid in seg_ids {
        if sid >= seg_to_task.len() {
            seg_to_task.resize(sid + 1, usize::MAX);
        }
        seg_to_task[sid] = tid;
    }
    for &vid in via_ids {
        if vid >= via_owners.len() {
            via_owners.resize(vid + 1, Vec::new());
        }
        if !via_owners[vid].contains(&tid) {
            via_owners[vid].push(tid);
        }
    }
}

/// Remove one task's copper. Segments are single-owned and always removed
/// (mutable only). Vias are reference-counted: the physical via is removed
/// only when its last owner is removed (and it is not a fixed via).
pub(crate) fn remove_task_copper(
    drc: &mut DrcEngine,
    seg_to_task: &mut [usize],
    via_owners: &mut [Vec<usize>],
    seg_ids: &[usize],
    via_ids: &[usize],
    tid: usize,
) {
    for &sid in seg_ids {
        if sid >= drc.fixed_seg_count {
            drc.remove_segment(sid);
            if sid < seg_to_task.len() {
                seg_to_task[sid] = usize::MAX;
            }
        }
    }
    for &vid in via_ids {
        if vid < via_owners.len() {
            via_owners[vid].retain(|&o| o != tid);
        }
        if vid >= drc.fixed_via_count {
            let empty = via_owners.get(vid).is_none_or(|o| o.is_empty());
            if empty {
                drc.remove_via(vid);
            }
        }
    }
}

pub(crate) fn try_commit_geometry(drc: &mut DrcEngine, segs: &[SegmentIR], vias: &[ViaIR]) -> bool {
    for s in segs {
        if !drc.is_segment_legal(s, None) {
            return false;
        }
    }
    for (i, v) in vias.iter().enumerate() {
        if !drc.is_via_legal(v, None) {
            return false;
        }
        // Check candidate-to-candidate drill spacing, copper clearance, and hole clearance.
        for o in &vias[(i + 1)..] {
            let dc = ((v.x_nm - o.x_nm) as f64).hypot((v.y_nm - o.y_nm) as f64);
            let same_net = v.net_id == o.net_id && v.net_id != 0;
            if same_net && dc <= 1_000.0 {
                continue;
            }
            if v.drill_nm > 0 && o.drill_nm > 0 {
                let hh =
                    v.drill_nm / 2 + o.drill_nm / 2 + drc.board.via_via_hole_to_hole_nm(same_net);
                if dc < hh as f64 - 0.5 {
                    return false;
                }
            }
            if same_net {
                continue;
            }
            let vr = v.diameter_nm / 2;
            let o_vr = o.diameter_nm / 2;
            let clr = drc.board.via_via_clearance_nm(v.net_id, o.net_id);
            if dc < (vr + o_vr + clr) as f64 - 0.5 {
                return false;
            }
            let has_inner = drc.board.vias_share_inner_layer(v, o);
            let hc_clr = drc
                .board
                .via_via_hole_clearance_nm(v.net_id, o.net_id, has_inner);
            let hc =
                grid_core::via_pair_hole_reach_nm(vr, v.drill_nm / 2, o_vr, o.drill_nm / 2, hc_clr);
            if hc > 0 && dc < hc as f64 - 0.5 {
                return false;
            }
        }
    }
    true
}

pub(crate) fn commit_geometry(
    drc: &mut DrcEngine,
    segs: &[SegmentIR],
    vias: &[ViaIR],
) -> (Vec<usize>, Vec<usize>) {
    let mut sids = Vec::with_capacity(segs.len());
    let mut vids = Vec::with_capacity(vias.len());
    for s in segs {
        sids.push(drc.add_segment(s.clone()));
    }
    for v in vias {
        // Share an existing coincident same-net via (<= 1 um): return its id
        // so ownership is reference-counted instead of skipping/duplicating.
        let existing = drc.vias.iter().position(|o| {
            o.as_ref().is_some_and(|o| {
                o.net_id == v.net_id
                    && ((o.x_nm - v.x_nm) as f64).hypot((o.y_nm - v.y_nm) as f64) <= 1_000.0
            })
        });
        match existing {
            Some(vid) => vids.push(vid),
            None => vids.push(drc.add_via(v.clone())),
        }
    }
    (sids, vids)
}

#[cfg(test)]
#[path = "commit_tests.rs"]
mod tests;
