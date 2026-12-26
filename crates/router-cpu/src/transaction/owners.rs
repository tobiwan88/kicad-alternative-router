use crate::transaction::CopperState;
use drc_check::DrcEngine;
use grid_core::SegmentIR;
use grid_core::ViaIR;

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum OwnerSet {
    Tasks(Vec<usize>),
    Static,
}

pub(crate) fn owners_of(
    drc: &mut DrcEngine,
    st: &CopperState,
    segs: &[SegmentIR],
    vias: &[ViaIR],
) -> OwnerSet {
    let mut out: Vec<usize> = Vec::new();

    fn push_owner(out: &mut Vec<usize>, tid: usize) {
        if !out.contains(&tid) {
            out.push(tid);
        }
    }

    for s in segs {
        for (bs, bv, _kind) in drc.find_all_segment_conflicts(s, None) {
            match (bs, bv) {
                (Some(sid), _) => {
                    if sid < drc.fixed_seg_count {
                        return OwnerSet::Static;
                    }
                    match st.seg_to_task.get(sid) {
                        Some(&tid) if tid != usize::MAX => push_owner(&mut out, tid),
                        _ => return OwnerSet::Static,
                    }
                }
                (None, Some(vid)) => {
                    if vid < drc.fixed_via_count {
                        return OwnerSet::Static;
                    }
                    match st.via_owners.get(vid) {
                        Some(owners) if !owners.is_empty() => {
                            for &tid in owners {
                                push_owner(&mut out, tid);
                            }
                        }
                        _ => return OwnerSet::Static,
                    }
                }
                (None, None) => return OwnerSet::Static,
            }
        }
    }
    for v in vias {
        for (bs, bv, _kind) in drc.find_all_via_conflicts(v, None) {
            match (bs, bv) {
                (Some(sid), _) => {
                    if sid < drc.fixed_seg_count {
                        return OwnerSet::Static;
                    }
                    match st.seg_to_task.get(sid) {
                        Some(&tid) if tid != usize::MAX => push_owner(&mut out, tid),
                        _ => return OwnerSet::Static,
                    }
                }
                (None, Some(vid)) => {
                    if vid < drc.fixed_via_count {
                        return OwnerSet::Static;
                    }
                    match st.via_owners.get(vid) {
                        Some(owners) if !owners.is_empty() => {
                            for &tid in owners {
                                push_owner(&mut out, tid);
                            }
                        }
                        _ => return OwnerSet::Static,
                    }
                }
                (None, None) => return OwnerSet::Static,
            }
        }
    }
    out.sort_unstable();
    out.dedup();
    OwnerSet::Tasks(out)
}
