use super::access::seg_len_nm;
use super::Candidate;
use crate::post::is_via_in_smd_pad;
use drc_check::DrcEngine;
use grid_core::{BoardIR, PadIR, SegmentIR};

/// A through via on the staggered opposite face can close every axial
/// exit. Turn at the end of the contact, never between adjacent contacts.
pub(super) fn append(
    board: &BoardIR,
    drc: &mut DrcEngine,
    pad: &PadIR,
    sites: &mut Vec<Candidate>,
) {
    let Some(first) = sites.first() else {
        return;
    };
    let v = &first.geom.via;
    let (dx, dy) = (v.x_nm - pad.x_nm, v.y_nm - pad.y_nm);
    if dx != 0 && dy != 0 {
        return;
    }
    let (ux, uy) = (dx.signum(), dy.signum());
    if sites.iter().any(|c| {
        let v = &c.geom.via;
        (v.x_nm - pad.x_nm).signum() != ux || (v.y_nm - pad.y_nm).signum() != uy
    }) {
        return;
    }
    let edge = pad.hx_nm.max(pad.hy_nm);
    let reach = dx.abs() + dy.abs() - edge;
    if reach <= 0 {
        return;
    }
    let origin = (pad.x_nm, pad.y_nm);
    let end = (origin.0 + ux * edge, origin.1 + uy * edge);
    let template = first.geom.clone();
    for sign in [-1, 1] {
        let mut geom = template.clone();
        let knee = (
            end.0 + (ux - sign * uy) * reach,
            end.1 + (uy + sign * ux) * reach,
        );
        let at = (knee.0 + ux * reach, knee.1 + uy * reach);
        if [end.0, end.1, knee.0, knee.1, at.0, at.1]
            .iter()
            .any(|v| v % 100 != 0)
        {
            continue;
        }
        let via = &mut geom.via;
        (via.x_nm, via.y_nm) = at;
        if !drc.is_via_legal(via, None) || is_via_in_smd_pad(board, at.0, at.1, via.diameter_nm) {
            continue;
        }
        geom.segs = [origin, end, knee, at]
            .windows(2)
            .map(|p| SegmentIR {
                ax_nm: p[0].0,
                ay_nm: p[0].1,
                bx_nm: p[1].0,
                by_nm: p[1].1,
                ..template.segs[0]
            })
            .collect();
        if geom.segs.iter().all(|s| drc.is_segment_legal(s, None)) {
            sites.push(Candidate {
                cost: geom.segs.iter().map(seg_len_nm).sum::<i64>() as u32,
                geom,
                #[cfg(test)]
                quadrant: super::candidates::quadrant(at.0 - origin.0, at.1 - origin.1),
            });
        }
    }
    sites.sort_by_key(|c| c.cost);
}
