use super::*;
use drc_check::DrcEngine;
use grid_core::contact::pad_seg_gap_nm;

pub(super) fn candidates(v: &ViaIR, causes: &[Copper], b: &BoardIR, max: i64) -> Vec<ViaIR> {
    let mut out = Vec::new();
    let original = Copper::Via(v.clone());
    for (dx, dy) in [
        (1, 0),
        (-1, 0),
        (0, 1),
        (0, -1),
        (1, 1),
        (1, -1),
        (-1, 1),
        (-1, -1),
    ] {
        let scale = (dx as f64).hypot(dy as f64);
        let mut hi = (max as f64 / scale).floor() as i64;
        let clear = |n: i64| {
            causes.iter().all(|c| {
                c.point_distance(v.x_nm + n * dx, v.y_nm + n * dy)
                    >= c.required(b, &original) as f64
            })
        };
        if hi <= 0 || !clear(hi) {
            continue;
        }
        let mut lo = 0;
        while hi - lo > 1 {
            let mid = lo + (hi - lo) / 2;
            if clear(mid) {
                hi = mid
            } else {
                lo = mid
            }
        }
        out.push((
            hi as f64 * scale,
            ViaIR {
                x_nm: v.x_nm + hi * dx,
                y_nm: v.y_nm + hi * dy,
                ..*v
            },
        ));
    }
    out.sort_by(|a, b| a.0.total_cmp(&b.0));
    out.into_iter().map(|(_, v)| v).collect()
}

pub(crate) fn attached(
    drc: &DrcEngine,
    v: &ViaIR,
) -> Result<Vec<(usize, SegmentIR, bool)>, ShoveFail> {
    let mut ends = Vec::new();
    let near = |x: i64, y: i64| ((x - v.x_nm) as f64).hypot((y - v.y_nm) as f64) <= 1000.0;
    for (id, slot) in drc.segs.iter().enumerate() {
        let Some(s) = slot else { continue };
        if s.net_id != v.net_id
            || !(v.top_layer.min(v.bottom_layer)..=v.top_layer.max(v.bottom_layer))
                .contains(&s.layer_idx)
        {
            continue;
        }
        let a = near(s.ax_nm, s.ay_nm);
        if !a && !near(s.bx_nm, s.by_nm) {
            continue;
        }
        if id < drc.fixed_seg_count {
            return Err(ShoveFail::Fixed);
        }
        ends.push((id, s.clone(), a));
    }
    Ok(ends)
}

pub(crate) fn follow(
    b: &BoardIR,
    s: &SegmentIR,
    a: bool,
    v: &ViaIR,
    axial_first: bool,
) -> Vec<SegmentIR> {
    let (mut x, mut y, ex, ey) = if a {
        (s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
    } else {
        (s.bx_nm, s.by_nm, s.ax_nm, s.ay_nm)
    };
    let point = SegmentIR {
        ax_nm: x,
        ay_nm: y,
        bx_nm: x,
        by_nm: y,
        ..*s
    };
    let anchored = b.pads.iter().any(|p| {
        p.net_id == s.net_id
            && p.layer_mask & (1 << s.layer_idx) != 0
            && pad_seg_gap_nm(p, &point) <= 1000.0
    });
    let mut out = Vec::new();
    if anchored {
        out.push(s.clone())
    } else {
        (x, y) = (ex, ey)
    }
    let stub = SegmentIR {
        ax_nm: v.x_nm,
        ay_nm: v.y_nm,
        bx_nm: x,
        by_nm: y,
        ..*s
    };
    out.extend(
        crate::geometry::bend::split(stub, axial_first)
            .into_iter()
            .filter(|s| (s.ax_nm, s.ay_nm) != (s.bx_nm, s.by_nm)),
    );
    out
}

// A pad partition cannot detect a dangling branch left by a displaced via.
pub(crate) fn untracked_contacts<'a>(
    d: &'a DrcEngine,
    v: &'a ViaIR,
    ends: &'a [(usize, SegmentIR, bool)],
) -> impl Iterator<Item = &'a SegmentIR> {
    d.segs.iter().enumerate().filter_map(move |(i, slot)| {
        let s = slot.as_ref()?;
        if s.net_id != v.net_id
            || !(v.top_layer.min(v.bottom_layer)..=v.top_layer.max(v.bottom_layer))
                .contains(&s.layer_idx)
            || gap_nm(v, s) > 1000.0
        {
            return None;
        }
        let retained = ends.iter().any(|(j, stub, a)| {
            // follow() retains the opposite endpoint, including its continuation.
            let fixed = if *a {
                (stub.bx_nm, stub.by_nm)
            } else {
                (stub.ax_nm, stub.ay_nm)
            };
            i == *j
                || (s.layer_idx == stub.layer_idx
                    && (fixed == (s.ax_nm, s.ay_nm) || fixed == (s.bx_nm, s.by_nm)))
        });
        (!retained).then_some(s)
    })
}

pub(crate) fn gap_nm(v: &ViaIR, s: &SegmentIR) -> f64 {
    grid_core::geom::dist_pt_seg(v.x_nm, v.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
        - (v.diameter_nm as f64 + s.width_nm as f64) / 2.0
}
