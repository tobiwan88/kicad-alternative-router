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

pub(super) fn attached(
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

pub(super) fn follow(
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
    let (dx, dy) = (x - v.x_nm, y - v.y_nm);
    let d = dx.abs().min(dy.abs());
    let (sx, sy) = (d * dx.signum(), d * dy.signum());
    let (mx, my) = if axial_first {
        (x - sx, y - sy)
    } else {
        (v.x_nm + sx, v.y_nm + sy)
    };
    if (mx, my) != (v.x_nm, v.y_nm) {
        out.push(SegmentIR {
            ax_nm: v.x_nm,
            ay_nm: v.y_nm,
            bx_nm: mx,
            by_nm: my,
            ..*s
        })
    }
    if (mx, my) != (x, y) {
        out.push(SegmentIR {
            ax_nm: mx,
            ay_nm: my,
            bx_nm: x,
            by_nm: y,
            ..*s
        })
    }
    out
}
