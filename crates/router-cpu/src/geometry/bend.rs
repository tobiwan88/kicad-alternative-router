use grid_core::SegmentIR;

fn corner(a: (i64, i64), b: (i64, i64), axial_first: bool) -> (i64, i64) {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let d = dx.abs().min(dy.abs());
    let (sx, sy) = (d * dx.signum(), d * dy.signum());
    if axial_first {
        (b.0 - sx, b.1 - sy)
    } else {
        (a.0 + sx, a.1 + sy)
    }
}

pub(crate) fn split(s: SegmentIR, axial_first: bool) -> [SegmentIR; 2] {
    let (x, y) = corner((s.ax_nm, s.ay_nm), (s.bx_nm, s.by_nm), axial_first);
    [
        SegmentIR {
            bx_nm: x,
            by_nm: y,
            ..s.clone()
        },
        SegmentIR {
            ax_nm: x,
            ay_nm: y,
            ..s
        },
    ]
}
