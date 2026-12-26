use super::*;

pub(super) fn push(
    s: &SegmentIR,
    causes: &[Copper],
    b: &BoardIR,
    max: i64,
) -> Result<Vec<SegmentIR>, ShoveFail> {
    let (dx, dy) = ((s.bx_nm - s.ax_nm) as f64, (s.by_nm - s.ay_nm) as f64);
    let len = dx.hypot(dy);
    if len == 0.0 {
        return Err(ShoveFail::Displacement);
    }
    let (nx, ny) = (-dy / len, dx / len);
    let mut shift: f64 = 0.0;
    for c in causes {
        let side: f64 = c
            .ends()
            .iter()
            .map(|&(x, y)| (x - s.ax_nm) as f64 * nx + (y - s.ay_nm) as f64 * ny)
            .sum();
        let delta = c.required(b, &Copper::Segment(s.clone())) as f64 - c.distance(s) + 1000.0;
        if delta > shift.abs() {
            shift = if side > 0.0 { -delta } else { delta };
        }
    }
    let (x, y) = ((shift * nx).round() as i64, (shift * ny).round() as i64);
    if (x as f64).hypot(y as f64) > max as f64 {
        return Err(ShoveFail::Displacement);
    }
    // Trim the translated span by one offset at each end for 45-degree joins.
    let (tx, ty) = if len > 2.0 * shift.abs() {
        (
            (dx / len * shift.abs()).round() as i64,
            (dy / len * shift.abs()).round() as i64,
        )
    } else {
        (0, 0)
    };
    let mid = SegmentIR {
        ax_nm: s.ax_nm + x + tx,
        ay_nm: s.ay_nm + y + ty,
        bx_nm: s.bx_nm + x - tx,
        by_nm: s.by_nm + y - ty,
        ..*s
    };
    Ok(vec![
        SegmentIR {
            bx_nm: mid.ax_nm,
            by_nm: mid.ay_nm,
            ..*s
        },
        mid.clone(),
        SegmentIR {
            ax_nm: mid.bx_nm,
            ay_nm: mid.by_nm,
            ..*s
        },
    ])
}
