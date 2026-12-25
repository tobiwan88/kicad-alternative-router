//! Exact integer-nanometer 2D geometric primitives used by both grid generation and DRC.

/// Squared Euclidean distance between two points (in nm², using `i128` to avoid overflow).
#[inline]
pub fn dist_sq_pt_pt(ax: i64, ay: i64, bx: i64, by: i64) -> i128 {
    let dx = (bx - ax) as i128;
    let dy = (by - ay) as i128;
    dx * dx + dy * dy
}

/// Squared distance from point `(px, py)` to line segment `(ax, ay)-(bx, by)`.
#[inline]
pub fn dist_sq_pt_seg(px: i64, py: i64, ax: i64, ay: i64, bx: i64, by: i64) -> f64 {
    let abx = (bx - ax) as f64;
    let aby = (by - ay) as f64;
    let apx = (px - ax) as f64;
    let apy = (py - ay) as f64;
    let len2 = abx * abx + aby * aby;
    if len2 <= 0.0 {
        return apx * apx + apy * apy;
    }
    let t = ((apx * abx + apy * aby) / len2).clamp(0.0, 1.0);
    let dx = apx - t * abx;
    let dy = apy - t * aby;
    dx * dx + dy * dy
}

#[inline]
pub fn dist_pt_seg(px: i64, py: i64, ax: i64, ay: i64, bx: i64, by: i64) -> f64 {
    dist_sq_pt_seg(px, py, ax, ay, bx, by).sqrt()
}

/// Exact orientation test `(b - a) x (c - a)` in `i128`.
#[inline]
fn orient(ax: i64, ay: i64, bx: i64, by: i64, cx: i64, cy: i64) -> i128 {
    (bx - ax) as i128 * (cy - ay) as i128 - (by - ay) as i128 * (cx - ax) as i128
}

#[inline]
fn on_segment(ax: i64, ay: i64, bx: i64, by: i64, px: i64, py: i64) -> bool {
    px >= ax.min(bx) && px <= ax.max(bx) && py >= ay.min(by) && py <= ay.max(by)
}

/// Returns true if closed segments AB and CD intersect.
#[allow(clippy::too_many_arguments)]
pub fn segments_intersect(
    ax: i64,
    ay: i64,
    bx: i64,
    by: i64,
    cx: i64,
    cy: i64,
    dx: i64,
    dy: i64,
) -> bool {
    let o1 = orient(ax, ay, bx, by, cx, cy);
    let o2 = orient(ax, ay, bx, by, dx, dy);
    let o3 = orient(cx, cy, dx, dy, ax, ay);
    let o4 = orient(cx, cy, dx, dy, bx, by);

    if (o1 > 0 && o2 < 0 || o1 < 0 && o2 > 0) && (o3 > 0 && o4 < 0 || o3 < 0 && o4 > 0) {
        return true;
    }
    if o1 == 0 && on_segment(ax, ay, bx, by, cx, cy) {
        return true;
    }
    if o2 == 0 && on_segment(ax, ay, bx, by, dx, dy) {
        return true;
    }
    if o3 == 0 && on_segment(cx, cy, dx, dy, ax, ay) {
        return true;
    }
    if o4 == 0 && on_segment(cx, cy, dx, dy, bx, by) {
        return true;
    }
    false
}

/// Minimum Euclidean distance (nm) between closed segments AB and CD.
#[allow(clippy::too_many_arguments)]
pub fn dist_seg_seg(ax: i64, ay: i64, bx: i64, by: i64, cx: i64, cy: i64, dx: i64, dy: i64) -> f64 {
    if segments_intersect(ax, ay, bx, by, cx, cy, dx, dy) {
        return 0.0;
    }
    let d1 = dist_sq_pt_seg(ax, ay, cx, cy, dx, dy);
    let d2 = dist_sq_pt_seg(bx, by, cx, cy, dx, dy);
    let d3 = dist_sq_pt_seg(cx, cy, ax, ay, bx, by);
    let d4 = dist_sq_pt_seg(dx, dy, ax, ay, bx, by);
    d1.min(d2).min(d3).min(d4).sqrt()
}

/// Even-odd ray-casting point-in-polygon test.
pub fn point_in_polygon(px: i64, py: i64, poly: &[(i64, i64)]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    let pxf = px as f64;
    let pyf = py as f64;
    for i in 0..n {
        let (xi, yi) = (poly[i].0 as f64, poly[i].1 as f64);
        let (xj, yj) = (poly[j].0 as f64, poly[j].1 as f64);
        let intersects =
            ((yi > pyf) != (yj > pyf)) && (pxf < (xj - xi) * (pyf - yi) / (yj - yi) + xi);
        if intersects {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// Minimum distance from point to any edge of a closed polygon.
pub fn dist_pt_polygon_boundary(px: i64, py: i64, poly: &[(i64, i64)]) -> f64 {
    let n = poly.len();
    if n < 2 {
        return f64::INFINITY;
    }
    let mut best = f64::INFINITY;
    for i in 0..n {
        let (ax, ay) = poly[i];
        let (bx, by) = poly[(i + 1) % n];
        best = best.min(dist_sq_pt_seg(px, py, ax, ay, bx, by));
    }
    best.sqrt()
}

/// Minimum distance from point `(px, py)` to a closed polygon (0.0 if inside).
pub fn dist_pt_polygon(px: i64, py: i64, poly: &[(i64, i64)]) -> f64 {
    if point_in_polygon(px, py, poly) {
        return 0.0;
    }
    dist_pt_polygon_boundary(px, py, poly)
}

/// Minimum distance from segment AB to an axis-aligned-then-rotated rectangle (OBB).
/// Center `(cx, cy)`, half-extents `(hx, hy)`, rotation `angle_rad` (CCW in standard math, i.e., x-right y-down screen angle).
#[allow(clippy::too_many_arguments)]
pub fn dist_seg_obb(
    ax: i64,
    ay: i64,
    bx: i64,
    by: i64,
    cx: i64,
    cy: i64,
    hx: i64,
    hy: i64,
    corner_r: i64,
    angle_deg: f64,
) -> f64 {
    // Rotate segment endpoints into OBB local frame.
    // KiCad `GetOrientationDegrees()` is CCW in screen y-up = clockwise in y-down, so inverse rotates by +angle_deg in y-down.
    let rad = angle_deg.to_radians();
    let (s, c) = rad.sin_cos();
    let to_local = |px: i64, py: i64| -> (f64, f64) {
        let dx = (px - cx) as f64;
        let dy = (py - cy) as f64;
        (dx * c - dy * s, dx * s + dy * c)
    };
    let (la_x, la_y) = to_local(ax, ay);
    let (lb_x, lb_y) = to_local(bx, by);

    let r = corner_r.min(hx).min(hy).max(0) as f64;
    let ihx = (hx as f64 - r).max(0.0);
    let ihy = (hy as f64 - r).max(0.0);

    // Distance to inner AABB [-ihx, ihx] x [-ihy, ihy], then subtract r (clamped to 0).
    let d_inner = dist_seg_aabb_f64(la_x, la_y, lb_x, lb_y, -ihx, -ihy, ihx, ihy);
    (d_inner - r).max(0.0)
}

#[allow(clippy::too_many_arguments)]
pub fn dist_pt_obb(
    px: i64,
    py: i64,
    cx: i64,
    cy: i64,
    hx: i64,
    hy: i64,
    corner_r: i64,
    angle_deg: f64,
) -> f64 {
    dist_seg_obb(px, py, px, py, cx, cy, hx, hy, corner_r, angle_deg)
}

/// Minimum distance between segment AB and AABB `[x0,x1] x [y0,y1]` in f64.
#[allow(clippy::too_many_arguments)]
fn dist_seg_aabb_f64(
    ax: f64,
    ay: f64,
    bx: f64,
    by: f64,
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
) -> f64 {
    // Check if either endpoint inside
    if (ax >= x0 && ax <= x1 && ay >= y0 && ay <= y1)
        || (bx >= x0 && bx <= x1 && by >= y0 && by <= y1)
    {
        return 0.0;
    }
    // Check intersection with AABB via slab method
    let dx = bx - ax;
    let dy = by - ay;
    let mut tmin = 0.0f64;
    let mut tmax = 1.0f64;
    if dx.abs() < 1e-12 {
        if ax < x0 || ax > x1 {
            tmin = 2.0;
        }
    } else {
        let mut t1 = (x0 - ax) / dx;
        let mut t2 = (x1 - ax) / dx;
        if t1 > t2 {
            std::mem::swap(&mut t1, &mut t2);
        }
        tmin = tmin.max(t1);
        tmax = tmax.min(t2);
    }
    if dy.abs() < 1e-12 {
        if ay < y0 || ay > y1 {
            tmin = 2.0;
        }
    } else {
        let mut t1 = (y0 - ay) / dy;
        let mut t2 = (y1 - ay) / dy;
        if t1 > t2 {
            std::mem::swap(&mut t1, &mut t2);
        }
        tmin = tmin.max(t1);
        tmax = tmax.min(t2);
    }
    if tmin <= tmax {
        return 0.0;
    }
    // Otherwise min distance to the 4 edges
    let corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)];
    let mut best = f64::INFINITY;
    for i in 0..4 {
        let (c0x, c0y) = corners[i];
        let (c1x, c1y) = corners[(i + 1) % 4];
        best = best.min(dist_seg_seg_f64(ax, ay, bx, by, c0x, c0y, c1x, c1y));
    }
    best
}

fn dist_pt_seg_f64(px: f64, py: f64, ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
    let abx = bx - ax;
    let aby = by - ay;
    let apx = px - ax;
    let apy = py - ay;
    let len2 = abx * abx + aby * aby;
    if len2 <= 1e-12 {
        return (apx * apx + apy * apy).sqrt();
    }
    let t = ((apx * abx + apy * aby) / len2).clamp(0.0, 1.0);
    let dx = apx - t * abx;
    let dy = apy - t * aby;
    (dx * dx + dy * dy).sqrt()
}

#[allow(clippy::too_many_arguments)]
fn dist_seg_seg_f64(ax: f64, ay: f64, bx: f64, by: f64, cx: f64, cy: f64, dx: f64, dy: f64) -> f64 {
    let orient = |p1x: f64, p1y: f64, p2x: f64, p2y: f64, p3x: f64, p3y: f64| -> f64 {
        (p2x - p1x) * (p3y - p1y) - (p2y - p1y) * (p3x - p1x)
    };
    let o1 = orient(ax, ay, bx, by, cx, cy);
    let o2 = orient(ax, ay, bx, by, dx, dy);
    let o3 = orient(cx, cy, dx, dy, ax, ay);
    let o4 = orient(cx, cy, dx, dy, bx, by);
    if (o1 > 0.0 && o2 < 0.0 || o1 < 0.0 && o2 > 0.0)
        && (o3 > 0.0 && o4 < 0.0 || o3 < 0.0 && o4 > 0.0)
    {
        return 0.0;
    }
    dist_pt_seg_f64(ax, ay, cx, cy, dx, dy)
        .min(dist_pt_seg_f64(bx, by, cx, cy, dx, dy))
        .min(dist_pt_seg_f64(cx, cy, ax, ay, bx, by))
        .min(dist_pt_seg_f64(dx, dy, ax, ay, bx, by))
}

/// Minimum distance from segment AB to a closed polygon boundary (0 if either endpoint is inside or crosses).
pub fn dist_seg_polygon(ax: i64, ay: i64, bx: i64, by: i64, poly: &[(i64, i64)]) -> f64 {
    if point_in_polygon(ax, ay, poly) || point_in_polygon(bx, by, poly) {
        return 0.0;
    }
    let n = poly.len();
    let mut best = f64::INFINITY;
    for i in 0..n {
        let (cx, cy) = poly[i];
        let (dx, dy) = poly[(i + 1) % n];
        let d = dist_seg_seg(ax, ay, bx, by, cx, cy, dx, dy);
        if d == 0.0 {
            return 0.0;
        }
        best = best.min(d);
    }
    best
}

/// Compute axis-aligned bounding box of a polygon.
pub fn polygon_bbox(poly: &[(i64, i64)]) -> (i64, i64, i64, i64) {
    let mut x0 = i64::MAX;
    let mut y0 = i64::MAX;
    let mut x1 = i64::MIN;
    let mut y1 = i64::MIN;
    for &(x, y) in poly {
        x0 = x0.min(x);
        y0 = y0.min(y);
        x1 = x1.max(x);
        y1 = y1.max(y);
    }
    (x0, y0, x1, y1)
}

/// Even-odd test for a polygon with interior cutout holes.
pub fn point_in_polygon_with_holes(
    px: i64,
    py: i64,
    outer: &[(i64, i64)],
    holes: &[Vec<(i64, i64)>],
) -> bool {
    point_in_polygon(px, py, outer) && !holes.iter().any(|h| point_in_polygon(px, py, h))
}

/// Minimum distance from point `(px, py)` to a polygon with holes (0.0 if in solid region).
pub fn dist_pt_polygon_with_holes(
    px: i64,
    py: i64,
    outer: &[(i64, i64)],
    holes: &[Vec<(i64, i64)>],
) -> f64 {
    if holes.is_empty() {
        return dist_pt_polygon(px, py, outer);
    }
    if point_in_polygon_with_holes(px, py, outer, holes) {
        return 0.0;
    }
    let mut best = dist_pt_polygon_boundary(px, py, outer);
    for h in holes {
        best = best.min(dist_pt_polygon_boundary(px, py, h));
    }
    best
}

/// Minimum distance from segment AB to a polygon with holes (0.0 if inside solid region or crossing).
pub fn dist_seg_polygon_with_holes(
    ax: i64,
    ay: i64,
    bx: i64,
    by: i64,
    outer: &[(i64, i64)],
    holes: &[Vec<(i64, i64)>],
) -> f64 {
    if holes.is_empty() {
        return dist_seg_polygon(ax, ay, bx, by, outer);
    }
    let mid = ((ax + bx) / 2, (ay + by) / 2);
    if point_in_polygon_with_holes(ax, ay, outer, holes)
        || point_in_polygon_with_holes(bx, by, outer, holes)
        || point_in_polygon_with_holes(mid.0, mid.1, outer, holes)
    {
        return 0.0;
    }
    let mut best = f64::INFINITY;
    for ring in std::iter::once(outer).chain(holes.iter().map(Vec::as_slice)) {
        let n = ring.len();
        if n < 2 {
            continue;
        }
        for i in 0..n {
            let (cx, cy) = ring[i];
            let (dx, dy) = ring[(i + 1) % n];
            let d = dist_seg_seg(ax, ay, bx, by, cx, cy, dx, dy);
            if d == 0.0 {
                return 0.0;
            }
            best = best.min(d);
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn polygon_with_hole_keeps_interior_clear_and_blocks_rim() {
        let outer = vec![
            (0, 0),
            (10_000_000, 0),
            (10_000_000, 10_000_000),
            (0, 10_000_000),
        ];
        let holes = vec![vec![
            (1_000_000, 1_000_000),
            (9_000_000, 1_000_000),
            (9_000_000, 9_000_000),
            (1_000_000, 9_000_000),
        ]];
        assert!(!point_in_polygon_with_holes(
            5_000_000, 5_000_000, &outer, &holes
        ));
        assert!(point_in_polygon_with_holes(
            500_000, 5_000_000, &outer, &holes
        ));
        assert!(
            (dist_pt_polygon_with_holes(5_000_000, 5_000_000, &outer, &holes) - 4_000_000.0).abs()
                < 1.0
        );
        assert_eq!(
            dist_pt_polygon_with_holes(500_000, 5_000_000, &outer, &holes),
            0.0
        );
        let d_in =
            dist_seg_polygon_with_holes(3_000_000, 5_000_000, 7_000_000, 5_000_000, &outer, &holes);
        assert!((d_in - 2_000_000.0).abs() < 1.0, "d_in={d_in}");
        assert_eq!(
            dist_seg_polygon_with_holes(500_000, 5_000_000, 5_000_000, 5_000_000, &outer, &holes),
            0.0
        );
        assert_eq!(
            dist_seg_polygon_with_holes(500_000, 500_000, 500_000, 9_500_000, &outer, &holes),
            0.0
        );
    }
}
