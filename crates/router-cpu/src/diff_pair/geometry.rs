use super::*;
pub(super) fn simplify_collinear_grid(
    path: &[(usize, usize, usize)],
) -> Vec<(usize, usize, usize)> {
    if path.len() <= 2 {
        return path.to_vec();
    }
    let mut out = Vec::with_capacity(path.len());
    out.push(path[0]);
    for i in 1..(path.len() - 1) {
        let a = *out.last().unwrap();
        let b = path[i];
        let c = path[i + 1];
        if a.2 == b.2 && b.2 == c.2 {
            let d1x = b.0 as isize - a.0 as isize;
            let d1y = b.1 as isize - a.1 as isize;
            let d2x = c.0 as isize - b.0 as isize;
            let d2y = c.1 as isize - b.1 as isize;
            if d1x * d2y == d1y * d2x {
                continue;
            }
        }
        out.push(b);
    }
    out.push(*path.last().unwrap());
    out
}

pub(super) fn offset_polyline_leg(
    pts: &[(f64, f64)],
    signed_offset: f64,
    max_miter: f64,
) -> Vec<(i64, i64)> {
    let n = pts.len();
    if n < 2 {
        return Vec::new();
    }
    let mut dirs = Vec::with_capacity(n - 1);
    let mut norms = Vec::with_capacity(n - 1);
    for w in pts.windows(2) {
        let dx = w[1].0 - w[0].0;
        let dy = w[1].1 - w[0].1;
        let len = dx.hypot(dy).max(1.0);
        let ux = dx / len;
        let uy = dy / len;
        dirs.push((ux, uy));
        norms.push((-uy, ux)); // left-hand unit normal
    }

    let mut out = Vec::with_capacity(n);
    out.push((
        (pts[0].0 + norms[0].0 * signed_offset).round() as i64,
        (pts[0].1 + norms[0].1 * signed_offset).round() as i64,
    ));
    for i in 1..(n - 1) {
        let n1 = norms[i - 1];
        let n2 = norms[i];
        let mx = n1.0 + n2.0;
        let my = n1.1 + n2.1;
        let mlen = mx.hypot(my);
        if mlen < 1e-4 {
            out.push((
                (pts[i].0 + n2.0 * signed_offset).round() as i64,
                (pts[i].1 + n2.1 * signed_offset).round() as i64,
            ));
        } else {
            let bx = mx / mlen;
            let by = my / mlen;
            let denom = (bx * n1.0 + by * n1.1).abs().max(0.35);
            let scale = (signed_offset / denom).clamp(-max_miter, max_miter);
            out.push((
                (pts[i].0 + bx * scale).round() as i64,
                (pts[i].1 + by * scale).round() as i64,
            ));
        }
    }
    let last_n = norms[n - 2];
    out.push((
        (pts[n - 1].0 + last_n.0 * signed_offset).round() as i64,
        (pts[n - 1].1 + last_n.1 * signed_offset).round() as i64,
    ));
    out
}

/// Check pad-to-pad electrical connectivity of one generated leg `(segs, vias)`.
pub(super) fn leg_connects_pads(
    segs: &[SegmentIR],
    vias: &[ViaIR],
    src_pad: &PadIR,
    dst_pad: &PadIR,
) -> bool {
    let n_s = segs.len();
    let n_v = vias.len();
    let total = 2 + n_s + n_v;
    let mut parent: Vec<usize> = (0..total).collect();
    fn find(p: &mut [usize], mut x: usize) -> usize {
        while p[x] != x {
            p[x] = p[p[x]];
            x = p[x];
        }
        x
    }
    fn unite(p: &mut [usize], a: usize, b: usize) {
        let ra = find(p, a);
        let rb = find(p, b);
        if ra != rb {
            p[ra] = rb;
        }
    }
    let tol = 2_000.0f64;
    let pad_pt_touch = |pad: &PadIR, layer: usize, x: i64, y: i64, r: i64| -> bool {
        if (pad.layer_mask & (1u64 << layer)) == 0 {
            return false;
        }
        grid_core::geom::dist_pt_obb(
            x,
            y,
            pad.x_nm,
            pad.y_nm,
            pad.hx_nm,
            pad.hy_nm,
            pad.corner_r_nm,
            pad.angle_deg,
        ) <= r as f64 + tol
    };
    for (pi, pad) in [src_pad, dst_pad].iter().enumerate() {
        for (si, s) in segs.iter().enumerate() {
            if pad_pt_touch(pad, s.layer_idx, s.ax_nm, s.ay_nm, s.width_nm / 2)
                || pad_pt_touch(pad, s.layer_idx, s.bx_nm, s.by_nm, s.width_nm / 2)
            {
                unite(&mut parent, pi, 2 + si);
            }
        }
        for (vi, v) in vias.iter().enumerate() {
            let max_l = v.bottom_layer.min(63);
            if (v.top_layer..=max_l).any(|l| (pad.layer_mask & (1u64 << l)) != 0) {
                let d = ((v.x_nm - pad.x_nm) as f64).hypot((v.y_nm - pad.y_nm) as f64);
                if d <= (pad.bound_r_nm + v.diameter_nm / 2) as f64 + tol {
                    unite(&mut parent, pi, 2 + n_s + vi);
                }
            }
        }
    }
    for i in 0..n_s {
        for j in (i + 1)..n_s {
            if segs[i].layer_idx != segs[j].layer_idx {
                continue;
            }
            let d = grid_core::geom::dist_seg_seg(
                segs[i].ax_nm,
                segs[i].ay_nm,
                segs[i].bx_nm,
                segs[i].by_nm,
                segs[j].ax_nm,
                segs[j].ay_nm,
                segs[j].bx_nm,
                segs[j].by_nm,
            );
            if d <= ((segs[i].width_nm + segs[j].width_nm) / 2) as f64 + tol {
                unite(&mut parent, 2 + i, 2 + j);
            }
        }
    }
    for (vi, v) in vias.iter().enumerate() {
        for (si, s) in segs.iter().enumerate() {
            if s.layer_idx < v.top_layer || s.layer_idx > v.bottom_layer {
                continue;
            }
            let d =
                grid_core::geom::dist_pt_seg(v.x_nm, v.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm);
            if d <= (v.diameter_nm / 2 + s.width_nm / 2) as f64 + tol {
                unite(&mut parent, 2 + n_s + vi, 2 + si);
            }
        }
    }
    find(&mut parent, 0) == find(&mut parent, 1)
}
