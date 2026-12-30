use grid_core::{pad_to_point_dist, BoardIR, NetId, RoutingGrid};

#[derive(Clone, Copy)]
pub(crate) struct AvoidZone {
    pub pad_id: usize,
    pub radius_nm: i64,
}

pub(super) fn apply_avoid_zones(
    b: &BoardIR,
    g: &mut RoutingGrid,
    own_pads: [usize; 2],
    zones: &[AvoidZone],
) {
    for z in zones {
        let zp = &b.pads[z.pad_id];
        let r = zp.bound_r_nm.saturating_add(z.radius_nm);
        let Some((x0, x1)) = g.span_x(zp.x_nm.saturating_sub(r), zp.x_nm.saturating_add(r)) else {
            continue;
        };
        let Some((y0, y1)) = g.span_y(zp.y_nm.saturating_sub(r), zp.y_nm.saturating_add(r)) else {
            continue;
        };
        for y in y0..=y1 {
            for x in x0..=x1 {
                let (xn, yn) = g.cell_to_nm(x, y);
                let dz = pad_to_point_dist(zp, xn, yn);
                if dz > z.radius_nm as f64 {
                    continue;
                }
                let keep_own = own_pads.iter().any(|&pid| {
                    let d_own = pad_to_point_dist(&b.pads[pid], xn, yn);
                    d_own <= 50_000.0 || d_own <= dz
                });
                if keep_own {
                    continue;
                }
                let col = g.col_idx(x, y);
                g.via_block_bits[col / 64] |= 1u64 << (col % 64);
                for l in 0..g.layers.min(u64::BITS as usize) {
                    if (zp.layer_mask & (1u64 << l)) != 0 {
                        let i = g.cell_idx(x, y, l);
                        g.static_obs_bits[i / 64] |= 1u64 << (i % 64);
                    }
                }
            }
        }
    }
}

fn mark_pad_vias(g: &mut RoutingGrid, p: &grid_core::PadIR, radius: i64) {
    let r = p.bound_r_nm.saturating_add(radius);
    let Some((x0, x1)) = g.span_x(p.x_nm.saturating_sub(r), p.x_nm.saturating_add(r)) else {
        return;
    };
    let Some((y0, y1)) = g.span_y(p.y_nm.saturating_sub(r), p.y_nm.saturating_add(r)) else {
        return;
    };
    for y in y0..=y1 {
        for x in x0..=x1 {
            let (a, c) = g.cell_to_nm(x, y);
            if pad_to_point_dist(p, a, c) <= radius as f64 {
                let i = g.col_idx(x, y);
                g.via_block_bits[i / 64] |= 1u64 << (i % 64);
            }
        }
    }
}

fn for_each_smd_pad_col(b: &BoardIR, g: &RoutingGrid, diameter: i64, mut f: impl FnMut(usize)) {
    let radius = (diameter / 2).min(50_000);
    for p in &b.pads {
        if p.is_through_hole || p.hx_nm.min(p.hy_nm) >= 1_000_000 {
            continue;
        }
        let r = p.bound_r_nm.saturating_add(radius);
        let Some((x0, x1)) = g.span_x(p.x_nm.saturating_sub(r), p.x_nm.saturating_add(r)) else {
            continue;
        };
        let Some((y0, y1)) = g.span_y(p.y_nm.saturating_sub(r), p.y_nm.saturating_add(r)) else {
            continue;
        };
        for y in y0..=y1 {
            for x in x0..=x1 {
                let (a, c) = g.cell_to_nm(x, y);
                if pad_to_point_dist(p, a, c) <= radius as f64 {
                    f(g.col_idx(x, y));
                }
            }
        }
    }
}

// The retry grid belongs to one net, so its through-hole mask can include its own pads.
pub(super) fn exclude_pad_vias(b: &BoardIR, g: &mut RoutingGrid, n: NetId, diameter: i64) {
    let radius = diameter / 2;
    for &pid in &b.net(n).pad_ids {
        mark_pad_vias(g, &b.pads[pid], radius);
    }
}

pub(crate) fn exclude_smd_pad_vias(b: &BoardIR, g: &mut RoutingGrid, diameter: i64) {
    let mut cols = Vec::new();
    for_each_smd_pad_col(b, g, diameter, |col| cols.push(col));
    for i in cols {
        g.via_block_bits[i / 64] |= 1u64 << (i % 64);
    }
}

pub(crate) fn stamp_smd_pad_vias_dyn(
    b: &BoardIR,
    g: &RoutingGrid,
    diameter: i64,
    sc: &mut crate::types::AStarScratch,
) {
    let dgen = sc.dyn_gen;
    for_each_smd_pad_col(b, g, diameter, |col| {
        if col < sc.dyn_via_stamp.len() {
            sc.dyn_via_stamp[col] = dgen;
        }
    });
}

#[test]
fn mask_blocks_annulus_overlap_but_preserves_wire_access() {
    use crate::escape::tests::{ball_grid, board};
    let b = board(2, (500_000, 250_000), ball_grid(2, 4_000_000, 250_000));
    let mut g = RoutingGrid::build_roi(&b, (4_000_000, 4_000_000), 50_000, 61, 61, 10000).unwrap();
    let access = g.is_blocked(20, 20, 0);
    assert!(!g.is_via_blocked(30, 20));
    exclude_pad_vias(&b, &mut g, 1, 500_000);
    assert!(g.is_via_blocked(30, 20));
    assert!(!g.is_via_blocked(31, 20));
    assert_eq!(access, g.is_blocked(20, 20, 0));
}

#[test]
fn smd_mask_matches_small_smd_policy_and_allows_tangent_via() {
    use crate::escape::tests::{ball_grid, board};
    let mut pads = ball_grid(3, 4_000_000, 250_000);
    pads[0].x_nm = 4_000_000;
    pads[0].y_nm = 4_000_000;
    pads[1].is_through_hole = true;
    pads[1].x_nm = 6_000_000;
    pads[1].y_nm = 4_000_000;
    pads[2].hx_nm = 1_000_000;
    pads[2].hy_nm = 1_000_000;
    pads[2].bound_r_nm = 1_500_000;
    pads[2].x_nm = 9_000_000;
    pads[2].y_nm = 4_000_000;
    let b = board(2, (500_000, 250_000), pads);
    let mut g =
        RoutingGrid::build_roi(&b, (3_500_000, 3_500_000), 50_000, 140, 30, 10_000).unwrap();
    let (x0, y0) = g.nm_to_cell_clamped(4_000_000, 4_000_000);
    let (xt, yt) = g.nm_to_cell_clamped(4_350_000, 4_000_000);
    let (xp, yp) = g.nm_to_cell_clamped(6_275_000, 4_000_000);
    let (xl, yl) = g.nm_to_cell_clamped(9_000_000, 4_000_000);
    let pth_before = g.is_via_blocked(xp, yp);
    let large_before = g.is_via_blocked(xl, yl);
    exclude_smd_pad_vias(&b, &mut g, 500_000);
    assert!(g.is_via_blocked(x0, y0));
    assert!(!g.is_via_blocked(xt, yt));
    assert_eq!(g.is_via_blocked(xp, yp), pth_before);
    assert_eq!(g.is_via_blocked(xl, yl), large_before);
}

#[test]
fn avoid_zones_block_opponent_half_plane_but_keep_adjacent_pad_open() {
    use crate::escape::tests::{ball_grid, board};
    let mut pads = ball_grid(2, 4_000_000, 100_000);
    pads[0].x_nm = 4_000_000;
    pads[0].y_nm = 4_000_000;
    pads[0].layer_mask = 1;
    pads[1].x_nm = 4_500_000;
    pads[1].y_nm = 4_000_000;
    pads[1].layer_mask = 1;
    let b = board(2, (500_000, 250_000), pads);
    let mut g = RoutingGrid::build_roi(&b, (3_000_000, 3_000_000), 50_000, 60, 40, 10_000).unwrap();
    let zone = AvoidZone {
        pad_id: 1,
        radius_nm: 450_000,
    };
    apply_avoid_zones(&b, &mut g, [0, 0], &[zone]);
    let (xo, yo) = g.nm_to_cell_clamped(4_800_000, 4_000_000);
    let (xa, ya) = g.nm_to_cell_clamped(4_000_000, 4_000_000);
    let (xm, ym) = g.nm_to_cell_clamped(4_200_000, 4_000_000);
    assert!(g.is_blocked(xo, yo, 0) && g.is_via_blocked(xo, yo));
    assert!(!g.is_blocked(xo, yo, 1));
    assert!(!g.is_blocked(xa, ya, 0) && !g.is_blocked(xm, ym, 0));

    let mut ep = ball_grid(2, 4_000_000, 100_000);
    for (i, x) in [4_000_000, 4_400_000].into_iter().enumerate() {
        ep[i].x_nm = x;
        ep[i].y_nm = 4_000_000;
        ep[i].shape = grid_core::PadShape::Obb;
        ep[i].hx_nm = 100_000;
        ep[i].hy_nm = 440_000;
        ep[i].corner_r_nm = 0;
        ep[i].angle_deg = 0.0;
        ep[i].bound_r_nm = 460_000;
        ep[i].layer_mask = 1;
    }
    let eb = board(2, (500_000, 250_000), ep);
    let mut eg =
        RoutingGrid::build_roi(&eb, (3_000_000, 3_000_000), 50_000, 60, 40, 10_000).unwrap();
    apply_avoid_zones(
        &eb,
        &mut eg,
        [0, 0],
        &[AvoidZone {
            pad_id: 1,
            radius_nm: 450_000,
        }],
    );
    let (enx, eny) = eg.nm_to_cell_clamped(4_650_000, 4_000_000);
    let (eox, eoy) = eg.nm_to_cell_clamped(4_000_000, 4_000_000);
    let (etx, ety) = eg.nm_to_cell_clamped(4_400_000, 4_800_000);
    let (eotx, eoty) = eg.nm_to_cell_clamped(4_000_000, 4_800_000);
    assert!(eg.is_blocked(enx, eny, 0) && !eg.is_blocked(eox, eoy, 0));
    assert!(eg.is_blocked(etx, ety, 0) && eg.is_via_blocked(etx, ety));
    assert!(!eg.is_blocked(eotx, eoty, 0));
}
