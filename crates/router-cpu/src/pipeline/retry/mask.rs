use grid_core::{pad_to_point_dist, BoardIR, NetId, RoutingGrid};

// The retry grid belongs to one net, so its through-hole mask can include its own pads.
pub(super) fn exclude_pad_vias(b: &BoardIR, g: &mut RoutingGrid, n: NetId, diameter: i64) {
    let radius = diameter / 2;
    for &pid in &b.net(n).pad_ids {
        let p = &b.pads[pid];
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
                    let i = g.col_idx(x, y);
                    g.via_block_bits[i / 64] |= 1u64 << (i % 64);
                }
            }
        }
    }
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
