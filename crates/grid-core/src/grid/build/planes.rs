use super::Raster;
use crate::geom::point_in_polygon;
use crate::grid::{get_bit, pad_to_point_dist};

impl Raster<'_> {
    pub(super) fn planes(
        self,
        min_via_r: i64,
        via_block_bits: &[u64],
    ) -> (Vec<u32>, Vec<u16>, Vec<u8>) {
        let board = self.board;
        let (width, height, layers) = (self.width, self.height, self.layers);
        let plane_cells = width * height;
        let total_cells = plane_cells * layers.max(1);
        let mut plane_net = vec![0u32; total_cells];
        // Planes are sorted by area. The smallest covering plane wins.
        for p in &board.planes {
            let l = p.layer_idx;
            let Some((gx0, gx1, gy0, gy1)) = self.window(p.bbox_nm, 0) else {
                continue;
            };
            for y in gy0..=gy1 {
                let yn = self.y_nm(y);
                for x in gx0..=gx1 {
                    let idx = (l * height + y) * width + x;
                    if plane_net[idx] != 0 {
                        continue;
                    }
                    let xn = self.x_nm(x);
                    if point_in_polygon(xn, yn, &p.polygon_nm) {
                        plane_net[idx] = p.net_id;
                    }
                }
            }
        }

        // Through-hole vias pierce every layer, so the SMD penalty is 2D (per column) and
        // applies regardless of each pad's layer_mask. Large exposed thermal pads
        // (>= 2 mm minimum dimension, i.e. half-dimension >= 1_000_000 nm) are exempt.
        let mut smd_via_penalty = vec![0u16; plane_cells];
        let edge_margin = min_via_r.min(100_000) as f64;
        for pad in &board.pads {
            if pad.is_through_hole || pad.hx_nm.min(pad.hy_nm) >= 1_000_000 {
                continue;
            }
            let reach = pad.bound_r_nm.saturating_add(edge_margin as i64);
            let Some((gx0, gx1, gy0, gy1)) = self.around(pad.x_nm, pad.y_nm, reach) else {
                continue;
            };
            for y in gy0..=gy1 {
                let yn = self.y_nm(y);
                for x in gx0..=gx1 {
                    let xn = self.x_nm(x);
                    let d = pad_to_point_dist(pad, xn, yn);
                    let col = y * width + x;
                    if d <= 0.5 {
                        smd_via_penalty[col] = smd_via_penalty[col].max(2);
                    } else if d <= edge_margin {
                        smd_via_penalty[col] = smd_via_penalty[col].max(1);
                    }
                }
            }
        }

        let mut ref_plane_solid = vec![0u8; total_cells];
        if layers <= 2 {
            ref_plane_solid.fill(1u8);
        } else {
            for l in 0..layers {
                for y in 0..height {
                    for x in 0..width {
                        let col = y * width + x;
                        if get_bit(via_block_bits, col) {
                            continue;
                        }
                        let adj_has_plane = l
                            .checked_sub(1)
                            .is_some_and(|adj| plane_net[(adj * height + y) * width + x] != 0)
                            || (l + 1 < layers
                                && plane_net[((l + 1) * height + y) * width + x] != 0);
                        if adj_has_plane {
                            ref_plane_solid[(l * height + y) * width + x] = 1u8;
                        }
                    }
                }
            }
        }

        (plane_net, smd_via_penalty, ref_plane_solid)
    }
}
