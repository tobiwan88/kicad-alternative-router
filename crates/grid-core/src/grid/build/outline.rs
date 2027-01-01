use super::Raster;
use crate::geom::{dist_pt_polygon_boundary, point_in_polygon};
use crate::grid::set_bit;
use crate::grid_snap::GridSpec;
use rayon::prelude::*;

impl Raster<'_> {
    pub(super) fn mark_outline(
        self,
        track_half: i64,
        via_radius: i64,
        static_obs_bits: &mut [u64],
        via_block_bits: &mut [u64],
    ) {
        let board = self.board;
        let plane_cells = self.width * self.height;
        let flags = outline_flags(
            self.spec,
            self.width,
            self.height,
            &board.outline_nm,
            board.seg_edge_clearance_nm().saturating_add(track_half),
            board.via_edge_clearance_nm().saturating_add(via_radius),
        );
        for (col, flag) in flags.into_iter().enumerate() {
            if flag == 2 {
                for l in 0..self.layers {
                    set_bit(static_obs_bits, l * plane_cells + col);
                }
            }
            if flag != 0 {
                set_bit(via_block_bits, col);
            }
        }
    }
}

fn outline_flags(
    spec: GridSpec,
    width: usize,
    height: usize,
    polygon: &[(i64, i64)],
    wire: i64,
    via: i64,
) -> Vec<u8> {
    let mut flags = vec![0; width * height];
    // At extreme coordinates floating-point rounding can exceed a grid step.
    let can_skip = polygon
        .iter()
        .all(|&(x, y)| x.unsigned_abs().max(y.unsigned_abs()) < 1 << 44);
    let clearance = wire.max(via).max(0) as f64;
    let pitch = spec.pitch_nm;
    let draw = |(y, row): (usize, &mut [u8])| {
        let yn = spec.origin_nm.1 + y as i64 * pitch;
        let mut x = 0;
        while x < row.len() {
            let xn = spec.origin_nm.0 + x as i64 * pitch;
            if !point_in_polygon(xn, yn, polygon) {
                row[x] = 2;
            } else {
                let distance = dist_pt_polygon_boundary(xn, yn, polygon);
                if distance < wire as f64 {
                    row[x] = 2;
                } else if distance < via as f64 {
                    row[x] = 1;
                } else if can_skip {
                    // Distance to the nearest edge falls by at most one pitch per step.
                    // Recheck the last step so skipped cells have a full pitch of slack.
                    let steps = ((distance - clearance) / pitch as f64) as usize;
                    x = x.saturating_add(steps.max(1));
                    continue;
                }
            }
            x += 1;
        }
    };
    if flags.len() >= 50_000 {
        flags.par_chunks_mut(width).enumerate().for_each(draw);
    } else {
        flags.chunks_mut(width).enumerate().for_each(draw);
    }
    flags
}

#[cfg(test)]
mod tests {
    use super::*;

    fn compare(spec: GridSpec, size: (usize, usize), polygon: &[(i64, i64)], wire: i64, via: i64) {
        let (w, h) = size;
        let flags = outline_flags(spec, w, h, polygon, wire, via);
        assert_eq!(flags.len(), w * h);
        for (i, flag) in flags.into_iter().enumerate() {
            let x = spec.origin_nm.0 + (i % w) as i64 * spec.pitch_nm;
            let y = spec.origin_nm.1 + (i / w) as i64 * spec.pitch_nm;
            let inside = point_in_polygon(x, y, polygon);
            let d = dist_pt_polygon_boundary(x, y, polygon);
            let expected = if !inside || d < wire as f64 {
                2
            } else if d < via as f64 {
                1
            } else {
                0
            };
            assert_eq!(flag, expected, "at ({x}, {y}), wire={wire}, via={via}");
        }
    }

    #[test]
    fn shifted_concave_outline_matches_every_cell_across_parallel_threshold() {
        let spec = GridSpec {
            origin_nm: (-200_000, -100_000),
            pitch_nm: 25_000,
        };
        let notch = [
            (0, 0),
            (5_800_000, 0),
            (5_800_000, 4_600_000),
            (3_010_000, 4_600_000),
            (3_000_000, 450_000),
            (2_990_000, 4_600_000),
            (0, 3_100_000),
            (0, 0),
        ];
        for size in [(250, 199), (250, 200)] {
            for (wire, via) in [(0, 0), (75_000, 125_000), (125_000, 50_000)] {
                compare(spec, size, &notch, wire, via);
            }
        }
    }

    #[test]
    fn degenerate_and_extreme_outlines_match_scalar_flags() {
        let offset = 1_i64 << 55;
        let spec = GridSpec {
            origin_nm: (offset, -5),
            pitch_nm: 1,
        };
        let triangle = [(offset, 0), (offset + 120, 0), (offset + 60, 52)];
        for polygon in [&triangle[..0], &triangle[..2], &triangle[..]] {
            compare(spec, (130, 60), polygon, 3, 7);
        }
    }
}
