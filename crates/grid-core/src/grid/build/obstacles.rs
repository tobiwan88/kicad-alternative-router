use super::Raster;
use crate::geom::dist_pt_polygon_with_holes;
use crate::grid::{pad_to_point_dist, set_bit};

impl Raster<'_> {
    pub(super) fn obstacles(self, min_via_r: i64) -> (Vec<u64>, Vec<u64>) {
        let board = self.board;
        let (width, height, layers) = (self.width, self.height, self.layers);
        let plane_cells = width * height;
        let total_cells = plane_cells * layers.max(1);

        let mut static_obs_bits = vec![0u64; total_cells.div_ceil(64)];
        let mut via_block_bits = vec![0u64; plane_cells.div_ceil(64)];
        let min_track_half = board.rules.min_track_width_nm / 2;
        let max_via_r = board
            .via_defs
            .iter()
            .map(|v| v.diameter_nm / 2)
            .max()
            .unwrap_or(300_000);
        let min_via_drill_r = board
            .via_defs
            .iter()
            .map(|v| v.drill_nm / 2)
            .min()
            .unwrap_or(150_000);
        self.mark_outline(
            min_track_half,
            min_via_r,
            &mut static_obs_bits,
            &mut via_block_bits,
        );

        let tr = &board.rules.type_rules;
        for ko in &board.keepouts {
            let ko_clr = ko.clearance_nm.max(0);
            let (ko_clr_w, ko_clr_v) = if ko.is_board_cutout {
                (
                    ko_clr.max(tr.track_edge_clearance_nm),
                    ko_clr.max(tr.via_edge_clearance_nm),
                )
            } else {
                (ko_clr, ko_clr)
            };
            let pad_w = min_track_half.saturating_add(ko_clr_w);
            let pad_v = min_via_r.saturating_add(ko_clr_v);
            let pad_max = pad_w.max(pad_v);
            let Some((gx0, gx1, gy0, gy1)) = self.window(ko.bbox_nm, pad_max) else {
                continue;
            };
            for y in gy0..=gy1 {
                let yn = self.y_nm(y);
                for x in gx0..=gx1 {
                    let xn = self.x_nm(x);
                    let d = if let Some((cx, cy, r)) = ko.circle {
                        let dist = (((xn - cx) as f64).hypot((yn - cy) as f64)) - r as f64;
                        dist.max(0.0)
                    } else {
                        dist_pt_polygon_with_holes(xn, yn, &ko.polygon_nm, &ko.holes_nm)
                    };
                    if ko.block_tracks && d <= pad_w as f64 {
                        for l in 0..layers {
                            if (ko.layer_mask & (1u64 << l)) != 0 {
                                set_bit(&mut static_obs_bits, (l * height + y) * width + x);
                            }
                        }
                    }
                    if ko.block_vias && d <= pad_v as f64 {
                        set_bit(&mut via_block_bits, y * width + x);
                    }
                }
            }
        }

        let hole_clearances = &board.rules.net_hole_clearances;
        let max_net_hole_clr = hole_clearances.values().copied().max().unwrap_or(0);
        for pad in &board.pads {
            if !pad.is_through_hole && pad.net_id != 0 {
                continue;
            }
            let pad_hc = board
                .hole_clearance_for_net(pad.net_id)
                .max(pad.local_clearance_nm)
                .max(max_net_hole_clr);
            let pad_cu_clr = board.rules.min_clearance_nm.max(pad.local_clearance_nm);
            let pad_cu_clr_wire = pad_cu_clr.max(tr.pad_to_track_clearance_nm);
            let pad_cu_clr_via = if pad.net_id == 0 {
                pad_cu_clr.max(tr.pad_to_via_clearance_nm)
            } else {
                pad_cu_clr
            };
            let is_npth = crate::is_npth_pad(pad);
            let (extra_hc_wire_inner, extra_hc_wire_outer, extra_hc_via) =
                self.hole_clearances(is_npth);
            let pad_hc_wire_inner = pad_hc.max(extra_hc_wire_inner);
            let pad_hc_wire_outer = pad_hc.max(extra_hc_wire_outer);
            let pad_hc_via = if pad.net_id == 0 {
                pad_hc.max(extra_hc_via)
            } else {
                pad_hc
            };
            let clearance_via = min_via_r.saturating_add(pad_cu_clr_via);
            let hh_via_block = if pad.net_id == 0 || is_npth {
                board.via_pad_hole_to_hole_nm(pad, false)
            } else {
                board
                    .via_pad_hole_to_hole_nm(pad, true)
                    .min(board.via_pad_hole_to_hole_nm(pad, false))
            };
            let clearance_hole = (pad.drill_nm / 2)
                .saturating_add(min_via_drill_r)
                .saturating_add(hh_via_block);
            let clearance_hole_cu =
                (pad.drill_nm / 2)
                    .saturating_add(min_via_r)
                    .saturating_add(if is_npth {
                        pad_hc_via
                    } else {
                        board.rules.inner_pth_hole_clearance_nm.max(pad_hc_via)
                    });
            let mut pad_r_extra = clearance_via
                .max(clearance_hole)
                .max(clearance_hole_cu)
                .max(max_via_r);
            if extra_hc_wire_inner > 0
                || extra_hc_wire_outer > 0
                || tr.pad_to_track_clearance_nm > 0
            {
                let clearance_hole_wire = (pad.drill_nm / 2)
                    .saturating_add(min_track_half)
                    .saturating_add(pad_hc_wire_inner.max(pad_hc_wire_outer));
                pad_r_extra = pad_r_extra
                    .max(clearance_hole_wire)
                    .max(min_track_half.saturating_add(pad_cu_clr_wire));
            }
            let pad_r = pad.bound_r_nm.saturating_add(pad_r_extra);
            let Some((gx0, gx1, gy0, gy1)) = self.around(pad.x_nm, pad.y_nm, pad_r) else {
                continue;
            };
            for y in gy0..=gy1 {
                let yn = self.y_nm(y);
                for x in gx0..=gx1 {
                    let xn = self.x_nm(x);
                    let d_center = ((xn - pad.x_nm) as f64).hypot((yn - pad.y_nm) as f64);
                    if pad.is_through_hole {
                        let req_hh = (pad.drill_nm / 2)
                            .saturating_add(min_via_drill_r)
                            .saturating_add(hh_via_block)
                            as f64;
                        let req_hc = (pad.drill_nm / 2)
                            .saturating_add(min_via_r)
                            .saturating_add(pad_hc_via) as f64;
                        let req_cu = pad_to_point_dist(pad, xn, yn)
                            < min_via_r.saturating_add(pad_cu_clr_via) as f64;
                        if d_center < req_hh || d_center < req_hc || req_cu {
                            set_bit(&mut via_block_bits, y * width + x);
                        }
                        if pad.net_id == 0 {
                            let req_inner = (pad.drill_nm / 2)
                                .saturating_add(min_track_half)
                                .saturating_add(pad_hc_wire_inner)
                                as f64;
                            let req_outer = (pad.drill_nm / 2)
                                .saturating_add(min_track_half)
                                .saturating_add(pad_hc_wire_outer)
                                as f64;
                            if d_center < req_inner.max(req_outer) {
                                for l in 0..layers {
                                    let is_inner = l > 0 && l + 1 < layers;
                                    if d_center < if is_inner { req_inner } else { req_outer } {
                                        set_bit(&mut static_obs_bits, (l * height + y) * width + x);
                                    }
                                }
                            }
                        }
                    } else if pad.net_id == 0 {
                        // Static no-net obstacle pad (e.g., mechanical pad)
                        let d_pad = pad_to_point_dist(pad, xn, yn);
                        if d_pad < min_track_half.saturating_add(pad_cu_clr_wire) as f64 {
                            for l in 0..layers {
                                if (pad.layer_mask & (1u64 << l)) != 0 {
                                    set_bit(&mut static_obs_bits, (l * height + y) * width + x);
                                }
                            }
                        }
                        if d_pad < min_via_r.saturating_add(pad_cu_clr_via) as f64 {
                            set_bit(&mut via_block_bits, y * width + x);
                        }
                    }
                }
            }
        }

        (static_obs_bits, via_block_bits)
    }
}
