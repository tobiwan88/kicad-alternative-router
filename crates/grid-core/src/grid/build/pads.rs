use super::{claim, Owners, Raster};
use crate::grid::pad_to_point_dist;

impl Raster<'_> {
    pub(super) fn pads(
        self,
        owners: &mut Owners,
        clr: i64,
        first_profile: bool,
        pad_proximity_penalty: &mut [u16],
    ) {
        let board = self.board;
        let (width, height, layers) = (self.width, self.height, self.layers);

        let Owners {
            rep_net,
            track_half,
            via_r,
            via_drill_r,
            hole_clr_prof,
            ref mut pad_owner,
            ref mut via_owner,
        } = *owners;
        let tr = &board.rules.type_rules;
        let inner_hole_clr = board.rules.inner_pth_hole_clearance_nm;
        let min_hole_to_hole = board.rules.min_hole_to_hole_nm;
        for pad in &board.pads {
            let hole_r = pad.drill_nm / 2;
            let is_outer_pour_pad = pad.net_id != 0 && board.outer_pour_covers_pad(pad);
            let prox_extra = if is_outer_pour_pad {
                780_000.0
            } else {
                550_000.0
            };
            let exact_clr = if pad.net_id == 0 {
                board.hole_clearance_for_net(rep_net)
            } else {
                board.pair_clearance_nm(rep_net, pad.net_id)
            };
            let pad_clr = exact_clr.max(pad.local_clearance_nm);
            let pad_clr_wire = pad_clr.max(tr.pad_to_track_clearance_nm);
            let pad_clr_via = pad_clr.max(tr.pad_to_via_clearance_nm);
            let is_npth = crate::is_npth_pad(pad);
            let (extra_hc_wire, outer_hc_extra, extra_hc_via) = self.hole_clearances(is_npth);
            let mut pad_ihc = (if is_npth {
                board.rules.min_hole_clearance_nm
            } else {
                inner_hole_clr
            })
            .max(pad.local_clearance_nm)
            .max(hole_clr_prof)
            .max(board.hole_clearance_for_net(pad.net_id));
            if pad.net_id == 0 {
                pad_ihc = pad_ihc.max(board.hole_clearance_for_net(rep_net));
            }
            let pad_ihc_wire = if extra_hc_wire > 0 {
                board
                    .rules
                    .min_hole_clearance_nm
                    .max(pad.local_clearance_nm)
                    .max(hole_clr_prof)
                    .max(board.hole_clearance_for_net(pad.net_id))
                    .max(if pad.net_id == 0 {
                        board.hole_clearance_for_net(rep_net)
                    } else {
                        0
                    })
                    .max(extra_hc_wire)
            } else {
                pad_ihc
            };
            let pad_ihc_via = pad_ihc.max(extra_hc_via);
            let outer_hc_wire = if outer_hc_extra > 0 {
                let mut base = board
                    .rules
                    .min_hole_clearance_nm
                    .max(pad.local_clearance_nm)
                    .max(hole_clr_prof)
                    .max(board.hole_clearance_for_net(pad.net_id))
                    .max(outer_hc_extra);
                if pad.net_id == 0 {
                    base = base.max(board.hole_clearance_for_net(rep_net));
                }
                base
            } else {
                0
            };
            let hh_via_foreign = board
                .via_pad_hole_to_hole_nm(pad, false)
                .max(min_hole_to_hole);
            let reach = pad
                .bound_r_nm
                .saturating_add(via_r.saturating_add(pad_clr_via.max(pad_ihc_via)).max(
                    track_half.saturating_add(pad_clr_wire.max(pad_ihc_wire).max(outer_hc_wire)),
                ))
                .saturating_add(if first_profile { prox_extra as i64 } else { 0 });
            let reach = if hh_via_foreign > min_hole_to_hole {
                reach.max(
                    hole_r
                        .saturating_add(via_drill_r)
                        .saturating_add(hh_via_foreign),
                )
            } else {
                reach
            };
            let Some((gx0, gx1, gy0, gy1)) = self.around(pad.x_nm, pad.y_nm, reach) else {
                continue;
            };
            let owner_val = if pad.net_id == 0 {
                u32::MAX
            } else {
                pad.net_id
            };
            let t_req = track_half.saturating_add(pad_clr_wire) as f64;
            let v_req = via_r.saturating_add(pad_clr_via) as f64;
            let h_req_wire = hole_r
                .saturating_add(track_half)
                .saturating_add(pad_ihc_wire) as f64;
            let h_req_wire_outer = hole_r
                .saturating_add(track_half)
                .saturating_add(outer_hc_wire) as f64;
            let h_req_via = hole_r
                .saturating_add(via_drill_r)
                .saturating_add(hh_via_foreign)
                .max(hole_r.saturating_add(via_r).saturating_add(pad_ihc_via))
                as f64;
            let prox_req = t_req + prox_extra;

            for y in gy0..=gy1 {
                let yn = self.y_nm(y);
                for x in gx0..=gx1 {
                    let xn = self.x_nm(x);
                    let d_cu = pad_to_point_dist(pad, xn, yn);
                    let d_center = ((xn - pad.x_nm) as f64).hypot((yn - pad.y_nm) as f64);

                    if d_cu < t_req {
                        for l in 0..layers {
                            if (pad.layer_mask & (1u64 << l)) != 0 {
                                let idx = (l * height + y) * width + x;
                                claim(&mut pad_owner[idx], owner_val);
                            }
                        }
                    } else if first_profile && d_cu < prox_req {
                        // Outer-layer soft proximity penalty preserves GND thermal relief spokes.
                        // KiCad orthogonal thermal spokes are cardinal (+-x / +-y): penalize the
                        // spoke corridors strongly, off-axis approaches only mildly.
                        let spoke_hw = pad.hx_nm.min(pad.hy_nm).max(150_000) + clr;
                        let in_spoke_corridor =
                            (xn - pad.x_nm).abs() <= spoke_hw || (yn - pad.y_nm).abs() <= spoke_hw;
                        for l in 0..layers {
                            if (pad.layer_mask & (1u64 << l)) != 0 {
                                let is_outer_layer = l == 0 || l + 1 == layers;
                                let (bump, cap): (u16, u16) = if is_outer_pour_pad && is_outer_layer
                                {
                                    if in_spoke_corridor && d_cu <= 580_000.0 {
                                        // Cap 54 stays strictly below the +65 plane floor below.
                                        (24, 54)
                                    } else if d_cu < 550_000.0 {
                                        (6, 18)
                                    } else {
                                        continue;
                                    }
                                } else if d_cu < t_req + 550_000.0 || is_outer_pour_pad {
                                    (if is_outer_layer { 10 } else { 6 }, 28)
                                } else {
                                    continue;
                                };
                                let idx = (l * height + y) * width + x;
                                let cur = pad_proximity_penalty[idx];
                                let next = cur.saturating_add(bump).min(cap);
                                pad_proximity_penalty[idx] = cur.max(next);
                            }
                        }
                    }
                    if pad.is_through_hole && hole_r > 0 && d_center < h_req_wire {
                        for l in 1..layers.saturating_sub(1) {
                            let idx = (l * height + y) * width + x;
                            claim(&mut pad_owner[idx], owner_val);
                        }
                    }
                    if outer_hc_extra > 0
                        && pad.is_through_hole
                        && hole_r > 0
                        && d_center < h_req_wire_outer
                    {
                        for l in [0usize, layers.saturating_sub(1)] {
                            let idx = (l * height + y) * width + x;
                            claim(&mut pad_owner[idx], owner_val);
                        }
                    }
                    if d_cu < v_req || (pad.is_through_hole && hole_r > 0 && d_center < h_req_via) {
                        let c = y * width + x;
                        claim(&mut via_owner[c], owner_val);
                    }
                }
            }
        }
    }
}
