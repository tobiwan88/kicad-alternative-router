use super::{claim, Owners, Raster};

impl Raster<'_> {
    pub(super) fn fixed(self, owners: &mut Owners) {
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
        for seg in &board.fixed_segments {
            let owner_val = if seg.net_id == 0 {
                u32::MAX
            } else {
                seg.net_id
            };
            let seg_clr = if seg.net_id == 0 {
                board.hole_clearance_for_net(rep_net)
            } else {
                board.pair_clearance_nm(rep_net, seg.net_id)
            };
            let r_wire = (seg.width_nm / 2)
                .saturating_add(track_half)
                .saturating_add(seg_clr.max(tr.track_to_track_clearance_nm))
                .max(0);
            let is_inner_seg = seg.layer_idx > 0 && seg.layer_idx + 1 < layers;
            let vt_clr = if is_inner_seg {
                tr.via_track_inner_nm
            } else {
                tr.via_track_outer_nm
            };
            let r_via_hole = if via_drill_r > 0 && vt_clr > 0 {
                (seg.width_nm / 2)
                    .saturating_add(via_drill_r)
                    .saturating_add(vt_clr)
            } else {
                0
            };
            let r_via = (seg.width_nm / 2)
                .saturating_add(via_r)
                .saturating_add(seg_clr.max(tr.via_to_track_clearance_nm))
                .max(r_via_hole)
                .max(0);
            let r_max = r_wire.max(r_via);
            if seg.layer_idx >= layers {
                continue;
            }
            let Some((gx0, gx1, gy0, gy1)) = self.window(
                (
                    seg.ax_nm.min(seg.bx_nm),
                    seg.ay_nm.min(seg.by_nm),
                    seg.ax_nm.max(seg.bx_nm),
                    seg.ay_nm.max(seg.by_nm),
                ),
                r_max,
            ) else {
                continue;
            };
            let rw_f = r_wire as f64 + 500.0;
            let rv_f = r_via as f64 + 500.0;
            for y in gy0..=gy1 {
                let yn = self.y_nm(y);
                for x in gx0..=gx1 {
                    let xn = self.x_nm(x);
                    let d = crate::geom::dist_pt_seg(
                        xn, yn, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm,
                    );
                    if d <= rw_f {
                        let idx = (seg.layer_idx * height + y) * width + x;
                        claim(&mut pad_owner[idx], owner_val);
                    }
                    if d <= rv_f {
                        let c = y * width + x;
                        claim(&mut via_owner[c], owner_val);
                    }
                }
            }
        }
        for v in &board.fixed_vias {
            let owner_val = if v.net_id == 0 { u32::MAX } else { v.net_id };
            let via_clr = if v.net_id == 0 {
                board.hole_clearance_for_net(rep_net)
            } else {
                board.pair_clearance_nm(rep_net, v.net_id)
            };
            let lo = v.top_layer.min(v.bottom_layer);
            let hi = v.top_layer.max(v.bottom_layer);
            let has_inner_v = layers > 2 && lo <= hi && lo < layers - 1 && hi > 0;
            let r_wire_base = (v.diameter_nm / 2)
                .saturating_add(track_half)
                .saturating_add(via_clr.max(tr.via_to_track_clearance_nm))
                .max(0);
            let rw_for = |vt_clr: i64| {
                let h = if v.drill_nm > 0 && vt_clr > 0 {
                    (v.drill_nm / 2)
                        .saturating_add(track_half)
                        .saturating_add(vt_clr)
                } else {
                    0
                };
                r_wire_base.max(h)
            };
            let r_wire_outer = rw_for(tr.via_track_outer_nm);
            let r_wire_inner = if has_inner_v {
                rw_for(tr.via_track_inner_nm)
            } else {
                r_wire_outer
            };
            let r_wire = r_wire_outer.max(r_wire_inner);
            let vv_leaf =
                tr.via_via_outer_nm
                    .max(if has_inner_v { tr.via_via_inner_nm } else { 0 });
            let vv_hc = board
                .hole_clearance_for_net(v.net_id)
                .max(hole_clr_prof)
                .max(vv_leaf);
            let r_via = (v.diameter_nm / 2)
                .saturating_add(via_r)
                .saturating_add(via_clr.max(tr.via_to_via_clearance_nm))
                .max(
                    (v.drill_nm / 2)
                        .saturating_add(via_drill_r)
                        .saturating_add(board.via_via_hole_to_hole_nm(false)),
                )
                .max(crate::via_pair_hole_reach_nm(
                    via_r,
                    via_drill_r,
                    v.diameter_nm / 2,
                    v.drill_nm / 2,
                    vv_hc,
                ));
            let r_max = r_wire.max(r_via);
            let Some((gx0, gx1, gy0, gy1)) = self.around(v.x_nm, v.y_nm, r_max) else {
                continue;
            };
            let rw_outer_f = r_wire_outer as f64 + 500.0;
            let rw_inner_f = r_wire_inner as f64 + 500.0;
            let rv_f = r_via as f64 + 500.0;
            let tl = v.top_layer.min(layers.saturating_sub(1));
            let bl = v.bottom_layer.min(layers.saturating_sub(1));
            for y in gy0..=gy1 {
                let yn = self.y_nm(y);
                for x in gx0..=gx1 {
                    let xn = self.x_nm(x);
                    let d = ((xn - v.x_nm) as f64).hypot((yn - v.y_nm) as f64);
                    if d <= rw_outer_f.max(rw_inner_f) {
                        for l in tl..=bl {
                            let is_inner_l = l > 0 && l + 1 < layers;
                            if d <= if is_inner_l { rw_inner_f } else { rw_outer_f } {
                                let idx = (l * height + y) * width + x;
                                claim(&mut pad_owner[idx], owner_val);
                            }
                        }
                    }
                    if d <= rv_f {
                        let c = y * width + x;
                        claim(&mut via_owner[c], owner_val);
                    }
                }
            }
        }
    }
}
