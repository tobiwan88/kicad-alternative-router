use super::*;
use expand::expand_centerline_to_pair;
use search::{astar_centerline, Search};
pub(super) struct Router<'a, 'b> {
    pub board: &'a BoardIR,
    pub grid: &'a RoutingGrid,
    pub drc: &'a mut DrcEngine<'b>,
    pub constraints: &'a CompiledConstraints,
    pub via_cost: u32,
    pub occupied: HashSet<(usize, usize, usize)>,
}
impl Router<'_, '_> {
    pub fn attempt(
        &mut self,
        dp: &CompiledDiffPair,
        hop: endpoints::Hop,
        hs: bool,
        crossover: bool,
    ) -> Result<(), String> {
        let (p_src_id, n_src_id, p_dst_id, n_dst_id) = hop;
        let Self {
            board,
            grid,
            drc,
            constraints,
            via_cost,
            occupied: pair_occ,
        } = self;
        let p_src = &board.pads[p_src_id];
        let n_src = &board.pads[n_src_id];
        let p_dst = &board.pads[p_dst_id];
        let n_dst = &board.pads[n_dst_id];

        let s_mid = ((p_src.x_nm + n_src.x_nm) / 2, (p_src.y_nm + n_src.y_nm) / 2);
        let t_mid = ((p_dst.x_nm + n_dst.x_nm) / 2, (p_dst.y_nm + n_dst.y_nm) / 2);
        // Stripline pairs: pads on outer copper, routing restricted to inner
        // layers. Fall back to the pad mask so A* can start/goal on the pad
        // layer and the expansion emits coupled boundary vias onto the
        // allowed layer(s); mid-span routing stays on allowed layers.
        let start_pad_mask = p_src.layer_mask & n_src.layer_mask;
        let goal_pad_mask = p_dst.layer_mask & n_dst.layer_mask;
        if start_pad_mask == 0 || goal_pad_mask == 0 {
            return Err("no common pad layer".into());
        }
        let mut start_mask = start_pad_mask & dp.allowed_layer_mask;
        if start_mask == 0 {
            start_mask = start_pad_mask;
        }
        let mut goal_mask = goal_pad_mask & dp.allowed_layer_mask;
        if goal_mask == 0 {
            goal_mask = goal_pad_mask;
        }

        // Inset start/goal slightly along channel direction so offset expansion stays cleanly outside pad pairs.
        let chx = (t_mid.0 - s_mid.0) as f64;
        let chy = (t_mid.1 - s_mid.1) as f64;
        let chlen = chx.hypot(chy).max(1.0);
        let ux = chx / chlen;
        let uy = chy / chlen;

        let mut last_note = "no legal coupled corridor found".to_string();

        let offsets = [500_000.0, 1_000_000.0, 0.0];
        let mut banned: HashSet<(usize, usize, usize)> = HashSet::new();

        for (off, side) in offsets.into_iter().map(|x| (x, 0.)).chain(
            [(750000., 500000.), (750000., -500000.)]
                .into_iter()
                .filter(|_| hs),
        ) {
            let s_try = (
                (s_mid.0 as f64 + ux * off - uy * side).round() as i64,
                (s_mid.1 as f64 + uy * off + ux * side).round() as i64,
            );
            let t_try = (
                (t_mid.0 as f64 - ux * off - uy * side).round() as i64,
                (t_mid.1 as f64 - uy * off + ux * side).round() as i64,
            );
            for _retry in 0..4 {
                let reverse = hs && side != 0.;
                let (start, goal, from, to) = if reverse {
                    (t_try, s_try, goal_mask, start_mask)
                } else {
                    (s_try, t_try, start_mask, goal_mask)
                };
                let Some(mut centerline) = astar_centerline(
                    Search {
                        board,
                        grid,
                        dp,
                        constraints,
                        pair_occ,
                        via_cost: *via_cost,
                    },
                    start,
                    goal,
                    from,
                    to,
                    &banned,
                ) else {
                    break;
                };
                if reverse {
                    centerline.reverse();
                }
                let Some((p_segs, p_vias, n_segs, n_vias)) = expand_centerline_to_pair(
                    board,
                    grid,
                    dp,
                    &centerline,
                    [p_src, n_src, p_dst, n_dst],
                    crossover.then_some(*constraints),
                ) else {
                    last_note = "pin polarity mismatch or degenerate centerline".into();
                    break;
                };

                // Stage P leg, verify P vs board + fixed copper, then verify N vs board + fixed + P.
                let mut added_s = Vec::new();
                let mut added_v = Vec::new();
                let mut fail_pt = None;
                'legs: for (segments, vias, net) in [
                    (&p_segs, &p_vias, dp.pos_net),
                    (&n_segs, &n_vias, dp.neg_net),
                ] {
                    if hs
                        && !vias.is_empty()
                        && (!constraints.is_via_allowed(net)
                            || constraints
                                .for_net(net)
                                .and_then(|nc| nc.max_vias)
                                .is_some_and(|max| {
                                    vias.len()
                                        + drc
                                            .vias
                                            .iter()
                                            .flatten()
                                            .filter(|v| v.net_id == net)
                                            .count()
                                        > max
                                }))
                    {
                        fail_pt = Some((vias[0].x_nm, vias[0].y_nm, None));
                        break;
                    }
                    for s in segments {
                        if !drc.is_segment_legal(s, None) {
                            fail_pt = Some((
                                (s.ax_nm + s.bx_nm) / 2,
                                (s.ay_nm + s.by_nm) / 2,
                                Some(s.layer_idx),
                            ));
                            break 'legs;
                        }
                        added_s.push(drc.add_segment(s.clone()));
                    }
                    for v in vias {
                        if !drc.is_via_legal(v, None) {
                            fail_pt = Some((v.x_nm, v.y_nm, None));
                            break 'legs;
                        }
                        added_v.push(drc.add_via(v.clone()));
                    }
                }
                let Some((fx, fy, fl_opt)) = fail_pt else {
                    for &(cx, cy, cl) in &centerline {
                        pair_occ.insert((cx, cy, cl));
                    }
                    return Ok(());
                };
                for sid in added_s {
                    drc.remove_segment(sid);
                }
                for vid in added_v {
                    drc.remove_via(vid);
                }

                let (cx, cy) = grid.nm_to_cell_clamped(fx, fy);
                if let Some(fl) = fl_opt {
                    banned.insert((cx, cy, fl));
                } else {
                    for l in 0..grid.layers {
                        banned.insert((cx, cy, l));
                    }
                }
                last_note = format!(
                    "DRC blocked near ({:.2}, {:.2}) mm",
                    fx as f64 / 1e6,
                    fy as f64 / 1e6
                );
            }
        }
        Err(last_note)
    }
}
