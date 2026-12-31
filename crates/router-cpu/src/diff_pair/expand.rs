use super::geometry::*;
use super::*;
/// Expand a simplified 3D centerline into matched parallel `P` and `N` segments & vias.
/// Preserves EVERY layer transition including start-pad and end-pad boundary vias!
pub(super) fn expand_centerline_to_pair(
    board: &BoardIR,
    grid: &RoutingGrid,
    dp: &CompiledDiffPair,
    raw_path: &[(usize, usize, usize)],
    pads: [&PadIR; 4],
    cross: Option<&CompiledConstraints>,
) -> Option<CoupledPairGeometry> {
    let [p_src, n_src, p_dst, n_dst] = pads;
    let simp = simplify_collinear_grid(raw_path);
    if simp.len() < 2 {
        return None;
    }

    // Split simplified centerline into same-layer runs separated by layer transitions.
    let mut runs: Vec<(usize, Vec<(f64, f64)>)> = Vec::new();
    let mut cur_layer = simp[0].2;
    let (fx, fy) = grid.cell_to_nm(simp[0].0, simp[0].1);
    let mut cur_pts = vec![(fx as f64, fy as f64)];
    for &node in &simp[1..] {
        let (x, y) = grid.cell_to_nm(node.0, node.1);
        if node.2 != cur_layer {
            runs.push((cur_layer, cur_pts));
            cur_layer = node.2;
            cur_pts = vec![(x as f64, y as f64)];
        } else {
            cur_pts.push((x as f64, y as f64));
        }
    }
    runs.push((cur_layer, cur_pts));

    // Only keep multi-point runs for parallel offset geometry, remembering start/end layers explicitly.
    let multi_runs: Vec<(usize, Vec<(f64, f64)>)> =
        runs.into_iter().filter(|(_, pts)| pts.len() >= 2).collect();
    if multi_runs.is_empty() {
        return None;
    }

    let first_run = &multi_runs[0];
    let dx0 = first_run.1[1].0 - first_run.1[0].0;
    let dy0 = first_run.1[1].1 - first_run.1[0].1;
    let len0 = dx0.hypot(dy0).max(1.0);
    let n0 = (-dy0 / len0, dx0 / len0);
    let dot_start =
        (p_src.x_nm - n_src.x_nm) as f64 * n0.0 + (p_src.y_nm - n_src.y_nm) as f64 * n0.1;
    let polarity = if dot_start >= 0.0 { 1.0 } else { -1.0 };

    let last_run = multi_runs.last()?;
    let lpts = &last_run.1;
    let dxe = lpts[lpts.len() - 1].0 - lpts[lpts.len() - 2].0;
    let dye = lpts[lpts.len() - 1].1 - lpts[lpts.len() - 2].1;
    let lene = dxe.hypot(dye).max(1.0);
    let ne = (-dye / lene, dxe / lene);
    let dot_end = (p_dst.x_nm - n_dst.x_nm) as f64 * ne.0 * polarity
        + (p_dst.y_nm - n_dst.y_nm) as f64 * ne.1 * polarity;
    if dot_end < 0.0 && cross.is_none() {
        return None;
    }

    let emit_via_pair = |p_vias: &mut Vec<ViaIR>,
                         n_vias: &mut Vec<ViaIR>,
                         vp_ref: (i64, i64),
                         vn_ref: (i64, i64)|
     -> Option<((i64, i64), (i64, i64))> {
        let max_gap = dp
            .layer_gaps_nm
            .iter()
            .map(|&(_, g)| g)
            .fold(dp.gap_nm, i64::max);
        let via_half_pitch = ((dp.width_nm + max_gap) as f64) * 0.5;

        if board.via_defs.is_empty() {
            return None;
        }
        let vd_p = &board.via_defs[board
            .net(dp.pos_net)
            .via_def_idx
            .min(board.via_defs.len() - 1)];
        let vd_n = &board.via_defs[board
            .net(dp.neg_net)
            .via_def_idx
            .min(board.via_defs.len() - 1)];
        let via_clr = board.via_via_clearance_nm(dp.pos_net, dp.neg_net);
        let via_hh = board.via_via_hole_to_hole_nm(false);
        let via_offset = ((vd_p.diameter_nm / 2 + vd_n.diameter_nm / 2 + via_clr)
            .max(vd_p.drill_nm / 2 + vd_n.drill_nm / 2 + via_hh) as f64
            * 0.5
            + 30_000.0)
            .max(via_half_pitch);
        let max_layer = board.num_layers().saturating_sub(1);

        let vx = (vp_ref.0 + vn_ref.0) as f64 * 0.5;
        let vy = (vp_ref.1 + vn_ref.1) as f64 * 0.5;
        let dx = (vp_ref.0 - vn_ref.0) as f64;
        let dy = (vp_ref.1 - vn_ref.1) as f64;
        let d = dx.hypot(dy).max(1.0);
        let ux = dx / d;
        let uy = dy / d;
        let vp = (
            (vx + ux * via_offset).round() as i64,
            (vy + uy * via_offset).round() as i64,
        );
        let vn = (
            (vx - ux * via_offset).round() as i64,
            (vy - uy * via_offset).round() as i64,
        );
        p_vias.push(ViaIR {
            net_id: dp.pos_net,
            x_nm: vp.0,
            y_nm: vp.1,
            diameter_nm: vd_p.diameter_nm,
            drill_nm: vd_p.drill_nm,
            via_def_idx: board.net(dp.pos_net).via_def_idx,
            top_layer: 0,
            bottom_layer: max_layer,
        });
        n_vias.push(ViaIR {
            net_id: dp.neg_net,
            x_nm: vn.0,
            y_nm: vn.1,
            diameter_nm: vd_n.diameter_nm,
            drill_nm: vd_n.drill_nm,
            via_def_idx: board.net(dp.neg_net).via_def_idx,
            top_layer: 0,
            bottom_layer: max_layer,
        });
        Some((vp, vn))
    };

    let start_pad_mask = p_src.layer_mask & n_src.layer_mask;
    let end_pad_mask = p_dst.layer_mask & n_dst.layer_mask;
    let first_common_layer = |mask: u64, pref: usize| -> Option<usize> {
        if (mask & (1u64 << pref)) != 0 {
            return Some(pref);
        }
        (0..board.num_layers()).find(|&l| (mask & (1u64 << l)) != 0)
    };
    let start_pad_layer = first_common_layer(start_pad_mask, first_run.0)?;
    let end_pad_layer = first_common_layer(end_pad_mask, last_run.0)?;

    let mut p_segs = Vec::new();
    let mut n_segs = Vec::new();
    let mut p_vias = Vec::new();
    let mut n_vias = Vec::new();

    let mut prev_p_end: Option<(i64, i64)> = None;
    let mut prev_n_end: Option<(i64, i64)> = None;

    for (ri, (layer, pts)) in multi_runs.iter().enumerate() {
        let run_half_pitch = ((dp.width_nm + dp.gap_for_layer(*layer)) as f64) * 0.5;
        let run_max_miter = run_half_pitch * 2.0;
        let mut p_pts = offset_polyline_leg(pts, polarity * run_half_pitch, run_max_miter);
        let mut n_pts = offset_polyline_leg(pts, -polarity * run_half_pitch, run_max_miter);

        if ri == 0 {
            if *layer != start_pad_layer {
                // Boundary via pair at start pad transition (e.g. F.Cu SMD pads routed on B.Cu).
                let (vp, vn) = emit_via_pair(&mut p_vias, &mut n_vias, p_pts[0], n_pts[0])?;
                p_segs.push(SegmentIR {
                    net_id: dp.pos_net,
                    layer_idx: start_pad_layer,
                    width_nm: dp.width_nm,
                    ax_nm: p_src.x_nm,
                    ay_nm: p_src.y_nm,
                    bx_nm: vp.0,
                    by_nm: vp.1,
                });
                n_segs.push(SegmentIR {
                    net_id: dp.neg_net,
                    layer_idx: start_pad_layer,
                    width_nm: dp.width_nm,
                    ax_nm: n_src.x_nm,
                    ay_nm: n_src.y_nm,
                    bx_nm: vn.0,
                    by_nm: vn.1,
                });
                p_segs.push(SegmentIR {
                    net_id: dp.pos_net,
                    layer_idx: *layer,
                    width_nm: dp.width_nm,
                    ax_nm: vp.0,
                    ay_nm: vp.1,
                    bx_nm: p_pts[0].0,
                    by_nm: p_pts[0].1,
                });
                n_segs.push(SegmentIR {
                    net_id: dp.neg_net,
                    layer_idx: *layer,
                    width_nm: dp.width_nm,
                    ax_nm: vn.0,
                    ay_nm: vn.1,
                    bx_nm: n_pts[0].0,
                    by_nm: n_pts[0].1,
                });
            } else {
                p_segs.push(SegmentIR {
                    net_id: dp.pos_net,
                    layer_idx: *layer,
                    width_nm: dp.width_nm,
                    ax_nm: p_src.x_nm,
                    ay_nm: p_src.y_nm,
                    bx_nm: p_pts[0].0,
                    by_nm: p_pts[0].1,
                });
                n_segs.push(SegmentIR {
                    net_id: dp.neg_net,
                    layer_idx: *layer,
                    width_nm: dp.width_nm,
                    ax_nm: n_src.x_nm,
                    ay_nm: n_src.y_nm,
                    bx_nm: n_pts[0].0,
                    by_nm: n_pts[0].1,
                });
            }
        } else {
            let (vp, vn) = emit_via_pair(&mut p_vias, &mut n_vias, p_pts[0], n_pts[0])?;
            let prev_layer = multi_runs[ri - 1].0;
            let (ppe_x, ppe_y) = prev_p_end.unwrap();
            let (pne_x, pne_y) = prev_n_end.unwrap();
            p_segs.push(SegmentIR {
                net_id: dp.pos_net,
                layer_idx: prev_layer,
                width_nm: dp.width_nm,
                ax_nm: ppe_x,
                ay_nm: ppe_y,
                bx_nm: vp.0,
                by_nm: vp.1,
            });
            n_segs.push(SegmentIR {
                net_id: dp.neg_net,
                layer_idx: prev_layer,
                width_nm: dp.width_nm,
                ax_nm: pne_x,
                ay_nm: pne_y,
                bx_nm: vn.0,
                by_nm: vn.1,
            });
            p_segs.push(SegmentIR {
                net_id: dp.pos_net,
                layer_idx: *layer,
                width_nm: dp.width_nm,
                ax_nm: vp.0,
                ay_nm: vp.1,
                bx_nm: p_pts[0].0,
                by_nm: p_pts[0].1,
            });
            n_segs.push(SegmentIR {
                net_id: dp.neg_net,
                layer_idx: *layer,
                width_nm: dp.width_nm,
                ax_nm: vn.0,
                ay_nm: vn.1,
                bx_nm: n_pts[0].0,
                by_nm: n_pts[0].1,
            });
        }

        let bridge = if dot_end < 0. && ri + 1 == multi_runs.len() {
            Some(crossover::bridge(
                board,
                dp,
                cross?,
                *layer,
                &mut p_pts,
                &mut n_pts,
                &mut p_vias,
            )?)
        } else {
            None
        };
        for (points, net_id, segs) in [
            (&p_pts, dp.pos_net, &mut p_segs),
            (&n_pts, dp.neg_net, &mut n_segs),
        ] {
            for (i, w) in points.windows(2).enumerate() {
                if w[0] != w[1] {
                    let layer_idx = bridge
                        .filter(|(idx, _)| net_id == dp.pos_net && i == *idx)
                        .map_or(*layer, |(_, l)| l);
                    segs.push(SegmentIR {
                        net_id,
                        layer_idx,
                        width_nm: dp.width_nm,
                        ax_nm: w[0].0,
                        ay_nm: w[0].1,
                        bx_nm: w[1].0,
                        by_nm: w[1].1,
                    });
                }
            }
        }
        prev_p_end = Some(*p_pts.last()?);
        prev_n_end = Some(*n_pts.last()?);
    }

    let end_route_layer = last_run.0;
    let (pe_x, pe_y) = prev_p_end?;
    let (ne_x, ne_y) = prev_n_end?;
    if end_route_layer != end_pad_layer {
        // Boundary via pair at end pad transition!
        let (vp, vn) = emit_via_pair(&mut p_vias, &mut n_vias, (pe_x, pe_y), (ne_x, ne_y))?;
        p_segs.push(SegmentIR {
            net_id: dp.pos_net,
            layer_idx: end_route_layer,
            width_nm: dp.width_nm,
            ax_nm: pe_x,
            ay_nm: pe_y,
            bx_nm: vp.0,
            by_nm: vp.1,
        });
        n_segs.push(SegmentIR {
            net_id: dp.neg_net,
            layer_idx: end_route_layer,
            width_nm: dp.width_nm,
            ax_nm: ne_x,
            ay_nm: ne_y,
            bx_nm: vn.0,
            by_nm: vn.1,
        });
        p_segs.push(SegmentIR {
            net_id: dp.pos_net,
            layer_idx: end_pad_layer,
            width_nm: dp.width_nm,
            ax_nm: vp.0,
            ay_nm: vp.1,
            bx_nm: p_dst.x_nm,
            by_nm: p_dst.y_nm,
        });
        n_segs.push(SegmentIR {
            net_id: dp.neg_net,
            layer_idx: end_pad_layer,
            width_nm: dp.width_nm,
            ax_nm: vn.0,
            ay_nm: vn.1,
            bx_nm: n_dst.x_nm,
            by_nm: n_dst.y_nm,
        });
    } else {
        p_segs.push(SegmentIR {
            net_id: dp.pos_net,
            layer_idx: end_route_layer,
            width_nm: dp.width_nm,
            ax_nm: pe_x,
            ay_nm: pe_y,
            bx_nm: p_dst.x_nm,
            by_nm: p_dst.y_nm,
        });
        n_segs.push(SegmentIR {
            net_id: dp.neg_net,
            layer_idx: end_route_layer,
            width_nm: dp.width_nm,
            ax_nm: ne_x,
            ay_nm: ne_y,
            bx_nm: n_dst.x_nm,
            by_nm: n_dst.y_nm,
        });
    }

    p_segs.retain(|s| s.ax_nm != s.bx_nm || s.ay_nm != s.by_nm);
    n_segs.retain(|s| s.ax_nm != s.bx_nm || s.ay_nm != s.by_nm);
    if !leg_connects_pads(&p_segs, &p_vias, p_src, p_dst)
        || !leg_connects_pads(&n_segs, &n_vias, n_src, n_dst)
    {
        return None;
    }
    Some((p_segs, p_vias, n_segs, n_vias))
}
