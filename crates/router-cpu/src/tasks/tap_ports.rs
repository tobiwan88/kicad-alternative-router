use crate::types::TapPort;
use drc_check::DrcEngine;
use grid_core::BoardIR;
use grid_core::RoutingGrid;
use grid_core::SegmentIR;
pub(crate) fn build_tap_ports(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
) -> Vec<Vec<TapPort>> {
    let mut ports = Vec::with_capacity(board.pads.len());
    for pad in &board.pads {
        let mut cands = Vec::new();
        let net_width = if pad.net_id > 0 {
            board.net(pad.net_id).width_nm
        } else {
            board.rules.default_track_width_nm
        };
        let reach = (pad.bound_r_nm + grid.pitch_nm * 2).max(grid.pitch_nm * 3);
        let max_escape_reach = (pad.bound_r_nm + 1_100_000).max(reach);
        let gx0 =
            (((pad.x_nm - max_escape_reach - grid.origin_x_nm) / grid.pitch_nm).max(0)) as usize;
        let gy0 =
            (((pad.y_nm - max_escape_reach - grid.origin_y_nm) / grid.pitch_nm).max(0)) as usize;
        let gx1 = (((pad.x_nm + max_escape_reach - grid.origin_x_nm) / grid.pitch_nm + 1)
            .min(grid.width as i64 - 1)) as usize;
        let gy1 = (((pad.y_nm + max_escape_reach - grid.origin_y_nm) / grid.pitch_nm + 1)
            .min(grid.height as i64 - 1)) as usize;

        let cid = if pad.net_id > 0 {
            board.net(pad.net_id).class_id
        } else {
            0
        };
        for l in 0..grid.layers {
            if (pad.layer_mask & (1u64 << l)) == 0 {
                continue;
            }
            let mut layer_cands = Vec::new();
            for y in gy0..=gy1 {
                for x in gx0..=gx1 {
                    let (xn, yn) = grid.cell_to_nm(x, y);
                    let dist = ((xn - pad.x_nm) as f64).hypot((yn - pad.y_nm) as f64) as i64;
                    if dist > reach {
                        continue;
                    }
                    if grid.is_blocked(x, y, l) && dist > pad.bound_r_nm {
                        continue;
                    }
                    let seg = SegmentIR {
                        net_id: pad.net_id,
                        layer_idx: l,
                        width_nm: net_width,
                        ax_nm: pad.x_nm,
                        ay_nm: pad.y_nm,
                        bx_nm: xn,
                        by_nm: yn,
                    };
                    if dist == 0 || drc.is_segment_legal(&seg, None) {
                        layer_cands.push(TapPort {
                            gx: x,
                            gy: y,
                            layer: l,
                            tap_dist_nm: dist,
                        });
                    }
                }
            }
            if layer_cands.is_empty()
                || layer_cands
                    .iter()
                    .all(|c| grid.is_pad_blocked_for(cid, pad.net_id, grid.cell_idx(c.gx, c.gy, l)))
            {
                for y in gy0..=gy1 {
                    for x in gx0..=gx1 {
                        let (xn, yn) = grid.cell_to_nm(x, y);
                        let dist = ((xn - pad.x_nm) as f64).hypot((yn - pad.y_nm) as f64) as i64;
                        if dist <= reach || dist > max_escape_reach {
                            continue;
                        }
                        if grid.is_blocked(x, y, l)
                            || grid.is_pad_blocked_for(cid, pad.net_id, grid.cell_idx(x, y, l))
                        {
                            continue;
                        }
                        let seg = SegmentIR {
                            net_id: pad.net_id,
                            layer_idx: l,
                            width_nm: net_width,
                            ax_nm: pad.x_nm,
                            ay_nm: pad.y_nm,
                            bx_nm: xn,
                            by_nm: yn,
                        };
                        if drc.is_segment_legal(&seg, None) {
                            layer_cands.push(TapPort {
                                gx: x,
                                gy: y,
                                layer: l,
                                tap_dist_nm: dist,
                            });
                        }
                    }
                }
            }
            layer_cands.sort_by_key(|p| {
                let blocked =
                    grid.is_pad_blocked_for(cid, pad.net_id, grid.cell_idx(p.gx, p.gy, l));
                (blocked, p.tap_dist_nm, p.gx, p.gy)
            });
            layer_cands.truncate(16);
            cands.extend(layer_cands);
        }

        if cands.is_empty() {
            let (cx, cy) = grid.nm_to_cell_clamped(pad.x_nm, pad.y_nm);
            for l in 0..grid.layers {
                if (pad.layer_mask & (1u64 << l)) != 0 {
                    cands.push(TapPort {
                        gx: cx,
                        gy: cy,
                        layer: l,
                        tap_dist_nm: 0,
                    });
                }
            }
        }
        ports.push(cands);
    }
    ports
}
