use crate::types::TapPort;
use drc_check::DrcEngine;
use grid_core::{BoardIR, PadIR, RoutingGrid, SegmentIR};

pub(crate) fn primary_tap_reach_nm(pad: &PadIR, pitch_nm: i64) -> i64 {
    (pad.bound_r_nm + pitch_nm * 2).max(pitch_nm * 3)
}

pub(crate) fn build_pad_tap_ports(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    pad: &PadIR,
    clamp_fallback: bool,
) -> Vec<TapPort> {
    if grid.width == 0 || grid.height == 0 {
        return Vec::new();
    }
    let net_width = if pad.net_id > 0 {
        board.net(pad.net_id).width_nm
    } else {
        board.rules.default_track_width_nm
    };
    let reach = primary_tap_reach_nm(pad, grid.pitch_nm);
    let max_escape_reach = (pad.bound_r_nm + 1_100_000).max(reach);
    let hi_x = pad.x_nm + max_escape_reach;
    let hi_y = pad.y_nm + max_escape_reach;
    if !clamp_fallback && (hi_x < grid.origin_x_nm || hi_y < grid.origin_y_nm) {
        return Vec::new();
    }
    let gx0_i = ((pad.x_nm - max_escape_reach - grid.origin_x_nm) / grid.pitch_nm).max(0);
    let gy0_i = ((pad.y_nm - max_escape_reach - grid.origin_y_nm) / grid.pitch_nm).max(0);
    let gx1_i = if hi_x < grid.origin_x_nm {
        -1
    } else {
        ((hi_x - grid.origin_x_nm) / grid.pitch_nm + 1).min(grid.width as i64 - 1)
    };
    let gy1_i = if hi_y < grid.origin_y_nm {
        -1
    } else {
        ((hi_y - grid.origin_y_nm) / grid.pitch_nm + 1).min(grid.height as i64 - 1)
    };
    if !clamp_fallback && (gx0_i > gx1_i || gy0_i > gy1_i) {
        return Vec::new();
    }

    let mut cands = Vec::new();
    if gx0_i <= gx1_i && gy0_i <= gy1_i {
        let (gx0, gx1) = (gx0_i as usize, gx1_i as usize);
        let (gy0, gy1) = (gy0_i as usize, gy1_i as usize);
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
                        layer_cands.push(TapPort::plain(x, y, l, dist));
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
                            layer_cands.push(TapPort::plain(x, y, l, dist));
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
    }

    if cands.is_empty() && clamp_fallback {
        let (cx, cy) = grid.nm_to_cell_clamped(pad.x_nm, pad.y_nm);
        for l in 0..grid.layers {
            if (pad.layer_mask & (1u64 << l)) != 0 {
                cands.push(TapPort {
                    shape: crate::types::TapShape::Clamped,
                    ..TapPort::plain(cx, cy, l, 0)
                });
            }
        }
    }
    cands
}

pub(crate) fn build_tap_ports(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
) -> Vec<Vec<TapPort>> {
    let mut ports = Vec::with_capacity(board.pads.len());
    for pad in &board.pads {
        ports.push(build_pad_tap_ports(board, grid, drc, pad, true));
    }
    ports
}
