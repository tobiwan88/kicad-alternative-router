use super::geom::is_gnd_plane_point;
use drc_check::DrcEngine;
use grid_core::net_tag;
use grid_core::pad_to_point_dist;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::NetId;
use grid_core::ViaIR;
pub const MAX_RETURN_VIAS: usize = 48;

pub fn insert_return_path_vias(
    board: &BoardIR,
    drc: &mut DrcEngine,
    constraints: &CompiledConstraints,
) -> usize {
    let num_layers = board.num_layers();
    if num_layers < 4 {
        return 0;
    }
    // Dominant inner GND plane net + its (inner) layer.
    let mut gnd: Option<(NetId, usize)> = None;
    for (layer_idx, dom) in board.dominant_inner_plane_net.iter().enumerate() {
        if layer_idx == 0 || layer_idx + 1 >= num_layers {
            continue; // inner layers only
        }
        let Some(net_id) = *dom else { continue };
        if net_id == 0 || (net_id as usize) > board.nets.len() {
            continue;
        }
        if net_tag(&board.net(net_id).name) == "ground" {
            gnd = Some((net_id, layer_idx));
            break;
        }
    }
    let Some((gnd_net, gnd_layer)) = gnd else {
        return 0;
    };
    if !constraints.is_layer_allowed(gnd_net, gnd_layer) {
        return 0;
    }
    // Respect the GND net's `max_vias` budget: existing active mutable GND
    // vias count against it, and additions are capped at
    // `48.min(max_vias - existing)`. No budget left -> insert nothing.
    let max_return_vias = constraints
        .for_net(gnd_net)
        .and_then(|nc| nc.max_vias)
        .map(|mv| {
            let existing_gnd_vias = (drc.fixed_via_count..drc.vias.len())
                .filter(|&vid| drc.vias[vid].as_ref().is_some_and(|v| v.net_id == gnd_net))
                .count();
            MAX_RETURN_VIAS.min(mv.saturating_sub(existing_gnd_vias))
        })
        .unwrap_or(MAX_RETURN_VIAS);
    if max_return_vias == 0 {
        return 0;
    }
    // Via definition: the GND net's def, else the smallest available def,
    // else synthesized from design rules (skip only if that is impossible).
    let (via_def_idx, via_dia, via_drill) = if board.via_defs.is_empty() {
        let dia = board.rules.min_via_diameter_nm;
        if dia <= 0 {
            return 0;
        }
        (0usize, dia, board.rules.min_via_drill_nm.max(0))
    } else {
        let net_via_idx = board.net(gnd_net).via_def_idx;
        let idx = if net_via_idx < board.via_defs.len() {
            net_via_idx
        } else {
            board
                .via_defs
                .iter()
                .enumerate()
                .min_by_key(|(_, vd)| vd.diameter_nm)
                .map(|(i, _)| i)
                .unwrap_or(0)
        };
        let vd = &board.via_defs[idx];
        let dia = if vd.diameter_nm > 0 {
            vd.diameter_nm
        } else {
            board.rules.min_via_diameter_nm
        };
        if dia <= 0 {
            return 0;
        }
        let drill = if vd.drill_nm > 0 {
            vd.drill_nm
        } else {
            board.rules.min_via_drill_nm.max(0)
        };
        (idx, dia, drill)
    };

    // Require >= 2 distinct GND copper layers at the candidate point so
    // every inserted return via stitches at least two reference layers.
    let is_gnd_plane_point = |x: i64, y: i64| -> bool { is_gnd_plane_point(board, gnd_net, x, y) };
    let gnd_via_or_pth_pad_near = |drc: &DrcEngine, x: i64, y: i64| -> bool {
        for opt in drc.vias.iter() {
            let Some(v) = opt else { continue };
            if v.net_id == gnd_net
                && ((x - v.x_nm) as f64).hypot((y - v.y_nm) as f64) <= 1_800_000.0
            {
                return true;
            }
        }
        board.pads.iter().any(|pad| {
            pad.net_id == gnd_net
                && pad.is_through_hole
                && ((x - pad.x_nm) as f64).hypot((y - pad.y_nm) as f64) <= 1_800_000.0
        })
    };

    let signal_vias: Vec<usize> = (drc.fixed_via_count..drc.vias.len())
        .filter(|&vid| {
            let Some(v) = &drc.vias[vid] else {
                return false;
            };
            if v.net_id == 0 || v.net_id == gnd_net {
                return false;
            }
            if (v.net_id as usize) > board.nets.len() {
                return false;
            }
            net_tag(&board.net(v.net_id).name) != "ground"
        })
        .collect();
    // Priority order: clock / diff-pair / SW/USB/SPI/CLK/TX/RX/PWM nets first,
    // tie-break by via id (deterministic).
    let mut signal_vias = signal_vias;
    signal_vias.sort_by_key(|&vid| {
        let prio = drc.vias[vid].as_ref().map_or(1u8, |v| {
            if (v.net_id as usize) > board.nets.len() || v.net_id == 0 {
                1
            } else {
                let name = &board.net(v.net_id).name;
                let tag = net_tag(name);
                let upper = name.to_ascii_uppercase();
                if tag == "clock"
                    || tag == "diff_pair"
                    || ["SW", "USB", "SPI", "CLK", "TX", "RX", "PWM"]
                        .iter()
                        .any(|k| upper.contains(k))
                {
                    0
                } else {
                    1
                }
            }
        });
        (prio, vid)
    });

    let rings = [750_000i64, 1_050_000, 1_350_000, 1_650_000];
    let mut added = 0usize;
    // Live DRC scan (drc.vias includes newly added return vias) prevents clustering.
    for vid in signal_vias {
        if added >= max_return_vias {
            break;
        }
        let Some(sig) = drc.vias.get(vid).and_then(|o| o.clone()) else {
            continue;
        };
        if gnd_via_or_pth_pad_near(drc, sig.x_nm, sig.y_nm) {
            continue;
        }
        let mut placed = false;
        for &radius in &rings {
            if placed {
                break;
            }
            for k in 0..12 {
                let ang = (k as f64) * 30.0f64.to_radians();
                let cx = sig.x_nm + (radius as f64 * ang.cos()).round() as i64;
                let cy = sig.y_nm + (radius as f64 * ang.sin()).round() as i64;
                if !is_gnd_plane_point(cx, cy) {
                    continue;
                }
                let smd_block = board.pads.iter().any(|pad| {
                    !pad.is_through_hole
                        && pad.hx_nm.min(pad.hy_nm) < 1_000_000
                        && pad_to_point_dist(pad, cx, cy) <= (via_dia / 2).min(100_000) as f64
                });
                if smd_block {
                    continue;
                }
                let cand = ViaIR {
                    net_id: gnd_net,
                    x_nm: cx,
                    y_nm: cy,
                    diameter_nm: via_dia,
                    drill_nm: via_drill,
                    via_def_idx,
                    top_layer: 0,
                    bottom_layer: num_layers - 1,
                };
                if drc.is_via_legal(&cand, None) {
                    drc.add_via(cand);
                    added += 1;
                    placed = true;
                    break;
                }
            }
        }
    }
    added
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------
