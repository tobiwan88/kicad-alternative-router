use super::access::pad_layer;
use super::AccessGeom;
use crate::post::is_via_in_smd_pad;
use drc_check::DrcEngine;
use grid_core::package::ArrayKind;
use grid_core::package::PadArray;
use grid_core::pad_to_point_dist;
use grid_core::BoardIR;
use grid_core::PadIR;
use grid_core::PadShape;
use grid_core::SegmentIR;
use grid_core::ViaIR;

const SES_UNIT_NM: i64 = 100;
const STEP_NM: i64 = 50_000;
const MAX_REACH_NM: i64 = 1_100_000;
const JOG_NM: [i64; 5] = [0, -50_000, 50_000, -100_000, 100_000];
const MAX_CANDIDATES: usize = 8;
const MAX_PER_QUADRANT: usize = 3;
/// Minimum spacing between kept sites, so near-duplicates do not fill the quota.
const AREA_SPACING_NM: f64 = 40_000.0;
/// Wider than for areas: neighbouring fine-pitch leads must be able to stagger.
const PERIMETER_SPACING_NM: f64 = 200_000.0;

#[derive(Debug, Clone)]
pub(crate) struct Candidate {
    pub(crate) geom: AccessGeom,
    pub(crate) cost: u32,
    #[cfg(test)]
    pub(crate) quadrant: u8,
}

struct Offset {
    dx: i64,
    dy: i64,
    cost: u32,
}

#[inline]
fn quantize(v_nm: i64) -> i64 {
    (v_nm + SES_UNIT_NM / 2).div_euclid(SES_UNIT_NM) * SES_UNIT_NM
}

/// Half-open quadrants, so each cardinal direction belongs to exactly one.
#[inline]
pub(super) fn quadrant(dx: i64, dy: i64) -> u8 {
    match (dx, dy) {
        (x, y) if x > 0 && y >= 0 => 0,
        (x, y) if x <= 0 && y > 0 => 1,
        (x, y) if x < 0 && y <= 0 => 2,
        _ => 3,
    }
}

/// Length plus twice the distance to the nearest ideal interstitial: centred
/// sites leave the most room for neighbouring vias and inner-layer channels.
fn area_offsets(pitch_nm: (i64, i64)) -> Vec<Offset> {
    let (hx, hy) = (pitch_nm.0 / 2, pitch_nm.1 / 2);
    let cost = |dx: i64, dy: i64| {
        let len = (dx as f64).hypot(dy as f64);
        let dev = ((dx.abs() - hx) as f64).hypot((dy.abs() - hy) as f64);
        (len + 2.0 * dev).round() as u32
    };
    let mut out = Vec::new();
    for (sx, sy) in [(1, 1), (-1, 1), (-1, -1), (1, -1)] {
        for jx in JOG_NM {
            for jy in JOG_NM {
                let (dx, dy) = (sx * hx + jx, sy * hy + jy);
                out.push(Offset {
                    dx,
                    dy,
                    cost: cost(dx, dy),
                });
            }
        }
    }
    let diag = std::f64::consts::FRAC_1_SQRT_2;
    for (ux, uy) in [
        (1, 0),
        (1, 1),
        (0, 1),
        (-1, 1),
        (-1, 0),
        (-1, -1),
        (0, -1),
        (1, -1),
    ] {
        let scale = if ux != 0 && uy != 0 { diag } else { 1.0 };
        for k in 1..=MAX_REACH_NM / STEP_NM {
            let t = ((k * STEP_NM) as f64 * scale).round() as i64;
            out.push(Offset {
                dx: ux * t,
                dy: uy * t,
                cost: cost(ux * t, uy * t),
            });
        }
    }
    out
}

/// Offsets on the pad's own long axis, both ways. A pad without a long axis has
/// no direction known to avoid the inter-lead channel, so it gets none.
fn axial_offsets(pad: &PadIR) -> Vec<Offset> {
    if pad.shape == PadShape::Circle || pad.hx_nm == pad.hy_nm {
        return Vec::new();
    }
    let (s, c) = pad.angle_deg.to_radians().sin_cos();
    // Board y points down: local +x maps to (c, -s) and local +y to (s, c).
    let (half, ux, uy) = if pad.hx_nm > pad.hy_nm {
        (pad.hx_nm, c, -s)
    } else {
        (pad.hy_nm, s, c)
    };
    let mut out = Vec::new();
    for k in 1..=(half + MAX_REACH_NM) / STEP_NM {
        let t = k * STEP_NM;
        for sign in [1.0, -1.0] {
            out.push(Offset {
                dx: (sign * ux * t as f64).round() as i64,
                dy: (sign * uy * t as f64).round() as i64,
                cost: t as u32,
            });
        }
    }
    out
}

fn access_geom(board: &BoardIR, pad: &PadIR, off: &Offset) -> Option<AccessGeom> {
    let net = board.net(pad.net_id);
    let def = board
        .via_defs
        .get(net.via_def_idx.min(board.via_defs.len().checked_sub(1)?))?;
    let (x_nm, y_nm) = (quantize(pad.x_nm + off.dx), quantize(pad.y_nm + off.dy));
    Some(AccessGeom {
        pad_id: pad.id,
        segs: vec![SegmentIR {
            net_id: pad.net_id,
            layer_idx: pad_layer(pad),
            width_nm: net.width_nm,
            ax_nm: quantize(pad.x_nm),
            ay_nm: quantize(pad.y_nm),
            bx_nm: x_nm,
            by_nm: y_nm,
        }],
        via: ViaIR {
            net_id: pad.net_id,
            x_nm,
            y_nm,
            diameter_nm: def.diameter_nm,
            drill_nm: def.drill_nm,
            via_def_idx: net.via_def_idx,
            top_layer: 0,
            bottom_layer: board.num_layers() - 1,
        },
    })
}

/// Best statically legal dogbone sites for the pad at `arr.pad_ids[slot]`,
/// cheapest first. `drc` should hold only copper that will never move.
pub(crate) fn pad_candidates(
    board: &BoardIR,
    drc: &mut DrcEngine,
    arr: &PadArray,
    slot: usize,
    allow_via_in_pad: bool,
    score_thermals: bool,
) -> Vec<Candidate> {
    let Some(pad) = arr.pad_ids.get(slot).and_then(|&id| board.pads.get(id)) else {
        return Vec::new();
    };
    if pad.net_id == 0 || pad.drill_nm > 0 || pad.layer_mask == 0 || board.num_layers() < 2 {
        return Vec::new();
    }
    let (mut offsets, spacing) = match arr.kind {
        ArrayKind::Area => (area_offsets(arr.pitch_nm), AREA_SPACING_NM),
        ArrayKind::Perimeter | ArrayKind::Rows => (axial_offsets(pad), PERIMETER_SPACING_NM),
    };
    offsets.sort_by_key(|o| (o.cost, quadrant(o.dx, o.dy), o.dx, o.dy));

    let has_outer = score_thermals && super::thermal_cost::has_outer_thermal_pours(board);
    let (pool_cap, quad_cap) = if has_outer {
        (MAX_CANDIDATES * 3, MAX_PER_QUADRANT * 2)
    } else {
        (MAX_CANDIDATES, MAX_PER_QUADRANT)
    };
    let mut kept: Vec<(u8, i64, i64, Candidate)> = Vec::new();
    let mut per_quadrant = [0usize; 4];
    for off in &offsets {
        if kept.len() == pool_cap {
            break;
        }
        let q = quadrant(off.dx, off.dy);
        if per_quadrant[q as usize] == quad_cap {
            continue;
        }
        let Some(geom) = access_geom(board, pad, off) else {
            break;
        };
        let v = &geom.via;
        let crowded = kept.iter().any(|(_, _, _, k)| {
            let o = &k.geom.via;
            ((o.x_nm - v.x_nm) as f64).hypot((o.y_nm - v.y_nm) as f64) < spacing
        });
        // The own-pad test is a cheap pre-filter for the full pad scan below.
        if crowded || (!allow_via_in_pad && pad_to_point_dist(pad, v.x_nm, v.y_nm) <= 0.0) {
            continue;
        }
        let legal = drc.is_via_legal(v, None)
            && geom.segs.iter().all(|s| drc.is_segment_legal(s, None))
            && (allow_via_in_pad || !is_via_in_smd_pad(board, v.x_nm, v.y_nm, v.diameter_nm));
        if legal {
            per_quadrant[q as usize] += 1;
            let surcharge = if has_outer {
                super::thermal_cost::spoke_surcharge(board, pad, &geom)
            } else {
                0
            };
            kept.push((
                q,
                off.dx,
                off.dy,
                Candidate {
                    geom,
                    cost: off.cost.saturating_add(surcharge),
                    #[cfg(test)]
                    quadrant: q,
                },
            ));
        }
    }
    if !has_outer {
        return kept.into_iter().map(|(_, _, _, c)| c).collect();
    }
    kept.sort_by_key(|&(q, dx, dy, ref c)| (c.cost, q, dx, dy));
    let mut final_kept = Vec::with_capacity(MAX_CANDIDATES);
    let mut final_quad = [0usize; 4];
    for (q, _, _, cand) in kept {
        if final_kept.len() == MAX_CANDIDATES {
            break;
        }
        if final_quad[q as usize] < MAX_PER_QUADRANT {
            final_quad[q as usize] += 1;
            final_kept.push(cand);
        }
    }
    final_kept
}
