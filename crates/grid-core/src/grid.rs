use crate::crosstalk::CrosstalkField;
use crate::geom::{
    dist_pt_obb, dist_pt_polygon_boundary, dist_pt_polygon_with_holes, point_in_polygon,
};
use crate::grid_snap::{checked_grid_dims, GridSpec};
use crate::ir::{BoardIR, NetId, PadIR, PadShape};
use rayon::prelude::*;

pub const COST_MAX: u32 = 0xFFFF_FFFF;

/// Flat Structure-of-Arrays (SoA) routing grid with bitset obstacle masks.
/// Designed so M2 can mirror these flat buffers directly into Apple Silicon unified memory (`MTLResourceStorageModeShared`).
pub struct RoutingGrid {
    pub width: usize,
    pub height: usize,
    pub layers: usize,
    pub pitch_nm: i64,
    pub origin_x_nm: i64,
    pub origin_y_nm: i64,
    /// 1 bit per `(layer, y, x)` cell: blocked by board outline, edge clearance, or wire keepouts.
    pub static_obs_bits: Vec<u64>,
    /// 1 bit per `(y, x)` 2D cell: blocked for through-hole vias (edge clearance, via keepouts, static PTH holes).
    pub via_block_bits: Vec<u64>,
    /// Per `(layer, y, x)`: plane net_id covering this cell (0 = none).
    pub plane_net: Vec<u32>,
    /// Dynamic PathFinder wire occupancy per `(layer, y, x)`.
    pub occ_count: Vec<u16>,
    /// Dynamic PathFinder 2D via occupancy per `(y, x)`.
    pub via_occ_count: Vec<u16>,
    /// Dynamic PathFinder historical congestion cost per `(layer, y, x)` (fixed-point, base = 100).
    pub hist_cost: Vec<u32>,
    /// Dynamic PathFinder historical congestion cost for 2D via columns (base = 100).
    pub via_hist_cost: Vec<u32>,
    /// Precomputed clearance halo offset stamps `(dx, dy)` per netclass index.
    pub wire_halo_stamps: Vec<Vec<(i32, i32)>>,
    /// Precomputed via clearance halo offset stamps `(dx, dy)` per netclass index.
    pub via_halo_stamps: Vec<Vec<(i32, i32)>>,
    /// Fast O(1) per-profile pad obstacle ownership grids:
    /// `0` = clear, `net_id` = owned solely by `net_id`, `u32::MAX` = blocked for all nets.
    /// Indexed by `class_to_profile[class_id]` (fallback) or `net_to_profile[net_id - 1]` (exact per-net rules).
    pub class_to_profile: Vec<usize>,
    pub net_to_profile: Vec<usize>,
    pub profile_pad_owner: Vec<Vec<u32>>,
    pub profile_via_owner: Vec<Vec<u32>>,
    pub profile_wire_halo_stamps: Vec<Vec<(i32, i32)>>,
    pub profile_via_halo_stamps: Vec<Vec<(i32, i32)>>,
    /// Soft routing penalty near pads (helps avoid starving thermal spokes on outer copper pours).
    pub pad_proximity_penalty: Vec<u16>,
    /// Per `(y, x)` 2D column penalty for placing through-hole vias on/near small SMD pads:
    /// `2` = via center on SMD copper, `1` = near-pad collar, `0` = clear.
    pub smd_via_penalty: Vec<u16>,
    /// Per `(layer, y, x)`: `1` iff this routing layer has a solid adjacent reference
    /// plane at this column (see `RoutingGrid::build`); always `1` on <=2-layer boards.
    pub ref_plane_solid: Vec<u8>,
    /// Dynamic crosstalk occupancy per `(layer, y, x)` (zeroed by `clone_clean`).
    pub crosstalk_occ: Vec<u16>,
    /// Direction- and net-owner-aware 3W crosstalk field.
    pub crosstalk: CrosstalkField,
}

pub(crate) fn max_cells(layers: usize) -> i64 {
    match layers {
        12.. => 2_400_000,
        8.. => 2_100_000,
        6.. => 1_800_000,
        _ => 1_400_000,
    }
}

#[inline]
pub fn choose_grid_pitch_nm(board: &BoardIR, override_um: Option<u32>) -> i64 {
    if let Some(um) = override_um {
        return (um as i64 * 1_000).max(50_000);
    }
    let w = (board.bbox_nm.2 - board.bbox_nm.0).max(1);
    let h = (board.bbox_nm.3 - board.bbox_nm.1).max(1);
    let l = board.num_layers() as i64;
    let min_pitch = if board.pads.len() > 1_200 {
        125_000
    } else {
        100_000
    };
    let base = ((board.rules.min_track_width_nm + board.rules.min_clearance_nm) / 2)
        .clamp(min_pitch, 175_000);
    let mut pitch = base;
    let max_cells = max_cells(l as usize);
    while ((w / pitch) + 2) * ((h / pitch) + 2) * l > max_cells && pitch < 400_000 {
        pitch += 25_000;
    }
    pitch
}

fn make_circle_stamp(radius_cells: i32) -> Vec<(i32, i32)> {
    let mut pts = Vec::new();
    let r2 = radius_cells * radius_cells;
    for dy in -radius_cells..=radius_cells {
        for dx in -radius_cells..=radius_cells {
            if dx * dx + dy * dy <= r2 {
                pts.push((dx, dy));
            }
        }
    }
    pts
}

#[inline]
fn span_cells(
    lo_nm: i64,
    hi_nm: i64,
    origin_nm: i64,
    pitch_nm: i64,
    dim: usize,
) -> Option<(usize, usize)> {
    if dim == 0 || hi_nm < origin_nm {
        return None;
    }
    let i0 = (lo_nm.saturating_sub(origin_nm) / pitch_nm).max(0);
    let i1 = (hi_nm.saturating_sub(origin_nm) / pitch_nm)
        .saturating_add(1)
        .min(dim as i64 - 1);
    (i0 <= i1).then_some((i0 as usize, i1 as usize))
}

impl RoutingGrid {
    #[inline]
    pub fn span_x(&self, lo_nm: i64, hi_nm: i64) -> Option<(usize, usize)> {
        span_cells(lo_nm, hi_nm, self.origin_x_nm, self.pitch_nm, self.width)
    }

    #[inline]
    pub fn span_y(&self, lo_nm: i64, hi_nm: i64) -> Option<(usize, usize)> {
        span_cells(lo_nm, hi_nm, self.origin_y_nm, self.pitch_nm, self.height)
    }

    pub fn build(board: &BoardIR, pitch_nm: i64) -> Self {
        Self::build_at(
            board,
            GridSpec {
                pitch_nm,
                origin_nm: (board.bbox_nm.0, board.bbox_nm.1),
            },
        )
    }

    pub fn build_at(board: &BoardIR, spec: GridSpec) -> Self {
        Self::build_spec(board, spec)
    }

    pub fn build_roi(
        board: &BoardIR,
        origin_nm: (i64, i64),
        pitch_nm: i64,
        width: usize,
        height: usize,
        max_total_cells: usize,
    ) -> Option<Self> {
        let layers = board.num_layers();
        if pitch_nm < 25_000 || width < 2 || height < 2 || layers == 0 {
            return None;
        }
        let plane = width.checked_mul(height)?;
        let total = plane.checked_mul(layers)?;
        if total > max_total_cells {
            return None;
        }
        Some(Self::build_dims(
            board,
            origin_nm.0,
            origin_nm.1,
            pitch_nm,
            width,
            height,
        ))
    }

    fn build_spec(board: &BoardIR, spec: GridSpec) -> Self {
        let (pitch_nm, origin_x_nm, origin_y_nm, width, height) =
            match checked_grid_dims(board, spec) {
                Some((w, h, _)) => (
                    spec.pitch_nm.max(1),
                    spec.origin_nm.0,
                    spec.origin_nm.1,
                    w,
                    h,
                ),
                None => {
                    let fb = GridSpec {
                        pitch_nm: choose_grid_pitch_nm(board, None),
                        origin_nm: (board.bbox_nm.0, board.bbox_nm.1),
                    };
                    match checked_grid_dims(board, fb) {
                        Some((w, h, _)) => {
                            (fb.pitch_nm.max(1), fb.origin_nm.0, fb.origin_nm.1, w, h)
                        }
                        None => (fb.pitch_nm.max(1), fb.origin_nm.0, fb.origin_nm.1, 1, 1),
                    }
                }
            };
        Self::build_dims(board, origin_x_nm, origin_y_nm, pitch_nm, width, height)
    }

    fn build_dims(
        board: &BoardIR,
        origin_x_nm: i64,
        origin_y_nm: i64,
        pitch_nm: i64,
        width: usize,
        height: usize,
    ) -> Self {
        let layers = board.num_layers();
        let plane_cells = width * height;
        let total_cells = plane_cells * layers.max(1);

        let mut static_obs_bits = vec![0u64; total_cells.div_ceil(64)];
        let mut via_block_bits = vec![0u64; plane_cells.div_ceil(64)];
        let mut plane_net = vec![0u32; total_cells];

        let min_track_half = board.rules.min_track_width_nm / 2;
        let min_edge_wire = board.seg_edge_clearance_nm().saturating_add(min_track_half);
        let max_via_r = board
            .via_defs
            .iter()
            .map(|v| v.diameter_nm / 2)
            .max()
            .unwrap_or(300_000);
        let min_via_r = board
            .via_defs
            .iter()
            .map(|v| v.diameter_nm / 2)
            .min()
            .unwrap_or(250_000);
        let min_via_drill_r = board
            .via_defs
            .iter()
            .map(|v| v.drill_nm / 2)
            .min()
            .unwrap_or(150_000);
        let min_edge_via = board.via_edge_clearance_nm().saturating_add(min_via_r);

        // 1. Mark outside board outline & edge clearance margin (Rayon-parallel over rows on large grids).
        let outline_flags: Vec<u8> = if plane_cells >= 50_000 {
            (0..height)
                .into_par_iter()
                .flat_map_iter(|y| {
                    let yn = origin_y_nm + y as i64 * pitch_nm;
                    let outline = &board.outline_nm;
                    (0..width).map(move |x| {
                        let xn = origin_x_nm + x as i64 * pitch_nm;
                        let inside = point_in_polygon(xn, yn, outline);
                        let edge_d = if inside {
                            dist_pt_polygon_boundary(xn, yn, outline)
                        } else {
                            0.0
                        };
                        if !inside || edge_d < min_edge_wire as f64 {
                            2u8
                        } else if edge_d < min_edge_via as f64 {
                            1u8
                        } else {
                            0u8
                        }
                    })
                })
                .collect()
        } else {
            let mut flags = Vec::with_capacity(plane_cells);
            for y in 0..height {
                let yn = origin_y_nm + y as i64 * pitch_nm;
                for x in 0..width {
                    let xn = origin_x_nm + x as i64 * pitch_nm;
                    let inside = point_in_polygon(xn, yn, &board.outline_nm);
                    let edge_d = if inside {
                        dist_pt_polygon_boundary(xn, yn, &board.outline_nm)
                    } else {
                        0.0
                    };
                    flags.push(if !inside || edge_d < min_edge_wire as f64 {
                        2u8
                    } else if edge_d < min_edge_via as f64 {
                        1u8
                    } else {
                        0u8
                    });
                }
            }
            flags
        };
        for y in 0..height {
            let row_base = y * width;
            for x in 0..width {
                let f = outline_flags[row_base + x];
                if f == 2 {
                    for l in 0..layers {
                        set_bit(&mut static_obs_bits, (l * height + y) * width + x);
                    }
                    set_bit(&mut via_block_bits, row_base + x);
                } else if f == 1 {
                    set_bit(&mut via_block_bits, row_base + x);
                }
            }
        }

        // 2. Mark keepouts (wire & via).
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
            let Some((gx0, gx1)) = span_cells(
                ko.bbox_nm.0.saturating_sub(pad_max),
                ko.bbox_nm.2.saturating_add(pad_max),
                origin_x_nm,
                pitch_nm,
                width,
            ) else {
                continue;
            };
            let Some((gy0, gy1)) = span_cells(
                ko.bbox_nm.1.saturating_sub(pad_max),
                ko.bbox_nm.3.saturating_add(pad_max),
                origin_y_nm,
                pitch_nm,
                height,
            ) else {
                continue;
            };
            for y in gy0..=gy1 {
                let yn = origin_y_nm + y as i64 * pitch_nm;
                for x in gx0..=gx1 {
                    let xn = origin_x_nm + x as i64 * pitch_nm;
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

        // 3. Mark static through-hole pad drills & NPTH holes as via-blocked (and pad copper handled dynamically per net).
        for pad in &board.pads {
            if !pad.is_through_hole && pad.net_id != 0 {
                continue;
            }
            let max_net_hole_clr = board
                .rules
                .net_hole_clearances
                .values()
                .copied()
                .max()
                .unwrap_or(0);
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
            let (extra_hc_wire_inner, extra_hc_wire_outer, extra_hc_via_outer, extra_hc_via_inner) =
                if is_npth {
                    (
                        tr.npth_track_inner_nm,
                        tr.npth_track_outer_nm,
                        tr.npth_via_outer_nm.max(tr.via_pad_outer_nm),
                        if layers <= 2 {
                            0
                        } else {
                            tr.npth_via_inner_nm.max(tr.via_pad_inner_nm)
                        },
                    )
                } else {
                    (
                        tr.pth_track_inner_nm,
                        tr.pth_track_outer_nm,
                        tr.pth_via_outer_nm.max(tr.via_pad_outer_nm),
                        if layers <= 2 {
                            0
                        } else {
                            tr.pth_via_inner_nm.max(tr.via_pad_inner_nm)
                        },
                    )
                };
            let extra_hc_via = extra_hc_via_outer.max(extra_hc_via_inner);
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
            let Some((gx0, gx1)) = span_cells(
                pad.x_nm.saturating_sub(pad_r),
                pad.x_nm.saturating_add(pad_r),
                origin_x_nm,
                pitch_nm,
                width,
            ) else {
                continue;
            };
            let Some((gy0, gy1)) = span_cells(
                pad.y_nm.saturating_sub(pad_r),
                pad.y_nm.saturating_add(pad_r),
                origin_y_nm,
                pitch_nm,
                height,
            ) else {
                continue;
            };
            for y in gy0..=gy1 {
                let yn = origin_y_nm + y as i64 * pitch_nm;
                for x in gx0..=gx1 {
                    let xn = origin_x_nm + x as i64 * pitch_nm;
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

        // 4. Populate `plane_net` map (planes are sorted smallest-area first, so first hit wins!).
        for p in &board.planes {
            let l = p.layer_idx;
            let Some((gx0, gx1)) =
                span_cells(p.bbox_nm.0, p.bbox_nm.2, origin_x_nm, pitch_nm, width)
            else {
                continue;
            };
            let Some((gy0, gy1)) =
                span_cells(p.bbox_nm.1, p.bbox_nm.3, origin_y_nm, pitch_nm, height)
            else {
                continue;
            };
            for y in gy0..=gy1 {
                let yn = origin_y_nm + y as i64 * pitch_nm;
                for x in gx0..=gx1 {
                    let idx = (l * height + y) * width + x;
                    if plane_net[idx] != 0 {
                        continue;
                    }
                    let xn = origin_x_nm + x as i64 * pitch_nm;
                    if point_in_polygon(xn, yn, &p.polygon_nm) {
                        plane_net[idx] = p.net_id;
                    }
                }
            }
        }

        // 4b. SMD via penalty, reference-plane solidity, and crosstalk occupancy buffers.
        // Through-hole vias pierce every layer, so the SMD penalty is 2D (per column) and
        // applies regardless of each pad's layer_mask. Large exposed thermal pads
        // (>= 2 mm minimum dimension, i.e. half-dimension >= 1_000_000 nm) are exempt.
        let mut smd_via_penalty = vec![0u16; plane_cells];
        let edge_margin = min_via_r.min(100_000) as f64;
        for pad in &board.pads {
            if pad.is_through_hole || pad.hx_nm.min(pad.hy_nm) >= 1_000_000 {
                continue;
            }
            let reach = pad.bound_r_nm.saturating_add(edge_margin as i64);
            let Some((gx0, gx1)) = span_cells(
                pad.x_nm.saturating_sub(reach),
                pad.x_nm.saturating_add(reach),
                origin_x_nm,
                pitch_nm,
                width,
            ) else {
                continue;
            };
            let Some((gy0, gy1)) = span_cells(
                pad.y_nm.saturating_sub(reach),
                pad.y_nm.saturating_add(reach),
                origin_y_nm,
                pitch_nm,
                height,
            ) else {
                continue;
            };
            for y in gy0..=gy1 {
                let yn = origin_y_nm + y as i64 * pitch_nm;
                for x in gx0..=gx1 {
                    let xn = origin_x_nm + x as i64 * pitch_nm;
                    let d = pad_to_point_dist(pad, xn, yn);
                    let col = y * width + x;
                    if d <= 0.5 {
                        smd_via_penalty[col] = smd_via_penalty[col].max(2);
                    } else if d <= edge_margin {
                        smd_via_penalty[col] = smd_via_penalty[col].max(1);
                    }
                }
            }
        }

        let mut ref_plane_solid = vec![0u8; total_cells];
        if layers <= 2 {
            ref_plane_solid.fill(1u8);
        } else {
            for l in 0..layers {
                for y in 0..height {
                    for x in 0..width {
                        let col = y * width + x;
                        if get_bit(&via_block_bits, col) {
                            continue;
                        }
                        let adj_has_plane = l
                            .checked_sub(1)
                            .is_some_and(|adj| plane_net[(adj * height + y) * width + x] != 0)
                            || (l + 1 < layers
                                && plane_net[((l + 1) * height + y) * width + x] != 0);
                        if adj_has_plane {
                            ref_plane_solid[(l * height + y) * width + x] = 1u8;
                        }
                    }
                }
            }
        }
        let crosstalk_occ = vec![0u16; total_cells];

        // 5. Precompute per-netclass clearance halo stamps + O(1) pad ownership tables per distinct rule profile.
        // Profiles are grouped by (width, own clearance, class, own hole clearance, via def);
        // `profile_rep_nets[pi]` is a representative net whose own pair clearance drives
        // the halo stamps, while pad/segment stamping uses exact pair clearances.
        // Using the own-net clearance (never the max over foreign classes) keeps dense
        // Default<->Default corridors at the Default clearance instead of exploding to
        // e.g. a Default<->PoE clearance.
        let mut wire_halo_stamps = Vec::with_capacity(board.netclasses.len());
        let mut via_halo_stamps = Vec::with_capacity(board.netclasses.len());
        let mut profiles: Vec<(i64, i64, usize, i64, usize)> = Vec::new();
        let mut profile_rep_nets: Vec<NetId> = Vec::new();
        let mut class_to_profile = Vec::with_capacity(board.netclasses.len());
        for nc in &board.netclasses {
            let rep = board.nets.iter().find(|n| n.class_id == nc.id);
            let rep_net = rep.map(|n| n.id).unwrap_or(0);
            let own_clr = if rep_net > 0 {
                board.pair_clearance_nm(rep_net, rep_net)
            } else {
                nc.clearance_nm.max(board.rules.min_clearance_nm)
            };
            let own_hole = if rep_net > 0 {
                board.hole_clearance_for_net(rep_net)
            } else {
                board.rules.min_hole_clearance_nm
            };
            let track_w = rep.map(|n| n.width_nm).unwrap_or(nc.width_nm);
            let via_idx = rep
                .map(|n| n.via_def_idx)
                .unwrap_or(nc.via_def_idx)
                .min(board.via_defs.len() - 1);
            let w_r = nc.width_nm / 2 + own_clr;
            let r_cells_w = ((w_r + pitch_nm - 1) / pitch_nm).max(0) as i32;
            wire_halo_stamps.push(make_circle_stamp(r_cells_w.min(3)));
            let vd = &board.via_defs[via_idx];
            let v_r = vd.diameter_nm / 2 + own_clr;
            let r_cells_v = ((v_r + pitch_nm - 1) / pitch_nm).max(1) as i32;
            via_halo_stamps.push(make_circle_stamp(r_cells_v.min(4)));

            let key = (track_w, own_clr, nc.id, own_hole, via_idx);
            if let Some(pos) = profiles.iter().position(|&k| k == key) {
                class_to_profile.push(pos);
            } else {
                class_to_profile.push(profiles.len());
                profiles.push(key);
                profile_rep_nets.push(rep_net);
            }
        }
        // Extend profiles with unique per-net overrides so wide/HV nets get exact pad maps.
        let mut net_to_profile = Vec::with_capacity(board.nets.len());
        for net in &board.nets {
            let via_idx = net.via_def_idx.min(board.via_defs.len() - 1);
            let key = (
                net.width_nm,
                board.pair_clearance_nm(net.id, net.id),
                net.class_id,
                board.hole_clearance_for_net(net.id),
                via_idx,
            );
            if let Some(pos) = profiles.iter().position(|&k| k == key) {
                net_to_profile.push(pos);
            } else {
                net_to_profile.push(profiles.len());
                profiles.push(key);
                profile_rep_nets.push(net.id);
            }
        }

        let mut profile_pad_owner = Vec::with_capacity(profiles.len());
        let mut profile_via_owner = Vec::with_capacity(profiles.len());
        let mut profile_wire_halo_stamps: Vec<Vec<(i32, i32)>> = Vec::with_capacity(profiles.len());
        let mut profile_via_halo_stamps: Vec<Vec<(i32, i32)>> = Vec::with_capacity(profiles.len());
        let mut pad_proximity_penalty = vec![0u16; total_cells];
        let inner_hole_clr = board.rules.inner_pth_hole_clearance_nm;
        let min_hole_to_hole = board.rules.min_hole_to_hole_nm;

        for (pi, &(track_w, own_clr, _class_id, hole_clr_prof, via_idx)) in
            profiles.iter().enumerate()
        {
            let rep_net = profile_rep_nets[pi];
            let via_dia = board.via_defs[via_idx].diameter_nm;
            let via_drill = board.via_defs[via_idx].drill_nm;
            let mut pad_owner = vec![0u32; total_cells];
            let mut via_owner = vec![0u32; plane_cells];
            let track_half = track_w / 2;
            let via_r = via_dia / 2;
            let via_drill_r = via_drill / 2;
            let clr = own_clr.max(board.rules.min_clearance_nm);
            let wire_clr_halo = clr.max(tr.track_to_track_clearance_nm);
            let via_clr_halo = clr
                .max(tr.via_to_via_clearance_nm)
                .max(tr.via_to_track_clearance_nm);
            let wire_r_cells =
                (((track_w / 2 + wire_clr_halo + pitch_nm - 1) / pitch_nm).clamp(1, 3)) as i32;
            let via_r_cells =
                (((via_dia / 2 + via_clr_halo + pitch_nm - 1) / pitch_nm).clamp(1, 4)) as i32;
            profile_wire_halo_stamps.push(make_circle_stamp(wire_r_cells));
            profile_via_halo_stamps.push(make_circle_stamp(via_r_cells));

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
                let (extra_hc_wire, outer_hc_extra, extra_hc_via_outer, extra_hc_via_inner) =
                    if is_npth {
                        (
                            tr.npth_track_inner_nm,
                            tr.npth_track_outer_nm,
                            tr.npth_via_outer_nm.max(tr.via_pad_outer_nm),
                            if layers <= 2 {
                                0
                            } else {
                                tr.npth_via_inner_nm.max(tr.via_pad_inner_nm)
                            },
                        )
                    } else {
                        (
                            tr.pth_track_inner_nm,
                            tr.pth_track_outer_nm,
                            tr.pth_via_outer_nm.max(tr.via_pad_outer_nm),
                            if layers <= 2 {
                                0
                            } else {
                                tr.pth_via_inner_nm.max(tr.via_pad_inner_nm)
                            },
                        )
                    };
                let extra_hc_via = extra_hc_via_outer.max(extra_hc_via_inner);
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
                    .saturating_add(
                        via_r.saturating_add(pad_clr_via.max(pad_ihc_via)).max(
                            track_half
                                .saturating_add(pad_clr_wire.max(pad_ihc_wire).max(outer_hc_wire)),
                        ),
                    )
                    .saturating_add(if pi == 0 { prox_extra as i64 } else { 0 });
                let reach = if hh_via_foreign > min_hole_to_hole {
                    reach.max(
                        hole_r
                            .saturating_add(via_drill_r)
                            .saturating_add(hh_via_foreign),
                    )
                } else {
                    reach
                };
                let Some((gx0, gx1)) = span_cells(
                    pad.x_nm.saturating_sub(reach),
                    pad.x_nm.saturating_add(reach),
                    origin_x_nm,
                    pitch_nm,
                    width,
                ) else {
                    continue;
                };
                let Some((gy0, gy1)) = span_cells(
                    pad.y_nm.saturating_sub(reach),
                    pad.y_nm.saturating_add(reach),
                    origin_y_nm,
                    pitch_nm,
                    height,
                ) else {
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
                    let yn = origin_y_nm + y as i64 * pitch_nm;
                    for x in gx0..=gx1 {
                        let xn = origin_x_nm + x as i64 * pitch_nm;
                        let d_cu = pad_to_point_dist(pad, xn, yn);
                        let d_center = ((xn - pad.x_nm) as f64).hypot((yn - pad.y_nm) as f64);

                        if d_cu < t_req {
                            for l in 0..layers {
                                if (pad.layer_mask & (1u64 << l)) != 0 {
                                    let idx = (l * height + y) * width + x;
                                    if pad_owner[idx] == 0 {
                                        pad_owner[idx] = owner_val;
                                    } else if pad_owner[idx] != owner_val {
                                        pad_owner[idx] = u32::MAX;
                                    }
                                }
                            }
                        } else if pi == 0 && d_cu < prox_req {
                            // Outer-layer soft proximity penalty preserves GND thermal relief spokes.
                            // KiCad orthogonal thermal spokes are cardinal (+-x / +-y): penalize the
                            // spoke corridors strongly, off-axis approaches only mildly.
                            let spoke_hw = pad.hx_nm.min(pad.hy_nm).max(150_000) + clr;
                            let in_spoke_corridor = (xn - pad.x_nm).abs() <= spoke_hw
                                || (yn - pad.y_nm).abs() <= spoke_hw;
                            for l in 0..layers {
                                if (pad.layer_mask & (1u64 << l)) != 0 {
                                    let is_outer_layer = l == 0 || l + 1 == layers;
                                    let (bump, cap): (u16, u16) =
                                        if is_outer_pour_pad && is_outer_layer {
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
                                if pad_owner[idx] == 0 {
                                    pad_owner[idx] = owner_val;
                                } else if pad_owner[idx] != owner_val {
                                    pad_owner[idx] = u32::MAX;
                                }
                            }
                        }
                        if outer_hc_extra > 0
                            && pad.is_through_hole
                            && hole_r > 0
                            && d_center < h_req_wire_outer
                        {
                            for l in [0usize, layers.saturating_sub(1)] {
                                let idx = (l * height + y) * width + x;
                                if pad_owner[idx] == 0 {
                                    pad_owner[idx] = owner_val;
                                } else if pad_owner[idx] != owner_val {
                                    pad_owner[idx] = u32::MAX;
                                }
                            }
                        }
                        if d_cu < v_req
                            || (pad.is_through_hole && hole_r > 0 && d_center < h_req_via)
                        {
                            let c = y * width + x;
                            if via_owner[c] == 0 {
                                via_owner[c] = owner_val;
                            } else if via_owner[c] != owner_val {
                                via_owner[c] = u32::MAX;
                            }
                        }
                    }
                }
            }
            // Stamp pre-existing fixed/locked copper for incremental routing (foreign nets blocked; same net allowed).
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
                let Some((gx0, gx1)) = span_cells(
                    seg.ax_nm.min(seg.bx_nm).saturating_sub(r_max),
                    seg.ax_nm.max(seg.bx_nm).saturating_add(r_max),
                    origin_x_nm,
                    pitch_nm,
                    width,
                ) else {
                    continue;
                };
                let Some((gy0, gy1)) = span_cells(
                    seg.ay_nm.min(seg.by_nm).saturating_sub(r_max),
                    seg.ay_nm.max(seg.by_nm).saturating_add(r_max),
                    origin_y_nm,
                    pitch_nm,
                    height,
                ) else {
                    continue;
                };
                let rw_f = r_wire as f64 + 500.0;
                let rv_f = r_via as f64 + 500.0;
                for y in gy0..=gy1 {
                    let yn = origin_y_nm + y as i64 * pitch_nm;
                    for x in gx0..=gx1 {
                        let xn = origin_x_nm + x as i64 * pitch_nm;
                        let d = crate::geom::dist_pt_seg(
                            xn, yn, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm,
                        );
                        if d <= rw_f {
                            let idx = (seg.layer_idx * height + y) * width + x;
                            if pad_owner[idx] == 0 {
                                pad_owner[idx] = owner_val;
                            } else if pad_owner[idx] != owner_val {
                                pad_owner[idx] = u32::MAX;
                            }
                        }
                        if d <= rv_f {
                            let c = y * width + x;
                            if via_owner[c] == 0 {
                                via_owner[c] = owner_val;
                            } else if via_owner[c] != owner_val {
                                via_owner[c] = u32::MAX;
                            }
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
                let Some((gx0, gx1)) = span_cells(
                    v.x_nm.saturating_sub(r_max),
                    v.x_nm.saturating_add(r_max),
                    origin_x_nm,
                    pitch_nm,
                    width,
                ) else {
                    continue;
                };
                let Some((gy0, gy1)) = span_cells(
                    v.y_nm.saturating_sub(r_max),
                    v.y_nm.saturating_add(r_max),
                    origin_y_nm,
                    pitch_nm,
                    height,
                ) else {
                    continue;
                };
                let rw_outer_f = r_wire_outer as f64 + 500.0;
                let rw_inner_f = r_wire_inner as f64 + 500.0;
                let rv_f = r_via as f64 + 500.0;
                let tl = v.top_layer.min(layers.saturating_sub(1));
                let bl = v.bottom_layer.min(layers.saturating_sub(1));
                for y in gy0..=gy1 {
                    let yn = origin_y_nm + y as i64 * pitch_nm;
                    for x in gx0..=gx1 {
                        let xn = origin_x_nm + x as i64 * pitch_nm;
                        let d = ((xn - v.x_nm) as f64).hypot((yn - v.y_nm) as f64);
                        if d <= rw_outer_f.max(rw_inner_f) {
                            for l in tl..=bl {
                                let is_inner_l = l > 0 && l + 1 < layers;
                                if d <= if is_inner_l { rw_inner_f } else { rw_outer_f } {
                                    let idx = (l * height + y) * width + x;
                                    if pad_owner[idx] == 0 {
                                        pad_owner[idx] = owner_val;
                                    } else if pad_owner[idx] != owner_val {
                                        pad_owner[idx] = u32::MAX;
                                    }
                                }
                            }
                        }
                        if d <= rv_f {
                            let c = y * width + x;
                            if via_owner[c] == 0 {
                                via_owner[c] = owner_val;
                            } else if via_owner[c] != owner_val {
                                via_owner[c] = u32::MAX;
                            }
                        }
                    }
                }
            }
            profile_pad_owner.push(pad_owner);
            profile_via_owner.push(via_owner);
        }

        Self {
            width,
            height,
            layers,
            pitch_nm,
            origin_x_nm,
            origin_y_nm,
            static_obs_bits,
            via_block_bits,
            plane_net,
            occ_count: vec![0u16; total_cells],
            via_occ_count: vec![0u16; plane_cells],
            hist_cost: vec![100u32; total_cells],
            via_hist_cost: vec![100u32; plane_cells],
            wire_halo_stamps,
            via_halo_stamps,
            class_to_profile,
            net_to_profile,
            profile_pad_owner,
            profile_via_owner,
            profile_wire_halo_stamps,
            profile_via_halo_stamps,
            pad_proximity_penalty,
            smd_via_penalty,
            ref_plane_solid,
            crosstalk_occ,
            crosstalk: CrosstalkField::new(width, height, layers),
        }
    }

    #[inline]
    pub fn cell_idx(&self, x: usize, y: usize, l: usize) -> usize {
        (l * self.height + y) * self.width + x
    }

    #[inline]
    pub fn col_idx(&self, x: usize, y: usize) -> usize {
        y * self.width + x
    }

    #[inline]
    pub fn total_cells(&self) -> usize {
        self.width * self.height * self.layers
    }

    #[inline]
    pub fn cell_to_nm(&self, x: usize, y: usize) -> (i64, i64) {
        (
            self.origin_x_nm + x as i64 * self.pitch_nm,
            self.origin_y_nm + y as i64 * self.pitch_nm,
        )
    }

    #[inline]
    pub fn nm_to_cell_clamped(&self, x_nm: i64, y_nm: i64) -> (usize, usize) {
        let gx = (((x_nm - self.origin_x_nm) as f64 / self.pitch_nm as f64).round() as isize)
            .clamp(0, self.width as isize - 1) as usize;
        let gy = (((y_nm - self.origin_y_nm) as f64 / self.pitch_nm as f64).round() as isize)
            .clamp(0, self.height as isize - 1) as usize;
        (gx, gy)
    }

    #[inline]
    pub fn is_blocked(&self, x: usize, y: usize, l: usize) -> bool {
        get_bit(&self.static_obs_bits, self.cell_idx(x, y, l))
    }

    #[inline]
    pub fn is_via_blocked(&self, x: usize, y: usize) -> bool {
        get_bit(&self.via_block_bits, self.col_idx(x, y))
    }

    #[inline]
    pub fn plane_at(&self, x: usize, y: usize, l: usize) -> NetId {
        self.plane_net[self.cell_idx(x, y, l)]
    }

    #[inline]
    pub fn is_smd_via_penalized(&self, x: usize, y: usize) -> u16 {
        self.smd_via_penalty[self.col_idx(x, y)]
    }

    #[inline]
    pub fn has_solid_ref_plane(&self, x: usize, y: usize, l: usize) -> bool {
        self.ref_plane_solid[self.cell_idx(x, y, l)] != 0
    }

    /// Add crosstalk occupancy weight in a circle of `radius_cells` around `(x, y, l)`.
    #[inline]
    pub fn add_crosstalk_occ(
        &mut self,
        x: usize,
        y: usize,
        l: usize,
        radius_cells: i32,
        weight: u16,
    ) {
        let r = radius_cells.max(0);
        let r2 = r * r;
        for dy in -r..=r {
            for dx in -r..=r {
                if dx * dx + dy * dy > r2 {
                    continue;
                }
                let nx = x as i32 + dx;
                let ny = y as i32 + dy;
                if nx < 0 || ny < 0 || nx >= self.width as i32 || ny >= self.height as i32 {
                    continue;
                }
                let idx = self.cell_idx(nx as usize, ny as usize, l);
                self.crosstalk_occ[idx] = self.crosstalk_occ[idx].saturating_add(weight);
            }
        }
    }

    /// Remove crosstalk occupancy weight in the same circle `add_crosstalk_occ` stamps.
    #[inline]
    pub fn remove_crosstalk_occ(
        &mut self,
        x: usize,
        y: usize,
        l: usize,
        radius_cells: i32,
        weight: u16,
    ) {
        let r = radius_cells.max(0);
        let r2 = r * r;
        for dy in -r..=r {
            for dx in -r..=r {
                if dx * dx + dy * dy > r2 {
                    continue;
                }
                let nx = x as i32 + dx;
                let ny = y as i32 + dy;
                if nx < 0 || ny < 0 || nx >= self.width as i32 || ny >= self.height as i32 {
                    continue;
                }
                let idx = self.cell_idx(nx as usize, ny as usize, l);
                self.crosstalk_occ[idx] = self.crosstalk_occ[idx].saturating_sub(weight);
            }
        }
    }

    /// Add occupancy + clearance halo weight for a wire cell.
    #[inline]
    pub fn add_wire_occ(&mut self, x: usize, y: usize, l: usize, _class_id: usize) {
        let idx = self.cell_idx(x, y, l);
        self.occ_count[idx] = self.occ_count[idx].saturating_add(1);
    }

    #[inline]
    pub fn remove_wire_occ(&mut self, x: usize, y: usize, l: usize, _class_id: usize) {
        let idx = self.cell_idx(x, y, l);
        self.occ_count[idx] = self.occ_count[idx].saturating_sub(1);
    }

    #[inline]
    pub fn add_via_occ(&mut self, x: usize, y: usize) {
        let c = self.col_idx(x, y);
        self.via_occ_count[c] = self.via_occ_count[c].saturating_add(1);
        for l in 0..self.layers {
            let idx = self.cell_idx(x, y, l);
            self.occ_count[idx] = self.occ_count[idx].saturating_add(1);
        }
    }

    #[inline]
    pub fn remove_via_occ(&mut self, x: usize, y: usize) {
        let c = self.col_idx(x, y);
        self.via_occ_count[c] = self.via_occ_count[c].saturating_sub(1);
        for l in 0..self.layers {
            let idx = self.cell_idx(x, y, l);
            self.occ_count[idx] = self.occ_count[idx].saturating_sub(1);
        }
    }

    #[inline]
    pub fn is_pad_blocked_for(&self, class_id: usize, net_id: NetId, idx: usize) -> bool {
        let pi = self.class_to_profile[class_id.min(self.class_to_profile.len() - 1)];
        let owner = self.profile_pad_owner[pi][idx];
        owner != 0 && owner != net_id
    }

    #[inline]
    pub fn is_via_pad_blocked_for(&self, class_id: usize, net_id: NetId, col: usize) -> bool {
        let pi = self.class_to_profile[class_id.min(self.class_to_profile.len() - 1)];
        let owner = self.profile_via_owner[pi][col];
        owner != 0 && owner != net_id
    }

    /// Clone static geometry buffers with freshly zeroed dynamic PathFinder occupancy & history.
    pub fn clone_clean(&self) -> Self {
        let total_cells = self.total_cells();
        let plane_cells = self.width * self.height;
        Self {
            width: self.width,
            height: self.height,
            layers: self.layers,
            pitch_nm: self.pitch_nm,
            origin_x_nm: self.origin_x_nm,
            origin_y_nm: self.origin_y_nm,
            static_obs_bits: self.static_obs_bits.clone(),
            via_block_bits: self.via_block_bits.clone(),
            plane_net: self.plane_net.clone(),
            occ_count: vec![0u16; total_cells],
            via_occ_count: vec![0u16; plane_cells],
            hist_cost: vec![100u32; total_cells],
            via_hist_cost: vec![100u32; plane_cells],
            wire_halo_stamps: self.wire_halo_stamps.clone(),
            via_halo_stamps: self.via_halo_stamps.clone(),
            class_to_profile: self.class_to_profile.clone(),
            net_to_profile: self.net_to_profile.clone(),
            profile_pad_owner: self.profile_pad_owner.clone(),
            profile_via_owner: self.profile_via_owner.clone(),
            profile_wire_halo_stamps: self.profile_wire_halo_stamps.clone(),
            profile_via_halo_stamps: self.profile_via_halo_stamps.clone(),
            pad_proximity_penalty: self.pad_proximity_penalty.clone(),
            smd_via_penalty: self.smd_via_penalty.clone(),
            ref_plane_solid: self.ref_plane_solid.clone(),
            crosstalk_occ: vec![0u16; total_cells],
            crosstalk: CrosstalkField::new(self.width, self.height, self.layers),
        }
    }
}

#[inline]
pub fn pad_to_point_dist(pad: &PadIR, px: i64, py: i64) -> f64 {
    match pad.shape {
        PadShape::Circle => {
            let d = ((px - pad.x_nm) as f64).hypot((py - pad.y_nm) as f64) - pad.hx_nm as f64;
            d.max(0.0)
        }
        PadShape::Obb => dist_pt_obb(
            px,
            py,
            pad.x_nm,
            pad.y_nm,
            pad.hx_nm,
            pad.hy_nm,
            pad.corner_r_nm,
            pad.angle_deg,
        ),
    }
}

#[inline]
fn set_bit(bits: &mut [u64], idx: usize) {
    bits[idx >> 6] |= 1u64 << (idx & 63);
}

#[inline]
fn get_bit(bits: &[u64], idx: usize) -> bool {
    (bits[idx >> 6] & (1u64 << (idx & 63))) != 0
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::impedance::StackupIR;
    use crate::ir::{DesignRules, LayerIR, NetClassIR, NetIR, PlaneIR};
    use dsn_ses_io::dsn::DsnViaDef;

    fn layer_name(idx: usize, n: usize) -> String {
        if idx == 0 {
            "F.Cu".to_string()
        } else if idx + 1 == n {
            "B.Cu".to_string()
        } else {
            format!("In{}.Cu", idx)
        }
    }

    fn pad(
        id: usize,
        x_nm: i64,
        y_nm: i64,
        hx_nm: i64,
        hy_nm: i64,
        is_through_hole: bool,
    ) -> PadIR {
        PadIR {
            id,
            reference: format!("U{}", id),
            pad_num: "1".to_string(),
            net_id: 1,
            x_nm,
            y_nm,
            // SMD pads live only on F.Cu; the penalty must still apply (vias pierce all layers).
            layer_mask: 0b0001,
            shape: PadShape::Circle,
            hx_nm,
            hy_nm,
            corner_r_nm: 0,
            angle_deg: 0.0,
            is_through_hole,
            is_npth: false,
            drill_nm: if is_through_hole { 300_000 } else { 0 },
            local_clearance_nm: 0,
            bound_r_nm: ((hx_nm as f64).hypot(hy_nm as f64)) as i64,
        }
    }

    fn make_board(n_layers: usize, pads: Vec<PadIR>, planes: Vec<PlaneIR>) -> BoardIR {
        let layer_names: Vec<String> = (0..n_layers).map(|i| layer_name(i, n_layers)).collect();
        BoardIR {
            pad_zone_connections: Vec::new(),
            pad_thermals: Default::default(),
            name: "test".to_string(),
            layers: (0..n_layers)
                .map(|i| LayerIR {
                    index: i,
                    name: layer_names[i].clone(),
                    is_power_plane: i == 1 && n_layers >= 4,
                })
                .collect(),
            outline_nm: vec![
                (0, 0),
                (10_000_000, 0),
                (10_000_000, 10_000_000),
                (0, 10_000_000),
            ],
            bbox_nm: (0, 0, 10_000_000, 10_000_000),
            rules: DesignRules::default(),
            netclasses: vec![NetClassIR {
                id: 0,
                name: "Default".to_string(),
                width_nm: 200_000,
                clearance_nm: 200_000,
                via_def_idx: 0,
            }],
            nets: vec![NetIR {
                id: 1,
                name: "/GND".to_string(),
                class_id: 0,
                width_nm: 200_000,
                clearance_nm: 200_000,
                via_def_idx: 0,
                pad_ids: vec![0],
            }],
            pads,
            keepouts: Vec::new(),
            planes,
            via_defs: vec![DsnViaDef {
                name: "Via[0-3]_600:300_um".to_string(),
                diameter_nm: 600_000,
                drill_nm: 300_000,
                layers: layer_names.clone(),
            }],
            dominant_inner_plane_net: vec![None; n_layers],
            ref_pad_pair_clearance_nm: std::collections::HashMap::new(),
            stackup: StackupIR::default_fr4(&layer_names),
            fixed_segments: Vec::new(),
            fixed_vias: Vec::new(),
            tuning_profiles: Default::default(),
        }
    }

    const PITCH: i64 = 500_000;

    #[test]
    fn smd_via_penalty_marks_inside_and_collar_but_skips_pth_and_large_thermal() {
        let board = make_board(
            2,
            vec![
                // Small SMD pad centered exactly on cell (10, 10): radius 400_000 nm.
                pad(0, 5_000_000, 5_000_000, 400_000, 400_000, false),
                // Through-hole pad of the same size at cell (4, 4): never penalized.
                pad(1, 2_000_000, 2_000_000, 400_000, 400_000, true),
                // Large exposed thermal pad (2 mm min dimension) at cell (16, 16): exempt.
                pad(2, 8_000_000, 8_000_000, 1_000_000, 1_000_000, false),
            ],
            Vec::new(),
        );
        let grid = RoutingGrid::build(&board, PITCH);
        assert_eq!(grid.smd_via_penalty.len(), grid.width * grid.height);
        // Via center strictly inside the small SMD pad copper.
        assert_eq!(grid.is_smd_via_penalized(10, 10), 2);
        // Cell (11, 10) is 500_000 nm from pad center => 100_000 nm from copper edge,
        // exactly the edge_margin collar boundary (min_via_r 300_000 capped at 100_000).
        assert_eq!(grid.is_smd_via_penalized(11, 10), 1);
        // Cell (12, 10) is 600_000 nm from the copper edge: clear.
        assert_eq!(grid.is_smd_via_penalized(12, 10), 0);
        // PTH pads are ignored even at their center.
        assert_eq!(grid.is_smd_via_penalized(4, 4), 0);
        // Large thermal pads (>= 2 mm min dimension) are exempt, center included.
        assert_eq!(grid.is_smd_via_penalized(16, 16), 0);
    }

    fn half_plane_board() -> BoardIR {
        // GND plane on In1.Cu covering the left half (x <= 5_000_000) only,
        // plus a PTH pad at cell (8, 10) whose column is via-blocked.
        make_board(
            4,
            vec![pad(0, 4_000_000, 5_000_000, 400_000, 400_000, true)],
            vec![PlaneIR {
                pad_connection: Default::default(),
                id: 0,
                net_id: 1,
                layer_idx: 1,
                polygon_nm: vec![
                    (0, 0),
                    (5_000_000, 0),
                    (5_000_000, 10_000_000),
                    (0, 10_000_000),
                ],
                bbox_nm: (0, 0, 5_000_000, 10_000_000),
                area_nm2: 5e13,
                clearance_nm: 250_000,
                is_inner: true,
                thermal_gap_nm: 0,
                thermal_bridge_width_nm: 0,
                min_thickness_nm: 0,
                priority: 0,
                thermal_min_spokes: 2,
            }],
        )
    }

    #[test]
    fn ref_plane_solid_two_layer_is_all_solid() {
        let board = make_board(2, Vec::new(), Vec::new());
        let grid = RoutingGrid::build(&board, PITCH);
        assert_eq!(grid.ref_plane_solid.len(), grid.total_cells());
        assert!(grid.ref_plane_solid.iter().all(|&v| v == 1));
        assert!(grid.has_solid_ref_plane(0, 0, 0));
        assert!(grid.has_solid_ref_plane(10, 10, 1));
    }

    #[test]
    fn ref_plane_solid_four_layer_adjacent_only_and_via_blocked_columns_clear() {
        let board = half_plane_board();
        let grid = RoutingGrid::build(&board, PITCH);
        assert_eq!(grid.ref_plane_solid.len(), grid.total_cells());
        // Outer layer F.Cu (0) adjacent to the In1.Cu GND plane, inside plane extent.
        assert!(grid.has_solid_ref_plane(4, 10, 0));
        // In2.Cu (2) is also adjacent to In1.Cu.
        assert!(grid.has_solid_ref_plane(4, 10, 2));
        // The plane layer itself has no plane on an adjacent layer.
        assert!(!grid.has_solid_ref_plane(4, 10, 1));
        // B.Cu (3) borders only In2.Cu (no plane).
        assert!(!grid.has_solid_ref_plane(4, 10, 3));
        // Cell (16, 10) lies outside the half-plane extent.
        assert!(!grid.has_solid_ref_plane(16, 10, 0));
        // Cell (8, 10) is inside the plane extent but via-blocked by the PTH pad.
        assert!(grid.is_via_blocked(8, 10));
        assert!(!grid.has_solid_ref_plane(8, 10, 0));
    }

    #[test]
    fn crosstalk_occ_add_remove_symmetry_and_clone_clean_zeroes_it() {
        let board = half_plane_board();
        let mut grid = RoutingGrid::build(&board, PITCH);
        assert!(grid.crosstalk_occ.iter().all(|&v| v == 0));

        grid.add_crosstalk_occ(10, 10, 0, 1, 5);
        // Radius-1 circle: center + 4 axial neighbours; corners untouched.
        assert_eq!(grid.crosstalk_occ[grid.cell_idx(10, 10, 0)], 5);
        assert_eq!(grid.crosstalk_occ[grid.cell_idx(11, 10, 0)], 5);
        assert_eq!(grid.crosstalk_occ[grid.cell_idx(10, 9, 0)], 5);
        assert_eq!(grid.crosstalk_occ[grid.cell_idx(11, 11, 0)], 0);
        assert_eq!(grid.crosstalk_occ[grid.cell_idx(10, 10, 1)], 0);

        grid.remove_crosstalk_occ(10, 10, 0, 1, 3);
        assert_eq!(grid.crosstalk_occ[grid.cell_idx(10, 10, 0)], 2);
        // Removing more than present saturates at 0 (never wraps).
        grid.remove_crosstalk_occ(10, 10, 0, 1, u16::MAX);
        assert!(grid.crosstalk_occ.iter().all(|&v| v == 0));

        // Add/remove symmetry over a larger circle, clamped at the grid corner.
        grid.add_crosstalk_occ(0, 0, 2, 2, 7);
        grid.remove_crosstalk_occ(0, 0, 2, 2, 7);
        assert!(grid.crosstalk_occ.iter().all(|&v| v == 0));

        grid.add_crosstalk_occ(10, 10, 0, 2, 9);
        let clean = grid.clone_clean();
        assert!(clean.crosstalk_occ.iter().all(|&v| v == 0));
        // Static buffers survive clone_clean unchanged.
        assert_eq!(clean.smd_via_penalty, grid.smd_via_penalty);
        assert_eq!(clean.ref_plane_solid, grid.ref_plane_solid);
        assert_eq!(clean.plane_net, grid.plane_net);
        // The source grid keeps its dynamic occupancy.
        assert!(grid.crosstalk_occ.iter().any(|&v| v != 0));
    }

    fn outer_plane() -> PlaneIR {
        PlaneIR {
            pad_connection: Default::default(),
            id: 0,
            net_id: 1,
            layer_idx: 0,
            polygon_nm: vec![
                (0, 0),
                (10_000_000, 0),
                (10_000_000, 10_000_000),
                (0, 10_000_000),
            ],
            bbox_nm: (0, 0, 10_000_000, 10_000_000),
            area_nm2: 1e14,
            clearance_nm: 250_000,
            is_inner: false,
            thermal_gap_nm: 0,
            thermal_bridge_width_nm: 0,
            min_thickness_nm: 0,
            priority: 0,
            thermal_min_spokes: 2,
        }
    }

    #[test]
    fn thermal_spoke_corridor_penalized_more_than_diagonal() {
        // Pitch 100_000: pad at cell (50,50), hx=hy=200_000, clr=200_000 => spoke_hw=400_000.
        // Spoke cell (55,50): dx=500_000, dy=0 (in corridor), d_cu=300_000 => bump 24 (cap 54 < +65 plane floor).
        // Diagonal cell (55,55): dx=dy=500_000 (outside corridor), d_cu~507_106 => bump 6.
        let board = make_board(
            2,
            vec![pad(0, 5_000_000, 5_000_000, 200_000, 200_000, false)],
            vec![outer_plane()],
        );
        assert!(board.outer_pour_covers_pad(&board.pads[0]));
        let grid = RoutingGrid::build(&board, 100_000);
        let spoke = grid.pad_proximity_penalty[grid.cell_idx(55, 50, 0)];
        let diag = grid.pad_proximity_penalty[grid.cell_idx(55, 55, 0)];
        assert_eq!(spoke, 24, "cardinal spoke cell");
        assert_eq!(diag, 6, "off-axis diagonal cell");
        assert!(spoke > diag);
    }

    #[test]
    fn ordinary_pad_after_outer_pads_never_lowers_spoke_penalty() {
        // Two outer-pour pads 400_000 apart in y both stamp cell (55,52) at pitch 100_000:
        // offsets (500_000,+-200_000), d_cu~338_000, in spoke corridor => 24+24 = 48 (cap 54).
        // A later ordinary (net 2, no outer pour) pad stamps the same cell with bump 10 cap 28;
        // order-safe combine must keep 48.
        let mut ordinary = pad(2, 6_000_000, 5_200_000, 200_000, 200_000, false);
        ordinary.net_id = 2;
        let mut board = make_board(
            2,
            vec![
                pad(0, 5_000_000, 5_000_000, 200_000, 200_000, false),
                pad(1, 5_000_000, 5_400_000, 200_000, 200_000, false),
                ordinary,
            ],
            vec![outer_plane()],
        );
        board.nets.push(NetIR {
            id: 2,
            name: "/SIG".to_string(),
            class_id: 0,
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_def_idx: 0,
            pad_ids: vec![2],
        });
        let grid = RoutingGrid::build(&board, 100_000);
        assert_eq!(grid.pad_proximity_penalty[grid.cell_idx(55, 52, 0)], 48);
    }

    #[test]
    fn profile_halo_stamps_match_profiles_and_survive_clone_clean() {
        let board = make_board(
            2,
            vec![pad(0, 5_000_000, 5_000_000, 200_000, 200_000, false)],
            vec![outer_plane()],
        );
        let grid = RoutingGrid::build(&board, 100_000);
        assert_eq!(
            grid.profile_wire_halo_stamps.len(),
            grid.profile_pad_owner.len()
        );
        assert_eq!(
            grid.profile_via_halo_stamps.len(),
            grid.profile_via_owner.len()
        );
        assert!(!grid.profile_wire_halo_stamps.is_empty());
        assert!(grid.profile_wire_halo_stamps.iter().all(|s| !s.is_empty()));
        assert!(grid.profile_via_halo_stamps.iter().all(|s| !s.is_empty()));
        let clean = grid.clone_clean();
        assert_eq!(
            clean.profile_wire_halo_stamps,
            grid.profile_wire_halo_stamps
        );
        assert_eq!(clean.profile_via_halo_stamps, grid.profile_via_halo_stamps);
    }

    #[test]
    fn default_corridor_uses_own_clearance_not_class_pair_max() {
        // Default<->PoE = 0.50 mm but Default own clearance = 0.125 mm.
        // Row A (y=3mm): two Default pads, 0.30 mm edge gap; the midpoint cell is
        // 0.15 mm from each edge = track_half(0.025) + own(0.125) => not blocked.
        // Row B (y=7mm): Default/PoE pads, 0.35 mm edge gap; midpoint cell is
        // 0.175 mm from the PoE edge < 0.025 + 0.50 => blocked for Default.
        let mut a1 = pad(0, 4_750_000, 3_000_000, 100_000, 100_000, false);
        a1.net_id = 1;
        let mut a2 = pad(1, 5_250_000, 3_000_000, 100_000, 100_000, false);
        a2.net_id = 2;
        let mut b1 = pad(2, 4_625_000, 7_000_000, 100_000, 100_000, false);
        b1.net_id = 1;
        let mut b2 = pad(3, 5_175_000, 7_000_000, 100_000, 100_000, false);
        b2.net_id = 3;
        let mut board = make_board(2, vec![a1, a2, b1, b2], Vec::new());
        board.rules.min_clearance_nm = 125_000;
        board.rules.min_track_width_nm = 50_000;
        board.rules.class_pair_clearances.insert((0, 1), 500_000);
        board.netclasses = vec![
            NetClassIR {
                id: 0,
                name: "Default".to_string(),
                width_nm: 50_000,
                clearance_nm: 125_000,
                via_def_idx: 0,
            },
            NetClassIR {
                id: 1,
                name: "PoE".to_string(),
                width_nm: 50_000,
                clearance_nm: 125_000,
                via_def_idx: 0,
            },
        ];
        board.nets = vec![
            NetIR {
                id: 1,
                name: "SIG_A".to_string(),
                class_id: 0,
                width_nm: 50_000,
                clearance_nm: 125_000,
                via_def_idx: 0,
                pad_ids: vec![0, 2],
            },
            NetIR {
                id: 2,
                name: "SIG_B".to_string(),
                class_id: 0,
                width_nm: 50_000,
                clearance_nm: 125_000,
                via_def_idx: 0,
                pad_ids: vec![1],
            },
            NetIR {
                id: 3,
                name: "POE_NET".to_string(),
                class_id: 1,
                width_nm: 50_000,
                clearance_nm: 125_000,
                via_def_idx: 0,
                pad_ids: vec![3],
            },
        ];
        assert_eq!(board.pair_clearance_nm(1, 2), 125_000);
        assert_eq!(board.pair_clearance_nm(1, 3), 500_000);
        let grid = RoutingGrid::build(&board, 100_000);
        let mid_a = grid.cell_idx(50, 30, 0);
        assert!(
            !grid.is_pad_blocked_for(0, 1, mid_a),
            "midpoint of 0.30mm Default-Default gap must not be blocked"
        );
        let mid_b = grid.cell_idx(49, 70, 0);
        assert!(
            grid.is_pad_blocked_for(0, 1, mid_b),
            "midpoint of 0.35mm Default-PoE gap must be blocked"
        );
    }

    #[test]
    fn npth_local_clearance_blocks_static_and_via_on_all_layers() {
        let mut npth = pad(0, 5_000_000, 5_000_000, 1_600_000, 1_600_000, true);
        npth.net_id = 0;
        npth.layer_mask = 0;
        npth.drill_nm = 3_200_000;
        npth.local_clearance_nm = 1_550_000;
        let board = make_board(4, vec![npth], Vec::new());
        let grid = RoutingGrid::build(&board, 100_000);
        // Cell (80,50) is 3.0 mm from the pad center: inside drill/2 + track_half + 1.55 mm.
        for l in 0..4 {
            assert!(grid.is_blocked(80, 50, l), "layer {l}");
        }
        assert!(grid.is_via_blocked(80, 50));
        // Cell (86,50) is 3.6 mm away: clear on every layer.
        for l in 0..4 {
            assert!(!grid.is_blocked(86, 50, l), "layer {l}");
        }
        assert!(!grid.is_via_blocked(86, 50));
    }

    #[test]
    fn choose_grid_pitch_uses_100um_floor_on_compact_fine_pitch_board() {
        let mut board = make_board(4, Vec::new(), Vec::new());
        board.rules.min_track_width_nm = 100_000;
        board.rules.min_clearance_nm = 100_000;
        assert_eq!(choose_grid_pitch_nm(&board, None), 100_000);
    }

    #[test]
    fn choose_grid_pitch_stays_within_cell_budget_on_12_layer_board() {
        let mut board = make_board(12, Vec::new(), Vec::new());
        board.rules.min_track_width_nm = 100_000;
        board.rules.min_clearance_nm = 100_000;
        board.outline_nm = vec![
            (0, 0),
            (100_000_000, 0),
            (100_000_000, 100_000_000),
            (0, 100_000_000),
        ];
        board.bbox_nm = (0, 0, 100_000_000, 100_000_000);
        let pitch = choose_grid_pitch_nm(&board, None);
        let cells = ((100_000_000 / pitch) + 2) * ((100_000_000 / pitch) + 2) * 12;
        assert!(cells <= 4_000_000, "pitch {pitch} cells {cells}");
    }

    #[test]
    fn choose_grid_pitch_uses_125um_floor_on_mega_board_within_cell_budget() {
        let pads: Vec<PadIR> = (0..1_201)
            .map(|i| pad(i, 1_000_000, 1_000_000, 200_000, 200_000, false))
            .collect();
        let mut board = make_board(14, pads, Vec::new());
        board.rules.min_track_width_nm = 100_000;
        board.rules.min_clearance_nm = 100_000;
        board.outline_nm = vec![
            (0, 0),
            (55_000_000, 0),
            (55_000_000, 40_000_000),
            (0, 40_000_000),
        ];
        board.bbox_nm = (0, 0, 55_000_000, 40_000_000);
        let pitch = choose_grid_pitch_nm(&board, None);
        assert_eq!(pitch, 125_000);
        let cells = ((55_000_000 / pitch) + 2) * ((40_000_000 / pitch) + 2) * 14;
        assert!(cells <= 2_400_000, "pitch {pitch} cells {cells}");
    }
}

#[cfg(test)]
#[path = "grid_type_tests.rs"]
mod grid_type_tests;
