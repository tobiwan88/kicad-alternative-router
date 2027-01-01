use crate::crosstalk::CrosstalkField;
use crate::geom::dist_pt_obb;
use crate::grid_snap::{checked_grid_dims, GridSpec};
use crate::ir::{BoardIR, NetId, PadIR, PadShape};

mod build;
mod cells;
#[cfg(test)]
mod tests;

pub const COST_MAX: u32 = 0xFFFF_FFFF;

/// Flat Structure-of-Arrays (SoA) routing grid with bitset obstacle masks.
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
        let origin_nm = (board.bbox_nm.0, board.bbox_nm.1);
        let spec = GridSpec {
            origin_nm,
            pitch_nm,
        };
        Self::build_at(board, spec)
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
        let total = width.checked_mul(height)?.checked_mul(layers)?;
        if total > max_total_cells {
            return None;
        }
        let spec = GridSpec {
            origin_nm,
            pitch_nm,
        };
        Some(Self::build_dims(board, spec, width, height))
    }

    pub fn build_at(board: &BoardIR, spec: GridSpec) -> Self {
        if let Some((w, h, _)) = checked_grid_dims(board, spec) {
            return Self::build_dims(board, spec, w, h);
        }
        let fallback = GridSpec {
            pitch_nm: choose_grid_pitch_nm(board, None),
            origin_nm: (board.bbox_nm.0, board.bbox_nm.1),
        };
        let (w, h, _) = checked_grid_dims(board, fallback).unwrap_or((1, 1, 1));
        Self::build_dims(board, fallback, w, h)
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
#[path = "grid_type_tests.rs"]
mod grid_type_tests;
