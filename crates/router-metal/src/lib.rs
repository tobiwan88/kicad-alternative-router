//! Apple Silicon Metal compute backend for batched 3D distance-field routing & history updates.
//!
//! Uses runtime-compiled MSL (`device.new_library_with_source`) so it works with macOS
//! CommandLineTools without requiring full Xcode.app. Buffers use `MTLResourceOptions::StorageModeShared`
//! for zero-copy access on Apple Silicon Unified Memory.

use grid_core::{BoardIR, NetId, RoutingGrid, COST_MAX};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::path::Path;
use std::time::Instant;
use thiserror::Error;

pub const ORTHO_COST: u32 = 10;
pub const DIAG_COST: u32 = 14;

#[derive(Debug, Error)]
pub enum MetalError {
    #[error("Metal backend is only available on macOS")]
    UnsupportedPlatform,
    #[error("no Metal GPU device found")]
    NoDevice,
    #[error("Metal shader compilation failed: {0}")]
    ShaderCompile(String),
    #[error("Metal pipeline error: {0}")]
    Pipeline(String),
    #[error("Metal command buffer failed with status {0:?}")]
    Execution(String),
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("JSON error: {0}")]
    Json(#[from] serde_json::Error),
    #[error("invalid input: {0}")]
    InvalidInput(String),
    #[error("Metal backend unavailable on this platform")]
    Unavailable,
}

/// Validate packed-field dimensions and buffer lengths with checked arithmetic.
pub(crate) fn validate_packed_fields(
    w: usize,
    h: usize,
    layers: usize,
    batch: usize,
    init_dist_len: usize,
    cell_cost_len: usize,
    via_cost_len: usize,
) -> Result<(usize, usize, usize, usize, usize, usize), MetalError> {
    if w == 0 || h == 0 || layers == 0 || batch == 0 {
        return Err(MetalError::InvalidInput(format!(
            "zero dimension in packed fields (w={w}, h={h}, layers={layers}, batch={batch})"
        )));
    }
    if w > u32::MAX as usize
        || h > u32::MAX as usize
        || layers > u32::MAX as usize
        || batch > u32::MAX as usize
    {
        return Err(MetalError::InvalidInput(format!(
            "dimension exceeds u32 in packed fields (w={w}, h={h}, layers={layers}, batch={batch})"
        )));
    }
    let invalid = |what: &str| {
        MetalError::InvalidInput(format!("integer overflow computing {what} for packed fields (w={w}, h={h}, layers={layers}, batch={batch})"))
    };
    let plane = w.checked_mul(h).ok_or_else(|| invalid("plane"))?;
    let n3 = plane.checked_mul(layers).ok_or_else(|| invalid("n3"))?;
    let total = n3.checked_mul(batch).ok_or_else(|| invalid("total"))?;
    let total_v = plane.checked_mul(batch).ok_or_else(|| invalid("total_v"))?;
    let bytes3 = total
        .checked_mul(std::mem::size_of::<u32>())
        .ok_or_else(|| invalid("bytes3"))?;
    let bytes_v = total_v
        .checked_mul(std::mem::size_of::<u32>())
        .ok_or_else(|| invalid("bytes_v"))?;
    if init_dist_len != total {
        return Err(MetalError::InvalidInput(format!(
            "init_dist length {init_dist_len} != expected total {total} (w={w}, h={h}, layers={layers}, batch={batch})"
        )));
    }
    if cell_cost_len != total {
        return Err(MetalError::InvalidInput(format!(
            "cell_cost length {cell_cost_len} != expected total {total} (w={w}, h={h}, layers={layers}, batch={batch})"
        )));
    }
    if via_cost_len != total_v {
        return Err(MetalError::InvalidInput(format!(
            "via_cost_grid length {via_cost_len} != expected total_v {total_v} (w={w}, h={h}, layers={layers}, batch={batch})"
        )));
    }
    Ok((plane, n3, total, total_v, bytes3, bytes_v))
}

pub(crate) fn validate_history_lengths(occ_len: usize, hist_len: usize) -> Result<(), MetalError> {
    if occ_len > u32::MAX as usize {
        return Err(MetalError::InvalidInput(format!(
            "history length {occ_len} exceeds u32::MAX"
        )));
    }
    if occ_len != hist_len {
        return Err(MetalError::InvalidInput(format!(
            "occ_count length {occ_len} != hist_cost length {hist_len}"
        )));
    }
    occ_len
        .checked_mul(std::mem::size_of::<u32>())
        .ok_or_else(|| {
            MetalError::InvalidInput(format!(
                "integer overflow computing history bytes for n={occ_len}"
            ))
        })?;
    Ok(())
}

pub type BatchPaths = Vec<Option<Vec<(usize, usize, usize)>>>;

#[derive(Debug, Clone)]
pub struct BatchFieldTask {
    pub net_id: u32,
    pub class_id: usize,
    /// Start cells in full-grid coordinates `(gx, gy, layer)`.
    pub starts: Vec<(usize, usize, usize)>,
    /// Goal cells in full-grid coordinates `(gx, gy, layer)` (empty for PlaneDrop).
    pub goals: Vec<(usize, usize, usize)>,
    pub is_plane_drop: bool,
    pub drop_layer: usize,
    /// ROI bounding box in full-grid cell coordinates `(gx0, gy0, gx1, gy1)` inclusive.
    pub roi: (usize, usize, usize, usize),
}

/// One local-repair window routed by [`MetalBackend::solve_local_window_batch`].
#[derive(Debug, Clone)]
pub struct LocalWindowTask {
    pub window_id: usize,
    pub net_id: NetId,
    /// ROI `(gx0, gy0, gx1, gy1)` inclusive, in global grid coordinates.
    pub roi: (usize, usize, usize, usize),
    /// Start cells in global grid coordinates `(x, y, l)`.
    pub starts: Vec<(usize, usize, usize)>,
    /// Goal cells in global grid coordinates `(x, y, l)` (ignored for plane drops).
    pub goals: Vec<(usize, usize, usize)>,
    pub is_plane_drop: bool,
    pub drop_layer: usize,
    /// Optional per-layer plane multiplier override; empty (or `0`) = `plane_layer_mult`
    /// (which itself defaults to `1` when `0`).
    pub layer_bias_mult: Vec<u32>,
    /// Extra dynamic blocked global cells `(x, y, l)` for this window only.
    pub blocked_cells: Vec<(usize, usize, usize)>,
    /// Extra dynamic blocked global via columns `(x, y)` for this window only.
    pub blocked_vias: Vec<(usize, usize)>,
    /// Extra dynamic soft-penalized global cells `(x, y, l)` (traversable with `soft_cell_pen`).
    pub soft_cells: Vec<(usize, usize, usize)>,
    /// Extra dynamic soft-penalized global via columns `(x, y)` (traversable with `soft_via_pen`).
    pub soft_vias: Vec<(usize, usize)>,
    pub soft_cell_pen: u32,
    pub soft_via_pen: u32,
    pub via_cost: u32,
    pub plane_layer_mult: u32,
    pub smd_via_pen: u32,
    /// Additive plane-penalty floor (e.g. `60`/`30`), matching CPU Wave-1 semantics.
    pub plane_floor: u32,
    /// If true, a missing solid reference plane on an outer layer adds `40`, else `10`.
    pub high_speed_ref_pen: bool,
}

#[derive(Debug, Clone)]
pub struct LocalWindowResult {
    pub window_id: usize,
    /// `COST_MAX` if unreachable.
    pub best_cost: u32,
    pub converged: bool,
    pub path: Option<Vec<(usize, usize, usize)>>,
}

/// Pack one local-repair window into tile cost/dist/via buffers with exact CPU-parity
/// semantics: per-profile pad/via owners, `pad_proximity_penalty` skipped on the task's
/// own plane net, plane penalty `(ORTHO_COST * lm).max(plane_floor)` on foreign power-plane
/// layers, `40`/`10` missing-ref-plane penalty on outer layers, SMD via penalty
/// (`smd_via_pen` / `smd_via_pen / 2`), dynamic `blocked_cells`/`blocked_vias`, and starts
/// seeded at distance `0` (and made traversable at at most `ORTHO_COST`, as in `solve_batch_fields`).
///
/// `c_tile`/`d_tile` are `[layers][tile_h][tile_w]`, `v_tile` is `[tile_h][tile_w]`;
/// ROI cells beyond the tile stay `COST_MAX`. Slice contents are fully overwritten.
#[allow(clippy::too_many_arguments)]
pub fn pack_window_costs(
    board: &BoardIR,
    grid: &RoutingGrid,
    task: &LocalWindowTask,
    tile_w: usize,
    tile_h: usize,
    c_tile: &mut [u32],
    d_tile: &mut [u32],
    v_tile: &mut [u32],
) {
    let layers = grid.layers;
    for v in c_tile.iter_mut() {
        *v = COST_MAX;
    }
    for v in d_tile.iter_mut() {
        *v = COST_MAX;
    }
    for v in v_tile.iter_mut() {
        *v = COST_MAX;
    }
    if tile_w == 0 || tile_h == 0 || layers == 0 {
        return;
    }
    let plane = tile_w * tile_h;
    if c_tile.len() < plane * layers || d_tile.len() < plane * layers || v_tile.len() < plane {
        return;
    }
    let (gx0, gy0, gx1, gy1) = task.roi;
    if gx1 < gx0 || gy1 < gy0 {
        return;
    }
    let rw = (gx1 - gx0 + 1)
        .min(tile_w)
        .min(grid.width.saturating_sub(gx0));
    let rh = (gy1 - gy0 + 1)
        .min(tile_h)
        .min(grid.height.saturating_sub(gy0));
    if rw == 0 || rh == 0 {
        return;
    }

    let has_inner_planes =
        layers >= 4 && board.dominant_inner_plane_net.iter().any(|o| o.is_some());
    let pi = if grid.net_to_profile.is_empty() {
        0
    } else {
        grid.net_to_profile
            [(task.net_id.saturating_sub(1) as usize).min(grid.net_to_profile.len() - 1)]
    };
    let pad_owner: &[u32] = grid
        .profile_pad_owner
        .get(pi)
        .map(|v| v.as_slice())
        .unwrap_or(&[]);
    let via_owner: &[u32] = grid
        .profile_via_owner
        .get(pi)
        .map(|v| v.as_slice())
        .unwrap_or(&[]);
    let blocked_cells: std::collections::HashSet<(usize, usize, usize)> =
        task.blocked_cells.iter().copied().collect();
    let blocked_vias: std::collections::HashSet<(usize, usize)> =
        task.blocked_vias.iter().copied().collect();

    let layer_mult = |l: usize| -> u32 {
        match task.layer_bias_mult.get(l) {
            Some(&v) if v > 0 => v,
            _ if task.plane_layer_mult > 0 => task.plane_layer_mult,
            _ => 1,
        }
    };

    for l in 0..layers {
        let is_inner_plane = board
            .layers
            .get(l)
            .map(|lay| lay.is_power_plane)
            .unwrap_or(false);
        for ty in 0..rh {
            let gy = gy0 + ty;
            for tx in 0..rw {
                let gx = gx0 + tx;
                if blocked_cells.contains(&(gx, gy, l)) {
                    continue;
                }
                let gidx = grid.cell_idx(gx, gy, l);
                if gidx >= pad_owner.len() && !pad_owner.is_empty() {
                    continue;
                }
                let po = if pad_owner.is_empty() {
                    0
                } else {
                    pad_owner[gidx]
                };
                if grid.is_blocked(gx, gy, l) || (po != 0 && po != task.net_id) {
                    continue;
                }
                let occ = grid.occ_count.get(gidx).copied().unwrap_or(0) as f32;
                let hist = grid.hist_cost.get(gidx).copied().unwrap_or(100) as f32 / 100.0;
                let mut c = (ORTHO_COST as f32 * hist * (1.0 + 0.6 * occ)) as u32;
                let p_owner = grid.plane_net.get(gidx).copied().unwrap_or(0);
                if p_owner != task.net_id {
                    c = c.saturating_add(
                        grid.pad_proximity_penalty.get(gidx).copied().unwrap_or(0) as u32,
                    );
                }
                if p_owner != 0 && p_owner != task.net_id && is_inner_plane {
                    let lm = layer_mult(l);
                    c = c.saturating_add(ORTHO_COST.saturating_mul(lm).max(task.plane_floor));
                }
                if (l == 0 || l + 1 == layers)
                    && has_inner_planes
                    && !task.is_plane_drop
                    && !grid.has_solid_ref_plane(gx, gy, l)
                {
                    c = c.saturating_add(if task.high_speed_ref_pen { 40 } else { 10 });
                }
                let tidx = (l * tile_h + ty) * tile_w + tx;
                c_tile[tidx] = c.max(1);
            }
        }
    }

    for ty in 0..rh {
        let gy = gy0 + ty;
        for tx in 0..rw {
            let gx = gx0 + tx;
            if blocked_vias.contains(&(gx, gy)) {
                continue;
            }
            let col = gy * grid.width + gx;
            let vo = if via_owner.is_empty() {
                0
            } else {
                via_owner.get(col).copied().unwrap_or(0)
            };
            if !grid.is_via_blocked(gx, gy) && (vo == 0 || vo == task.net_id) {
                let v_occ = grid.via_occ_count.get(col).copied().unwrap_or(0) as f32;
                let v_hist = grid.via_hist_cost.get(col).copied().unwrap_or(100) as f32 / 100.0;
                let smd_p = grid.is_smd_via_penalized(gx, gy);
                let smd_add = if smd_p >= 2 {
                    task.smd_via_pen
                } else if smd_p == 1 {
                    task.smd_via_pen / 2
                } else {
                    0
                };
                v_tile[ty * tile_w + tx] = ((task.via_cost as f32 * v_hist * (1.0 + 0.6 * v_occ))
                    .max(1.0) as u32)
                    .saturating_add(smd_add);
            }
        }
    }

    if task.soft_cell_pen > 0 && !task.soft_cells.is_empty() {
        let soft_cells: std::collections::HashSet<(usize, usize, usize)> =
            task.soft_cells.iter().copied().collect();
        for (gx, gy, l) in soft_cells {
            if gx >= gx0 && gy >= gy0 && l < layers {
                let tx = gx - gx0;
                let ty = gy - gy0;
                if tx < rw && ty < rh {
                    let tidx = (l * tile_h + ty) * tile_w + tx;
                    if c_tile[tidx] != COST_MAX {
                        c_tile[tidx] = c_tile[tidx].saturating_add(task.soft_cell_pen);
                    }
                }
            }
        }
    }
    if task.soft_via_pen > 0 && !task.soft_vias.is_empty() {
        let soft_vias: std::collections::HashSet<(usize, usize)> =
            task.soft_vias.iter().copied().collect();
        for (gx, gy) in soft_vias {
            if gx >= gx0 && gy >= gy0 {
                let tx = gx - gx0;
                let ty = gy - gy0;
                if tx < rw && ty < rh {
                    let vidx = ty * tile_w + tx;
                    if v_tile[vidx] != COST_MAX {
                        v_tile[vidx] = v_tile[vidx].saturating_add(task.soft_via_pen);
                    }
                }
            }
        }
    }

    // Seed starts at distance 0 and ensure they are traversable (mirrors solve_batch_fields).
    for &(sx, sy, sl) in &task.starts {
        if sx >= gx0 && sx <= gx1 && sy >= gy0 && sy <= gy1 && sl < layers {
            let tx = sx - gx0;
            let ty = sy - gy0;
            if tx < tile_w && ty < tile_h {
                let tidx = (sl * tile_h + ty) * tile_w + tx;
                c_tile[tidx] = c_tile[tidx].clamp(1, ORTHO_COST);
                d_tile[tidx] = 0;
            }
        }
    }
    if !task.is_plane_drop {
        for &(gx, gy, gl) in &task.goals {
            if gx >= gx0 && gx <= gx1 && gy >= gy0 && gy <= gy1 && gl < layers {
                let tx = gx - gx0;
                let ty = gy - gy0;
                if tx < tile_w && ty < tile_h {
                    let tidx = (gl * tile_h + ty) * tile_w + tx;
                    if c_tile[tidx] == COST_MAX {
                        c_tile[tidx] = ORTHO_COST;
                    }
                }
            }
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CrossoverPoint {
    pub w: usize,
    pub h: usize,
    pub layers: usize,
    pub grid_cells: usize,
    pub batch: usize,
    pub total_batch_cells: usize,
    pub cpu_astar_st_ms: f64,
    pub cpu_astar_rayon_ms: f64,
    pub cpu_full_field_ms: f64,
    pub metal_batched_ms: f64,
    pub metal_vs_cpu_field_x: f64,
    pub metal_vs_astar_st_x: f64,
    pub metal_vs_astar_rayon_x: f64,
    pub winner: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CrossoverReport {
    pub device_name: String,
    pub recommended_min_batch: usize,
    pub recommended_min_batch_cells: usize,
    pub note: String,
    pub points: Vec<CrossoverPoint>,
}

#[cfg(target_os = "macos")]
mod macos {
    use super::*;
    use metal::objc::rc::autoreleasepool;
    use metal::{
        Buffer, CommandQueue, ComputePipelineState, Device, MTLCommandBufferStatus,
        MTLResourceOptions, MTLSize,
    };

    const MSL_SRC: &str = include_str!("kernels.metal");

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct BatchDims {
        w: u32,
        h: u32,
        layers: u32,
        batch: u32,
        via_cost: u32,
        ortho_cost: u32,
        diag_cost: u32,
        pres_fac_q8: u32,
    }

    pub struct MetalBackend {
        pub device_name: String,
        device: Device,
        queue: CommandQueue,
        pipe_sweep_x: ComputePipelineState,
        pipe_sweep_y: ComputePipelineState,
        pipe_relax_dv: ComputePipelineState,
        pipe_update_hist: ComputePipelineState,
        // Reusable unified-memory buffers (grow monotonically to avoid steady-state allocations).
        buf_dist_a: Option<(Buffer, usize)>,
        buf_dist_b: Option<(Buffer, usize)>,
        buf_cost: Option<(Buffer, usize)>,
        buf_via_cost: Option<(Buffer, usize)>,
        buf_changed: Buffer,
        buf_hist_occ: Option<(Buffer, usize)>,
        buf_hist_val: Option<(Buffer, usize)>,
    }

    fn ensure_buf<'a>(
        slot: &'a mut Option<(Buffer, usize)>,
        device: &Device,
        bytes: usize,
    ) -> &'a Buffer {
        let need = bytes.max(64);
        let realloc = match slot {
            Some((_, cap)) => *cap < need,
            None => true,
        };
        if realloc {
            // Round up to 16 KB page boundary for Apple Silicon unified memory efficiency.
            let cap = need.div_ceil(16384) * 16384;
            let buf = device.new_buffer(cap as u64, MTLResourceOptions::StorageModeShared);
            *slot = Some((buf, cap));
        }
        &slot.as_ref().unwrap().0
    }

    impl MetalBackend {
        pub fn new() -> Result<Self, MetalError> {
            let device = Device::system_default().ok_or(MetalError::NoDevice)?;
            let device_name = device.name().to_string();
            let queue = device.new_command_queue();
            let opts = metal::CompileOptions::new();
            let lib = device
                .new_library_with_source(MSL_SRC, &opts)
                .map_err(MetalError::ShaderCompile)?;

            let load_pipe = |name: &str| -> Result<ComputePipelineState, MetalError> {
                let f = lib
                    .get_function(name, None)
                    .map_err(|e| MetalError::Pipeline(format!("{name}: {e}")))?;
                device
                    .new_compute_pipeline_state_with_function(&f)
                    .map_err(|e| MetalError::Pipeline(format!("{name}: {e}")))
            };

            let pipe_sweep_x = load_pipe("sweep_x_bidir")?;
            let pipe_sweep_y = load_pipe("sweep_y_bidir")?;
            let pipe_relax_dv = load_pipe("relax_diag_and_vias")?;
            let pipe_update_hist = load_pipe("update_history_gpu")?;
            let buf_changed = device.new_buffer(4, MTLResourceOptions::StorageModeShared);

            Ok(Self {
                device_name,
                device,
                queue,
                pipe_sweep_x,
                pipe_sweep_y,
                pipe_relax_dv,
                pipe_update_hist,
                buf_dist_a: None,
                buf_dist_b: None,
                buf_cost: None,
                buf_via_cost: None,
                buf_changed,
                buf_hist_occ: None,
                buf_hist_val: None,
            })
        }

        /// Executes separable bidirectional 3D sweeps + diagonal/via relaxation on a packed batch.
        /// `init_dist`, `cell_cost`, `via_cost_grid` are flattened `[batch][layers][h][w]` (and `[batch][h][w]` for vias).
        /// Returns the converged distance field slice directly from unified memory.
        #[allow(clippy::too_many_arguments)]
        pub fn run_packed_fields(
            &mut self,
            w: usize,
            h: usize,
            layers: usize,
            batch: usize,
            via_cost: u32,
            init_dist: &[u32],
            cell_cost: &[u32],
            via_cost_grid: &[u32],
            max_rounds: usize,
        ) -> Result<Vec<u32>, MetalError> {
            let (_plane, _n3, total, total_v, bytes3, bytes_v) = validate_packed_fields(
                w,
                h,
                layers,
                batch,
                init_dist.len(),
                cell_cost.len(),
                via_cost_grid.len(),
            )?;

            let dims = BatchDims {
                w: w as u32,
                h: h as u32,
                layers: layers as u32,
                batch: batch as u32,
                via_cost,
                ortho_cost: ORTHO_COST,
                diag_cost: DIAG_COST,
                pres_fac_q8: 256,
            };

            let (res_is_a, rounds_done) =
                autoreleasepool(|| -> Result<(bool, usize), MetalError> {
                    let b_a = ensure_buf(&mut self.buf_dist_a, &self.device, bytes3);
                    let b_b = ensure_buf(&mut self.buf_dist_b, &self.device, bytes3);
                    let b_c = ensure_buf(&mut self.buf_cost, &self.device, bytes3);
                    let b_v = ensure_buf(&mut self.buf_via_cost, &self.device, bytes_v);

                    unsafe {
                        std::ptr::copy_nonoverlapping(
                            init_dist.as_ptr(),
                            b_a.contents() as *mut u32,
                            total,
                        );
                        std::ptr::copy_nonoverlapping(
                            init_dist.as_ptr(),
                            b_b.contents() as *mut u32,
                            total,
                        );
                        std::ptr::copy_nonoverlapping(
                            cell_cost.as_ptr(),
                            b_c.contents() as *mut u32,
                            total,
                        );
                        std::ptr::copy_nonoverlapping(
                            via_cost_grid.as_ptr(),
                            b_v.contents() as *mut u32,
                            total_v,
                        );
                    }

                    let rows = (batch * layers * h) as u64;
                    let cols = (batch * layers * w) as u64;
                    let total_u64 = total as u64;
                    let tg_1d = 64u64;
                    let tg_dv = 256u64.min(self.pipe_relax_dv.max_total_threads_per_threadgroup());
                    let dims_bytes = std::mem::size_of::<BatchDims>() as u64;
                    let dims_ptr = &dims as *const BatchDims as *const std::ffi::c_void;

                    let mut src_is_a = true;
                    let mut done = 0usize;
                    let burst = 4usize;

                    while done < max_rounds {
                        let steps = burst.min(max_rounds - done);
                        unsafe {
                            *(self.buf_changed.contents() as *mut u32) = 0;
                        }
                        let cmd = self.queue.new_command_buffer();
                        for _ in 0..steps {
                            let (src, dst) = if src_is_a { (b_a, b_b) } else { (b_b, b_a) };
                            let enc = cmd.new_compute_command_encoder();

                            // 1. Horizontal sweep in-place on `src`
                            enc.set_compute_pipeline_state(&self.pipe_sweep_x);
                            enc.set_buffer(0, Some(src), 0);
                            enc.set_buffer(1, Some(b_c), 0);
                            enc.set_bytes(2, dims_bytes, dims_ptr);
                            enc.set_buffer(3, Some(&self.buf_changed), 0);
                            enc.dispatch_threads(
                                MTLSize::new(rows, 1, 1),
                                MTLSize::new(tg_1d.min(rows.max(1)), 1, 1),
                            );
                            enc.memory_barrier_with_resources(&[src]);

                            // 2. Vertical sweep in-place on `src`
                            enc.set_compute_pipeline_state(&self.pipe_sweep_y);
                            enc.set_buffer(0, Some(src), 0);
                            enc.set_buffer(1, Some(b_c), 0);
                            enc.set_bytes(2, dims_bytes, dims_ptr);
                            enc.set_buffer(3, Some(&self.buf_changed), 0);
                            enc.dispatch_threads(
                                MTLSize::new(cols, 1, 1),
                                MTLSize::new(tg_1d.min(cols.max(1)), 1, 1),
                            );
                            enc.memory_barrier_with_resources(&[src]);

                            // 3. Diagonal + via ping-pong relaxation `src -> dst`
                            enc.set_compute_pipeline_state(&self.pipe_relax_dv);
                            enc.set_buffer(0, Some(src), 0);
                            enc.set_buffer(1, Some(dst), 0);
                            enc.set_buffer(2, Some(b_c), 0);
                            enc.set_buffer(3, Some(b_v), 0);
                            enc.set_bytes(4, dims_bytes, dims_ptr);
                            enc.set_buffer(5, Some(&self.buf_changed), 0);
                            enc.dispatch_threads(
                                MTLSize::new(total_u64, 1, 1),
                                MTLSize::new(tg_dv.min(total_u64.max(1)), 1, 1),
                            );
                            enc.end_encoding();

                            src_is_a = !src_is_a;
                            done += 1;
                        }
                        cmd.commit();
                        cmd.wait_until_completed();
                        if cmd.status() != MTLCommandBufferStatus::Completed {
                            return Err(MetalError::Execution(format!("{:?}", cmd.status())));
                        }
                        let changed = unsafe { *(self.buf_changed.contents() as *const u32) };
                        if changed == 0 {
                            break;
                        }
                    }
                    Ok((src_is_a, done))
                })?;
            let _ = rounds_done;

            let out_buf = if res_is_a {
                &self.buf_dist_a.as_ref().unwrap().0
            } else {
                &self.buf_dist_b.as_ref().unwrap().0
            };
            let mut out = vec![0u32; total];
            unsafe {
                std::ptr::copy_nonoverlapping(
                    out_buf.contents() as *const u32,
                    out.as_mut_ptr(),
                    total,
                );
            }
            Ok(out)
        }

        /// Parallel PathFinder history cost update executed directly on Apple M4 GPU.
        pub fn update_history(
            &mut self,
            occ_count: &[u16],
            hist_cost: &mut [u32],
            increment: u32,
        ) -> Result<(), MetalError> {
            validate_history_lengths(occ_count.len(), hist_cost.len())?;
            let n = occ_count.len();
            if n > u32::MAX as usize {
                return Err(MetalError::InvalidInput(format!(
                    "history length {n} exceeds u32::MAX"
                )));
            }
            if n == 0 {
                return Ok(());
            }
            let bytes = n.checked_mul(std::mem::size_of::<u32>()).ok_or_else(|| {
                MetalError::InvalidInput(format!(
                    "integer overflow computing history bytes for n={n}"
                ))
            })?;
            autoreleasepool(|| -> Result<(), MetalError> {
                let b_occ = ensure_buf(&mut self.buf_hist_occ, &self.device, bytes);
                let b_hist = ensure_buf(&mut self.buf_hist_val, &self.device, bytes);
                unsafe {
                    let op = b_occ.contents() as *mut u32;
                    for (i, &v) in occ_count.iter().enumerate() {
                        *op.add(i) = v as u32;
                    }
                    std::ptr::copy_nonoverlapping(
                        hist_cost.as_ptr(),
                        b_hist.contents() as *mut u32,
                        n,
                    );
                }
                let count_u32 = n as u32;
                let cmd = self.queue.new_command_buffer();
                let enc = cmd.new_compute_command_encoder();
                enc.set_compute_pipeline_state(&self.pipe_update_hist);
                enc.set_buffer(0, Some(b_occ), 0);
                enc.set_buffer(1, Some(b_hist), 0);
                enc.set_bytes(2, 4, &count_u32 as *const u32 as *const std::ffi::c_void);
                enc.set_bytes(3, 4, &increment as *const u32 as *const std::ffi::c_void);
                let tg = 256u64.min(self.pipe_update_hist.max_total_threads_per_threadgroup());
                enc.dispatch_threads(
                    MTLSize::new(n as u64, 1, 1),
                    MTLSize::new(tg.min(n as u64), 1, 1),
                );
                enc.end_encoding();
                cmd.commit();
                cmd.wait_until_completed();
                if cmd.status() != MTLCommandBufferStatus::Completed {
                    return Err(MetalError::Execution(format!("{:?}", cmd.status())));
                }
                unsafe {
                    std::ptr::copy_nonoverlapping(
                        b_hist.contents() as *const u32,
                        hist_cost.as_mut_ptr(),
                        n,
                    );
                }
                Ok(())
            })
        }

        /// Solves a batch of independent routing tasks using ROI-cropped tiles on Metal.
        /// Each tile is padded to `(tile_w, tile_h)` for the batch so all tasks dispatch in one GPU kernel burst.
        pub fn solve_batch_fields(
            &mut self,
            board: &BoardIR,
            grid: &RoutingGrid,
            tasks: &[BatchFieldTask],
            pres_fac: f32,
            via_cost: u32,
            plane_layer_mult: u32,
        ) -> Result<BatchPaths, MetalError> {
            if tasks.is_empty() {
                return Ok(Vec::new());
            }
            let layers = grid.layers;
            let has_inner_planes =
                layers >= 4 && board.dominant_inner_plane_net.iter().any(|o| o.is_some());
            let batch = tasks.len();
            let mut tile_w = 1usize;
            let mut tile_h = 1usize;
            for t in tasks {
                tile_w = tile_w.max(t.roi.2 - t.roi.0 + 1);
                tile_h = tile_h.max(t.roi.3 - t.roi.1 + 1);
            }
            let tile_w = tile_w.min(grid.width);
            let tile_h = tile_h.min(grid.height);
            let plane = tile_w * tile_h;
            let n3 = plane * layers;
            let total = n3 * batch;
            let total_v = plane * batch;

            let mut init_dist = vec![COST_MAX; total];
            let mut cell_cost = vec![COST_MAX; total];
            let mut via_cost_grid = vec![COST_MAX; total_v];

            // Pack tiles in parallel using Rayon for fast CPU->Unified-Memory preparation.
            let cost_chunks: Vec<_> = cell_cost.chunks_mut(n3).collect();
            let dist_chunks: Vec<_> = init_dist.chunks_mut(n3).collect();
            let via_chunks: Vec<_> = via_cost_grid.chunks_mut(plane).collect();

            tasks
                .par_iter()
                .zip(cost_chunks.into_par_iter())
                .zip(dist_chunks.into_par_iter())
                .zip(via_chunks.into_par_iter())
                .for_each(|(((t, c_tile), d_tile), v_tile)| {
                    let (gx0, gy0, gx1, gy1) = t.roi;
                    let rw = (gx1 - gx0 + 1).min(tile_w);
                    let rh = (gy1 - gy0 + 1).min(tile_h);
                    let pi = if grid.net_to_profile.is_empty() {
                        0
                    } else {
                        grid.net_to_profile[(t.net_id.saturating_sub(1) as usize)
                            .min(grid.net_to_profile.len() - 1)]
                    };
                    let pad_owner = &grid.profile_pad_owner[pi];
                    let via_owner = &grid.profile_via_owner[pi];

                    for (l, layer_ir) in board.layers.iter().enumerate().take(layers) {
                        let is_inner_plane = layer_ir.is_power_plane;
                        for ty in 0..rh {
                            let gy = gy0 + ty;
                            for tx in 0..rw {
                                let gx = gx0 + tx;
                                let gidx = grid.cell_idx(gx, gy, l);
                                let tidx = (l * tile_h + ty) * tile_w + tx;
                                let po = pad_owner[gidx];
                                if grid.is_blocked(gx, gy, l) || (po != 0 && po != t.net_id) {
                                    continue;
                                }
                                let occ = grid.occ_count[gidx] as f32;
                                let hist = grid.hist_cost[gidx] as f32 / 100.0;
                                let mut c =
                                    (ORTHO_COST as f32 * hist * (1.0 + pres_fac * occ)) as u32;
                                let p_owner = grid.plane_net[gidx];
                                if p_owner != t.net_id {
                                    c = c.saturating_add(grid.pad_proximity_penalty[gidx] as u32);
                                }
                                if (l == 0 || l + 1 == layers)
                                    && has_inner_planes
                                    && !t.is_plane_drop
                                    && !grid.has_solid_ref_plane(gx, gy, l)
                                {
                                    c = c.saturating_add(10);
                                }
                                if p_owner != 0 && p_owner != t.net_id && is_inner_plane {
                                    c = c.saturating_add(
                                        ORTHO_COST
                                            .saturating_mul(plane_layer_mult)
                                            .saturating_add(65),
                                    );
                                }
                                c_tile[tidx] = c.max(1);
                            }
                        }
                    }

                    for ty in 0..rh {
                        let gy = gy0 + ty;
                        for tx in 0..rw {
                            let gx = gx0 + tx;
                            let col = gy * grid.width + gx;
                            if !grid.is_via_blocked(gx, gy)
                                && (via_owner[col] == 0 || via_owner[col] == t.net_id)
                            {
                                let v_occ = grid.via_occ_count[col] as f32;
                                let v_hist = grid.via_hist_cost[col] as f32 / 100.0;
                                let smd_p = grid.is_smd_via_penalized(gx, gy);
                                let smd_add = if smd_p >= 2 {
                                    750
                                } else if smd_p == 1 {
                                    375
                                } else {
                                    0
                                };
                                v_tile[ty * tile_w + tx] =
                                    ((via_cost as f32 * v_hist * (1.0 + pres_fac * v_occ)).max(1.0)
                                        as u32)
                                        .saturating_add(smd_add);
                            }
                        }
                    }

                    // Ensure start and goal cells are traversable and seed start distances.
                    for &(sx, sy, sl) in &t.starts {
                        if sx >= gx0 && sx <= gx1 && sy >= gy0 && sy <= gy1 {
                            let tx = sx - gx0;
                            let ty = sy - gy0;
                            if tx < tile_w && ty < tile_h {
                                let tidx = (sl * tile_h + ty) * tile_w + tx;
                                c_tile[tidx] = c_tile[tidx].clamp(1, ORTHO_COST);
                                d_tile[tidx] = 0;
                            }
                        }
                    }
                    if !t.is_plane_drop {
                        for &(tx_g, ty_g, tl) in &t.goals {
                            if tx_g >= gx0 && tx_g <= gx1 && ty_g >= gy0 && ty_g <= gy1 {
                                let tx = tx_g - gx0;
                                let ty = ty_g - gy0;
                                if tx < tile_w && ty < tile_h {
                                    let tidx = (tl * tile_h + ty) * tile_w + tx;
                                    if c_tile[tidx] == COST_MAX {
                                        c_tile[tidx] = ORTHO_COST;
                                    }
                                }
                            }
                        }
                    }
                });

            let dist = self.run_packed_fields(
                tile_w,
                tile_h,
                layers,
                batch,
                via_cost,
                &init_dist,
                &cell_cost,
                &via_cost_grid,
                32,
            )?;

            // Deterministic steepest-descent path reconstruction from unified memory output.
            let mut results = Vec::with_capacity(batch);
            for (bi, t) in tasks.iter().enumerate() {
                let d_tile = &dist[bi * n3..(bi + 1) * n3];
                let c_tile = &cell_cost[bi * n3..(bi + 1) * n3];
                let v_tile = &via_cost_grid[bi * plane..(bi + 1) * plane];
                let (gx0, gy0, gx1, gy1) = t.roi;
                let rw = (gx1 - gx0 + 1).min(tile_w);
                let rh = (gy1 - gy0 + 1).min(tile_h);

                // Pick lowest-cost reachable goal cell.
                let mut best_goal: Option<(usize, usize, usize, u32)> = None;
                if t.is_plane_drop {
                    let l = t.drop_layer;
                    for ty in 0..rh {
                        let gy = gy0 + ty;
                        for tx in 0..rw {
                            let gx = gx0 + tx;
                            let tidx = (l * tile_h + ty) * tile_w + tx;
                            let dv = d_tile[tidx];
                            if dv != COST_MAX
                                && v_tile[ty * tile_w + tx] != COST_MAX
                                && grid.plane_at(gx, gy, l) == t.net_id
                                && best_goal.is_none_or(|bg| dv < bg.3)
                            {
                                best_goal = Some((tx, ty, l, dv));
                            }
                        }
                    }
                } else {
                    for &(gx, gy, gl) in &t.goals {
                        if gx < gx0 || gx > gx1 || gy < gy0 || gy > gy1 {
                            continue;
                        }
                        let tx = gx - gx0;
                        let ty = gy - gy0;
                        if tx >= tile_w || ty >= tile_h {
                            continue;
                        }
                        let dv = d_tile[(gl * tile_h + ty) * tile_w + tx];
                        if dv != COST_MAX && best_goal.is_none_or(|bg| dv < bg.3) {
                            best_goal = Some((tx, ty, gl, dv));
                        }
                    }
                }

                let Some((mut cx, mut cy, mut cl, _)) = best_goal else {
                    results.push(None);
                    continue;
                };

                // Backtrack strictly decreasing distances to a zero-distance start cell.
                let mut path = vec![(gx0 + cx, gy0 + cy, cl)];
                let max_steps = tile_w + tile_h + 256;
                let mut reached = false;
                for _ in 0..max_steps {
                    let cur_d = d_tile[(cl * tile_h + cy) * tile_w + cx];
                    if cur_d == 0 {
                        reached = true;
                        break;
                    }
                    let cur_c = c_tile[(cl * tile_h + cy) * tile_w + cx];
                    let diag_c = (cur_c.saturating_mul(DIAG_COST)) / ORTHO_COST;
                    let mut best_prev: Option<(usize, usize, usize, u32)> = None;

                    let dirs: [(i32, i32, u32); 8] = [
                        (-1, 0, cur_c),
                        (1, 0, cur_c),
                        (0, -1, cur_c),
                        (0, 1, cur_c),
                        (-1, -1, diag_c),
                        (1, -1, diag_c),
                        (-1, 1, diag_c),
                        (1, 1, diag_c),
                    ];
                    for (dx, dy, enter) in dirs {
                        let nx = cx as i32 + dx;
                        let ny = cy as i32 + dy;
                        if nx < 0 || nx >= rw as i32 || ny < 0 || ny >= rh as i32 {
                            continue;
                        }
                        let (nxu, nyu) = (nx as usize, ny as usize);
                        let nd = d_tile[(cl * tile_h + nyu) * tile_w + nxu];
                        if nd != COST_MAX
                            && nd < cur_d
                            && nd.saturating_add(enter) <= cur_d.saturating_add(2)
                            && best_prev.is_none_or(|bp| nd < bp.3)
                        {
                            best_prev = Some((nxu, nyu, cl, nd));
                        }
                    }
                    let vc = v_tile[cy * tile_w + cx];
                    if vc != COST_MAX {
                        for ol in 0..layers {
                            if ol == cl {
                                continue;
                            }
                            let nd = d_tile[(ol * tile_h + cy) * tile_w + cx];
                            if nd != COST_MAX
                                && nd < cur_d
                                && nd.saturating_add(vc) <= cur_d.saturating_add(2)
                                && best_prev.is_none_or(|bp| nd < bp.3)
                            {
                                best_prev = Some((cx, cy, ol, nd));
                            }
                        }
                    }
                    // Loose fallback if integer rounding created a 1-2 unit gap
                    if best_prev.is_none() {
                        for (dx, dy, _) in dirs {
                            let nx = cx as i32 + dx;
                            let ny = cy as i32 + dy;
                            if nx < 0 || nx >= rw as i32 || ny < 0 || ny >= rh as i32 {
                                continue;
                            }
                            let (nxu, nyu) = (nx as usize, ny as usize);
                            let nd = d_tile[(cl * tile_h + nyu) * tile_w + nxu];
                            if nd < cur_d && best_prev.is_none_or(|bp| nd < bp.3) {
                                best_prev = Some((nxu, nyu, cl, nd));
                            }
                        }
                        if vc != COST_MAX {
                            for ol in 0..layers {
                                if ol == cl {
                                    continue;
                                }
                                let nd = d_tile[(ol * tile_h + cy) * tile_w + cx];
                                if nd < cur_d && best_prev.is_none_or(|bp| nd < bp.3) {
                                    best_prev = Some((cx, cy, ol, nd));
                                }
                            }
                        }
                    }

                    if let Some((px, py, pl, _)) = best_prev {
                        cx = px;
                        cy = py;
                        cl = pl;
                        path.push((gx0 + cx, gy0 + cy, cl));
                    } else {
                        break;
                    }
                }
                if reached {
                    path.reverse();
                    results.push(Some(path));
                } else {
                    results.push(None);
                }
            }

            Ok(results)
        }

        /// Solves 1..=128 local-repair windows per unified-memory dispatch (chunking larger
        /// inputs), packing each window via [`pack_window_costs`] (CPU-parity costs) and
        /// reconstructing deterministic steepest-descent paths from the converged fields.
        pub fn solve_local_window_batch(
            &mut self,
            board: &BoardIR,
            grid: &RoutingGrid,
            windows: &[LocalWindowTask],
            max_rounds: usize,
        ) -> Result<Vec<LocalWindowResult>, MetalError> {
            if windows.is_empty() {
                return Ok(Vec::new());
            }
            let layers = grid.layers;
            let rounds = if max_rounds == 0 { 32 } else { max_rounds };
            let mut results: Vec<LocalWindowResult> = Vec::with_capacity(windows.len());

            for chunk in windows.chunks(128) {
                let batch = chunk.len();
                let mut tile_w = 1usize;
                let mut tile_h = 1usize;
                for t in chunk {
                    tile_w = tile_w.max(t.roi.2.saturating_sub(t.roi.0).saturating_add(1));
                    tile_h = tile_h.max(t.roi.3.saturating_sub(t.roi.1).saturating_add(1));
                }
                let tile_w = tile_w.min(grid.width.max(1));
                let tile_h = tile_h.min(grid.height.max(1));
                let plane = tile_w.checked_mul(tile_h).ok_or_else(|| {
                    MetalError::InvalidInput(format!(
                        "local window tile overflow: {tile_w}x{tile_h}"
                    ))
                })?;
                let n3 = plane.checked_mul(layers).ok_or_else(|| {
                    MetalError::InvalidInput(format!(
                        "local window volume overflow: {plane}x{layers}"
                    ))
                })?;
                let n3_batch = n3.checked_mul(batch).ok_or_else(|| {
                    MetalError::InvalidInput(format!("local window batch overflow: {n3}x{batch}"))
                })?;
                let plane_batch = plane.checked_mul(batch).ok_or_else(|| {
                    MetalError::InvalidInput(format!(
                        "local window plane batch overflow: {plane}x{batch}"
                    ))
                })?;
                let max_via = chunk.iter().map(|t| t.via_cost).max().unwrap_or(0);

                let mut init_dist = vec![COST_MAX; n3_batch];
                let mut cell_cost = vec![COST_MAX; n3_batch];
                let mut via_cost_grid = vec![COST_MAX; plane_batch];
                for (bi, t) in chunk.iter().enumerate() {
                    pack_window_costs(
                        board,
                        grid,
                        t,
                        tile_w,
                        tile_h,
                        &mut cell_cost[bi * n3..(bi + 1) * n3],
                        &mut init_dist[bi * n3..(bi + 1) * n3],
                        &mut via_cost_grid[bi * plane..(bi + 1) * plane],
                    );
                }

                // One unified-memory (MTLResourceStorageModeShared via run_packed_fields) dispatch.
                let dist = self.run_packed_fields(
                    tile_w,
                    tile_h,
                    layers,
                    batch,
                    max_via,
                    &init_dist,
                    &cell_cost,
                    &via_cost_grid,
                    rounds,
                )?;

                for (bi, t) in chunk.iter().enumerate() {
                    let d_tile = &dist[bi * n3..(bi + 1) * n3];
                    let c_tile = &cell_cost[bi * n3..(bi + 1) * n3];
                    let v_tile = &via_cost_grid[bi * plane..(bi + 1) * plane];
                    let (gx0, gy0, gx1, gy1) = t.roi;
                    let rw = (gx1.saturating_sub(gx0) + 1)
                        .min(tile_w)
                        .min(grid.width.saturating_sub(gx0));
                    let rh = (gy1.saturating_sub(gy0) + 1)
                        .min(tile_h)
                        .min(grid.height.saturating_sub(gy0));

                    let mut best_goal: Option<(usize, usize, usize, u32)> = None;
                    if t.is_plane_drop {
                        let l = t.drop_layer;
                        if l < layers {
                            for ty in 0..rh {
                                let gy = gy0 + ty;
                                for tx in 0..rw {
                                    let gx = gx0 + tx;
                                    let dv = d_tile[(l * tile_h + ty) * tile_w + tx];
                                    if dv != COST_MAX
                                        && v_tile[ty * tile_w + tx] != COST_MAX
                                        && grid.plane_at(gx, gy, l) == t.net_id
                                        && best_goal.is_none_or(|bg| dv < bg.3)
                                    {
                                        best_goal = Some((tx, ty, l, dv));
                                    }
                                }
                            }
                        }
                    } else {
                        for &(gx, gy, gl) in &t.goals {
                            if gx < gx0 || gx > gx1 || gy < gy0 || gy > gy1 || gl >= layers {
                                continue;
                            }
                            let (tx, ty) = (gx - gx0, gy - gy0);
                            if tx >= tile_w || ty >= tile_h {
                                continue;
                            }
                            let dv = d_tile[(gl * tile_h + ty) * tile_w + tx];
                            if dv != COST_MAX && best_goal.is_none_or(|bg| dv < bg.3) {
                                best_goal = Some((tx, ty, gl, dv));
                            }
                        }
                    }

                    let Some((mut cx, mut cy, mut cl, best_cost)) = best_goal else {
                        results.push(LocalWindowResult {
                            window_id: t.window_id,
                            best_cost: COST_MAX,
                            converged: false,
                            path: None,
                        });
                        continue;
                    };

                    // Deterministic steepest-descent backtrack to a zero-distance start.
                    let mut path = vec![(gx0 + cx, gy0 + cy, cl)];
                    let max_steps = tile_w + tile_h + 4 * layers * (tile_w + tile_h) + 256;
                    let mut reached = false;
                    for _ in 0..max_steps {
                        let cur_d = d_tile[(cl * tile_h + cy) * tile_w + cx];
                        if cur_d == 0 {
                            reached = true;
                            break;
                        }
                        let cur_c = c_tile[(cl * tile_h + cy) * tile_w + cx];
                        let diag_c = cur_c.saturating_mul(DIAG_COST) / ORTHO_COST;
                        let mut best_prev: Option<(usize, usize, usize, u32)> = None;
                        let dirs: [(i32, i32, u32); 8] = [
                            (-1, 0, cur_c),
                            (1, 0, cur_c),
                            (0, -1, cur_c),
                            (0, 1, cur_c),
                            (-1, -1, diag_c),
                            (1, -1, diag_c),
                            (-1, 1, diag_c),
                            (1, 1, diag_c),
                        ];
                        for (dx, dy, enter) in dirs {
                            let nx = cx as i32 + dx;
                            let ny = cy as i32 + dy;
                            if nx < 0 || nx >= rw as i32 || ny < 0 || ny >= rh as i32 {
                                continue;
                            }
                            let (nxu, nyu) = (nx as usize, ny as usize);
                            let nd = d_tile[(cl * tile_h + nyu) * tile_w + nxu];
                            if nd != COST_MAX
                                && nd < cur_d
                                && nd.saturating_add(enter) <= cur_d.saturating_add(2)
                                && best_prev.is_none_or(|bp| nd < bp.3)
                            {
                                best_prev = Some((nxu, nyu, cl, nd));
                            }
                        }
                        let vc = v_tile[cy * tile_w + cx];
                        if vc != COST_MAX {
                            for ol in 0..layers {
                                if ol == cl {
                                    continue;
                                }
                                let nd = d_tile[(ol * tile_h + cy) * tile_w + cx];
                                if nd != COST_MAX
                                    && nd < cur_d
                                    && nd.saturating_add(vc) <= cur_d.saturating_add(2)
                                    && best_prev.is_none_or(|bp| nd < bp.3)
                                {
                                    best_prev = Some((cx, cy, ol, nd));
                                }
                            }
                        }
                        if best_prev.is_none() {
                            for (dx, dy, _) in dirs {
                                let nx = cx as i32 + dx;
                                let ny = cy as i32 + dy;
                                if nx < 0 || nx >= rw as i32 || ny < 0 || ny >= rh as i32 {
                                    continue;
                                }
                                let (nxu, nyu) = (nx as usize, ny as usize);
                                let nd = d_tile[(cl * tile_h + nyu) * tile_w + nxu];
                                if nd != COST_MAX
                                    && nd < cur_d
                                    && best_prev.is_none_or(|bp| nd < bp.3)
                                {
                                    best_prev = Some((nxu, nyu, cl, nd));
                                }
                            }
                            if vc != COST_MAX {
                                for ol in 0..layers {
                                    if ol == cl {
                                        continue;
                                    }
                                    let nd = d_tile[(ol * tile_h + cy) * tile_w + cx];
                                    if nd != COST_MAX
                                        && nd < cur_d
                                        && best_prev.is_none_or(|bp| nd < bp.3)
                                    {
                                        best_prev = Some((cx, cy, ol, nd));
                                    }
                                }
                            }
                        }
                        if let Some((px, py, pl, _)) = best_prev {
                            cx = px;
                            cy = py;
                            cl = pl;
                            path.push((gx0 + cx, gy0 + cy, cl));
                        } else {
                            break;
                        }
                    }
                    let path = if reached {
                        path.reverse();
                        Some(path)
                    } else {
                        None
                    };
                    results.push(LocalWindowResult {
                        window_id: t.window_id,
                        best_cost,
                        converged: best_cost < COST_MAX,
                        path,
                    });
                }
            }
            Ok(results)
        }
    }
}

#[cfg(target_os = "macos")]
pub use macos::MetalBackend;

#[cfg(not(target_os = "macos"))]
pub struct MetalBackend {
    pub device_name: String,
}

#[cfg(not(target_os = "macos"))]
impl MetalBackend {
    pub fn new() -> Result<Self, MetalError> {
        Err(MetalError::UnsupportedPlatform)
    }
    #[allow(clippy::too_many_arguments)]
    pub fn run_packed_fields(
        &mut self,
        w: usize,
        h: usize,
        layers: usize,
        batch: usize,
        _via_cost: u32,
        init_dist: &[u32],
        cell_cost: &[u32],
        via_cost_grid: &[u32],
        _max_rounds: usize,
    ) -> Result<Vec<u32>, MetalError> {
        validate_packed_fields(
            w,
            h,
            layers,
            batch,
            init_dist.len(),
            cell_cost.len(),
            via_cost_grid.len(),
        )?;
        Err(MetalError::UnsupportedPlatform)
    }
    pub fn update_history(
        &mut self,
        occ_count: &[u16],
        hist_cost: &mut [u32],
        _increment: u32,
    ) -> Result<(), MetalError> {
        validate_history_lengths(occ_count.len(), hist_cost.len())?;
        Err(MetalError::UnsupportedPlatform)
    }
    pub fn solve_batch_fields(
        &mut self,
        _board: &BoardIR,
        _grid: &RoutingGrid,
        _tasks: &[BatchFieldTask],
        _pres_fac: f32,
        _via_cost: u32,
        _plane_layer_mult: u32,
    ) -> Result<BatchPaths, MetalError> {
        Err(MetalError::UnsupportedPlatform)
    }
    pub fn solve_local_window_batch(
        &mut self,
        _board: &BoardIR,
        _grid: &RoutingGrid,
        _windows: &[LocalWindowTask],
        _max_rounds: usize,
    ) -> Result<Vec<LocalWindowResult>, MetalError> {
        Err(MetalError::Unavailable)
    }
}

/// CPU reference Dijkstra for parity testing and crossover benchmarking.
#[allow(clippy::too_many_arguments)]
fn cpu_dijkstra_single(
    w: usize,
    h: usize,
    layers: usize,
    _via_cost: u32,
    cell_cost: &[u32],
    via_cost_grid: &[u32],
    start: (usize, usize, usize),
    goal: (usize, usize, usize),
    early_exit: bool,
) -> (Vec<u32>, u32) {
    #[derive(Copy, Clone, Eq, PartialEq)]
    struct Item {
        d: u32,
        idx: usize,
    }
    impl Ord for Item {
        fn cmp(&self, other: &Self) -> Ordering {
            other.d.cmp(&self.d).then_with(|| self.idx.cmp(&other.idx))
        }
    }
    impl PartialOrd for Item {
        fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
            Some(self.cmp(other))
        }
    }
    let plane = w * h;
    let n = plane * layers;
    let mut dist = vec![COST_MAX; n];
    let sidx = (start.2 * h + start.1) * w + start.0;
    let gidx = (goal.2 * h + goal.1) * w + goal.0;
    let mut heap = BinaryHeap::new();
    dist[sidx] = 0;
    heap.push(Item { d: 0, idx: sidx });

    let dirs: [(i32, i32, bool); 8] = [
        (1, 0, false),
        (-1, 0, false),
        (0, 1, false),
        (0, -1, false),
        (1, 1, true),
        (1, -1, true),
        (-1, 1, true),
        (-1, -1, true),
    ];

    while let Some(Item { d, idx }) = heap.pop() {
        if d > dist[idx] {
            continue;
        }
        if early_exit && idx == gidx {
            return (dist, d);
        }
        let l = idx / plane;
        let rem = idx % plane;
        let y = rem / w;
        let x = rem % w;
        for &(dx, dy, is_diag) in &dirs {
            let nx = x as i32 + dx;
            let ny = y as i32 + dy;
            if nx < 0 || nx >= w as i32 || ny < 0 || ny >= h as i32 {
                continue;
            }
            let nidx = (l * h + ny as usize) * w + nx as usize;
            let c = cell_cost[nidx];
            if c == COST_MAX {
                continue;
            }
            let step = if is_diag {
                (c * DIAG_COST) / ORTHO_COST
            } else {
                c
            };
            let nd = d.saturating_add(step);
            if nd < dist[nidx] {
                dist[nidx] = nd;
                heap.push(Item { d: nd, idx: nidx });
            }
        }
        let vc = via_cost_grid[rem];
        if vc != COST_MAX {
            for ol in 0..layers {
                if ol == l {
                    continue;
                }
                let nidx = ol * plane + rem;
                if cell_cost[nidx] == COST_MAX {
                    continue;
                }
                let nd = d.saturating_add(vc);
                if nd < dist[nidx] {
                    dist[nidx] = nd;
                    heap.push(Item { d: nd, idx: nidx });
                }
            }
        }
    }
    let gd = dist[gidx];
    (dist, gd)
}

/// CPU octilinear A* with early exit for honest crossover comparison against Metal batched fields.
#[allow(clippy::too_many_arguments)]
fn cpu_astar_early_exit(
    w: usize,
    h: usize,
    layers: usize,
    _via_cost: u32,
    cell_cost: &[u32],
    via_cost_grid: &[u32],
    start: (usize, usize, usize),
    goal: (usize, usize, usize),
) -> u32 {
    #[derive(Copy, Clone, Eq, PartialEq)]
    struct Item {
        f: u32,
        g: u32,
        idx: usize,
    }
    impl Ord for Item {
        fn cmp(&self, other: &Self) -> Ordering {
            other.f.cmp(&self.f).then_with(|| other.g.cmp(&self.g))
        }
    }
    impl PartialOrd for Item {
        fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
            Some(self.cmp(other))
        }
    }
    let octile = |x: usize, y: usize| -> u32 {
        let dx = x.abs_diff(goal.0) as u32;
        let dy = y.abs_diff(goal.1) as u32;
        let (mn, mx) = if dx < dy { (dx, dy) } else { (dy, dx) };
        mn * DIAG_COST + (mx - mn) * ORTHO_COST
    };
    let plane = w * h;
    let n = plane * layers;
    let mut dist = vec![COST_MAX; n];
    let sidx = (start.2 * h + start.1) * w + start.0;
    let gidx = (goal.2 * h + goal.1) * w + goal.0;
    let mut heap = BinaryHeap::new();
    dist[sidx] = 0;
    heap.push(Item {
        f: octile(start.0, start.1),
        g: 0,
        idx: sidx,
    });

    let dirs: [(i32, i32, bool); 8] = [
        (1, 0, false),
        (-1, 0, false),
        (0, 1, false),
        (0, -1, false),
        (1, 1, true),
        (1, -1, true),
        (-1, 1, true),
        (-1, -1, true),
    ];
    while let Some(Item { g, idx, .. }) = heap.pop() {
        if g > dist[idx] {
            continue;
        }
        if idx == gidx {
            return g;
        }
        let l = idx / plane;
        let rem = idx % plane;
        let y = rem / w;
        let x = rem % w;
        for &(dx, dy, is_diag) in &dirs {
            let nx = x as i32 + dx;
            let ny = y as i32 + dy;
            if nx < 0 || nx >= w as i32 || ny < 0 || ny >= h as i32 {
                continue;
            }
            let (nxu, nyu) = (nx as usize, ny as usize);
            let nidx = (l * h + nyu) * w + nxu;
            let c = cell_cost[nidx];
            if c == COST_MAX {
                continue;
            }
            let step = if is_diag {
                (c * DIAG_COST) / ORTHO_COST
            } else {
                c
            };
            let ng = g.saturating_add(step);
            if ng < dist[nidx] {
                dist[nidx] = ng;
                heap.push(Item {
                    f: ng.saturating_add(octile(nxu, nyu)),
                    g: ng,
                    idx: nidx,
                });
            }
        }
        let vc = via_cost_grid[rem];
        if vc != COST_MAX {
            for ol in 0..layers {
                if ol == l {
                    continue;
                }
                let nidx = ol * plane + rem;
                if cell_cost[nidx] == COST_MAX {
                    continue;
                }
                let ng = g.saturating_add(vc);
                if ng < dist[nidx] {
                    dist[nidx] = ng;
                    heap.push(Item {
                        f: ng.saturating_add(octile(x, y)),
                        g: ng,
                        idx: nidx,
                    });
                }
            }
        }
    }
    COST_MAX
}

fn median(vals: &mut [f64]) -> f64 {
    vals.sort_by(|a, b| a.partial_cmp(b).unwrap_or(Ordering::Equal));
    vals[vals.len() / 2]
}

/// Runs the honest empirical Apple M4 CPU↔Metal crossover benchmark across grid sizes & batch sizes.
pub fn run_crossover_benchmark(
    out_json_path: Option<&Path>,
) -> Result<CrossoverReport, MetalError> {
    let mut metal = MetalBackend::new()?;
    let configs = [
        (64usize, 64usize, 2usize),
        (128, 128, 4),
        (256, 256, 4),
        (512, 512, 4),
    ];
    let batches = [1usize, 4, 8, 16, 32, 64];
    let via_cost = 65u32;

    let mut points = Vec::new();
    let mut min_win_batch = usize::MAX;
    let mut min_win_cells = usize::MAX;

    for &(w, h, layers) in &configs {
        let plane = w * h;
        let n = plane * layers;
        let mut base_cost = vec![ORTHO_COST; n];
        let mut base_via = vec![via_cost; plane];

        // Deterministic obstacle walls forcing real maze detours & layer changes.
        for y in (h / 5)..(4 * h / 5) {
            if y % 12 < 9 {
                base_cost[y * w + w / 2] = COST_MAX;
                base_cost[(h + y) * w + (w / 3)] = COST_MAX;
            }
        }
        for x in (w / 4)..(3 * w / 4) {
            if x % 10 < 7 {
                base_via[(h / 2) * w + x] = COST_MAX;
            }
        }

        for &batch in &batches {
            if n * batch > 67_108_864 {
                // Guard unified memory budget for 512x512x4x64 (~268 MB per buffer x 4 > 1 GB).
                continue;
            }
            type StartGoalPair = ((usize, usize, usize), (usize, usize, usize));
            let pairs: Vec<StartGoalPair> = (0..batch)
                .map(|b| {
                    let sy = 2 + (b * 7) % (h - 4);
                    let gy = 2 + (h - 5 - ((b * 5) % (h - 4)));
                    ((2, sy, 0), (w - 3, gy, (b % layers)))
                })
                .collect();

            let mut init_dist = vec![COST_MAX; n * batch];
            let mut cell_cost = Vec::with_capacity(n * batch);
            let mut via_grid = Vec::with_capacity(plane * batch);
            for (b, &(s, _)) in pairs.iter().enumerate() {
                init_dist[b * n + (s.2 * h + s.1) * w + s.0] = 0;
                cell_cost.extend_from_slice(&base_cost);
                via_grid.extend_from_slice(&base_via);
            }

            // Warmup GPU
            let _ = metal.run_packed_fields(
                w, h, layers, batch, via_cost, &init_dist, &cell_cost, &via_grid, 12,
            )?;

            let reps = if n * batch > 8_000_000 { 3 } else { 5 };
            let mut m_times = Vec::with_capacity(reps);
            for _ in 0..reps {
                let t0 = Instant::now();
                let _ = metal.run_packed_fields(
                    w, h, layers, batch, via_cost, &init_dist, &cell_cost, &via_grid, 12,
                )?;
                m_times.push(t0.elapsed().as_secs_f64() * 1000.0);
            }
            let metal_ms = median(&mut m_times);

            // CPU single-thread A* (skip huge reps)
            let a_reps = if n * batch > 16_000_000 { 1 } else { 3 };
            let mut ast_times = Vec::with_capacity(a_reps);
            for _ in 0..a_reps {
                let t0 = Instant::now();
                let mut acc = 0u64;
                for &(s, g) in &pairs {
                    acc = acc.wrapping_add(cpu_astar_early_exit(
                        w, h, layers, via_cost, &base_cost, &base_via, s, g,
                    ) as u64);
                }
                std::hint::black_box(acc);
                ast_times.push(t0.elapsed().as_secs_f64() * 1000.0);
            }
            let cpu_astar_st_ms = median(&mut ast_times);

            // CPU Rayon A*
            let mut ar_times = Vec::with_capacity(a_reps);
            for _ in 0..a_reps {
                let t0 = Instant::now();
                let acc: u64 = pairs
                    .par_iter()
                    .map(|&(s, g)| {
                        cpu_astar_early_exit(w, h, layers, via_cost, &base_cost, &base_via, s, g)
                            as u64
                    })
                    .sum();
                std::hint::black_box(acc);
                ar_times.push(t0.elapsed().as_secs_f64() * 1000.0);
            }
            let cpu_astar_rayon_ms = median(&mut ar_times);

            // CPU full distance field (single-thread Dijkstra, capped to 10% sample when huge and extrapolated)
            let f_sample = if n >= 262_144 && batch > 8 {
                4
            } else if n >= 65_536 && batch > 16 {
                8
            } else {
                batch
            };
            let t0 = Instant::now();
            let mut acc_f = 0u64;
            for &(s, g) in pairs.iter().take(f_sample) {
                let (_, gd) =
                    cpu_dijkstra_single(w, h, layers, via_cost, &base_cost, &base_via, s, g, false);
                acc_f = acc_f.wrapping_add(gd as u64);
            }
            std::hint::black_box(acc_f);
            let cpu_full_field_ms =
                (t0.elapsed().as_secs_f64() * 1000.0) * (batch as f64 / f_sample as f64);

            let vs_field = cpu_full_field_ms / metal_ms.max(0.001);
            let vs_st = cpu_astar_st_ms / metal_ms.max(0.001);
            let vs_rayon = cpu_astar_rayon_ms / metal_ms.max(0.001);
            let winner = if metal_ms < cpu_astar_rayon_ms {
                if batch < min_win_batch {
                    min_win_batch = batch;
                }
                if n * batch < min_win_cells {
                    min_win_cells = n * batch;
                }
                "metal".to_string()
            } else if cpu_astar_rayon_ms < cpu_astar_st_ms {
                "cpu_rayon_astar".to_string()
            } else {
                "cpu_st_astar".to_string()
            };

            points.push(CrossoverPoint {
                w,
                h,
                layers,
                grid_cells: n,
                batch,
                total_batch_cells: n * batch,
                cpu_astar_st_ms: round2(cpu_astar_st_ms),
                cpu_astar_rayon_ms: round2(cpu_astar_rayon_ms),
                cpu_full_field_ms: round2(cpu_full_field_ms),
                metal_batched_ms: round2(metal_ms),
                metal_vs_cpu_field_x: round2(vs_field),
                metal_vs_astar_st_x: round2(vs_st),
                metal_vs_astar_rayon_x: round2(vs_rayon),
                winner,
            });
        }
    }

    let (rec_batch, rec_cells, note) = if min_win_batch == usize::MAX {
        (
            64,
            16_777_216,
            "On this benchmark matrix, Metal beats CPU full distance fields decisively, while Rayon early-exit A* stayed faster for single-source/single-target pairs. Set high auto threshold so real boards stay on Rayon unless very large multi-target batches qualify.".to_string(),
        )
    } else {
        (
            min_win_batch,
            min_win_cells,
            "Measured crossover where Metal batched 3D separable sweeps beat Rayon early-exit A* on Apple M4.".to_string(),
        )
    };

    let report = CrossoverReport {
        device_name: metal.device_name,
        recommended_min_batch: rec_batch,
        recommended_min_batch_cells: rec_cells,
        note,
        points,
    };
    if let Some(p) = out_json_path {
        if let Some(parent) = p.parent() {
            std::fs::create_dir_all(parent).ok();
        }
        std::fs::write(p, serde_json::to_string_pretty(&report)?)?;
    }
    Ok(report)
}

#[inline]
fn round2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

#[cfg(test)]
fn local_window_fixture() -> (BoardIR, RoutingGrid, Vec<LocalWindowTask>) {
    use grid_core::{DesignRules, LayerIR, NetClassIR, NetIR, PadIR, PadShape, StackupIR};
    let layer_names: Vec<String> = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"]
        .iter()
        .map(|s| s.to_string())
        .collect();
    let mkpad = |id: usize, net_id: u32, x: i64, y: i64| PadIR {
        id,
        reference: format!("U{id}"),
        pad_num: "1".to_string(),
        net_id,
        x_nm: x,
        y_nm: y,
        layer_mask: 0b0001,
        shape: PadShape::Circle,
        hx_nm: 400_000,
        hy_nm: 400_000,
        corner_r_nm: 0,
        angle_deg: 0.0,
        is_through_hole: false,
        is_npth: false,
        drill_nm: 0,
        bound_r_nm: 565_685,
        local_clearance_nm: 0,
    };
    let board = BoardIR {
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
        name: "local_window_test".to_string(),
        layers: (0..4)
            .map(|i| LayerIR {
                index: i,
                name: layer_names[i].clone(),
                is_power_plane: i == 1,
            })
            .collect(),
        outline_nm: vec![
            (0, 0),
            (10_000_000, 0),
            (10_000_000, 8_000_000),
            (0, 8_000_000),
        ],
        bbox_nm: (0, 0, 10_000_000, 8_000_000),
        rules: DesignRules::default(),
        netclasses: vec![NetClassIR {
            id: 0,
            name: "Default".to_string(),
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_def_idx: 0,
        }],
        nets: vec![
            NetIR {
                id: 1,
                name: "/SIG".to_string(),
                class_id: 0,
                width_nm: 200_000,
                clearance_nm: 200_000,
                via_def_idx: 0,
                pad_ids: vec![0],
            },
            NetIR {
                id: 2,
                name: "/GND".to_string(),
                class_id: 0,
                width_nm: 200_000,
                clearance_nm: 200_000,
                via_def_idx: 0,
                pad_ids: vec![1],
            },
        ],
        pads: vec![
            mkpad(0, 1, 1_000_000, 2_500_000),
            mkpad(1, 2, 4_000_000, 2_500_000),
        ],
        keepouts: Vec::new(),
        planes: Vec::new(),
        via_defs: Vec::new(),
        dominant_inner_plane_net: vec![None, Some(2), None, None],
        ref_pad_pair_clearance_nm: std::collections::HashMap::new(),
        stackup: StackupIR::default_fr4(&layer_names),
        fixed_segments: Vec::new(),
        fixed_vias: Vec::new(),
        tuning_profiles: Default::default(),
    };

    let (w, h, layers) = (20usize, 16usize, 4usize);
    let plane = w * h;
    let total = plane * layers;
    let mut grid = RoutingGrid {
        width: w,
        height: h,
        layers,
        pitch_nm: 500_000,
        origin_x_nm: 0,
        origin_y_nm: 0,
        static_obs_bits: vec![0u64; total.div_ceil(64)],
        via_block_bits: vec![0u64; plane.div_ceil(64)],
        plane_net: vec![0u32; total],
        occ_count: vec![0u16; total],
        via_occ_count: vec![0u16; plane],
        hist_cost: vec![100u32; total],
        via_hist_cost: vec![100u32; plane],
        wire_halo_stamps: vec![Vec::new()],
        via_halo_stamps: vec![Vec::new()],
        class_to_profile: vec![0],
        net_to_profile: vec![0, 0],
        profile_pad_owner: vec![vec![0u32; total]],
        profile_via_owner: vec![vec![0u32; plane]],
        profile_wire_halo_stamps: vec![Vec::new()],
        profile_via_halo_stamps: vec![Vec::new()],
        pad_proximity_penalty: vec![0u16; total],
        smd_via_penalty: vec![0u16; plane],
        ref_plane_solid: vec![1u8; total],
        crosstalk_occ: vec![0u16; total],
        crosstalk: grid_core::CrosstalkField::new(w, h, layers),
    };
    // Inner GND plane (net 2) on layer 1; own-plane cell for net 1 on layer 0.
    let cidx = |x: usize, y: usize, l: usize| (l * h + y) * w + x;
    for y in 0..h {
        for x in 0..w {
            grid.plane_net[cidx(x, y, 1)] = 2;
        }
    }
    grid.plane_net[cidx(3, 3, 0)] = 1;
    grid.pad_proximity_penalty[cidx(3, 3, 0)] = 20;
    grid.pad_proximity_penalty[cidx(6, 5, 1)] = 7;
    grid.ref_plane_solid[cidx(4, 5, 0)] = 0;
    grid.smd_via_penalty[5 * w + 5] = 2;
    grid.smd_via_penalty[5 * w + 6] = 1;

    let base = |window_id: usize,
                blocked_cells: Vec<(usize, usize, usize)>,
                blocked_vias: Vec<(usize, usize)>| LocalWindowTask {
        window_id,
        net_id: 1,
        roi: (2, 2, 11, 10),
        starts: vec![(2, 5, 0)],
        goals: vec![(8, 5, 0)],
        is_plane_drop: false,
        drop_layer: 1,
        layer_bias_mult: Vec::new(),
        blocked_cells,
        blocked_vias,
        soft_cells: Vec::new(),
        soft_vias: Vec::new(),
        soft_cell_pen: 0,
        soft_via_pen: 0,
        via_cost: 65,
        plane_layer_mult: 3,
        smd_via_pen: 750,
        plane_floor: 60,
        high_speed_ref_pen: false,
    };
    let tasks = vec![
        base(10, Vec::new(), Vec::new()),
        base(
            11,
            vec![(5, 3, 0), (5, 4, 0), (5, 5, 0), (5, 6, 0), (5, 7, 0)],
            vec![(5, 5)],
        ),
    ];
    (board, grid, tasks)
}

#[cfg(all(test, target_os = "macos"))]
mod tests {
    use super::*;

    #[test]
    fn metal_matches_cpu_dijkstra_shortest_path_cost_2l_and_4l() {
        let mut metal = MetalBackend::new().expect("Metal device available on Apple Silicon");
        for &(w, h, layers, via_cost) in &[(24usize, 20usize, 2usize, 65u32), (32, 24, 4, 50)] {
            let plane = w * h;
            let n = plane * layers;
            let mut cost = vec![ORTHO_COST; n];
            let mut vcost = vec![via_cost; plane];
            // Add wall forcing detour + layer hop
            for y in 2..(h - 4) {
                cost[y * w + w / 2] = COST_MAX;
            }
            vcost[5 * w + 4] = COST_MAX;
            cost[8 * w + 6] = 35; // congested cell

            let start = (2, 10, 0);
            let goal = (w - 3, 6, layers - 1);
            let mut init_dist = vec![COST_MAX; n];
            init_dist[(start.2 * h + start.1) * w + start.0] = 0;

            let gpu_dist = metal
                .run_packed_fields(w, h, layers, 1, via_cost, &init_dist, &cost, &vcost, 32)
                .unwrap();
            let (cpu_dist, cpu_goal) =
                cpu_dijkstra_single(w, h, layers, via_cost, &cost, &vcost, start, goal, false);
            let gpu_goal = gpu_dist[(goal.2 * h + goal.1) * w + goal.0];
            println!("[parity {w}x{h}x{layers}] cpu_goal={cpu_goal} gpu_goal={gpu_goal}");
            assert_eq!(
                gpu_goal, cpu_goal,
                "goal cost mismatch on {w}x{h}x{layers}: gpu={gpu_goal} cpu={cpu_goal}"
            );
            // Check exact match across every reachable cell!
            let mut mismatches = 0usize;
            for i in 0..n {
                if cpu_dist[i] != gpu_dist[i] {
                    mismatches += 1;
                }
            }
            println!("[parity {w}x{h}x{layers}] exact cell mismatches={mismatches}/{n}");
            assert_eq!(
                mismatches, 0,
                "expected 0 distance-field mismatches on {w}x{h}x{layers}"
            );
        }
    }

    #[test]
    fn local_window_batch_matches_cpu_packed_costs_4l() {
        let mut metal = MetalBackend::new().expect("Metal device available on Apple Silicon");
        let (board, grid, tasks) = local_window_fixture();
        let layers = grid.layers;
        let (tile_w, tile_h) = (10usize, 9usize);
        let plane = tile_w * tile_h;
        let n3 = plane * layers;

        // CPU reference: Dijkstra over the identically packed tile for each window.
        let mut cpu_goals = Vec::new();
        for t in &tasks {
            let mut c = vec![COST_MAX; n3];
            let mut d = vec![COST_MAX; n3];
            let mut v = vec![COST_MAX; plane];
            pack_window_costs(&board, &grid, t, tile_w, tile_h, &mut c, &mut d, &mut v);
            assert_eq!(d[3 * tile_w], 0, "start must be seeded at 0");
            let (_, gd) = cpu_dijkstra_single(
                tile_w,
                tile_h,
                layers,
                t.via_cost,
                &c,
                &v,
                (0, 3, 0),
                (6, 3, 0),
                false,
            );
            cpu_goals.push(gd);
        }

        let results = metal
            .solve_local_window_batch(&board, &grid, &tasks, 64)
            .expect("local window batch must succeed on Metal");
        assert_eq!(results.len(), 2);
        for (i, (res, t)) in results.iter().zip(tasks.iter()).enumerate() {
            assert_eq!(res.window_id, t.window_id);
            assert!(res.converged, "window {} must converge", t.window_id);
            assert_ne!(res.best_cost, COST_MAX);
            assert_eq!(
                res.best_cost, cpu_goals[i],
                "Metal/CPU packed-cost parity window {}",
                t.window_id
            );
            let path = res
                .path
                .as_ref()
                .expect("converged window must have a path");
            assert!(!path.is_empty());
            assert_eq!(path[0], (2, 5, 0));
            assert_eq!(*path.last().unwrap(), (8, 5, 0));
            for &(x, y, l) in path.iter() {
                assert!(
                    (2..=11).contains(&x) && (2..=10).contains(&y) && l < layers,
                    "path cell in ROI"
                );
                assert!(
                    !t.blocked_cells.contains(&(x, y, l)),
                    "path avoids blocked cells"
                );
            }
            for win in path.windows(2) {
                let (a, b) = (win[0], win[1]);
                let (dx, dy, dl) = (
                    (a.0 as i32 - b.0 as i32).abs(),
                    (a.1 as i32 - b.1 as i32).abs(),
                    (a.2 as i32 - b.2 as i32).abs(),
                );
                let is_step = dl == 0 && dx <= 1 && dy <= 1 && (dx + dy) > 0;
                let is_via = dx == 0 && dy == 0 && dl > 0;
                assert!(is_step || is_via, "connected step {a:?} -> {b:?}");
                if is_via {
                    assert!(
                        !t.blocked_vias.contains(&(a.0, a.1)),
                        "path avoids blocked vias"
                    );
                }
            }
        }
        // Detour window must cost strictly more than the open window.
        assert!(results[1].best_cost > results[0].best_cost);
    }
}

#[cfg(test)]
mod validation_tests {
    use super::*;

    #[test]
    fn packed_fields_rejects_mismatched_buffers_and_overflow() {
        // plane=2*2=4, n3=8, total=8, total_v=4
        assert!(matches!(
            validate_packed_fields(2, 2, 2, 1, 7, 8, 4),
            Err(MetalError::InvalidInput(_))
        ));
        assert!(matches!(
            validate_packed_fields(2, 2, 2, 1, 8, 7, 4),
            Err(MetalError::InvalidInput(_))
        ));
        assert!(matches!(
            validate_packed_fields(2, 2, 2, 1, 8, 8, 3),
            Err(MetalError::InvalidInput(_))
        ));
        assert!(matches!(
            validate_packed_fields(0, 2, 2, 1, 0, 0, 0),
            Err(MetalError::InvalidInput(_))
        ));
        assert!(matches!(
            validate_packed_fields(2, 2, 0, 1, 0, 0, 0),
            Err(MetalError::InvalidInput(_))
        ));
        assert!(matches!(
            validate_packed_fields(usize::MAX, 2, 2, 1, 0, 0, 0),
            Err(MetalError::InvalidInput(_))
        ));
        assert!(matches!(
            validate_packed_fields(usize::MAX / 2, usize::MAX / 2, 2, 2, 0, 0, 0),
            Err(MetalError::InvalidInput(_))
        ));
        // Valid exact lengths pass.
        assert!(validate_packed_fields(2, 2, 2, 1, 8, 8, 4).is_ok());
        // Display formatting.
        let e = validate_packed_fields(0, 1, 1, 1, 0, 0, 0).unwrap_err();
        assert!(e.to_string().contains("invalid input"));
    }

    #[test]
    fn history_rejects_mismatched_lengths() {
        assert!(matches!(
            validate_history_lengths(3, 2),
            Err(MetalError::InvalidInput(_))
        ));
        assert!(validate_history_lengths(3, 3).is_ok());
        assert!(validate_history_lengths(0, 0).is_ok());
    }

    #[test]
    fn pack_window_costs_cpu_parity_costs() {
        let (board, grid, tasks) = local_window_fixture();
        let (tile_w, tile_h, layers) = (10usize, 9usize, 4usize);
        let plane = tile_w * tile_h;
        let idx = |gx: usize, gy: usize, l: usize| (l * tile_h + (gy - 2)) * tile_w + (gx - 2);
        let vidx = |gx: usize, gy: usize| (gy - 2) * tile_w + (gx - 2);

        let mut c = vec![0u32; plane * layers];
        let mut d = vec![0u32; plane * layers];
        let mut v = vec![0u32; plane];
        pack_window_costs(
            &board, &grid, &tasks[0], tile_w, tile_h, &mut c, &mut d, &mut v,
        );
        assert_eq!(d[idx(2, 5, 0)], 0);
        assert_eq!(
            c[idx(3, 3, 0)],
            10,
            "own plane net: no pad_proximity penalty"
        );
        assert_eq!(c[idx(4, 5, 0)], 20, "outer missing ref plane adds 10");
        assert_eq!(
            c[idx(6, 5, 1)],
            77,
            "plane: 10 + prox 7 + max(10*3, floor 60)"
        );
        assert_eq!(v[vidx(5, 5)], 65 + 750, "SMD via penalty level 2");
        assert_eq!(v[vidx(6, 5)], 65 + 375, "SMD via penalty level 1 = pen/2");

        let mut c2 = vec![0u32; plane * layers];
        let mut d2 = vec![0u32; plane * layers];
        let mut v2 = vec![0u32; plane];
        pack_window_costs(
            &board, &grid, &tasks[1], tile_w, tile_h, &mut c2, &mut d2, &mut v2,
        );
        assert_eq!(c2[idx(5, 5, 0)], COST_MAX, "dynamic blocked cell");
        assert_eq!(v2[vidx(5, 5)], COST_MAX, "dynamic blocked via");
    }

    #[test]
    fn pack_window_costs_applies_soft_penalties_without_overriding_hard_blocks() {
        let (board, grid, tasks) = local_window_fixture();
        let (tile_w, tile_h, layers) = (10usize, 9usize, 4usize);
        let plane = tile_w * tile_h;
        let idx = |gx: usize, gy: usize, l: usize| (l * tile_h + (gy - 2)) * tile_w + (gx - 2);
        let vidx = |gx: usize, gy: usize| (gy - 2) * tile_w + (gx - 2);

        let mut base_c = vec![0u32; plane * layers];
        let mut base_d = vec![0u32; plane * layers];
        let mut base_v = vec![0u32; plane];
        pack_window_costs(
            &board,
            &grid,
            &tasks[0],
            tile_w,
            tile_h,
            &mut base_c,
            &mut base_d,
            &mut base_v,
        );

        let mut soft_task = tasks[0].clone();
        soft_task.blocked_cells = vec![(5, 5, 0)];
        soft_task.blocked_vias = vec![(5, 5)];
        soft_task.soft_cells = vec![
            (5, 5, 0),
            (5, 4, 0),
            (5, 4, 0),
            (5, 3, 0),
            (5, 6, 0),
            (5, 7, 0),
        ];
        soft_task.soft_vias = vec![(5, 5), (6, 5), (6, 5)];
        soft_task.soft_cell_pen = 120;
        soft_task.soft_via_pen = 400;

        let mut c = vec![0u32; plane * layers];
        let mut d = vec![0u32; plane * layers];
        let mut v = vec![0u32; plane];
        pack_window_costs(
            &board, &grid, &soft_task, tile_w, tile_h, &mut c, &mut d, &mut v,
        );
        assert_eq!(c[idx(5, 5, 0)], COST_MAX, "hard block stays COST_MAX");
        assert_eq!(v[vidx(5, 5)], COST_MAX, "hard via block stays COST_MAX");
        assert_eq!(
            c[idx(5, 4, 0)],
            base_c[idx(5, 4, 0)] + 120,
            "duplicate soft cell penalized once"
        );
        assert_eq!(
            v[vidx(6, 5)],
            base_v[vidx(6, 5)] + 400,
            "duplicate soft via penalized once"
        );

        #[cfg(target_os = "macos")]
        {
            if let Ok(mut metal) = MetalBackend::new() {
                soft_task.soft_vias.clear();
                soft_task.blocked_cells.clear();
                soft_task.blocked_vias.clear();
                soft_task.soft_cells = (3..=7).map(|y| (5, y, 0)).collect();
                soft_task.via_cost = 5000;
                let res = metal
                    .solve_local_window_batch(&board, &grid, &[soft_task], 48)
                    .expect("metal solve");
                let path = res[0].path.as_ref().expect("path through gap");
                assert!(
                    path.iter()
                        .all(|&(x, y, l)| !(x == 5 && (3..=7).contains(&y) && l == 0)),
                    "metal should detour around soft wall: {path:?}"
                );
            }
        }
    }

    #[cfg(target_os = "macos")]
    #[test]
    fn backend_rejects_invalid_inputs_before_gpu() {
        if let Ok(mut metal) = MetalBackend::new() {
            let err =
                metal.run_packed_fields(2, 2, 2, 1, 65, &[0u32; 3], &[10u32; 8], &[65u32; 4], 4);
            assert!(matches!(err, Err(MetalError::InvalidInput(_))), "{err:?}");
            let err = metal.run_packed_fields(usize::MAX, 2, 2, 1, 65, &[], &[], &[], 4);
            assert!(matches!(err, Err(MetalError::InvalidInput(_))), "{err:?}");
            let mut hist = vec![100u32; 2];
            let err = metal.update_history(&[0u16; 3], &mut hist, 10);
            assert!(matches!(err, Err(MetalError::InvalidInput(_))), "{err:?}");
            // hist untouched on validation failure.
            assert_eq!(hist, vec![100u32; 2]);
        }
    }
}
