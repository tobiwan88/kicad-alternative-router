mod bridge;
pub(crate) mod candidates;
mod chain;
mod crossing;
mod fine_roi;
#[cfg(test)]
mod fixtures;
pub(crate) mod foreign;
mod legacy_raster;
pub(crate) mod metal_dispatch;
mod net_evict;
pub(crate) use net_evict::connected_mutable_branch_capped;
#[cfg(test)]
pub(crate) use net_evict::{connected_mutable_branch, MAX_BRANCH_SEGS};
pub(crate) mod open_ripup;
pub(crate) mod oracle;
mod path_audit;
mod plane_drop;
mod raster;
mod sensitive;
pub(crate) use sensitive::{inferred_sensitive, protected_nets};
mod v2;

use candidates::discover_hot_windows;
pub use candidates::FocusWindow;
use metal_dispatch::optimize_hot_window;
pub use oracle::{evaluate_board_oracle, OracleScore};

use crate::types::{AStarScratch, TapPort};
use drc_check::DrcEngine;
use grid_core::{BoardIR, CompiledConstraints, RoutingGrid};
use policy_api::WindowRanker;
use router_metal::MetalBackend;
use std::time::Instant;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WindowOptConfig {
    pub exact_stamps: bool,
    pub stamp_parts: crate::phase6::StampParts,
    pub max_windows: usize,
    pub max_elapsed_ms: u64,
    pub allow_via_in_pad: bool,
    pub forbid_new_smd_vip: bool,
    pub alternate_bend: bool,
    pub window_pin_vias: bool,
    pub window_guard_pairs: bool,
    pub window_soft_cross: bool,
    pub window_merge_chains: bool,
    pub window_net_evict: bool,
    pub window_fine_pitch: bool,
    pub plane_contacted_only: bool,
    pub window_v2: bool,
}

impl Default for WindowOptConfig {
    fn default() -> Self {
        Self {
            exact_stamps: false,
            stamp_parts: Default::default(),
            max_windows: 12,
            max_elapsed_ms: 1800,
            allow_via_in_pad: false,
            forbid_new_smd_vip: false,
            alternate_bend: false,
            window_pin_vias: false,
            window_guard_pairs: false,
            window_soft_cross: false,
            window_merge_chains: false,
            window_net_evict: false,
            window_fine_pitch: false,
            plane_contacted_only: false,
            window_v2: false,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct WindowRejectCounts {
    pub no_terminal: usize,
    pub no_path: usize,
    pub conversion_failed: usize,
    pub drc_conflict: usize,
    pub via_blocker: usize,
    pub blocker_limit: usize,
    pub ripup_failed: usize,
    pub oracle_rejected: usize,
    pub deadline: usize,
}

impl WindowRejectCounts {
    pub fn to_map(&self) -> std::collections::BTreeMap<String, usize> {
        let mut out = std::collections::BTreeMap::new();
        let entries = [
            ("no_terminal", self.no_terminal),
            ("no_path", self.no_path),
            ("conversion_failed", self.conversion_failed),
            ("drc_conflict", self.drc_conflict),
            ("via_blocker", self.via_blocker),
            ("blocker_limit", self.blocker_limit),
            ("ripup_failed", self.ripup_failed),
            ("oracle_rejected", self.oracle_rejected),
            ("deadline", self.deadline),
        ];
        for (k, v) in entries {
            if v > 0 {
                out.insert(k.to_string(), v);
            }
        }
        out
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct ViaSite {
    net: grid_core::NetId,
    xy: (i64, i64),
    span: (usize, usize),
}

impl From<&grid_core::ViaIR> for ViaSite {
    fn from(v: &grid_core::ViaIR) -> Self {
        Self {
            net: v.net_id,
            xy: (v.x_nm, v.y_nm),
            span: (
                v.top_layer.min(v.bottom_layer),
                v.top_layer.max(v.bottom_layer),
            ),
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct WindowOptStats {
    sensitive: std::collections::HashSet<grid_core::NetId>,
    blocking_sites: std::collections::BTreeSet<ViaSite>,
    pub(crate) shove_diagnostics: std::collections::BTreeMap<String, usize>,
    pub windows_scanned: usize,
    pub windows_attempted: usize,
    pub windows_accepted: usize,
    pub rejects: WindowRejectCounts,
    pub metal_batches: usize,
    pub metal_ms: f64,
    pub before_score: Option<OracleScore>,
    pub after_score: Option<OracleScore>,
}

impl WindowOptStats {
    pub(crate) fn unique_blocking_vias(&self) -> usize {
        self.blocking_sites.len()
    }
}

#[derive(Clone, Copy)]
pub(crate) struct WindowCtx<'a> {
    pub board: &'a BoardIR,
    pub grid: &'a RoutingGrid,
    pub tap_ports: &'a [Vec<TapPort>],
    pub constraints: &'a CompiledConstraints,
    pub allow_via_in_pad: bool,
    pub forbid_new_smd_vip: bool,
    pub alternate_bend: bool,
    pub window_pin_vias: bool,
    pub window_soft_cross: bool,
    pub window_merge_chains: bool,
    pub window_net_evict: bool,
    pub window_fine_pitch: bool,
    pub plane_contacted_only: bool,
    pub window_v2: Option<&'a oracle::WindowOracle>,
    pub t0: Instant,
    pub max_elapsed_ms: u64,
}

#[cfg(test)]
impl<'a> WindowCtx<'a> {
    pub(crate) fn test_default(
        board: &'a BoardIR,
        grid: &'a RoutingGrid,
        tap_ports: &'a [Vec<TapPort>],
        constraints: &'a CompiledConstraints,
        window_v2: Option<&'a oracle::WindowOracle>,
    ) -> Self {
        Self {
            board,
            grid,
            tap_ports,
            constraints,
            allow_via_in_pad: false,
            forbid_new_smd_vip: false,
            alternate_bend: false,
            window_pin_vias: false,
            window_soft_cross: false,
            window_merge_chains: false,
            window_net_evict: false,
            window_fine_pitch: false,
            plane_contacted_only: false,
            window_v2,
            t0: Instant::now(),
            max_elapsed_ms: 10_000,
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn run_window_optimizer(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    tap_ports: &[Vec<TapPort>],
    constraints: &CompiledConstraints,
    metal_backend: Option<&mut MetalBackend>,
    config: &WindowOptConfig,
    focus_windows: &[FocusWindow],
    ranker: &dyn WindowRanker,
) -> WindowOptStats {
    let start = Instant::now();
    let before = evaluate_board_oracle(board, drc, constraints);
    let mut stats = WindowOptStats {
        before_score: Some(before),
        ..Default::default()
    };
    if before.open_components == 0
        && before.thermal_spoke_risk == 0
        && before.inner_plane_cuts_um < 500
        && focus_windows.is_empty()
    {
        stats.after_score = Some(before);
        return stats;
    }
    if config.window_v2 && config.window_guard_pairs {
        stats.sensitive = sensitive::inferred_sensitive(board);
    }
    let hot = discover_hot_windows(board, grid, drc, focus_windows, ranker);
    let mut best = before;
    let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    let stamps = config.stamp_parts.resolve(config.exact_stamps);
    scratch.exact_stamps = stamps.radii;
    scratch.strict_boundary = stamps.boundary;
    scratch.release_start = stamps.start;
    let mut metal_backend = metal_backend;
    let cache = config
        .window_v2
        .then(|| oracle::WindowOracle::new_with(board, drc, config.forbid_new_smd_vip));
    let ctx = WindowCtx {
        board,
        grid,
        tap_ports,
        constraints,
        allow_via_in_pad: config.allow_via_in_pad,
        forbid_new_smd_vip: config.forbid_new_smd_vip,
        alternate_bend: config.alternate_bend,
        window_pin_vias: config.window_pin_vias,
        window_soft_cross: config.window_soft_cross,
        window_merge_chains: config.window_merge_chains,
        window_net_evict: config.window_net_evict,
        window_fine_pitch: config.window_fine_pitch,
        plane_contacted_only: config.plane_contacted_only,
        window_v2: cache.as_ref(),
        t0: start,
        max_elapsed_ms: config.max_elapsed_ms,
    };
    for window in hot.iter().take(config.max_windows) {
        if start.elapsed().as_millis() as u64 >= config.max_elapsed_ms {
            stats.rejects.deadline += 1;
            continue;
        }
        stats.windows_attempted += 1;
        let accepted = optimize_hot_window(
            ctx,
            drc,
            window,
            metal_backend.as_deref_mut(),
            &mut stats,
            &mut scratch,
            &mut best,
        );
        if accepted {
            stats.windows_accepted += 1;
        }
    }
    if config.window_fine_pitch && best.open_components > 0 {
        if let Some(ref cache) = cache {
            let remaining = discover_hot_windows(board, grid, drc, focus_windows, ranker);
            for window in remaining
                .iter()
                .filter(|w| w.kind == "open")
                .take(config.max_windows)
            {
                if start.elapsed().as_millis() as u64 >= config.max_elapsed_ms {
                    break;
                }
                let Some(task) = window
                    .src_pad_ids
                    .first()
                    .zip(window.dst_pad_ids.first())
                    .and_then(|(&s0, &d0)| {
                        metal_dispatch::synth_task_for_pads(board, window.net_id, s0, d0)
                    })
                else {
                    continue;
                };
                let fine = fine_roi::FineRoi {
                    ctx,
                    cache,
                    hot: window,
                    stats: &mut stats,
                    best: &mut best,
                };
                if fine.solve(drc, metal_backend.as_deref_mut(), &scratch, task) {
                    stats.windows_accepted += 1;
                }
            }
        }
    }
    stats.windows_scanned = stats.windows_attempted;
    stats.after_score = Some(evaluate_board_oracle(board, drc, constraints));
    stats
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_v2;
#[cfg(test)]
mod tests_w5;
