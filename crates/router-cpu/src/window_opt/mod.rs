#![allow(dead_code)]
pub(crate) mod candidates;
pub(crate) mod foreign;
pub(crate) mod metal_dispatch;
pub(crate) mod open_ripup;
pub(crate) mod oracle;

#[allow(unused_imports)]
pub use candidates::FocusWindow;
#[allow(unused_imports)]
use candidates::{discover_hot_windows, HotWindow};
#[allow(unused_imports)]
use metal_dispatch::{build_window_batch, optimize_hot_window};
pub use oracle::{evaluate_board_oracle, OracleScore};

use crate::types::{AStarScratch, TapPort};
use drc_check::DrcEngine;
use grid_core::{BoardIR, CompiledConstraints, RoutingGrid};
use policy_api::WindowRanker;
use router_metal::MetalBackend;
use std::time::Instant;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WindowOptConfig {
    pub max_windows: usize,
    pub max_elapsed_ms: u64,
    pub allow_via_in_pad: bool,
}

impl Default for WindowOptConfig {
    fn default() -> Self {
        Self {
            max_windows: 12,
            max_elapsed_ms: 1800,
            allow_via_in_pad: false,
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

#[derive(Debug, Clone, Default)]
pub struct WindowOptStats {
    pub windows_scanned: usize,
    pub windows_attempted: usize,
    pub windows_accepted: usize,
    pub rejects: WindowRejectCounts,
    pub metal_batches: usize,
    pub metal_ms: f64,
    pub before_score: Option<OracleScore>,
    pub after_score: Option<OracleScore>,
}

#[derive(Clone, Copy)]
pub(crate) struct WindowCtx<'a> {
    pub board: &'a BoardIR,
    pub grid: &'a RoutingGrid,
    pub tap_ports: &'a [Vec<TapPort>],
    pub constraints: &'a CompiledConstraints,
    pub allow_via_in_pad: bool,
    pub t0: Instant,
    pub max_elapsed_ms: u64,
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
    let hot = discover_hot_windows(board, grid, drc, focus_windows, ranker);
    let mut best = before;
    let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    let mut metal_backend = metal_backend;
    let ctx = WindowCtx {
        board,
        grid,
        tap_ports,
        constraints,
        allow_via_in_pad: config.allow_via_in_pad,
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
    stats.windows_scanned = stats.windows_attempted;
    stats.after_score = Some(evaluate_board_oracle(board, drc, constraints));
    stats
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_w5;
