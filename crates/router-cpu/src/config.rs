use crate::diff_pair::DiffPairResult;
use crate::length_match::LengthMatchResult;
use crate::phase6::Phase6Config;
use crate::phase6::Phase6Stats;
use crate::window_opt::FocusWindow;
use grid_core::ImpedanceSolution;
use grid_core::SegmentIR;
use grid_core::ViaIR;
use policy_api::NetOrderMode;
use policy_api::PortfolioArmPolicy;
use serde::Deserialize;
use serde::Serialize;
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ConstraintReport {
    pub active: bool,
    pub stackup_source: String,
    pub fixed_segments_preserved: usize,
    pub fixed_vias_preserved: usize,
    pub tasks_skipped_already_connected: usize,
    pub strict_plane_foreign_segs: usize,
    pub impedance_solutions: Vec<ImpedanceSolution>,
    pub diff_pairs: Vec<DiffPairResult>,
    pub length_match_groups: Vec<LengthMatchResult>,
    pub warnings: Vec<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BackendMode {
    Auto,
    Cpu,
    Metal,
}

#[derive(Debug, Clone)]
pub struct RouterConfig {
    pub grid_pitch_um: Option<u32>,
    pub max_iterations: usize,
    pub max_repair_rounds: usize,
    pub via_cost: u32,
    pub plane_layer_mult: u32,
    pub dogbone_penalty: u32,
    pub present_start: f32,
    pub present_mult: f32,
    pub net_order_mode: NetOrderMode,
    pub portfolio_size: usize, // 0 = auto (up to 4 on multi-core, 1 when threads == 1)
    pub intra_pass_batching: bool,
    pub policy_arms: Option<Vec<PortfolioArmPolicy>>,
    pub threads: usize, // 0 = auto (all logical cores)
    pub backend: BackendMode,
    pub metal_min_batch: usize,
    pub metal_min_cells: usize,
    pub allow_via_in_pad: bool,
    pub enable_crosstalk_halo: bool,
    pub enable_return_vias: bool,
    pub enable_window_opt: bool,
    pub focus_windows: Vec<FocusWindow>,
    pub window_ranker_url: Option<String>,
    pub phase6: Phase6Config,
}

impl Default for RouterConfig {
    fn default() -> Self {
        Self {
            grid_pitch_um: None,
            max_iterations: 16,
            max_repair_rounds: 18,
            via_cost: 65,
            plane_layer_mult: 3,
            dogbone_penalty: 0,
            present_start: 0.6,
            present_mult: 1.55,
            net_order_mode: NetOrderMode::ShortFirst,
            portfolio_size: 0,
            intra_pass_batching: false,
            policy_arms: None,
            threads: 0,
            backend: BackendMode::Auto,
            // Calibrated against Apple M4 `--bench-metal` crossover report:
            // Metal wins decisively vs CPU full fields (up to 9.42x) and vs ST A* (up to 1.77x),
            // while 10-core Rayon early-exit A* beats full-field Metal sweeps on typical S->T batches.
            metal_min_batch: 64,
            metal_min_cells: 16_777_216,
            allow_via_in_pad: false,
            enable_crosstalk_halo: true,
            enable_return_vias: true,
            enable_window_opt: true,
            focus_windows: Vec::new(),
            window_ranker_url: None,
            phase6: Phase6Config::default(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RouteMetrics {
    pub grid_width: usize,
    pub grid_height: usize,
    pub grid_layers: usize,
    pub grid_pitch_nm: i64,
    pub grid_cells: usize,
    pub total_tasks: usize,
    pub plane_drop_tasks: usize,
    pub mst_tasks: usize,
    pub routed_tasks: usize,
    pub unrouted_tasks: usize,
    #[serde(default)]
    pub open_components_final: usize,
    pub pathfinder_iterations: usize,
    pub repair_rounds: usize,
    pub stitch_vias_added: usize,
    pub vias_eliminated_2l: usize,
    pub acute_angles_fixed: usize,
    pub vias_pruned_ml: usize,
    pub return_vias_added: usize,
    pub via_in_smd_pad_relocated: usize,
    pub fixed_segments_preserved: usize,
    pub fixed_vias_preserved: usize,
    pub tasks_skipped_already_connected: usize,
    pub strict_plane_foreign_segs: usize,
    pub constraint_violations: usize,
    pub total_segs: usize,
    pub total_vias: usize,
    pub total_wirelength_mm: f64,
    pub internal_drc_violations: usize,
    pub estimated_thermal_risk: usize,
    pub portfolio_arms_run: usize,
    pub winning_arm: String,
    pub policy_provider: String,
    pub policy_fallback: Option<String>,
    pub threads_used: usize,
    pub backend_used: String,
    pub metal_batches: usize,
    pub metal_ms: f64,
    pub window_opt_windows_tried: usize,
    pub window_opt_accepted: usize,
    #[serde(default)]
    pub window_opt_attempted: usize,
    #[serde(default)]
    pub window_opt_rejects: std::collections::BTreeMap<String, usize>,
    #[serde(default)]
    pub window_opt_shove_diagnostics: std::collections::BTreeMap<String, usize>,
    #[serde(default)]
    pub window_opt_unique_blocking_vias: usize,
    pub window_opt_ms: f64,
    pub grid_ms: f64,
    pub pathfinder_ms: f64,
    pub repair_polish_ms: f64,
    pub drc_ms: f64,
    pub total_ms: f64,
    #[serde(default)]
    pub phase6: Phase6Stats,
}

#[derive(Debug, Clone)]
pub struct RouteResult {
    pub segments: Vec<SegmentIR>,
    pub vias: Vec<ViaIR>,
    pub metrics: RouteMetrics,
    pub constraint_report: ConstraintReport,
}

#[inline]
pub(crate) fn round2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}
