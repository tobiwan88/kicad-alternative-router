//! Deterministic Rayon + Apple Silicon Metal PCB autorouter (M2).
//!
//! Pipeline:
//!   Phase A: Signal MST 2-pin airwire + dogbone PlaneDrop decomposition + off-grid PinTapPort generation.
//!   Phase B: Negotiated Congestion (PathFinder) with conflict-graph independent batching,
//!            thread-local reusable A* scratch buffers (Rayon), optional Apple M4 Metal batched
//!            3D distance-field dispatch above crossover threshold, and canonical `tid`-order commit.
//!   Phase C: Exact nm DRC-guarded commit, adaptive margin retry, bounded local rip-up & reroute,
//!            small outer-pour stitching, 2-layer via-elimination polish, and collinear segment merge.

pub mod diff_pair;
pub mod length_match;
pub mod polish;

pub use diff_pair::DiffPairResult;
pub use length_match::{LengthMatchResult, NetLengthEntry};

use drc_check::DrcEngine;
use grid_core::geom::{dist_pt_polygon_boundary, dist_pt_seg, dist_seg_seg, point_in_polygon};
use grid_core::{
    choose_grid_pitch_nm, pad_to_point_dist, BoardIR, CompiledConstraints, CompiledLengthGroup,
    ImpedanceSolution, NetId, PadIR, PreferredDir, RoutingGrid, SegmentIR, ViaIR,
};
use policy_api::{
    build_policy_request, HeuristicPolicy, NetOrderMode, PolicyResponse, PortfolioArmPolicy,
};
use rayon::prelude::*;
use router_metal::{BatchFieldTask, MetalBackend};
use serde::{Deserialize, Serialize};
use std::cell::RefCell;
use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap, HashSet};
use std::time::Instant;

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
    pub grid_ms: f64,
    pub pathfinder_ms: f64,
    pub repair_polish_ms: f64,
    pub drc_ms: f64,
    pub total_ms: f64,
}

#[derive(Debug, Clone)]
pub struct RouteResult {
    pub segments: Vec<SegmentIR>,
    pub vias: Vec<ViaIR>,
    pub metrics: RouteMetrics,
    pub constraint_report: ConstraintReport,
}

#[derive(Debug, Clone)]
struct TapPort {
    gx: usize,
    gy: usize,
    layer: usize,
    tap_dist_nm: i64,
}

#[derive(Debug, Clone)]
enum TaskGoal {
    Pad(usize),
    PlaneDrop { layer_idx: usize },
}

#[derive(Debug, Clone)]
struct RouteTask {
    id: usize,
    net_id: NetId,
    class_id: usize,
    width_nm: i64,
    via_dia_nm: i64,
    via_drill_nm: i64,
    via_def_idx: usize,
    src_pad_id: usize,
    goal: TaskGoal,
    est_dist_nm: i64,
    bbox_nm: (i64, i64, i64, i64),
}

#[derive(Debug, Clone)]
struct CommittedTask {
    seg_ids: Vec<usize>,
    via_ids: Vec<usize>,
    grid_path: Vec<(usize, usize, usize)>,
}

#[derive(Copy, Clone, Eq, PartialEq)]
struct HeapEntry {
    f: u32,
    g: u32,
    idx: usize,
    dir: u8,
}

impl Ord for HeapEntry {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f
            .cmp(&self.f)
            .then_with(|| other.g.cmp(&self.g))
            .then_with(|| self.idx.cmp(&other.idx))
    }
}

impl PartialOrd for HeapEntry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

const DIRS_8: [(i32, i32, u32); 8] = [
    (1, 0, 10),
    (-1, 0, 10),
    (0, 1, 10),
    (0, -1, 10),
    (1, 1, 14),
    (1, -1, 14),
    (-1, 1, 14),
    (-1, -1, 14),
];

struct AStarScratch {
    g_score: Vec<u32>,
    parent: Vec<u32>,
    seen_gen: Vec<u32>,
    closed_gen: Vec<u32>,
    gen: u32,
    heap: BinaryHeap<HeapEntry>,
    dyn_stamp: Vec<u32>,
    dyn_via_stamp: Vec<u32>,
    dyn_gen: u32,
    goal_stamp: Vec<u32>,
    goal_gen: u32,
    ban_stamp: Vec<u32>,
    ban_via_stamp: Vec<u32>,
    ban_gen: u32,
    /// Extra goal cells stamped by `astar_hard_blocked` in addition to tap ports
    /// (Steiner same-net goal tapping / connectivity rescue). Cleared by callers.
    steiner_goals: Vec<usize>,
    /// Pad ids whose tap ports / connected copper form the goal component in
    /// `final_connectivity_rescue` (component B). Empty for ordinary tasks,
    /// where the goal component is just the destination pad. Cleared by callers.
    steiner_goal_pads: Vec<usize>,
}

impl AStarScratch {
    fn new(total_cells: usize, plane_cells: usize) -> Self {
        Self {
            g_score: vec![u32::MAX; total_cells],
            parent: vec![u32::MAX; total_cells],
            seen_gen: vec![0; total_cells],
            closed_gen: vec![0; total_cells],
            gen: 0,
            heap: BinaryHeap::with_capacity(4096),
            dyn_stamp: vec![0; total_cells],
            dyn_via_stamp: vec![0; plane_cells],
            dyn_gen: 0,
            goal_stamp: vec![0; total_cells],
            goal_gen: 0,
            ban_stamp: vec![0; total_cells],
            ban_via_stamp: vec![0; plane_cells],
            ban_gen: 0,
            steiner_goals: Vec::new(),
            steiner_goal_pads: Vec::new(),
        }
    }

    fn next_gen(&mut self) -> u32 {
        self.gen = self.gen.wrapping_add(1).max(1);
        if self.gen == 1 {
            self.seen_gen.fill(0);
            self.closed_gen.fill(0);
        }
        self.heap.clear();
        self.gen
    }

    fn next_goal_gen(&mut self) -> u32 {
        self.goal_gen = self.goal_gen.wrapping_add(1).max(1);
        if self.goal_gen == 1 {
            self.goal_stamp.fill(0);
        }
        self.goal_gen
    }

    fn next_dyn_gen(&mut self) -> u32 {
        self.dyn_gen = self.dyn_gen.wrapping_add(1).max(1);
        if self.dyn_gen == 1 {
            self.dyn_stamp.fill(0);
            self.dyn_via_stamp.fill(0);
        }
        self.dyn_gen
    }

    fn next_ban_gen(&mut self) -> u32 {
        self.ban_gen = self.ban_gen.wrapping_add(1).max(1);
        if self.ban_gen == 1 {
            self.ban_stamp.fill(0);
            self.ban_via_stamp.fill(0);
        }
        self.ban_gen
    }
}

/// Epoch-stamped dedup scratch for clearance-true PathFinder halo occupancy.
struct HaloStampScratch {
    wire_seen: Vec<u32>,
    via_seen: Vec<u32>,
    gen: u32,
}

impl HaloStampScratch {
    fn new(total_cells: usize, plane_cells: usize) -> Self {
        Self {
            wire_seen: vec![0; total_cells],
            via_seen: vec![0; plane_cells],
            gen: 0,
        }
    }
    fn next_gen(&mut self) -> u32 {
        if self.gen == u32::MAX {
            self.wire_seen.fill(0);
            self.via_seen.fill(0);
            self.gen = 0;
        }
        self.gen += 1;
        self.gen
    }
}

#[inline]
fn profile_index(grid: &RoutingGrid, net_id: NetId) -> usize {
    if grid.net_to_profile.is_empty() || net_id == 0 {
        0
    } else {
        grid.net_to_profile[(net_id as usize - 1).min(grid.net_to_profile.len() - 1)]
    }
}

thread_local! {
    static TLS_SCRATCH: RefCell<Option<(usize, usize, AStarScratch)>> = const { RefCell::new(None) };
}

fn with_tls_scratch<R>(
    total_cells: usize,
    plane_cells: usize,
    f: impl FnOnce(&mut AStarScratch) -> R,
) -> R {
    TLS_SCRATCH.with(|cell| {
        let mut guard = cell.borrow_mut();
        let need_new = match guard.as_ref() {
            Some((tc, pc, _)) => *tc != total_cells || *pc != plane_cells,
            None => true,
        };
        if need_new {
            *guard = Some((total_cells, plane_cells, AStarScratch::new(total_cells, plane_cells)));
        }
        let (_, _, scratch) = guard.as_mut().unwrap();
        f(scratch)
    })
}

struct Dsu {
    parent: Vec<usize>,
}

impl Dsu {
    fn new(n: usize) -> Self {
        Self {
            parent: (0..n).collect(),
        }
    }
    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            self.parent[x] = self.parent[self.parent[x]];
            x = self.parent[x];
        }
        x
    }
    fn union(&mut self, a: usize, b: usize) -> bool {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra == rb {
            return false;
        }
        self.parent[rb] = ra;
        true
    }
}

/// Deterministic greedy BBox-overlap coloring into independent batches (max 64 tasks per batch).
/// Tasks of the same `net_id` or with overlapping dilated bounding boxes go into separate batches.
fn partition_independent_batches(
    tasks: &[RouteTask],
    to_reroute: &[usize],
    slack_nm: i64,
    max_batch: usize,
) -> Vec<Vec<usize>> {
    let margin = slack_nm.min(2_500_000);
    let mut batches: Vec<Vec<usize>> = Vec::new();
    let mut batch_boxes: Vec<Vec<(i64, i64, i64, i64)>> = Vec::new();
    let mut batch_nets: Vec<HashSet<NetId>> = Vec::new();

    for &tid in to_reroute {
        let t = &tasks[tid];
        let b = (
            t.bbox_nm.0.saturating_sub(margin),
            t.bbox_nm.1.saturating_sub(margin),
            t.bbox_nm.2.saturating_add(margin),
            t.bbox_nm.3.saturating_add(margin),
        );
        let mut placed = false;
        for bi in 0..batches.len() {
            if batches[bi].len() >= max_batch || batch_nets[bi].contains(&t.net_id) {
                continue;
            }
            let overlaps = batch_boxes[bi]
                .iter()
                .any(|ob| !(b.2 < ob.0 || b.0 > ob.2 || b.3 < ob.1 || b.1 > ob.3));
            if !overlaps {
                batches[bi].push(tid);
                batch_boxes[bi].push(b);
                batch_nets[bi].insert(t.net_id);
                placed = true;
                break;
            }
        }
        if !placed {
            let mut ns = HashSet::new();
            ns.insert(t.net_id);
            batches.push(vec![tid]);
            batch_boxes.push(vec![b]);
            batch_nets.push(ns);
        }
    }
    batches
}

pub fn route_board(board: &BoardIR, cfg: &RouterConfig) -> RouteResult {
    let req = build_policy_request(board, None);
    let policy = HeuristicPolicy.evaluate(&req, board);
    route_board_with_policy(board, cfg, &policy, None)
}

/// Route a board using an explicit validated `policy.v1` response and deterministic parallel
/// multi-start portfolio selection across Apple Silicon cores.
pub fn route_board_with_policy(
    board: &BoardIR,
    cfg: &RouterConfig,
    policy: &PolicyResponse,
    fallback_reason: Option<String>,
) -> RouteResult {
    let empty_c = CompiledConstraints::empty(board);
    route_board_with_constraints(board, cfg, policy, fallback_reason, &empty_c)
}

/// Route a board with compiled `constraints.v1` (incremental fixed copper, layer/plane rules,
/// coupled differential pairs, impedance widths, and serpentine length matching).
pub fn route_board_with_constraints(
    board: &BoardIR,
    cfg: &RouterConfig,
    policy: &PolicyResponse,
    fallback_reason: Option<String>,
    constraints: &CompiledConstraints,
) -> RouteResult {
    let t_start = Instant::now();
    let threads_used = if cfg.threads == 0 {
        std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
    } else {
        cfg.threads.max(1)
    };
    let pool = if threads_used > 1 {
        rayon::ThreadPoolBuilder::new()
            .num_threads(threads_used)
            .build()
            .ok()
    } else {
        None
    };

    let pitch_nm = choose_grid_pitch_nm(board, cfg.grid_pitch_um);
    let base_grid = if let Some(ref p) = pool {
        p.install(|| RoutingGrid::build(board, pitch_nm))
    } else {
        RoutingGrid::build(board, pitch_nm)
    };
    let mut tap_drc = DrcEngine::new(board);
    let tap_ports = build_tap_ports(board, &base_grid, &mut tap_drc);
    let t_grid = t_start.elapsed().as_secs_f64() * 1000.0;

    let net_priorities: HashMap<NetId, u8> = policy
        .net_classifications
        .iter()
        .map(|nc| (nc.net_id, nc.priority))
        .collect();

    let arms_source: Vec<PortfolioArmPolicy> = if let Some(ref custom) = cfg.policy_arms {
        custom.clone()
    } else if !policy.portfolio_arms.is_empty() {
        policy.portfolio_arms.clone()
    } else {
        vec![PortfolioArmPolicy {
            name: "default".to_string(),
            plane_layer_mult: cfg.plane_layer_mult,
            via_cost: cfg.via_cost,
            dogbone_penalty: cfg.dogbone_penalty,
            present_start: cfg.present_start,
            present_mult: cfg.present_mult,
            max_repair_rounds: cfg.max_repair_rounds,
            net_order_mode: cfg.net_order_mode,
            prefer_metal_field: cfg.backend == BackendMode::Metal,
        }]
    };

    let desired_n = if cfg.portfolio_size == 0 {
        if threads_used > 1 && cfg.backend != BackendMode::Metal {
            arms_source.len().min(4)
        } else {
            1
        }
    } else {
        cfg.portfolio_size.min(arms_source.len()).max(1)
    };
    let n_arms = if threads_used == 1 && cfg.portfolio_size == 0 {
        1
    } else {
        desired_n
    };

    let metal_available = match cfg.backend {
        BackendMode::Cpu => false,
        BackendMode::Auto | BackendMode::Metal => MetalBackend::new().is_ok(),
    };

    let make_arm_cfg = |arm: &PortfolioArmPolicy| -> RouterConfig {
        let use_metal_arm = cfg.backend == BackendMode::Metal
            || (arm.prefer_metal_field
                && cfg.backend == BackendMode::Auto
                && metal_available
                && board.num_layers() >= 4
                && board.pads.len() >= 300);
        RouterConfig {
            grid_pitch_um: cfg.grid_pitch_um,
            max_iterations: cfg.max_iterations,
            max_repair_rounds: arm.max_repair_rounds.max(cfg.max_repair_rounds.min(18)),
            via_cost: arm.via_cost,
            plane_layer_mult: arm.plane_layer_mult,
            dogbone_penalty: arm.dogbone_penalty,
            present_start: arm.present_start,
            present_mult: arm.present_mult,
            net_order_mode: arm.net_order_mode,
            portfolio_size: 1,
            intra_pass_batching: cfg.intra_pass_batching || use_metal_arm,
            policy_arms: None,
            threads: if n_arms > 1 { 1 } else { threads_used },
            backend: if use_metal_arm {
                BackendMode::Metal
            } else {
                BackendMode::Cpu
            },
            metal_min_batch: cfg.metal_min_batch,
            metal_min_cells: cfg.metal_min_cells,
            allow_via_in_pad: cfg.allow_via_in_pad,
            enable_crosstalk_halo: cfg.enable_crosstalk_halo,
            enable_return_vias: cfg.enable_return_vias,
        }
    };

    let mut arm_results: Vec<(usize, RouteResult)> = if n_arms == 1 {
        let arm = &arms_source[0];
        let arm_cfg = make_arm_cfg(arm);
        let res = route_single_arm(
            board,
            base_grid,
            &tap_ports,
            &net_priorities,
            &arm_cfg,
            constraints,
            &arm.name,
            pool.as_ref(),
            t_grid,
            threads_used,
        );
        vec![(0, res)]
    } else {
        let run_arms = || {
            (0..n_arms)
                .into_par_iter()
                .map(|ai| {
                    let arm = &arms_source[ai];
                    let arm_cfg = make_arm_cfg(arm);
                    let g = base_grid.clone_clean();
                    let res = route_single_arm(
                        board,
                        g,
                        &tap_ports,
                        &net_priorities,
                        &arm_cfg,
                        constraints,
                        &arm.name,
                        None,
                        t_grid,
                        threads_used,
                    );
                    (ai, res)
                })
                .collect::<Vec<_>>()
        };
        if let Some(ref p) = pool {
            p.install(run_arms)
        } else {
            run_arms()
        }
    };

    // Canonical deterministic selection across portfolio arms (honoring active constraints first).
    arm_results.sort_by_key(|(ai, r)| {
        let uncoupled_dp = r
            .constraint_report
            .diff_pairs
            .iter()
            .filter(|d| !d.coupled)
            .count();
        let unmatched_lg = r
            .constraint_report
            .length_match_groups
            .iter()
            .filter(|g| !g.met)
            .count();
        let smd_vip_count = r
            .vias
            .iter()
            .filter(|v| is_via_in_smd_pad(board, v.x_nm, v.y_nm, v.diameter_nm))
            .count();
        let nl = board.num_layers();
        let inner_foreign_mm: f64 = if nl <= 2 {
            0.0
        } else {
            r.segments
                .iter()
                .filter(|s| s.layer_idx >= 1 && s.layer_idx + 1 < nl)
                .filter_map(|s| {
                    let owner = board.plane_owner_at(
                        (s.ax_nm + s.bx_nm) / 2,
                        (s.ay_nm + s.by_nm) / 2,
                        s.layer_idx,
                    );
                    if owner != 0 && owner != s.net_id {
                        Some(
                            ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64)
                                / 1e6,
                        )
                    } else {
                        None
                    }
                })
                .sum()
        };
        let inner_plane_foreign_mm_bucket = (inner_foreign_mm / 2.0).round() as usize;
        (
            r.metrics.internal_drc_violations,
            r.metrics.unrouted_tasks,
            r.metrics.strict_plane_foreign_segs,
            r.metrics.constraint_violations,
            uncoupled_dp,
            unmatched_lg,
            r.metrics.estimated_thermal_risk,
            inner_plane_foreign_mm_bucket,
            smd_vip_count,
            r.metrics.total_vias,
            (r.metrics.total_wirelength_mm * 1000.0).round() as i64,
            *ai,
        )
    });

    let (_, mut winner) = arm_results.into_iter().next().expect("at least one arm");
    winner.metrics.portfolio_arms_run = n_arms;
    winner.metrics.policy_provider = policy.provider.clone();
    winner.metrics.policy_fallback = fallback_reason;
    winner.metrics.total_ms = round2(t_start.elapsed().as_secs_f64() * 1000.0);
    if n_arms > 1 && winner.metrics.backend_used == "cpu_st" {
        winner.metrics.backend_used = format!("portfolio_{n_arms}_cpu");
    } else if n_arms > 1 && winner.metrics.metal_batches > 0 {
        winner.metrics.backend_used = format!("portfolio_{n_arms}_metal");
    }
    winner
}

#[allow(clippy::too_many_arguments)]
fn route_single_arm(
    board: &BoardIR,
    mut grid: RoutingGrid,
    tap_ports: &[Vec<TapPort>],
    net_priorities: &HashMap<NetId, u8>,
    cfg: &RouterConfig,
    constraints: &CompiledConstraints,
    arm_name: &str,
    pool: Option<&rayon::ThreadPool>,
    t_grid: f64,
    threads_used: usize,
) -> RouteResult {
    let t_arm_start = Instant::now();
    let mut drc = DrcEngine::new(board);
    let mut main_scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    let mut halo_sc = HaloStampScratch::new(grid.total_cells(), grid.width * grid.height);

    let via_cost = if board.num_layers() == 2 {
        cfg.via_cost.max(180)
    } else {
        cfg.via_cost
    };

    // Initialize Metal backend only when this arm explicitly runs Metal (and no hard layer constraints).
    let mut arm_warnings = constraints.warnings.clone();
    if matches!(cfg.backend, BackendMode::Metal) && constraints.active {
        arm_warnings.push(
            "Metal backend disabled because routing constraints are active; running on CPU".to_string(),
        );
    }
    let mut metal_backend = match cfg.backend {
        BackendMode::Cpu => None,
        BackendMode::Auto | BackendMode::Metal if !constraints.active => MetalBackend::new().ok(),
        _ => None,
    };
    let mut metal_batches = 0usize;
    let mut metal_ms = 0.0f64;
    let mut used_rayon = false;

    // Phase A.5: Coupled differential-pair routing (saved so Phase C can re-commit after `clear_routes`).
    let fixed_conn = build_fixed_connectivity(board);
    let (mut diff_pair_results, joined_dp_edges) = if !constraints.diff_pairs.is_empty() {
        diff_pair::route_diff_pairs(
            board,
            &grid,
            &mut drc,
            constraints,
            |nid, a, b| fixed_conn.pads_connected(nid, a, b),
            via_cost,
        )
    } else {
        (Vec::new(), Vec::new())
    };
    let dp_segs: Vec<SegmentIR> = (drc.fixed_seg_count..drc.segs.len())
        .filter_map(|sid| drc.segs[sid].clone())
        .collect();
    let dp_vias: Vec<ViaIR> = (drc.fixed_via_count..drc.vias.len())
        .filter_map(|vid| drc.vias[vid].clone())
        .collect();
    // Stamp diff-pair copper clearance halos into `grid` before PathFinder so
    // Phase B routes cleanly around coupled diff pairs.
    for s in &dp_segs {
        let pi = profile_index(&grid, s.net_id);
        stamp_segment_halo(&mut grid, &mut halo_sc, pi, s);
    }
    for v in &dp_vias {
        let pi = profile_index(&grid, v.net_id);
        stamp_via_halo(&mut grid, &mut halo_sc, pi, v);
    }

    // Phase A: Signal MST escapes FIRST, flexible soft-dogbone PlaneDrops AFTER.
    // Pass exact joined diff-pair pad edges (NOT whole net IDs!) so multi-pad pairs still route remaining pads.
    let (mut tasks, plane_drop_count, mst_count, skipped_already_connected) =
        build_tasks(board, &fixed_conn, &joined_dp_edges);
    tasks.sort_by_key(|t| {
        let is_plane = matches!(t.goal, TaskGoal::PlaneDrop { .. });
        let prio = *net_priorities.get(&t.net_id).unwrap_or(&2);
        match cfg.net_order_mode {
            NetOrderMode::ShortFirst => (is_plane, 0u8, t.est_dist_nm, t.net_id, t.id),
            NetOrderMode::LongFirst => {
                (is_plane, 0u8, i64::MAX - t.est_dist_nm, t.net_id, t.id)
            }
            NetOrderMode::CriticalFirst => (is_plane, prio, t.est_dist_nm, t.net_id, t.id),
        }
    });
    for (i, t) in tasks.iter_mut().enumerate() {
        t.id = i;
    }

    // Phase B: Negotiated Congestion (PathFinder).
    // Default inside each arm is immediate-commit sequential (matches M1's fast convergence);
    // intra-pass batching is enabled only when Metal is requested or explicitly turned on.
    let t_pf_start = Instant::now();
    let mut pf_paths: Vec<Option<Vec<(usize, usize, usize)>>> = vec![None; tasks.len()];
    let mut pf_iters = 0usize;
    let task_order: Vec<usize> = (0..tasks.len()).collect();

    let mut pres_fac = cfg.present_start;
    let mut best_overused = usize::MAX;
    let mut stagnant = 0usize;
    let total_cells = grid.total_cells();
    let plane_cells = grid.width * grid.height;
    let smd_via_pen_pf: u32 = if cfg.allow_via_in_pad { 0 } else { 750 };
    let smd_pen_for_round = |round: usize| -> u32 {
        if cfg.allow_via_in_pad {
            0
        } else if round < 6 {
            750
        } else {
            180
        }
    };

    for iter in 0..cfg.max_iterations {
        pf_iters = iter + 1;
        let to_reroute: Vec<usize> = if iter == 0 {
            task_order.clone()
        } else {
            let mut list = Vec::new();
            for &tid in &task_order {
                let needs = match &pf_paths[tid] {
                    None => true,
                    Some(path) => path_is_overused_halo(
                        &grid,
                        &mut halo_sc,
                        profile_index(&grid, tasks[tid].net_id),
                        path,
                        matches!(tasks[tid].goal, TaskGoal::PlaneDrop { .. }),
                    ),
                };
                if needs {
                    if let Some(old) = pf_paths[tid].take() {
                        let pi = profile_index(&grid, tasks[tid].net_id);
                        remove_path_occ_halo(&mut grid, &mut halo_sc, pi, &old);
                        if cfg.enable_crosstalk_halo {
                            let w = net_crosstalk_weight(board, &tasks[tid], constraints);
                            remove_path_crosstalk(&mut grid, &old, w);
                        }
                    }
                    list.push(tid);
                }
            }
            if list.is_empty() {
                break;
            }
            update_history(&mut grid);
            pres_fac = (pres_fac * cfg.present_mult).min(64.0);
            list
        };

        let mut overused_now = 0usize;
        let default_slack = if iter < 3 {
            4_500_000i64
        } else if iter < 7 {
            10_000_000i64
        } else {
            i64::MAX / 4
        };

        let use_batching = cfg.intra_pass_batching && (pool.is_some() || cfg.backend == BackendMode::Metal);
        if use_batching && to_reroute.len() >= 2 {
            // Split signal MST and PlaneDrop tasks so flexible PlaneDrops don't box out MST signals.
            let mst_list: Vec<usize> = to_reroute
                .iter()
                .copied()
                .filter(|&tid| !matches!(tasks[tid].goal, TaskGoal::PlaneDrop { .. }))
                .collect();
            let drop_list: Vec<usize> = to_reroute
                .iter()
                .copied()
                .filter(|&tid| matches!(tasks[tid].goal, TaskGoal::PlaneDrop { .. }))
                .collect();

            for group in [&mst_list, &drop_list] {
                if group.is_empty() {
                    continue;
                }
                let batches = partition_independent_batches(&tasks, group, default_slack, 64);
                for batch in batches {
                    // Estimate padded ROI tile volume for Metal crossover gate.
                    let mut tile_w = 1usize;
                    let mut tile_h = 1usize;
                    let mut batch_tasks_m: Vec<BatchFieldTask> = Vec::new();
                    let can_try_metal = metal_backend.is_some() && cfg.backend != BackendMode::Cpu;

                    let metal_paths: Option<Vec<Option<Vec<(usize, usize, usize)>>>> =
                        if can_try_metal && batch.len() >= 8 && default_slack < i64::MAX / 8 {
                            for &tid in &batch {
                                let t = &tasks[tid];
                                let is_plane = matches!(t.goal, TaskGoal::PlaneDrop { .. });
                                let slack = if is_plane {
                                    if iter < 5 { 3_000_000 } else { 6_000_000 }
                                } else {
                                    default_slack
                                };
                                let gx0 = (((t.bbox_nm.0.saturating_sub(slack) - grid.origin_x_nm)
                                    / grid.pitch_nm)
                                    .max(0)) as usize;
                                let gy0 = (((t.bbox_nm.1.saturating_sub(slack) - grid.origin_y_nm)
                                    / grid.pitch_nm)
                                    .max(0)) as usize;
                                let gx1 = (((t.bbox_nm.2.saturating_add(slack) - grid.origin_x_nm)
                                    / grid.pitch_nm
                                    + 1)
                                .min(grid.width as i64 - 1)) as usize;
                                let gy1 = (((t.bbox_nm.3.saturating_add(slack) - grid.origin_y_nm)
                                    / grid.pitch_nm
                                    + 1)
                                .min(grid.height as i64 - 1)) as usize;
                                tile_w = tile_w.max(gx1 - gx0 + 1);
                                tile_h = tile_h.max(gy1 - gy0 + 1);
                                let starts: Vec<_> =
                                    tap_ports[t.src_pad_id].iter().map(|p| (p.gx, p.gy, p.layer)).collect();
                                let (goals, drop_layer) = match t.goal {
                                    TaskGoal::Pad(dst) => (
                                        tap_ports[dst].iter().map(|p| (p.gx, p.gy, p.layer)).collect(),
                                        0,
                                    ),
                                    TaskGoal::PlaneDrop { layer_idx } => (Vec::new(), layer_idx),
                                };
                                batch_tasks_m.push(BatchFieldTask {
                                    net_id: t.net_id,
                                    class_id: t.class_id,
                                    starts,
                                    goals,
                                    is_plane_drop: is_plane,
                                    drop_layer,
                                    roi: (gx0, gy0, gx1, gy1),
                                });
                            }
                            let tile_cells = tile_w * tile_h * grid.layers * batch.len();
                            let dispatch_metal = match cfg.backend {
                                // Explicit-Metal arms (e.g. metal_assisted_dogbone) must not bypass
                                // the crossover gates: tiny batches fall back to CPU A*.
                                BackendMode::Metal => {
                                    batch.len() >= 8
                                        && tile_cells >= cfg.metal_min_cells
                                        && tile_cells <= 40_000_000
                                }
                                BackendMode::Auto => {
                                    batch.len() >= cfg.metal_min_batch
                                        && tile_cells >= cfg.metal_min_cells
                                        && tile_cells <= 40_000_000
                                }
                                BackendMode::Cpu => false,
                            };
                            if dispatch_metal {
                                let tm0 = Instant::now();
                                let res = metal_backend.as_mut().unwrap().solve_batch_fields(
                                    board,
                                    &grid,
                                    &batch_tasks_m,
                                    pres_fac,
                                    via_cost,
                                    cfg.plane_layer_mult,
                                );
                                metal_ms += tm0.elapsed().as_secs_f64() * 1000.0;
                                match res {
                                    Ok(paths) => {
                                        metal_batches += 1;
                                        Some(paths)
                                    }
                                    Err(_) => None, // atomic fallback to CPU
                                }
                            } else {
                                None
                            }
                        } else {
                            None
                        };

                    let mut results: Vec<(usize, Option<Vec<(usize, usize, usize)>>)> =
                        if let Some(mpaths) = metal_paths {
                            batch.iter().copied().zip(mpaths.into_iter()).collect()
                        } else if let (Some(p), true) = (pool, batch.len() >= 4) {
                            used_rayon = true;
                            p.install(|| {
                                batch
                                    .par_iter()
                                    .map(|&tid| {
                                        let task = &tasks[tid];
                                        let is_plane = matches!(task.goal, TaskGoal::PlaneDrop { .. });
                                        let slack = if is_plane {
                                            if iter < 5 { 3_000_000 } else { 6_000_000 }
                                        } else {
                                            default_slack
                                        };
                                        let path = with_tls_scratch(
                                            total_cells,
                                            plane_cells,
                                            |sc| {
                                                astar_pathfinder(
                                                    board,
                                                    &grid,
                                                    task,
                                                    tap_ports,
                                                    sc,
                                                    constraints,
                                                    pres_fac,
                                                    via_cost,
                                                    cfg.plane_layer_mult,
                                                    slack,
                                                    0,
                                                    smd_via_pen_pf,
                                                    cfg.enable_crosstalk_halo,
                                                )
                                            },
                                        );
                                        (tid, path)
                                    })
                                    .collect()
                            })
                        } else {
                            batch
                                .iter()
                                .map(|&tid| {
                                    let task = &tasks[tid];
                                    let is_plane = matches!(task.goal, TaskGoal::PlaneDrop { .. });
                                    let slack = if is_plane {
                                        if iter < 5 { 3_000_000 } else { 6_000_000 }
                                    } else {
                                        default_slack
                                    };
                                    let path = astar_pathfinder(
                                        board,
                                        &grid,
                                        task,
                                        tap_ports,
                                        &mut main_scratch,
                                        constraints,
                                        pres_fac,
                                        via_cost,
                                        cfg.plane_layer_mult,
                                        slack,
                                        0,
                                        smd_via_pen_pf,
                                        cfg.enable_crosstalk_halo,
                                    );
                                    (tid, path)
                                })
                                .collect()
                        };

                    // Canonical deterministic commit sorted by `tid`.
                    results.sort_by_key(|(tid, _)| *tid);
                    for (tid, opt_path) in results {
                        let is_plane = matches!(tasks[tid].goal, TaskGoal::PlaneDrop { .. });
                        if let Some(path) = opt_path {
                            let pi = profile_index(&grid, tasks[tid].net_id);
                            add_path_occ_halo(&mut grid, &mut halo_sc, pi, &path);
                            if cfg.enable_crosstalk_halo {
                                let w = net_crosstalk_weight(board, &tasks[tid], constraints);
                                add_path_crosstalk(&mut grid, &path, w);
                            }
                            if path_is_overused_halo(&grid, &mut halo_sc, pi, &path, is_plane) {
                                overused_now += 1;
                            }
                            pf_paths[tid] = Some(path);
                        }
                    }
                }
            }
        } else {
            for &tid in &to_reroute {
                let task = &tasks[tid];
                let is_plane = matches!(task.goal, TaskGoal::PlaneDrop { .. });
                let bbox_slack = if is_plane {
                    if iter < 5 { 3_000_000i64 } else { 6_000_000i64 }
                } else {
                    default_slack
                };
                if let Some(path) = astar_pathfinder(
                    board,
                    &grid,
                    task,
                    tap_ports,
                    &mut main_scratch,
                    constraints,
                    pres_fac,
                    via_cost,
                    cfg.plane_layer_mult,
                    bbox_slack,
                    0,
                    smd_via_pen_pf,
                    cfg.enable_crosstalk_halo,
                ) {
                    let pi = profile_index(&grid, tasks[tid].net_id);
                    add_path_occ_halo(&mut grid, &mut halo_sc, pi, &path);
                    if cfg.enable_crosstalk_halo {
                        let w = net_crosstalk_weight(board, &tasks[tid], constraints);
                        add_path_crosstalk(&mut grid, &path, w);
                    }
                    if path_is_overused_halo(&grid, &mut halo_sc, pi, &path, is_plane) {
                        overused_now += 1;
                    }
                    pf_paths[tid] = Some(path);
                }
            }
        }

        if overused_now == 0 && pf_paths.iter().all(|p| p.is_some()) {
            break;
        }
        if iter >= 3 {
            if overused_now < best_overused {
                best_overused = overused_now;
                stagnant = 0;
            } else {
                stagnant += 1;
                if stagnant >= 3 {
                    break;
                }
            }
        }
    }
    let t_pf = t_pf_start.elapsed().as_secs_f64() * 1000.0;

    // Phase C: Exact nm DRC-guarded commit + adaptive retry + local rip-up + stitching + 2L via polish.
    let t_rep_start = Instant::now();
    // Drop speculative PathFinder crosstalk occupancy so stale halo weights
    // from the negotiation phase never leak into Phase C repair.
    grid.crosstalk_occ.fill(0);
    drc.clear_routes();
    // Re-commit Phase A.5 coupled diff-pairs on top of preserved fixed copper.
    for s in &dp_segs {
        drc.add_segment(s.clone());
    }
    for v in &dp_vias {
        drc.add_via(v.clone());
    }
    let mut committed: Vec<Option<CommittedTask>> = vec![None; tasks.len()];
    let mut pending: Vec<usize> = Vec::new();

    for (tid, task) in tasks.iter().enumerate() {
        if let Some(ref gpath) = pf_paths[tid] {
            if let Some((segs, vias)) = path_to_geometry(board, &grid, task, gpath, tap_ports, Some(&drc)) {
                if try_commit_geometry(&mut drc, &segs, &vias) {
                    let (seg_ids, via_ids) = commit_geometry(&mut drc, &segs, &vias);
                    committed[tid] = Some(CommittedTask {
                        seg_ids,
                        via_ids,
                        grid_path: gpath.clone(),
                    });
                    continue;
                }
            }
        }
        pending.push(tid);
    }

    let mut seg_to_task: Vec<usize> = vec![usize::MAX; drc.segs.len()];
    let mut via_owners: Vec<Vec<usize>> = vec![Vec::new(); drc.vias.len()];
    for (tid, c) in committed.iter().enumerate() {
        if let Some(ct) = c {
            record_owner(&mut seg_to_task, &mut via_owners, &ct.seg_ids, &ct.via_ids, tid);
        }
    }

    let mut repair_rounds_used = 0usize;
    for round in 0..cfg.max_repair_rounds {
        if pending.is_empty() {
            break;
        }
        if round >= 9 && t_rep_start.elapsed().as_secs_f64() > 7.5 {
            break;
        }
        repair_rounds_used = round + 1;
        let current_pending = std::mem::take(&mut pending);
        let mut next_pending = Vec::new();
        let mut made_progress = false;

        // Keep inner split-plane protection strong in rounds 0..8 (>=60 floor, strictly above
        // the 54 outer-pour spoke cap), then relax to 30 at round >= 8 for dense 6L escapes.
        let cur_plane_mult = if round < 4 {
            cfg.plane_layer_mult.max(4)
        } else if round < 8 {
            4
        } else {
            2
        };
        let cur_dogbone = 0u32;
        let cur_smd_pen = smd_pen_for_round(round);
        let margin_shrink_nm = if round >= 4 { grid.pitch_nm / 3 } else { 0 };

        for tid in current_pending {
            if round >= 9 && t_rep_start.elapsed().as_secs_f64() > 7.5 {
                next_pending.push(tid);
                continue;
            }
            let task = &tasks[tid];
            stamp_committed_into_dyn(&grid, board, &drc, task, &mut main_scratch, margin_shrink_nm);
            if round >= 2 && matches!(task.goal, TaskGoal::Pad(_)) {
                main_scratch.steiner_goals = steiner_goal_cells(&grid, board, &drc, task);
            }
            let route_res = route_task_drc_clean(
                board,
                &grid,
                &mut drc,
                task,
                tap_ports,
                &mut main_scratch,
                constraints,
                via_cost,
                cur_plane_mult,
                round,
                cur_dogbone,
                None,
                cur_smd_pen,
                false,
            );
            main_scratch.steiner_goals.clear();
            if let Some((segs, vias, gpath)) = route_res {
                let (seg_ids, via_ids) = commit_geometry(&mut drc, &segs, &vias);
                record_owner(&mut seg_to_task, &mut via_owners, &seg_ids, &via_ids, tid);
                committed[tid] = Some(CommittedTask {
                    seg_ids,
                    via_ids,
                    grid_path: gpath,
                });
                made_progress = true;
            } else {
                next_pending.push(tid);
            }
        }

        // Fallback: if a PlaneDrop still cannot land inside its plane after round 8, connect as MST Pad task.
        if round == 8 && !next_pending.is_empty() {
            for &tid in &next_pending {
                if matches!(tasks[tid].goal, TaskGoal::PlaneDrop { .. }) {
                    let src_id = tasks[tid].src_pad_id;
                    let net_id = tasks[tid].net_id;
                    let src_pad = &board.pads[src_id];
                    let nearest = board
                        .net(net_id)
                        .pad_ids
                        .iter()
                        .copied()
                        .filter(|&pid| pid != src_id)
                        .min_by_key(|&pid| {
                            let p = &board.pads[pid];
                            ((p.x_nm - src_pad.x_nm) as f64).hypot((p.y_nm - src_pad.y_nm) as f64)
                                as i64
                        });
                    if let Some(dst_id) = nearest {
                        let dst_pad = &board.pads[dst_id];
                        let d = ((dst_pad.x_nm - src_pad.x_nm) as f64)
                            .hypot((dst_pad.y_nm - src_pad.y_nm) as f64)
                            as i64;
                        tasks[tid].goal = TaskGoal::Pad(dst_id);
                        tasks[tid].est_dist_nm = d;
                        tasks[tid].bbox_nm = (
                            src_pad.x_nm.min(dst_pad.x_nm),
                            src_pad.y_nm.min(dst_pad.y_nm),
                            src_pad.x_nm.max(dst_pad.x_nm),
                            src_pad.y_nm.max(dst_pad.y_nm),
                        );
                    }
                }
            }
        }

        // Wall-clock safety budget: stop further multi-blocker rip-up rounds cleanly
        // after round 8 (preserving round 8 PlaneDrop->Pad fallback + round 9 up to 7.5 s).
        if !next_pending.is_empty() && round >= 9 && t_rep_start.elapsed().as_secs_f64() > 7.5 {
            break;
        }

        // Pass 2: bounded local rip-up & reroute with multi-blocker probe and
        // up to 3 blocker orderings; atomic rollback only if all orderings fail.
        if !next_pending.is_empty() {
            let blocker_slack = 10_000_000i64;
            let ripup_shrink = grid.pitch_nm / 3;
            let ripup_dogbone = 0u32;
            let mut still_pending = Vec::new();
            for tid in next_pending {
                if round >= 9 && t_rep_start.elapsed().as_secs_f64() > 7.5 {
                    still_pending.push(tid);
                    continue;
                }
                let task = &tasks[tid];
                let probe = find_blocking_tasks(
                    board,
                    &grid,
                    &mut drc,
                    task,
                    tap_ports,
                    &mut main_scratch,
                    constraints,
                    &seg_to_task,
                    &via_owners,
                    via_cost,
                    cur_plane_mult,
                    blocker_slack,
                    ripup_dogbone,
                    cur_smd_pen,
                    false,
                );
                let blockers = match probe {
                    BlockerProbe::Blockers(b) if !b.is_empty() && b.len() <= 12 => b,
                    _ => {
                        still_pending.push(tid);
                        continue;
                    }
                };
                let mut reversed = blockers.clone();
                reversed.reverse();
                let mut shortest_first = blockers.clone();
                shortest_first.sort_by_key(|&b| (tasks[b].est_dist_nm, b));
                let mut orderings: Vec<Vec<usize>> = Vec::new();
                let ordering_candidates: Vec<Vec<usize>> = if blockers.len() > 4 {
                    vec![blockers.clone(), reversed]
                } else {
                    vec![blockers.clone(), reversed, shortest_first]
                };
                for o in ordering_candidates {
                    if !orderings.contains(&o) {
                        orderings.push(o);
                    }
                }
                let mut succeeded = false;
                for ordering in orderings {
                    let mut saved_blockers: Vec<(
                        usize,
                        Vec<SegmentIR>,
                        Vec<ViaIR>,
                        Vec<(usize, usize, usize)>,
                    )> = Vec::new();
                    for &btid in &blockers {
                        if let Some(ct) = committed[btid].take() {
                            let bsegs: Vec<SegmentIR> = ct
                                .seg_ids
                                .iter()
                                .filter_map(|&sid| {
                                    drc.segs.get(sid).and_then(|o| o.clone())
                                })
                                .collect();
                            let bvias: Vec<ViaIR> = ct
                                .via_ids
                                .iter()
                                .filter_map(|&vid| {
                                    drc.vias.get(vid).and_then(|o| o.clone())
                                })
                                .collect();
                            saved_blockers
                                .push((btid, bsegs, bvias, ct.grid_path.clone()));
                            remove_task_copper(
                                &mut drc,
                                &mut seg_to_task,
                                &mut via_owners,
                                &ct.seg_ids,
                                &ct.via_ids,
                                btid,
                            );
                        }
                    }
                    stamp_committed_into_dyn(
                        &grid,
                        board,
                        &drc,
                        task,
                        &mut main_scratch,
                        ripup_shrink,
                    );
                    if round >= 2 && matches!(task.goal, TaskGoal::Pad(_)) {
                        main_scratch.steiner_goals =
                            steiner_goal_cells(&grid, board, &drc, task);
                    }
                    let tid_route = route_task_drc_clean(
                        board,
                        &grid,
                        &mut drc,
                        task,
                        tap_ports,
                        &mut main_scratch,
                        constraints,
                        via_cost,
                        cur_plane_mult,
                        round + 4,
                        ripup_dogbone,
                        None,
                        smd_pen_for_round(round + 4),
                        false,
                    );
                    main_scratch.steiner_goals.clear();
                    let mut new_entries: Vec<(
                        usize,
                        Vec<usize>,
                        Vec<usize>,
                        Vec<(usize, usize, usize)>,
                    )> = Vec::new();
                    let mut ok = false;
                    if let Some((segs, vias, gpath)) = tid_route {
                        let (seg_ids, via_ids) =
                            commit_geometry(&mut drc, &segs, &vias);
                        record_owner(
                            &mut seg_to_task,
                            &mut via_owners,
                            &seg_ids,
                            &via_ids,
                            tid,
                        );
                        new_entries.push((tid, seg_ids, via_ids, gpath));
                        ok = true;
                        for &btid in &ordering {
                            let btask = &tasks[btid];
                            stamp_committed_into_dyn(
                                &grid,
                                board,
                                &drc,
                                btask,
                                &mut main_scratch,
                                ripup_shrink,
                            );
                            if round >= 2
                                && matches!(btask.goal, TaskGoal::Pad(_))
                            {
                                main_scratch.steiner_goals =
                                    steiner_goal_cells(&grid, board, &drc, btask);
                            }
                            let blocker_route = route_task_drc_clean(
                                board,
                                &grid,
                                &mut drc,
                                btask,
                                tap_ports,
                                &mut main_scratch,
                                constraints,
                                via_cost,
                                cur_plane_mult,
                                round + 3,
                                ripup_dogbone,
                                None,
                                smd_pen_for_round(round + 3),
                                true,
                            );
                            main_scratch.steiner_goals.clear();
                            if let Some((bsegs2, bvias2, bgpath)) = blocker_route {
                                let (bsids, bvids) =
                                    commit_geometry(&mut drc, &bsegs2, &bvias2);
                                record_owner(
                                    &mut seg_to_task,
                                    &mut via_owners,
                                    &bsids,
                                    &bvids,
                                    btid,
                                );
                                new_entries.push((btid, bsids, bvids, bgpath));
                            } else {
                                ok = false;
                                break;
                            }
                        }
                    }
                    if ok {
                        for (ntid, sids, vids, gp) in new_entries {
                            committed[ntid] = Some(CommittedTask {
                                seg_ids: sids,
                                via_ids: vids,
                                grid_path: gp,
                            });
                        }
                        made_progress = true;
                        succeeded = true;
                        break;
                    }
                    for (ntid, sids, vids, _) in new_entries {
                        remove_task_copper(
                            &mut drc,
                            &mut seg_to_task,
                            &mut via_owners,
                            &sids,
                            &vids,
                            ntid,
                        );
                    }
                    for (btid, bsegs, bvias, bgp) in saved_blockers {
                        let (bsids, bvids) =
                            commit_geometry(&mut drc, &bsegs, &bvias);
                        record_owner(
                            &mut seg_to_task,
                            &mut via_owners,
                            &bsids,
                            &bvids,
                            btid,
                        );
                        committed[btid] = Some(CommittedTask {
                            seg_ids: bsids,
                            via_ids: bvids,
                            grid_path: bgp,
                        });
                    }
                }
                if !succeeded {
                    still_pending.push(tid);
                }
            }
            next_pending = still_pending;
        }

        pending = next_pending;
        let has_plane_drop = pending
            .iter()
            .any(|&tid| matches!(tasks[tid].goal, TaskGoal::PlaneDrop { .. }));
        if !made_progress && round >= 12 && !(round < 8 && has_plane_drop) {
            break;
        }
    }

    // Monotone Post-Phase-C thermal polish: relocate only outer-pour SMD PlaneDrop via-in-pads
    // off-pad with atomic rollback (zero connectivity risk!).
    if cfg.dogbone_penalty > 0 {
        let _ = polish_via_in_pad_thermals(
            board,
            &grid,
            &mut drc,
            &tasks,
            tap_ports,
            &mut committed,
            &mut seg_to_task,
            &mut via_owners,
            &mut main_scratch,
            constraints,
            via_cost,
            cfg.dogbone_penalty,
            smd_via_pen_pf,
        );
    }

    // Zero via-in-SMD-pad by construction (monotone): relocate any remaining SMD-pad vias.
    let via_in_smd_pad_relocated = if !cfg.allow_via_in_pad {
        relocate_smd_via_in_pads(
            board,
            &grid,
            &mut drc,
            &tasks,
            tap_ports,
            &mut committed,
            &mut seg_to_task,
            &mut via_owners,
            &mut main_scratch,
            constraints,
            via_cost,
            cfg.plane_layer_mult.max(4),
        )
    } else {
        0
    };

    // Fix C: Stitch small outer-layer copper pours containing a PTH pad + overlapping inner plane.
    let stitch_vias_added = stitch_small_outer_pours(board, &grid, &mut drc, constraints);

    // Fix D: 2-layer via-elimination polish (deterministic `tid` order).
    let vias_eliminated_2l = if board.num_layers() == 2 {
        eliminate_unnecessary_vias_2l(
            board,
            &grid,
            &mut drc,
            &tasks,
            tap_ports,
            &mut committed,
            &mut seg_to_task,
            &mut via_owners,
            &mut main_scratch,
            constraints,
            smd_via_pen_pf,
        )
    } else {
        0
    };

    let exempt_diff_nets: HashSet<NetId> = constraints
        .diff_pairs
        .iter()
        .flat_map(|dp| [dp.pos_net, dp.neg_net])
        .collect();
    let vias_pruned_ml = if board.num_layers() >= 3 {
        polish::prune_short_hop_vias_ml(board, &mut drc, constraints, &exempt_diff_nets)
    } else {
        0
    };

    // Phase D: Deterministic DRC-clean serpentine length matching (explicit groups + coupled diff-pair intra-pair skew).
    let mut lm_groups: Vec<CompiledLengthGroup> = constraints.length_groups.clone();
    for (dp_spec, dp_res) in constraints.diff_pairs.iter().zip(diff_pair_results.iter()) {
        if dp_res.coupled {
            let exists = lm_groups
                .iter()
                .any(|g| g.net_ids.contains(&dp_spec.pos_net) && g.net_ids.contains(&dp_spec.neg_net));
            if !exists {
                lm_groups.push(CompiledLengthGroup {
                    name: format!("dp_skew:{}", dp_spec.name),
                    net_ids: vec![dp_spec.pos_net, dp_spec.neg_net],
                    target_nm: None,
                    max_skew_nm: dp_spec.max_skew_nm,
                });
            }
        }
    }
    // Post-Phase-C polish order (P1#3):
    //   1. `prune_short_hop_vias_ml` already ran above (3L+ boards).
    //   2. Merge collinear & normalize mutable segments into `drc`
    //      (preserving `fixed_seg_count` / `fixed_via_count` via clear_routes).
    //   3. Chamfer acute angles BEFORE Phase D, so length matching measures
    //      true post-chamfer copper (meanders already use 45°-chamfered
    //      135° corners, so they need no second acute pass).
    //   4. Phase D length matching on the normalized, chamfered geometry.
    //   5. Normalize/merge again (without re-running acute-angle elimination
    //      on length-matched traces), then return-path vias.
    let fsc = drc.fixed_seg_count;
    let fvc = drc.fixed_via_count;
    {
        let mut_segs: Vec<SegmentIR> = drc.segs[fsc..].iter().filter_map(|s| s.clone()).collect();
        let cur_vias: Vec<ViaIR> =
            deduplicate_vias(drc.vias[fvc..].iter().filter_map(|v| v.clone()).collect());
        let merged_segs =
            length_match::normalize_and_dedup_segments(merge_collinear_segments(mut_segs));
        drc.clear_routes();
        for s in merged_segs {
            drc.add_segment(s);
        }
        for v in cur_vias {
            drc.add_via(v);
        }
    }
    let acute_angles_fixed =
        polish::eliminate_acute_angles(board, &mut drc, &exempt_diff_nets);
    let length_match_results = if !lm_groups.is_empty() {
        length_match::apply_length_matching(board, &mut drc, &lm_groups)
    } else {
        Vec::new()
    };

    // Re-normalize after Phase D (no second acute-angle pass), then return vias.
    let mut_segs: Vec<SegmentIR> = drc.segs[fsc..].iter().filter_map(|s| s.clone()).collect();
    let cur_vias: Vec<ViaIR> = deduplicate_vias(drc.vias[fvc..].iter().filter_map(|v| v.clone()).collect());
    let merged_segs = length_match::normalize_and_dedup_segments(merge_collinear_segments(mut_segs));
    drc.clear_routes();
    for s in merged_segs {
        drc.add_segment(s);
    }
    for v in cur_vias {
        drc.add_via(v);
    }
    let _rescue_bridges = final_connectivity_rescue(
        board,
        &grid,
        &mut drc,
        tap_ports,
        constraints,
        via_cost,
        &mut main_scratch,
    );
    let return_vias_added = if cfg.enable_return_vias {
        polish::insert_return_path_vias(board, &mut drc, constraints)
    } else {
        0
    };

    // Emit ONLY newly routed segments/vias (never duplicate preserved fixed copper into .ses!).
    let final_segs: Vec<SegmentIR> = drc.segs[fsc..].iter().filter_map(|s| s.clone()).collect();
    let final_vias: Vec<ViaIR> = deduplicate_vias(drc.vias[fvc..].iter().filter_map(|v| v.clone()).collect());
    let t_rep = t_rep_start.elapsed().as_secs_f64() * 1000.0;

    let t_drc_start = Instant::now();
    drc.clear_routes();
    for s in &final_segs {
        drc.add_segment(s.clone());
    }
    for v in &final_vias {
        drc.add_via(v.clone());
    }
    let violations = drc.check_all();
    let estimated_thermal_risk = compute_thermal_and_split_risk(board, &final_segs, &final_vias);
    let strict_plane_foreign_segs = final_segs
        .iter()
        .filter(|s| {
            constraints.strict_no_foreign.get(s.layer_idx).copied().unwrap_or(false)
                && constraints.layer_ref_net.get(s.layer_idx).and_then(|o| *o) != Some(s.net_id)
        })
        .count();

    // Independent post-route verifier: recompute diff-pair metrics, impedance verification,
    // max_vias budgets, and disallowed-layer segment violations from FINAL normalized geometry.
    let mut constraint_violations = 0usize;
    let mut seg_len_by_net: HashMap<NetId, f64> = HashMap::new();
    let mut seg_len_by_net_layer: HashMap<(NetId, usize), f64> = HashMap::new();
    let mut via_count_by_net: HashMap<NetId, usize> = HashMap::new();
    for s in &final_segs {
        let l = ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64);
        *seg_len_by_net.entry(s.net_id).or_insert(0.0) += l;
        *seg_len_by_net_layer.entry((s.net_id, s.layer_idx)).or_insert(0.0) += l;
    }
    for v in &final_vias {
        *via_count_by_net.entry(v.net_id).or_insert(0) += 1;
    }
    if constraints.active {
        let escape_r = (grid.pitch_nm * 2 + 100_000) as f64;
        let mut disallowed_segs = 0usize;
        for s in &final_segs {
            if !constraints.is_layer_allowed(s.net_id, s.layer_idx) {
                let is_pad_escape = board.net(s.net_id).pad_ids.iter().any(|&pid| {
                    let p = &board.pads[pid];
                    let pad_has_allowed = (0..board.num_layers()).any(|l| {
                        (p.layer_mask & (1u64 << l)) != 0 && constraints.is_layer_allowed(s.net_id, l)
                    });
                    !pad_has_allowed
                        && (p.layer_mask & (1u64 << s.layer_idx)) != 0
                        && ((s.ax_nm - p.x_nm) as f64).hypot((s.ay_nm - p.y_nm) as f64) <= escape_r
                        && ((s.bx_nm - p.x_nm) as f64).hypot((s.by_nm - p.y_nm) as f64) <= escape_r
                });
                if !is_pad_escape {
                    disallowed_segs += 1;
                }
            }
        }
        if disallowed_segs > 0 {
            constraint_violations += disallowed_segs;
            arm_warnings.push(format!(
                "{disallowed_segs} segment(s) violated allowed_layers / strict plane constraints"
            ));
        }
        for net in &board.nets {
            if let Some(nc) = constraints.for_net(net.id) {
                if let Some(mv) = nc.max_vias {
                    let used = *via_count_by_net.get(&net.id).unwrap_or(&0);
                    if used > mv {
                        constraint_violations += used - mv;
                        arm_warnings.push(format!(
                            "net `{}` used {used} vias exceeding max_vias={mv}",
                            net.name
                        ));
                    }
                }
            }
        }
    }
    // Recompute diff-pair final metrics post-Phase-D so skew/lengths are never stale.
    for (dp_spec, dp_res) in constraints.diff_pairs.iter().zip(diff_pair_results.iter_mut()) {
        if dp_res.coupled {
            let pl = *seg_len_by_net.get(&dp_spec.pos_net).unwrap_or(&0.0) / 1e6;
            let nl = *seg_len_by_net.get(&dp_spec.neg_net).unwrap_or(&0.0) / 1e6;
            if pl > 0.0 || nl > 0.0 {
                dp_res.pos_len_mm = (pl * 1000.0).round() / 1000.0;
                dp_res.neg_len_mm = (nl * 1000.0).round() / 1000.0;
                dp_res.skew_mm = ((pl - nl).abs() * 1000.0).round() / 1000.0;
            }
            dp_res.vias_per_leg = (*via_count_by_net.get(&dp_spec.pos_net).unwrap_or(&0))
                .max(*via_count_by_net.get(&dp_spec.neg_net).unwrap_or(&0));
        }
    }
    // Update impedance solution verification status from routed copper & diff-pair coupling state.
    let mut verified_imp = constraints.impedance_solutions.clone();
    for sol in &mut verified_imp {
        if let Some(dp_res) = diff_pair_results.iter().find(|d| d.name == sol.name) {
            if !dp_res.coupled {
                sol.verified = false;
                sol.status = "uncoupled_fallback".to_string();
                continue;
            }
        }
        if sol.kind == "differential" {
            let matching_dp = constraints
                .diff_pairs
                .iter()
                .zip(diff_pair_results.iter())
                .find(|(sp, _)| {
                    sp.name == sol.name
                        || (sol.name.to_ascii_lowercase().contains(&sp.name.to_ascii_lowercase()))
                });
            if let Some((_, dr)) = matching_dp {
                if !dr.coupled {
                    sol.verified = false;
                    sol.status = "uncoupled_fallback".to_string();
                    continue;
                }
            }
        }
        if sol.net_ids.is_empty() {
            sol.verified = false;
            sol.status = "no_target_nets".to_string();
            continue;
        }
        if let Some(li) = board.layers.iter().position(|l| l.name == sol.layer) {
            let has_matching_layer_copper =
                sol_copper_matches(sol, li, &final_segs, &board.fixed_segments);
            if has_matching_layer_copper {
                sol.verified = true;
                sol.status = "verified".to_string();
            } else {
                sol.verified = false;
                sol.status = "layer_or_width_mismatch".to_string();
            }
        }
    }
    let _ = seg_len_by_net_layer;
    let t_drc = t_drc_start.elapsed().as_secs_f64() * 1000.0;

    let routed_tasks = committed.iter().filter(|c| c.is_some()).count();
    let unrouted_tasks = tasks.len() - routed_tasks;
    let total_wl_nm: f64 = final_segs
        .iter()
        .map(|s| ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64))
        .sum();
    let total_ms = t_arm_start.elapsed().as_secs_f64() * 1000.0 + t_grid;

    let backend_used = if metal_batches > 0 && used_rayon {
        "hybrid_metal+rayon".to_string()
    } else if metal_batches > 0 {
        "metal".to_string()
    } else if used_rayon {
        "cpu_rayon".to_string()
    } else {
        "cpu_st".to_string()
    };

    let constraint_report = ConstraintReport {
        active: constraints.active,
        stackup_source: board.stackup.source.clone(),
        fixed_segments_preserved: fsc,
        fixed_vias_preserved: fvc,
        tasks_skipped_already_connected: skipped_already_connected,
        strict_plane_foreign_segs,
        impedance_solutions: verified_imp,
        diff_pairs: diff_pair_results,
        length_match_groups: length_match_results,
        warnings: arm_warnings,
    };

    RouteResult {
        metrics: RouteMetrics {
            grid_width: grid.width,
            grid_height: grid.height,
            grid_layers: grid.layers,
            grid_pitch_nm: grid.pitch_nm,
            grid_cells: grid.total_cells(),
            total_tasks: tasks.len(),
            plane_drop_tasks: plane_drop_count,
            mst_tasks: mst_count,
            routed_tasks,
            unrouted_tasks,
            pathfinder_iterations: pf_iters,
            repair_rounds: repair_rounds_used,
            stitch_vias_added,
            vias_eliminated_2l,
            acute_angles_fixed,
            vias_pruned_ml,
            return_vias_added,
            via_in_smd_pad_relocated,
            fixed_segments_preserved: fsc,
            fixed_vias_preserved: fvc,
            tasks_skipped_already_connected: skipped_already_connected,
            strict_plane_foreign_segs,
            constraint_violations,
            total_segs: final_segs.len(),
            total_vias: final_vias.len(),
            total_wirelength_mm: (total_wl_nm / 1e6 * 1000.0).round() / 1000.0,
            internal_drc_violations: violations.len(),
            estimated_thermal_risk,
            portfolio_arms_run: 1,
            winning_arm: arm_name.to_string(),
            policy_provider: "heuristic".to_string(),
            policy_fallback: None,
            threads_used,
            backend_used,
            metal_batches,
            metal_ms: round2(metal_ms),
            grid_ms: round2(t_grid),
            pathfinder_ms: round2(t_pf),
            repair_polish_ms: round2(t_rep),
            drc_ms: round2(t_drc),
            total_ms: round2(total_ms),
        },
        segments: final_segs,
        vias: final_vias,
        constraint_report,
    }
}

#[inline]
fn round2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

/// Net-specific impedance verification: matching-width copper on `layer_idx`
/// belonging only to one of `sol.net_ids` (routed or preserved fixed copper).
/// Empty `net_ids` never verifies.
fn sol_copper_matches(
    sol: &ImpedanceSolution,
    layer_idx: usize,
    final_segs: &[SegmentIR],
    fixed_segs: &[SegmentIR],
) -> bool {
    if sol.net_ids.is_empty() {
        return false;
    }
    final_segs
        .iter()
        .chain(fixed_segs.iter())
        .any(|s| {
            sol.net_ids.contains(&s.net_id)
                && s.layer_idx == layer_idx
                && (s.width_nm - sol.width_nm).abs() <= 10_000
        })
}

/// First index `j > i` of a candidate via drill-overlapping an earlier
/// candidate via in the same path (coincident same-net `<= 1 um` exempt).
fn intra_path_bad_via(vias: &[ViaIR], min_hole_to_hole_nm: i64) -> Option<usize> {
    for i in 0..vias.len() {
        for j in (i + 1)..vias.len() {
            let v = &vias[i];
            let o = &vias[j];
            let dc = ((v.x_nm - o.x_nm) as f64).hypot((v.y_nm - o.y_nm) as f64);
            if v.net_id == o.net_id && v.net_id != 0 && dc <= 1_000.0 {
                continue;
            }
            if v.drill_nm > 0 && o.drill_nm > 0 {
                let req =
                    (v.drill_nm / 2 + o.drill_nm / 2 + min_hole_to_hole_nm) as f64;
                if dc < req - 0.5 {
                    return Some(j);
                }
            }
        }
    }
    None
}

#[inline]
fn is_dogbone_ok(board: &BoardIR, src_pad_id: usize, via_dia_nm: i64, x_nm: i64, y_nm: i64) -> bool {
    let src_pad = &board.pads[src_pad_id];
    if src_pad.is_through_hole {
        return true;
    }
    let min_clear = (via_dia_nm / 2 + 120_000) as f64;
    pad_to_point_dist(src_pad, x_nm, y_nm) >= min_clear
}

#[inline]
fn is_via_in_smd_pad(board: &BoardIR, x_nm: i64, y_nm: i64, via_dia_nm: i64) -> bool {
    board.pads.iter().any(|pad| {
        !pad.is_through_hole
            && pad.hx_nm.min(pad.hy_nm) < 1_000_000
            && pad_to_point_dist(pad, x_nm, y_nm) <= (via_dia_nm / 2).min(50_000) as f64
    })
}

fn net_crosstalk_weight(board: &BoardIR, task: &RouteTask, constraints: &CompiledConstraints) -> u16 {
    if matches!(task.goal, TaskGoal::PlaneDrop { .. }) {
        return 0;
    }
    let net = board.net(task.net_id);
    let tag = grid_core::net_tag(&net.name);
    if tag == "clock" || tag == "diff_pair" {
        return 2;
    }
    let upper = net.name.to_ascii_uppercase();
    if ["SW", "BUCK", "BOOST", "MOSI", "MISO", "SCK", "USB", "PWM", "TX", "RX"]
        .iter()
        .any(|k| upper.contains(k))
    {
        return 2;
    }
    if constraints
        .diff_pairs
        .iter()
        .any(|dp| dp.pos_net == task.net_id || dp.neg_net == task.net_id)
    {
        return 2;
    }
    1
}

#[inline]
fn add_path_crosstalk(grid: &mut RoutingGrid, path: &[(usize, usize, usize)], w: u16) {
    if w == 0 {
        return;
    }
    for &(x, y, l) in path {
        grid.add_crosstalk_occ(x, y, l, 2, w);
    }
}

#[inline]
fn remove_path_crosstalk(grid: &mut RoutingGrid, path: &[(usize, usize, usize)], w: u16) {
    if w == 0 {
        return;
    }
    for &(x, y, l) in path {
        grid.remove_crosstalk_occ(x, y, l, 2, w);
    }
}

#[allow(dead_code)]
fn plane_drop_is_dogbone(
    board: &BoardIR,
    grid: &RoutingGrid,
    task: &RouteTask,
    path: &[(usize, usize, usize)],
) -> bool {
    if let Some(&(gx, gy, _)) = path.last() {
        let (vx, vy) = grid.cell_to_nm(gx, gy);
        return is_dogbone_ok(board, task.src_pad_id, task.via_dia_nm, vx, vy);
    }
    false
}

/// Guaranteed-monotone post-Phase-C thermal polish: relocates committed outer-pour SMD
/// `PlaneDrop` vias that landed via-in-pad (`!is_dogbone_ok`) cleanly off-pad, rolling back
/// atomically if no DRC-clean dogbone exists.
#[allow(clippy::too_many_arguments)]
fn polish_via_in_pad_thermals(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    tasks: &[RouteTask],
    tap_ports: &[Vec<TapPort>],
    committed: &mut [Option<CommittedTask>],
    seg_to_task: &mut Vec<usize>,
    via_owners: &mut Vec<Vec<usize>>,
    scratch: &mut AStarScratch,
    constraints: &CompiledConstraints,
    via_cost: u32,
    dogbone_penalty: u32,
    smd_via_pen: u32,
) -> usize {
    let mut relocated = 0usize;
    for tid in 0..tasks.len() {
        let task = &tasks[tid];
        if !matches!(task.goal, TaskGoal::PlaneDrop { .. }) {
            continue;
        }
        let src_pad = &board.pads[task.src_pad_id];
        if src_pad.is_through_hole || !board.outer_pour_covers_pad(src_pad) {
            continue;
        }
        let needs_polish = committed[tid].as_ref().map_or(false, |ct| {
            ct.via_ids.iter().any(|&vid| {
                drc.vias[vid].as_ref().map_or(false, |v| {
                    !is_dogbone_ok(board, task.src_pad_id, task.via_dia_nm, v.x_nm, v.y_nm)
                })
            })
        });
        if !needs_polish {
            continue;
        }

        let ct = committed[tid].take().unwrap();
        let old_segs: Vec<SegmentIR> = ct
            .seg_ids
            .iter()
            .filter_map(|&sid| drc.segs[sid].clone())
            .collect();
        let old_vias: Vec<ViaIR> = ct
            .via_ids
            .iter()
            .filter_map(|&vid| drc.vias[vid].clone())
            .collect();

        remove_task_copper(drc, seg_to_task, via_owners, &ct.seg_ids, &ct.via_ids, tid);

        stamp_committed_into_dyn(grid, board, drc, task, scratch, 0);
        let new_route = route_task_drc_clean(
            board,
            grid,
            drc,
            task,
            tap_ports,
            scratch,
            constraints,
            via_cost,
            1,
            4,
            dogbone_penalty,
            None,
            smd_via_pen,
            false,
        );
        let accept = new_route.as_ref().map_or(false, |(_, vias, _)| {
            !vias.is_empty()
                && vias
                    .iter()
                    .all(|v| is_dogbone_ok(board, task.src_pad_id, task.via_dia_nm, v.x_nm, v.y_nm))
        });

        if accept {
            let (nsegs, nvias, ngpath) = new_route.unwrap();
            let (sids, vids) = commit_geometry(drc, &nsegs, &nvias);
            record_owner(seg_to_task, via_owners, &sids, &vids, tid);
            committed[tid] = Some(CommittedTask {
                seg_ids: sids,
                via_ids: vids,
                grid_path: ngpath,
            });
            relocated += 1;
        } else {
            let (sids, vids) = commit_geometry(drc, &old_segs, &old_vias);
            record_owner(seg_to_task, via_owners, &sids, &vids, tid);
            committed[tid] = Some(CommittedTask {
                seg_ids: sids,
                via_ids: vids,
                grid_path: ct.grid_path,
            });
        }
    }
    relocated
}

/// Monotone post-Phase-C pass: relocate committed vias that landed in small SMD pads
/// (any pad, any net) with a strong `smd_via_pen`, accepting only strict improvements.
#[allow(clippy::too_many_arguments)]
fn relocate_smd_via_in_pads(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    tasks: &[RouteTask],
    tap_ports: &[Vec<TapPort>],
    committed: &mut [Option<CommittedTask>],
    seg_to_task: &mut Vec<usize>,
    via_owners: &mut Vec<Vec<usize>>,
    scratch: &mut AStarScratch,
    constraints: &CompiledConstraints,
    via_cost: u32,
    plane_layer_mult: u32,
) -> usize {
    let mut relocated = 0usize;
    let fixed_via_count = drc.fixed_via_count;
    for tid in 0..tasks.len() {
        let old_vip = match &committed[tid] {
            Some(ct) => ct
                .via_ids
                .iter()
                .filter(|&&vid| vid >= fixed_via_count)
                .filter_map(|&vid| drc.vias[vid].clone())
                .filter(|v| is_via_in_smd_pad(board, v.x_nm, v.y_nm, v.diameter_nm))
                .count(),
            None => 0,
        };
        if old_vip == 0 {
            continue;
        }
        let task = &tasks[tid];
        let ct = committed[tid].take().unwrap();
        let mut old_segs: Vec<SegmentIR> = Vec::new();
        let mut old_vias: Vec<ViaIR> = Vec::new();
        for &sid in &ct.seg_ids {
            if sid >= drc.fixed_seg_count {
                if let Some(s) = drc.segs[sid].clone() {
                    old_segs.push(s);
                }
            }
        }
        for &vid in &ct.via_ids {
            if vid >= fixed_via_count {
                if let Some(v) = drc.vias[vid].clone() {
                    old_vias.push(v);
                }
            }
        }
        remove_task_copper(drc, seg_to_task, via_owners, &ct.seg_ids, &ct.via_ids, tid);
        // Preserve any fixed-owned ids in ct (none expected for committed tasks) so rollback is exact.
        let kept_seg_ids: Vec<usize> = ct.seg_ids.iter().copied().filter(|&sid| sid < drc.fixed_seg_count).collect();
        let kept_via_ids: Vec<usize> = ct.via_ids.iter().copied().filter(|&vid| vid < fixed_via_count).collect();

        stamp_committed_into_dyn(grid, board, drc, task, scratch, 0);
        let new_route = route_task_drc_clean(
            board,
            grid,
            drc,
            task,
            tap_ports,
            scratch,
            constraints,
            via_cost,
            plane_layer_mult,
            4,
            0,
            None,
            1500,
            false,
        );
        let new_vip = new_route.as_ref().map_or(usize::MAX, |(_, vias, _)| {
            vias.iter()
                .filter(|v| is_via_in_smd_pad(board, v.x_nm, v.y_nm, v.diameter_nm))
                .count()
        });
        if new_route.is_some() && new_vip < old_vip {
            let (nsegs, nvias, ngpath) = new_route.unwrap();
            let (mut sids, mut vids) = commit_geometry(drc, &nsegs, &nvias);
            sids.extend(kept_seg_ids);
            vids.extend(kept_via_ids);
            record_owner(seg_to_task, via_owners, &sids, &vids, tid);
            committed[tid] = Some(CommittedTask {
                seg_ids: sids,
                via_ids: vids,
                grid_path: ngpath,
            });
            relocated += old_vip - new_vip;
        } else {
            let (mut sids, mut vids) = commit_geometry(drc, &old_segs, &old_vias);
            sids.extend(kept_seg_ids);
            vids.extend(kept_via_ids);
            record_owner(seg_to_task, via_owners, &sids, &vids, tid);
            committed[tid] = Some(CommittedTask {
                seg_ids: sids,
                via_ids: vids,
                grid_path: ct.grid_path,
            });
        }
    }
    relocated
}

/// Returns true if no foreign-net segment on `layer_idx` passes within `clr_nm` of `(ax,ay)-(bx,by)`.
fn path_clear_of_foreign_segs_slice(
    segs: &[SegmentIR],
    net_id: NetId,
    ax: i64,
    ay: i64,
    bx: i64,
    by: i64,
    clr_nm: i64,
) -> bool {
    for seg in segs {
        if seg.net_id == net_id {
            continue;
        }
        let d = dist_seg_seg(ax, ay, bx, by, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm);
        if d < (seg.width_nm / 2 + clr_nm) as f64 {
            return false;
        }
    }
    true
}

/// Deterministic thermal-choke & split-plane risk estimator for portfolio arm ranking.
/// Lower is better (0 = no risky pads or split-plane crossings detected).
fn compute_thermal_and_split_risk(board: &BoardIR, segs: &[SegmentIR], vias: &[ViaIR]) -> usize {
    let mut risk = 0usize;
    let board_area = ((board.bbox_nm.2 - board.bbox_nm.0).max(1) as f64)
        * ((board.bbox_nm.3 - board.bbox_nm.1).max(1) as f64);

    // 1. Outer-pour thermal relief spoke blockage check (4 cardinal rays).
    //    Covers PTH pads and outer-pour SMD pads (`!is_through_hole`): starving
    //    the spokes on e.g. U6 Pad 1 / C6 Pad 2 must penalize the arm just like
    //    a PTH `starved_thermal`. SMD pads are checked on their copper outer
    //    layer(s) only (the layer_mask gate below).
    for pad in &board.pads {
        if pad.net_id == 0 || !board.outer_pour_covers_pad(pad) {
            continue;
        }
        let is_outer_smd_pad = !pad.is_through_hole;
        let clr = board.pair_clearance_nm(pad.net_id, pad.net_id).max(150_000);
        let reach_x = pad.hx_nm + 450_000;
        let reach_y = pad.hy_nm + 450_000;
        let dirs = [
            (pad.x_nm + reach_x, pad.y_nm),
            (pad.x_nm - reach_x, pad.y_nm),
            (pad.x_nm, pad.y_nm + reach_y),
            (pad.x_nm, pad.y_nm - reach_y),
        ];

        for l in [0usize, board.num_layers().saturating_sub(1)] {
            if l >= board.num_layers() || (pad.layer_mask & (1u64 << l)) == 0 {
                continue;
            }
            // Per-layer outer-pour check (not `plane_owner_at`, whose
            // smallest-first ordering can shadow this pad's own pour with a
            // smaller foreign polygon covering the pad centre and skip the
            // pad entirely — a real hazard for outer-pour SMD pads).
            let layer_has_outer_pour = board.planes.iter().any(|p| {
                !p.is_inner
                    && p.layer_idx == l
                    && p.net_id == pad.net_id
                    && point_in_polygon(pad.x_nm, pad.y_nm, &p.polygon_nm)
            });
            if !layer_has_outer_pour {
                continue;
            }
            let mut clear_spokes = 0usize;
            for &(ex, ey) in &dirs {
                let mut blocked = false;
                for s in segs {
                    if s.layer_idx != l || s.net_id == pad.net_id {
                        continue;
                    }
                    let d = dist_seg_seg(
                        pad.x_nm, pad.y_nm, ex, ey, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm,
                    );
                    if d < (s.width_nm / 2 + clr) as f64 {
                        blocked = true;
                        break;
                    }
                }
                if !blocked {
                    for v in vias {
                        if v.net_id == pad.net_id {
                            // Same-net via-in-pad also destroys thermal spokes on outer SMD pours.
                            let dv_pad = pad_to_point_dist(pad, v.x_nm, v.y_nm);
                            if !pad.is_through_hole && dv_pad < (v.diameter_nm / 2 + 120_000) as f64 {
                                let d_ray = dist_pt_seg(v.x_nm, v.y_nm, pad.x_nm, pad.y_nm, ex, ey);
                                if d_ray < (v.diameter_nm / 2 + 80_000) as f64 {
                                    blocked = true;
                                    break;
                                }
                            }
                            continue;
                        }
                        let d = dist_pt_seg(v.x_nm, v.y_nm, pad.x_nm, pad.y_nm, ex, ey);
                        if d < (v.diameter_nm / 2 + clr) as f64 {
                            blocked = true;
                            break;
                        }
                    }
                }
                if !blocked {
                    clear_spokes += 1;
                }
            }
            if clear_spokes < 2 {
                risk += if is_outer_smd_pad { 4 } else { 6 };
            }
            if l == 0 && board.num_layers() == 1 {
                break;
            }
        }
    }

    // 2. Foreign track length cutting across small split inner planes (area < 35% of board).
    let mut split_plane_foreign_nm = 0.0f64;
    for p in &board.planes {
        if !p.is_inner || p.area_nm2 <= 0.0 || p.area_nm2 >= board_area * 0.35 {
            continue;
        }
        for s in segs {
            if s.layer_idx != p.layer_idx || s.net_id == p.net_id {
                continue;
            }
            let mx = (s.ax_nm + s.bx_nm) / 2;
            let my = (s.ay_nm + s.by_nm) / 2;
            if mx >= p.bbox_nm.0
                && mx <= p.bbox_nm.2
                && my >= p.bbox_nm.1
                && my <= p.bbox_nm.3
                && point_in_polygon(mx, my, &p.polygon_nm)
            {
                split_plane_foreign_nm +=
                    ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64);
            }
        }
    }
    risk += (split_plane_foreign_nm / 2_000_000.0).floor() as usize;
    risk
}

/// Fix C: Add 1 DRC-checked stitching via per PTH pad sitting inside a small outer-layer copper
/// pour that overlaps an inner plane of the same net (prevents `starved_thermal: isolated island`
/// on e.g. `J4:2 /VBAT_IN`, even when another pad's via sits elsewhere in the same polygon).
fn stitch_small_outer_pours(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    constraints: &CompiledConstraints,
) -> usize {
    let board_area = ((board.bbox_nm.2 - board.bbox_nm.0).max(1) as f64)
        * ((board.bbox_nm.3 - board.bbox_nm.1).max(1) as f64);
    let mut added = 0usize;

    for p in &board.planes {
        if p.is_inner || p.area_nm2 >= board_area * 0.25 || p.area_nm2 <= 0.0 {
            continue;
        }
        if constraints.active
            && constraints.for_net(p.net_id).and_then(|nc| nc.max_vias) == Some(0)
        {
            continue;
        }
        let clr_nm = board.pair_clearance_nm(p.net_id, p.net_id).max(200_000);
        // Check all PTH pads of this net inside the outer pour.
        let pth_pads: Vec<&PadIR> = board
            .pads
            .iter()
            .filter(|pad| {
                pad.net_id == p.net_id
                    && pad.is_through_hole
                    && point_in_polygon(pad.x_nm, pad.y_nm, &p.polygon_nm)
                    && dist_pt_polygon_boundary(pad.x_nm, pad.y_nm, &p.polygon_nm) >= 250_000.0
            })
            .collect();
        if pth_pads.is_empty() {
            continue;
        }
        let has_inner_mate = board.planes.iter().any(|ip| {
            ip.is_inner
                && ip.net_id == p.net_id
                && !(ip.bbox_nm.2 < p.bbox_nm.0
                    || ip.bbox_nm.0 > p.bbox_nm.2
                    || ip.bbox_nm.3 < p.bbox_nm.1
                    || ip.bbox_nm.1 > p.bbox_nm.3)
        });
        if !has_inner_mate {
            continue;
        }

        let net = board.net(p.net_id);
        let vd = &board.via_defs[net.via_def_idx.min(board.via_defs.len() - 1)];
        let pour_foreign_segs: Vec<SegmentIR> = drc
            .segs
            .iter()
            .flatten()
            .filter(|s| {
                if s.layer_idx != p.layer_idx || s.net_id == p.net_id {
                    return false;
                }
                let sx0 = s.ax_nm.min(s.bx_nm) - clr_nm - s.width_nm;
                let sx1 = s.ax_nm.max(s.bx_nm) + clr_nm + s.width_nm;
                let sy0 = s.ay_nm.min(s.by_nm) - clr_nm - s.width_nm;
                let sy1 = s.ay_nm.max(s.by_nm) + clr_nm + s.width_nm;
                !(sx1 < p.bbox_nm.0 || sx0 > p.bbox_nm.2 || sy1 < p.bbox_nm.1 || sy0 > p.bbox_nm.3)
            })
            .cloned()
            .collect();
        let gx0 = (((p.bbox_nm.0 - grid.origin_x_nm) / grid.pitch_nm).max(0)) as usize;
        let gy0 = (((p.bbox_nm.1 - grid.origin_y_nm) / grid.pitch_nm).max(0)) as usize;
        let gx1 = (((p.bbox_nm.2 - grid.origin_x_nm) / grid.pitch_nm + 1).min(grid.width as i64 - 1))
            as usize;
        let gy1 = (((p.bbox_nm.3 - grid.origin_y_nm) / grid.pitch_nm + 1)
            .min(grid.height as i64 - 1)) as usize;

        for anchor in pth_pads {
            // Skip only if a same-net via already sits nearby inside `p` with clear copper path.
            let already_stitched = drc.vias.iter().flatten().any(|v| {
                if v.net_id != p.net_id {
                    return false;
                }
                let d = ((v.x_nm - anchor.x_nm) as f64).hypot((v.y_nm - anchor.y_nm) as f64);
                d <= 2_600_000.0
                    && point_in_polygon(v.x_nm, v.y_nm, &p.polygon_nm)
                    && dist_pt_polygon_boundary(v.x_nm, v.y_nm, &p.polygon_nm) >= 180_000.0
                    && path_clear_of_foreign_segs_slice(
                        &pour_foreign_segs,
                        p.net_id,
                        anchor.x_nm,
                        anchor.y_nm,
                        v.x_nm,
                        v.y_nm,
                        clr_nm,
                    )
            });
            if already_stitched {
                continue;
            }

            let min_edge_dist = (vd.diameter_nm / 2 + clr_nm + 50_000) as f64;
            let mut cands: Vec<(i64, i64, i64)> = Vec::new();
            for y in gy0..=gy1 {
                for x in gx0..=gx1 {
                    if grid.is_via_blocked(x, y) {
                        continue;
                    }
                    let (vx, vy) = grid.cell_to_nm(x, y);
                    let dist = ((vx - anchor.x_nm) as f64).hypot((vy - anchor.y_nm) as f64) as i64;
                    if dist > 3_800_000 {
                        continue;
                    }
                    let pad_d = pad_to_point_dist(anchor, vx, vy);
                    if pad_d < min_edge_dist {
                        continue;
                    }
                    if !point_in_polygon(vx, vy, &p.polygon_nm)
                        || dist_pt_polygon_boundary(vx, vy, &p.polygon_nm)
                            < (vd.diameter_nm / 2 + 180_000) as f64
                    {
                        continue;
                    }
                    let on_inner = board.planes.iter().any(|ip| {
                        ip.is_inner
                            && ip.net_id == p.net_id
                            && board.plane_owner_at(vx, vy, ip.layer_idx) == p.net_id
                    });
                    if !on_inner {
                        continue;
                    }
                    if !path_clear_of_foreign_segs_slice(
                        &pour_foreign_segs,
                        p.net_id,
                        anchor.x_nm,
                        anchor.y_nm,
                        vx,
                        vy,
                        150_000,
                    ) {
                        continue;
                    }
                    cands.push((pad_d.round() as i64, vx, vy));
                }
            }
            cands.sort_by_key(|c| (c.0, c.1, c.2));
            for (_, vx, vy) in cands {
                let via = ViaIR {
                    net_id: p.net_id,
                    x_nm: vx,
                    y_nm: vy,
                    diameter_nm: vd.diameter_nm,
                    drill_nm: vd.drill_nm,
                    via_def_idx: net.via_def_idx,
                    top_layer: 0,
                    bottom_layer: board.num_layers().saturating_sub(1),
                };
                if drc.is_via_legal(&via, None) {
                    drc.add_via(via);
                    added += 1;
                    break;
                }
            }
        }
    }
    added
}

/// Fix D: On 2-layer boards, try replacing each route containing vias with a 0-via single-layer route
/// (if DRC-clean and wirelength <= 1.30x original).
#[allow(clippy::too_many_arguments)]
fn eliminate_unnecessary_vias_2l(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    tasks: &[RouteTask],
    tap_ports: &[Vec<TapPort>],
    committed: &mut [Option<CommittedTask>],
    seg_to_task: &mut Vec<usize>,
    via_owners: &mut Vec<Vec<usize>>,
    scratch: &mut AStarScratch,
    constraints: &CompiledConstraints,
    smd_via_pen: u32,
) -> usize {
    let mut eliminated = 0usize;
    for tid in 0..tasks.len() {
        let has_via = committed[tid]
            .as_ref()
            .map_or(false, |ct| !ct.via_ids.is_empty());
        if !has_via {
            continue;
        }
        let ct = committed[tid].take().unwrap();
        let old_segs: Vec<SegmentIR> = ct
            .seg_ids
            .iter()
            .filter_map(|&sid| drc.segs[sid].clone())
            .collect();
        let old_vias: Vec<ViaIR> = ct
            .via_ids
            .iter()
            .filter_map(|&vid| drc.vias[vid].clone())
            .collect();
        let old_wl: f64 = old_segs
            .iter()
            .map(|s| ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64))
            .sum();

        remove_task_copper(drc, seg_to_task, via_owners, &ct.seg_ids, &ct.via_ids, tid);

        let task = &tasks[tid];
        stamp_committed_into_dyn(grid, board, drc, task, scratch, 0);
        let mut best_new: Option<(f64, Vec<SegmentIR>, Vec<ViaIR>, Vec<(usize, usize, usize)>)> =
            None;
        for layer_only in 0..2usize {
            if let Some((segs, vias, gpath)) = route_task_drc_clean(
                board,
                grid,
                drc,
                task,
                tap_ports,
                scratch,
                constraints,
                1000,
                0,
                4,
                0,
                Some(layer_only),
                smd_via_pen,
                false,
            ) {
                if !vias.is_empty() {
                    continue;
                }
                let wl: f64 = segs
                    .iter()
                    .map(|s| ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64))
                    .sum();
                if wl <= old_wl * 1.35 + 1_500_000.0
                    && best_new.as_ref().map_or(true, |b| wl < b.0)
                {
                    best_new = Some((wl, segs, vias, gpath));
                }
            }
        }

        if let Some((_, nsegs, nvias, ngpath)) = best_new {
            let (sids, vids) = commit_geometry(drc, &nsegs, &nvias);
            record_owner(seg_to_task, via_owners, &sids, &vids, tid);
            eliminated += old_vias.len();
            committed[tid] = Some(CommittedTask {
                seg_ids: sids,
                via_ids: vids,
                grid_path: ngpath,
            });
        } else {
            let (sids, vids) = commit_geometry(drc, &old_segs, &old_vias);
            record_owner(seg_to_task, via_owners, &sids, &vids, tid);
            committed[tid] = Some(CommittedTask {
                seg_ids: sids,
                via_ids: vids,
                grid_path: ct.grid_path,
            });
        }
    }
    eliminated
}

fn record_owner(
    seg_to_task: &mut Vec<usize>,
    via_owners: &mut Vec<Vec<usize>>,
    seg_ids: &[usize],
    via_ids: &[usize],
    tid: usize,
) {
    for &sid in seg_ids {
        if sid >= seg_to_task.len() {
            seg_to_task.resize(sid + 1, usize::MAX);
        }
        seg_to_task[sid] = tid;
    }
    for &vid in via_ids {
        if vid >= via_owners.len() {
            via_owners.resize(vid + 1, Vec::new());
        }
        if !via_owners[vid].contains(&tid) {
            via_owners[vid].push(tid);
        }
    }
}

/// Remove one task's copper. Segments are single-owned and always removed
/// (mutable only). Vias are reference-counted: the physical via is removed
/// only when its last owner is removed (and it is not a fixed via).
fn remove_task_copper(
    drc: &mut DrcEngine,
    seg_to_task: &mut Vec<usize>,
    via_owners: &mut Vec<Vec<usize>>,
    seg_ids: &[usize],
    via_ids: &[usize],
    tid: usize,
) {
    for &sid in seg_ids {
        if sid >= drc.fixed_seg_count {
            drc.remove_segment(sid);
            if sid < seg_to_task.len() {
                seg_to_task[sid] = usize::MAX;
            }
        }
    }
    for &vid in via_ids {
        if vid < via_owners.len() {
            via_owners[vid].retain(|&o| o != tid);
        }
        if vid >= drc.fixed_via_count {
            let empty = via_owners.get(vid).map_or(true, |o| o.is_empty());
            if empty {
                drc.remove_via(vid);
            }
        }
    }
}

/// Precomputed electrical connectivity graph from preserved fixed/locked copper.
struct FixedConnectivity {
    pad_to_cluster: HashMap<(NetId, usize), usize>,
    plane_connected: HashSet<(NetId, usize, usize)>, // (net_id, pad_id, layer_idx)
}

impl FixedConnectivity {
    fn pads_connected(&self, net_id: NetId, a: usize, b: usize) -> bool {
        match (
            self.pad_to_cluster.get(&(net_id, a)),
            self.pad_to_cluster.get(&(net_id, b)),
        ) {
            (Some(ca), Some(cb)) => ca == cb,
            _ => false,
        }
    }

    fn pad_connected_to_plane(&self, net_id: NetId, pad_id: usize, layer_idx: usize) -> bool {
        self.plane_connected.contains(&(net_id, pad_id, layer_idx))
    }
}

fn build_fixed_connectivity(board: &BoardIR) -> FixedConnectivity {
    let mut pad_to_cluster = HashMap::new();
    let mut plane_connected = HashSet::new();
    if board.fixed_segments.is_empty() && board.fixed_vias.is_empty() {
        return FixedConnectivity {
            pad_to_cluster,
            plane_connected,
        };
    }

    let tol_nm = 1_500.0f64;
    let mut segs_by_net: HashMap<NetId, Vec<&SegmentIR>> = HashMap::new();
    let mut vias_by_net: HashMap<NetId, Vec<&ViaIR>> = HashMap::new();
    for s in &board.fixed_segments {
        if s.net_id > 0 {
            segs_by_net.entry(s.net_id).or_default().push(s);
        }
    }
    for v in &board.fixed_vias {
        if v.net_id > 0 {
            vias_by_net.entry(v.net_id).or_default().push(v);
        }
    }

    for net in &board.nets {
        let n_segs = segs_by_net.get(&net.id).map(|v| v.as_slice()).unwrap_or(&[]);
        let n_vias = vias_by_net.get(&net.id).map(|v| v.as_slice()).unwrap_or(&[]);
        if n_segs.is_empty() && n_vias.is_empty() {
            continue;
        }
        let n_pads = net.pad_ids.len();
        let off_seg = n_pads;
        let off_via = n_pads + n_segs.len();
        let mut dsu = Dsu::new(n_pads + n_segs.len() + n_vias.len());

        // Pad <-> pad direct overlap (same net, shared copper layer)
        for i in 0..n_pads {
            let pa = &board.pads[net.pad_ids[i]];
            for j in (i + 1)..n_pads {
                let pb = &board.pads[net.pad_ids[j]];
                if (pa.layer_mask & pb.layer_mask) == 0 {
                    continue;
                }
                let d = pad_to_point_dist(pa, pb.x_nm, pb.y_nm) - pb.bound_r_nm as f64;
                if d <= tol_nm {
                    dsu.union(i, j);
                }
            }
        }
        // Pad <-> fixed segment
        for (pi, &pid) in net.pad_ids.iter().enumerate() {
            let pad = &board.pads[pid];
            for (si, s) in n_segs.iter().enumerate() {
                if (pad.layer_mask & (1u64 << s.layer_idx)) == 0 {
                    continue;
                }
                let d = dist_pt_seg(pad.x_nm, pad.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm);
                if d <= (pad.bound_r_nm + s.width_nm / 2) as f64 + tol_nm {
                    if grid_core::geom::dist_seg_obb(
                        s.ax_nm,
                        s.ay_nm,
                        s.bx_nm,
                        s.by_nm,
                        pad.x_nm,
                        pad.y_nm,
                        pad.hx_nm,
                        pad.hy_nm,
                        pad.corner_r_nm,
                        pad.angle_deg,
                    ) <= (s.width_nm / 2) as f64 + tol_nm
                    {
                        dsu.union(pi, off_seg + si);
                    }
                }
            }
            for (vi, v) in n_vias.iter().enumerate() {
                let max_l = v.bottom_layer.min(board.num_layers().saturating_sub(1));
                let shares_layer = (v.top_layer..=max_l).any(|l| (pad.layer_mask & (1u64 << l)) != 0);
                if shares_layer
                    && pad_to_point_dist(pad, v.x_nm, v.y_nm) <= (v.diameter_nm / 2) as f64 + tol_nm
                {
                    dsu.union(pi, off_via + vi);
                }
            }
        }
        // Fixed segment <-> fixed segment (same layer)
        for i in 0..n_segs.len() {
            let a = n_segs[i];
            for j in (i + 1)..n_segs.len() {
                let b = n_segs[j];
                if a.layer_idx != b.layer_idx {
                    continue;
                }
                if dist_seg_seg(a.ax_nm, a.ay_nm, a.bx_nm, a.by_nm, b.ax_nm, b.ay_nm, b.bx_nm, b.by_nm)
                    <= ((a.width_nm + b.width_nm) / 2) as f64 + tol_nm
                {
                    dsu.union(off_seg + i, off_seg + j);
                }
            }
        }
        // Fixed via <-> fixed segment (respecting via layer span!) & via <-> via
        for (vi, v) in n_vias.iter().enumerate() {
            let tl = v.top_layer.min(board.num_layers().saturating_sub(1));
            let bl = v.bottom_layer.min(board.num_layers().saturating_sub(1));
            for (si, s) in n_segs.iter().enumerate() {
                if s.layer_idx < tl || s.layer_idx > bl {
                    continue;
                }
                let d = dist_pt_seg(v.x_nm, v.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm);
                if d <= (v.diameter_nm / 2 + s.width_nm / 2) as f64 + tol_nm {
                    dsu.union(off_via + vi, off_seg + si);
                }
            }
            for vj in (vi + 1)..n_vias.len() {
                let o = n_vias[vj];
                let otl = o.top_layer.min(board.num_layers().saturating_sub(1));
                let obl = o.bottom_layer.min(board.num_layers().saturating_sub(1));
                if bl < otl || obl < tl {
                    continue;
                }
                let d = ((v.x_nm - o.x_nm) as f64).hypot((v.y_nm - o.y_nm) as f64);
                if d <= ((v.diameter_nm + o.diameter_nm) / 2) as f64 + tol_nm {
                    dsu.union(off_via + vi, off_via + vj);
                }
            }
        }

        // Record pad clusters and which inner plane layers each cluster already hits via a fixed via.
        let mut cluster_layers: HashMap<usize, HashSet<usize>> = HashMap::new();
        for (vi, v) in n_vias.iter().enumerate() {
            let root = dsu.find(off_via + vi);
            let tl = v.top_layer.max(1);
            let bl = v.bottom_layer.min(board.num_layers().saturating_sub(2));
            if tl <= bl {
                for l in tl..=bl {
                    if board.plane_owner_at(v.x_nm, v.y_nm, l) == net.id {
                        cluster_layers.entry(root).or_default().insert(l);
                    }
                }
            }
        }
        for (pi, &pid) in net.pad_ids.iter().enumerate() {
            let root = dsu.find(pi);
            pad_to_cluster.insert((net.id, pid), root);
            if let Some(ls) = cluster_layers.get(&root) {
                for &l in ls {
                    plane_connected.insert((net.id, pid, l));
                }
            }
        }
    }

    FixedConnectivity {
        pad_to_cluster,
        plane_connected,
    }
}

fn build_tasks(
    board: &BoardIR,
    fixed_conn: &FixedConnectivity,
    joined_edges: &[(NetId, usize, usize)],
) -> (Vec<RouteTask>, usize, usize, usize) {
    let mut tasks = Vec::new();
    let mut plane_drop_count = 0usize;
    let mut mst_count = 0usize;
    let mut skipped_count = 0usize;

    let mut inner_planes_by_net: HashMap<NetId, Vec<usize>> = HashMap::new();
    for p in &board.planes {
        if p.is_inner {
            inner_planes_by_net.entry(p.net_id).or_default().push(p.id);
        }
    }

    for net in &board.nets {
        if net.pad_ids.len() < 2 {
            continue;
        }
        let vd = &board.via_defs[net.via_def_idx.min(board.via_defs.len() - 1)];

        let mut plane_group_rep: HashMap<usize, Vec<usize>> = HashMap::new();
        if let Some(pids) = inner_planes_by_net.get(&net.id) {
            for &pad_id in &net.pad_ids {
                let pad = &board.pads[pad_id];
                let mut matched_plane: Option<(usize, usize)> = None;
                for &plane_id in pids {
                    let p = &board.planes[plane_id];
                    if pad.x_nm < p.bbox_nm.0
                        || pad.x_nm > p.bbox_nm.2
                        || pad.y_nm < p.bbox_nm.1
                        || pad.y_nm > p.bbox_nm.3
                    {
                        continue;
                    }
                    if board.plane_owner_at(pad.x_nm, pad.y_nm, p.layer_idx) == net.id
                        && point_in_polygon(pad.x_nm, pad.y_nm, &p.polygon_nm)
                        && dist_pt_polygon_boundary(pad.x_nm, pad.y_nm, &p.polygon_nm) > 250_000.0
                    {
                        matched_plane = Some((plane_id, p.layer_idx));
                        break;
                    }
                }
                if let Some((plane_id, layer_idx)) = matched_plane {
                    let already_on_layer = (pad.layer_mask & (1u64 << layer_idx)) != 0
                        || fixed_conn.pad_connected_to_plane(net.id, pad_id, layer_idx);
                    if !already_on_layer {
                        let margin = 2_500_000i64;
                        tasks.push(RouteTask {
                            id: tasks.len(),
                            net_id: net.id,
                            class_id: net.class_id,
                            width_nm: net.width_nm,
                            via_dia_nm: vd.diameter_nm,
                            via_drill_nm: vd.drill_nm,
                            via_def_idx: net.via_def_idx,
                            src_pad_id: pad_id,
                            goal: TaskGoal::PlaneDrop { layer_idx },
                            est_dist_nm: 300_000,
                            bbox_nm: (
                                pad.x_nm - margin,
                                pad.y_nm - margin,
                                pad.x_nm + margin,
                                pad.y_nm + margin,
                            ),
                        });
                        plane_drop_count += 1;
                    } else if (pad.layer_mask & (1u64 << layer_idx)) == 0 {
                        skipped_count += 1;
                    }
                    plane_group_rep.entry(plane_id).or_default().push(pad_id);
                }
            }
        }

        let n = net.pad_ids.len();
        let mut dsu = Dsu::new(n);
        let pad_pos_to_local: HashMap<usize, usize> = net
            .pad_ids
            .iter()
            .enumerate()
            .map(|(li, &pid)| (pid, li))
            .collect();
        for group in plane_group_rep.values() {
            if group.len() >= 2 {
                let first = pad_pos_to_local[&group[0]];
                for &pid in &group[1..] {
                    dsu.union(first, pad_pos_to_local[&pid]);
                }
            }
        }
        // Union pads already connected by fixed/locked copper or coupled diff-pair edges.
        for &(jn, pa, pb) in joined_edges {
            if jn == net.id {
                if let (Some(&la), Some(&lb)) = (pad_pos_to_local.get(&pa), pad_pos_to_local.get(&pb)) {
                    dsu.union(la, lb);
                }
            }
        }
        for i in 0..n {
            for j in (i + 1)..n {
                if fixed_conn.pads_connected(net.id, net.pad_ids[i], net.pad_ids[j]) {
                    if dsu.union(i, j) {
                        skipped_count += 1;
                    }
                }
            }
        }
        let mut edges: Vec<(i64, usize, usize)> = Vec::new();
        for i in 0..n {
            let pa = &board.pads[net.pad_ids[i]];
            for j in (i + 1)..n {
                if dsu.find(i) == dsu.find(j) {
                    continue;
                }
                let pb = &board.pads[net.pad_ids[j]];
                let d = ((pb.x_nm - pa.x_nm) as f64).hypot((pb.y_nm - pa.y_nm) as f64) as i64;
                edges.push((d, i, j));
            }
        }
        edges.sort_by_key(|e| e.0);
        for (d, i, j) in edges {
            if dsu.union(i, j) {
                let pa_id = net.pad_ids[i];
                let pb_id = net.pad_ids[j];
                let pa = &board.pads[pa_id];
                let pb = &board.pads[pb_id];
                tasks.push(RouteTask {
                    id: tasks.len(),
                    net_id: net.id,
                    class_id: net.class_id,
                    width_nm: net.width_nm,
                    via_dia_nm: vd.diameter_nm,
                    via_drill_nm: vd.drill_nm,
                    via_def_idx: net.via_def_idx,
                    src_pad_id: pa_id,
                    goal: TaskGoal::Pad(pb_id),
                    est_dist_nm: d,
                    bbox_nm: (
                        pa.x_nm.min(pb.x_nm),
                        pa.y_nm.min(pb.y_nm),
                        pa.x_nm.max(pb.x_nm),
                        pa.y_nm.max(pb.y_nm),
                    ),
                });
                mst_count += 1;
            }
        }
    }

    (tasks, plane_drop_count, mst_count, skipped_count)
}

fn build_tap_ports(board: &BoardIR, grid: &RoutingGrid, drc: &mut DrcEngine) -> Vec<Vec<TapPort>> {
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
        let gx0 = (((pad.x_nm - max_escape_reach - grid.origin_x_nm) / grid.pitch_nm).max(0)) as usize;
        let gy0 = (((pad.y_nm - max_escape_reach - grid.origin_y_nm) / grid.pitch_nm).max(0)) as usize;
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

#[inline]
fn path_is_overused_halo(
    grid: &RoutingGrid,
    halo: &mut HaloStampScratch,
    pi: usize,
    path: &[(usize, usize, usize)],
    is_plane_drop: bool,
) -> bool {
    if path.is_empty() {
        return false;
    }
    let gen = halo.next_gen();
    let wire_stamp: &[(i32, i32)] = match grid.profile_wire_halo_stamps.get(pi) {
        Some(v) => v.as_slice(),
        None => &[],
    };
    let via_stamp: &[(i32, i32)] = match grid.profile_via_halo_stamps.get(pi) {
        Some(v) => v.as_slice(),
        None => &[],
    };
    let last_idx = path.len() - 1;
    let mut prev_layer: Option<usize> = None;
    for (i, &(x, y, l)) in path.iter().enumerate() {
        let is_term_plane = is_plane_drop && i == last_idx;
        if let Some(pl) = prev_layer {
            if pl != l {
                for &(dx, dy) in via_stamp {
                    let nx = x as i32 + dx;
                    let ny = y as i32 + dy;
                    if nx < 0 || ny < 0 || nx >= grid.width as i32 || ny >= grid.height as i32 {
                        continue;
                    }
                    let (nxu, nyu) = (nx as usize, ny as usize);
                    let c = grid.col_idx(nxu, nyu);
                    if halo.via_seen[c] != gen {
                        halo.via_seen[c] = gen;
                        if grid.via_occ_count[c] > 1 {
                            return true;
                        }
                        if !is_term_plane {
                            for ll in 0..grid.layers {
                                let idx = grid.cell_idx(nxu, nyu, ll);
                                if halo.wire_seen[idx] != gen {
                                    halo.wire_seen[idx] = gen;
                                    if grid.occ_count[idx] > 1 {
                                        return true;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        if !is_term_plane {
            for &(dx, dy) in wire_stamp {
                let nx = x as i32 + dx;
                let ny = y as i32 + dy;
                if nx < 0 || ny < 0 || nx >= grid.width as i32 || ny >= grid.height as i32 {
                    continue;
                }
                let idx = grid.cell_idx(nx as usize, ny as usize, l);
                if halo.wire_seen[idx] != gen {
                    halo.wire_seen[idx] = gen;
                    if grid.occ_count[idx] > 1 {
                        return true;
                    }
                }
            }
        }
        prev_layer = Some(l);
    }
    false
}

#[inline]
fn apply_path_occ_halo(
    grid: &mut RoutingGrid,
    halo: &mut HaloStampScratch,
    pi: usize,
    path: &[(usize, usize, usize)],
    add: bool,
) {
    let gen = halo.next_gen();
    // Clone stamp offsets (small) so we can mutate grid fields freely.
    let wire_stamp: Vec<(i32, i32)> = grid
        .profile_wire_halo_stamps
        .get(pi)
        .cloned()
        .unwrap_or_default();
    let via_stamp: Vec<(i32, i32)> = grid
        .profile_via_halo_stamps
        .get(pi)
        .cloned()
        .unwrap_or_default();
    let bump = |v: u16| -> u16 {
        if add {
            v.saturating_add(1)
        } else {
            v.saturating_sub(1)
        }
    };
    let mut prev_layer: Option<usize> = None;
    for &(x, y, l) in path {
        if let Some(pl) = prev_layer {
            if pl != l {
                for &(dx, dy) in &via_stamp {
                    let nx = x as i32 + dx;
                    let ny = y as i32 + dy;
                    if nx < 0 || ny < 0 || nx >= grid.width as i32 || ny >= grid.height as i32 {
                        continue;
                    }
                    let (nxu, nyu) = (nx as usize, ny as usize);
                    let c = grid.col_idx(nxu, nyu);
                    if halo.via_seen[c] != gen {
                        halo.via_seen[c] = gen;
                        grid.via_occ_count[c] = bump(grid.via_occ_count[c]);
                        for ll in 0..grid.layers {
                            let idx = grid.cell_idx(nxu, nyu, ll);
                            if halo.wire_seen[idx] != gen {
                                halo.wire_seen[idx] = gen;
                                grid.occ_count[idx] = bump(grid.occ_count[idx]);
                            }
                        }
                    }
                }
            }
        }
        for &(dx, dy) in &wire_stamp {
            let nx = x as i32 + dx;
            let ny = y as i32 + dy;
            if nx < 0 || ny < 0 || nx >= grid.width as i32 || ny >= grid.height as i32 {
                continue;
            }
            let idx = grid.cell_idx(nx as usize, ny as usize, l);
            if halo.wire_seen[idx] != gen {
                halo.wire_seen[idx] = gen;
                grid.occ_count[idx] = bump(grid.occ_count[idx]);
            }
        }
        prev_layer = Some(l);
    }
}

#[inline]
fn add_path_occ_halo(
    grid: &mut RoutingGrid,
    halo: &mut HaloStampScratch,
    pi: usize,
    path: &[(usize, usize, usize)],
) {
    apply_path_occ_halo(grid, halo, pi, path, true);
}

#[inline]
fn remove_path_occ_halo(
    grid: &mut RoutingGrid,
    halo: &mut HaloStampScratch,
    pi: usize,
    path: &[(usize, usize, usize)],
) {
    apply_path_occ_halo(grid, halo, pi, path, false);
}

/// Stamp one committed segment's clearance halo into grid occupancy (Phase A.5).
fn stamp_segment_halo(grid: &mut RoutingGrid, halo: &mut HaloStampScratch, pi: usize, s: &SegmentIR) {
    let gen = halo.next_gen();
    let wire_stamp: Vec<(i32, i32)> = grid
        .profile_wire_halo_stamps
        .get(pi)
        .cloned()
        .unwrap_or_default();
    let (ax, ay) = grid.nm_to_cell_clamped(s.ax_nm, s.ay_nm);
    let (bx, by) = grid.nm_to_cell_clamped(s.bx_nm, s.by_nm);
    let steps = ax.abs_diff(bx).max(ay.abs_diff(by)).max(1);
    for k in 0..=steps {
        let x = (ax as f64 + (bx as f64 - ax as f64) * (k as f64 / steps as f64)).round() as usize;
        let y = (ay as f64 + (by as f64 - ay as f64) * (k as f64 / steps as f64)).round() as usize;
        let (x, y) = (x.min(grid.width - 1), y.min(grid.height - 1));
        for &(dx, dy) in &wire_stamp {
            let nx = x as i32 + dx;
            let ny = y as i32 + dy;
            if nx < 0 || ny < 0 || nx >= grid.width as i32 || ny >= grid.height as i32 {
                continue;
            }
            let idx = grid.cell_idx(nx as usize, ny as usize, s.layer_idx);
            if halo.wire_seen[idx] != gen {
                halo.wire_seen[idx] = gen;
                grid.occ_count[idx] = grid.occ_count[idx].saturating_add(1);
            }
        }
    }
}

/// Stamp one committed via's clearance halo into grid occupancy (Phase A.5).
fn stamp_via_halo(grid: &mut RoutingGrid, halo: &mut HaloStampScratch, pi: usize, v: &ViaIR) {
    let gen = halo.next_gen();
    let via_stamp: Vec<(i32, i32)> = grid
        .profile_via_halo_stamps
        .get(pi)
        .cloned()
        .unwrap_or_default();
    let (x, y) = grid.nm_to_cell_clamped(v.x_nm, v.y_nm);
    for &(dx, dy) in &via_stamp {
        let nx = x as i32 + dx;
        let ny = y as i32 + dy;
        if nx < 0 || ny < 0 || nx >= grid.width as i32 || ny >= grid.height as i32 {
            continue;
        }
        let (nxu, nyu) = (nx as usize, ny as usize);
        let c = grid.col_idx(nxu, nyu);
        if halo.via_seen[c] != gen {
            halo.via_seen[c] = gen;
            grid.via_occ_count[c] = grid.via_occ_count[c].saturating_add(1);
            for ll in 0..grid.layers {
                let idx = grid.cell_idx(nxu, nyu, ll);
                if halo.wire_seen[idx] != gen {
                    halo.wire_seen[idx] = gen;
                    grid.occ_count[idx] = grid.occ_count[idx].saturating_add(1);
                }
            }
        }
    }
}

fn update_history(grid: &mut RoutingGrid) {
    for i in 0..grid.occ_count.len() {
        let occ = grid.occ_count[i];
        if occ > 1 {
            grid.hist_cost[i] = grid.hist_cost[i]
                .saturating_add(((occ - 1) as u32) * 40)
                .min(50_000);
        }
    }
    for i in 0..grid.via_occ_count.len() {
        let occ = grid.via_occ_count[i];
        if occ > 1 {
            grid.via_hist_cost[i] = grid.via_hist_cost[i]
                .saturating_add(((occ - 1) as u32) * 90)
                .min(50_000);
        }
    }
}

#[inline]
fn octile_heuristic(x: usize, y: usize, tx: usize, ty: usize) -> u32 {
    let dx = x.abs_diff(tx) as u32;
    let dy = y.abs_diff(ty) as u32;
    let (mn, mx) = if dx < dy { (dx, dy) } else { (dy, dx) };
    mn * 14 + (mx - mn) * 10
}

#[allow(clippy::too_many_arguments)]
fn astar_pathfinder(
    board: &BoardIR,
    grid: &RoutingGrid,
    task: &RouteTask,
    tap_ports: &[Vec<TapPort>],
    scratch: &mut AStarScratch,
    constraints: &CompiledConstraints,
    pres_fac: f32,
    via_cost: u32,
    plane_layer_mult: u32,
    bbox_slack_nm: i64,
    dogbone_penalty: u32,
    smd_via_pen: u32,
    enable_crosstalk_halo: bool,
) -> Option<Vec<(usize, usize, usize)>> {
    let starts = &tap_ports[task.src_pad_id];
    if starts.is_empty() {
        return None;
    }

    let ggen = scratch.next_goal_gen();
    let is_plane_drop = matches!(task.goal, TaskGoal::PlaneDrop { .. });
    let drop_layer = match task.goal {
        TaskGoal::PlaneDrop { layer_idx } => layer_idx,
        _ => usize::MAX,
    };
    let has_inner_planes =
        grid.layers >= 4 && board.dominant_inner_plane_net.iter().any(|o| o.is_some());
    let xtalk_weight = net_crosstalk_weight(board, task, constraints);
    let (target_x, target_y) = match task.goal {
        TaskGoal::Pad(dst_id) => {
            let goals = &tap_ports[dst_id];
            if goals.is_empty() {
                return None;
            }
            for gp in goals {
                scratch.goal_stamp[grid.cell_idx(gp.gx, gp.gy, gp.layer)] = ggen;
            }
            let p = &board.pads[dst_id];
            grid.nm_to_cell_clamped(p.x_nm, p.y_nm)
        }
        TaskGoal::PlaneDrop { .. } => {
            let p = &board.pads[task.src_pad_id];
            grid.nm_to_cell_clamped(p.x_nm, p.y_nm)
        }
    };

    let gx0 = (((task.bbox_nm.0.saturating_sub(bbox_slack_nm) - grid.origin_x_nm) / grid.pitch_nm)
        .max(0)) as usize;
    let gy0 = (((task.bbox_nm.1.saturating_sub(bbox_slack_nm) - grid.origin_y_nm) / grid.pitch_nm)
        .max(0)) as usize;
    let gx1 = (((task.bbox_nm.2.saturating_add(bbox_slack_nm) - grid.origin_x_nm) / grid.pitch_nm
        + 1)
    .min(grid.width as i64 - 1)) as usize;
    let gy1 = (((task.bbox_nm.3.saturating_add(bbox_slack_nm) - grid.origin_y_nm) / grid.pitch_nm
        + 1)
    .min(grid.height as i64 - 1)) as usize;

    let gen = scratch.next_gen();
    let pi = grid.net_to_profile[(task.net_id as usize - 1).min(grid.net_to_profile.len() - 1)];
    let pad_owner = &grid.profile_pad_owner[pi];
    let via_owner = &grid.profile_via_owner[pi];

    let net_c = if constraints.active {
        constraints.for_net(task.net_id)
    } else {
        None
    };
    let eff_via_cost = net_c
        .map(|nc| nc.via_cost_override.unwrap_or_else(|| via_cost.saturating_mul(nc.via_cost_mult)))
        .unwrap_or(via_cost);
    let max_vias_zero = net_c.and_then(|nc| nc.max_vias) == Some(0);
    let src_pad_ref = &board.pads[task.src_pad_id];
    let dst_pad_opt = match task.goal {
        TaskGoal::Pad(pid) => Some(&board.pads[pid]),
        TaskGoal::PlaneDrop { .. } => None,
    };
    let escape_r_nm = (grid.pitch_nm * 2) as f64;
    let in_pad_escape = |gx: usize, gy: usize, l: usize| -> bool {
        let (xn, yn) = grid.cell_to_nm(gx, gy);
        let check_pad = |p: &PadIR| -> bool {
            let has_allowed = (0..board.num_layers()).any(|al| {
                (p.layer_mask & (1u64 << al)) != 0 && constraints.is_layer_allowed(task.net_id, al)
            });
            !has_allowed
                && (p.layer_mask & (1u64 << l)) != 0
                && ((xn - p.x_nm) as f64).hypot((yn - p.y_nm) as f64) <= escape_r_nm
        };
        check_pad(src_pad_ref) || dst_pad_opt.map_or(false, check_pad)
    };
    let any_allowed_start = starts
        .iter()
        .any(|sp| !constraints.active || constraints.is_layer_allowed(task.net_id, sp.layer));

    for sp in starts {
        if any_allowed_start && constraints.active && !constraints.is_layer_allowed(task.net_id, sp.layer) {
            continue;
        }
        let idx = grid.cell_idx(sp.gx, sp.gy, sp.layer);
        let init_g = (sp.tap_dist_nm / (grid.pitch_nm / 10).max(1)) as u32;
        if scratch.seen_gen[idx] != gen || init_g < scratch.g_score[idx] {
            scratch.seen_gen[idx] = gen;
            scratch.g_score[idx] = init_g;
            scratch.parent[idx] = u32::MAX;
            let h = if is_plane_drop {
                0
            } else {
                octile_heuristic(sp.gx, sp.gy, target_x, target_y)
            };
            scratch.heap.push(HeapEntry {
                f: init_g.saturating_add(h),
                g: init_g,
                idx,
                dir: 255,
            });
        }
    }

    let w = grid.width;
    let h_grid = grid.height;
    let plane_sz = w * h_grid;
    let mut expanded = 0usize;
    let roi_cells = (gx1 - gx0 + 1) * (gy1 - gy0 + 1) * grid.layers;
    let max_expand = if is_plane_drop {
        (roi_cells / 2).clamp(20_000, 80_000)
    } else {
        (roi_cells * 2).clamp(120_000, 450_000)
    };

    while let Some(cur) = scratch.heap.pop() {
        if scratch.closed_gen[cur.idx] == gen {
            continue;
        }
        scratch.closed_gen[cur.idx] = gen;
        expanded += 1;
        if expanded > max_expand {
            return None;
        }

        let l = cur.idx / plane_sz;
        let rem = cur.idx % plane_sz;
        let y = rem / w;
        let x = rem % w;
        let col = y * w + x;

        if is_plane_drop {
            if l == drop_layer
                && grid.plane_net[cur.idx] == task.net_id
                && !grid.is_via_blocked(x, y)
                && (via_owner[col] == 0 || via_owner[col] == task.net_id)
            {
                return Some(reconstruct_path(cur.idx, w, h_grid, &scratch.parent));
            }
        } else if scratch.goal_stamp[cur.idx] == ggen {
            return Some(reconstruct_path(cur.idx, w, h_grid, &scratch.parent));
        }

        for (dir_i, &(dx, dy, base_step)) in DIRS_8.iter().enumerate() {
            let nx = x as i32 + dx;
            let ny = y as i32 + dy;
            if nx < gx0 as i32 || nx > gx1 as i32 || ny < gy0 as i32 || ny > gy1 as i32 {
                continue;
            }
            let (nxu, nyu) = (nx as usize, ny as usize);
            let nidx = grid.cell_idx(nxu, nyu, l);
            if scratch.closed_gen[nidx] == gen {
                continue;
            }
            let is_goal_cell = !is_plane_drop && scratch.goal_stamp[nidx] == ggen;
            if !is_plane_drop
                && constraints.active
                && !constraints.is_layer_allowed(task.net_id, l)
                && !in_pad_escape(nxu, nyu, l)
            {
                continue;
            }
            let po = pad_owner[nidx];
            if !is_goal_cell && (grid.is_blocked(nxu, nyu, l) || (po != 0 && po != task.net_id)) {
                continue;
            }
            let occ = grid.occ_count[nidx] as f32;
            let hist = grid.hist_cost[nidx] as f32 / 100.0;
            let pres = 1.0 + pres_fac * occ;
            let mut step = (base_step as f32 * hist * pres) as u32;
            if cur.dir != 255 && cur.dir != dir_i as u8 {
                step = step.saturating_add(2);
            }
            let skip_own_prox = is_plane_drop
                && dogbone_penalty > 0
                && !board.pads[task.src_pad_id].is_through_hole
                && board.outer_pour_covers_pad(&board.pads[task.src_pad_id])
                && {
                    let sp = &board.pads[task.src_pad_id];
                    let (nxn, nyn) = grid.cell_to_nm(nxu, nyu);
                    (nxn - sp.x_nm).abs() <= 1_200_000 && (nyn - sp.y_nm).abs() <= 1_200_000
                };
            if !skip_own_prox && grid.plane_net[nidx] != task.net_id {
                step = step.saturating_add(grid.pad_proximity_penalty[nidx] as u32);
            }
            let p_owner = grid.plane_net[nidx];
            let plane_pen_applies = (p_owner != 0 && p_owner != task.net_id && board.layers[l].is_power_plane)
                || (constraints.active
                    && constraints.layer_foreign_mult[l] > 1
                    && constraints.layer_ref_net[l] != Some(task.net_id));
            if plane_pen_applies {
                let lm = if constraints.active {
                    plane_layer_mult.max(constraints.layer_foreign_mult[l])
                } else {
                    plane_layer_mult
                };
                step = step.saturating_add((base_step * lm).max(60));
            }
            if enable_crosstalk_halo && !is_plane_drop {
                step = step
                    .saturating_add(((grid.crosstalk_occ[nidx] as u32) * 4).min(32));
            }
            if has_inner_planes && !is_plane_drop && (l == 0 || l + 1 == grid.layers)
                && !grid.has_solid_ref_plane(nxu, nyu, l)
            {
                step = step.saturating_add(if xtalk_weight >= 2 { 40 } else { 10 });
            }
            if let Some(nc) = net_c {
                if (nc.preferred_layer_mask & (1u64 << l)) == 0 {
                    step = step.saturating_add(nc.non_preferred_penalty);
                }
            }
            if constraints.active {
                match constraints.layer_pref_dir[l] {
                    PreferredDir::Horizontal if dy != 0 && dx == 0 => step = step.saturating_add(4),
                    PreferredDir::Vertical if dx != 0 && dy == 0 => step = step.saturating_add(4),
                    _ => {}
                }
            }
            let ng = cur.g.saturating_add(step.max(1));
            if scratch.seen_gen[nidx] != gen || ng < scratch.g_score[nidx] {
                scratch.seen_gen[nidx] = gen;
                scratch.g_score[nidx] = ng;
                scratch.parent[nidx] = cur.idx as u32;
                let h = if is_plane_drop {
                    0
                } else {
                    octile_heuristic(nxu, nyu, target_x, target_y)
                };
                scratch.heap.push(HeapEntry {
                    f: ng.saturating_add(h),
                    g: ng,
                    idx: nidx,
                    dir: dir_i as u8,
                });
            }
        }

        if !max_vias_zero && !grid.is_via_blocked(x, y) && (via_owner[col] == 0 || via_owner[col] == task.net_id) {
            let (vx, vy) = grid.cell_to_nm(x, y);
            let soft_db_pen = if is_plane_drop
                && dogbone_penalty > 0
                && !board.pads[task.src_pad_id].is_through_hole
                && board.outer_pour_covers_pad(&board.pads[task.src_pad_id])
                && !is_dogbone_ok(board, task.src_pad_id, task.via_dia_nm, vx, vy)
            {
                dogbone_penalty
            } else {
                0
            };
            let v_occ = grid.via_occ_count[col] as f32;
            let v_hist = grid.via_hist_cost[col] as f32 / 100.0;
            let smd_p = grid.is_smd_via_penalized(x, y);
            let smd_add = if smd_p >= 2 {
                smd_via_pen
            } else if smd_p == 1 {
                smd_via_pen / 2
            } else {
                0
            };
            let v_step = ((eff_via_cost as f32 * v_hist * (1.0 + pres_fac * v_occ)) as u32)
                .saturating_add(soft_db_pen)
                .saturating_add(smd_add);
            for nl in 0..grid.layers {
                if nl == l {
                    continue;
                }
                if is_plane_drop && nl != drop_layer {
                    continue;
                }
                if !is_plane_drop && constraints.active && !constraints.is_layer_allowed(task.net_id, nl) {
                    continue;
                }
                let nidx = grid.cell_idx(x, y, nl);
                if scratch.closed_gen[nidx] == gen {
                    continue;
                }
                let is_plane_goal =
                    is_plane_drop && nl == drop_layer && grid.plane_net[nidx] == task.net_id;
                let is_goal_cell =
                    (!is_plane_drop && scratch.goal_stamp[nidx] == ggen) || is_plane_goal;
                let po = pad_owner[nidx];
                if !is_goal_cell
                    && (grid.is_blocked(x, y, nl) || (po != 0 && po != task.net_id))
                {
                    continue;
                }
                let ng = cur.g.saturating_add(v_step.max(1));
                if scratch.seen_gen[nidx] != gen || ng < scratch.g_score[nidx] {
                    scratch.seen_gen[nidx] = gen;
                    scratch.g_score[nidx] = ng;
                    scratch.parent[nidx] = cur.idx as u32;
                    let h = if is_plane_drop {
                        0
                    } else {
                        octile_heuristic(x, y, target_x, target_y)
                    };
                    scratch.heap.push(HeapEntry {
                        f: ng.saturating_add(h),
                        g: ng,
                        idx: nidx,
                        dir: 255,
                    });
                }
            }
        }
    }
    None
}

fn reconstruct_path(mut idx: usize, w: usize, h: usize, parent: &[u32]) -> Vec<(usize, usize, usize)> {
    let plane_sz = w * h;
    let mut rev = Vec::new();
    while idx != u32::MAX as usize {
        let l = idx / plane_sz;
        let rem = idx % plane_sz;
        let y = rem / w;
        let x = rem % w;
        rev.push((x, y, l));
        let p = parent[idx];
        if p == u32::MAX {
            break;
        }
        idx = p as usize;
    }
    rev.reverse();
    rev
}

fn stamp_committed_into_dyn(
    grid: &RoutingGrid,
    board: &BoardIR,
    drc: &DrcEngine,
    task: &RouteTask,
    scratch: &mut AStarScratch,
    shrink_nm: i64,
) {
    let dgen = scratch.next_dyn_gen();
    let hw = task.width_nm / 2;
    let vr = task.via_dia_nm / 2;
    let dr = task.via_drill_nm / 2;
    let pitch = grid.pitch_nm;
    let w = grid.width;
    let h = grid.height;

    for seg in drc.segs.iter().flatten() {
        if seg.net_id == task.net_id {
            continue;
        }
        let clr = board.pair_clearance_nm(task.net_id, seg.net_id);
        let r_wire = (seg.width_nm / 2 + hw + clr - shrink_nm).max(0);
        let r_via =
            (seg.width_nm / 2 + vr + clr.max(board.rules.min_hole_clearance_nm) - shrink_nm).max(0);
        let r_max = r_wire.max(r_via);
        let gx0 = (((seg.ax_nm.min(seg.bx_nm) - r_max - grid.origin_x_nm) / pitch).max(0)) as usize;
        let gy0 = (((seg.ay_nm.min(seg.by_nm) - r_max - grid.origin_y_nm) / pitch).max(0)) as usize;
        let gx1 = (((seg.ax_nm.max(seg.bx_nm) + r_max - grid.origin_x_nm) / pitch + 1)
            .min(w as i64 - 1)) as usize;
        let gy1 = (((seg.ay_nm.max(seg.by_nm) + r_max - grid.origin_y_nm) / pitch + 1)
            .min(h as i64 - 1)) as usize;
        if gx0 > gx1 || gy0 > gy1 {
            continue;
        }
        let rw_f = r_wire as f64 + 500.0;
        let rv_f = r_via as f64 + 500.0;
        for y in gy0..=gy1 {
            let yn = grid.origin_y_nm + y as i64 * pitch;
            for x in gx0..=gx1 {
                let xn = grid.origin_x_nm + x as i64 * pitch;
                let d = dist_pt_seg(xn, yn, seg.ax_nm, seg.ay_nm, seg.bx_nm, seg.by_nm);
                if d <= rw_f {
                    scratch.dyn_stamp[grid.cell_idx(x, y, seg.layer_idx)] = dgen;
                }
                if d <= rv_f {
                    scratch.dyn_via_stamp[grid.col_idx(x, y)] = dgen;
                }
            }
        }
    }

    for v in drc.vias.iter().flatten() {
        if v.net_id == task.net_id {
            continue;
        }
        let clr = board.pair_clearance_nm(task.net_id, v.net_id);
        let r_wire =
            (v.diameter_nm / 2 + hw + clr.max(board.rules.min_hole_clearance_nm) - shrink_nm).max(0);
        let r_via = ((v.diameter_nm / 2 + vr + clr)
            .max(v.drill_nm / 2 + dr + board.rules.min_hole_to_hole_nm)
            .max(v.drill_nm / 2 + vr + board.rules.min_hole_clearance_nm)
            - shrink_nm)
            .max(0);
        let r_max = r_wire.max(r_via);
        let gx0 = (((v.x_nm - r_max - grid.origin_x_nm) / pitch).max(0)) as usize;
        let gy0 = (((v.y_nm - r_max - grid.origin_y_nm) / pitch).max(0)) as usize;
        let gx1 = (((v.x_nm + r_max - grid.origin_x_nm) / pitch + 1).min(w as i64 - 1)) as usize;
        let gy1 = (((v.y_nm + r_max - grid.origin_y_nm) / pitch + 1).min(h as i64 - 1)) as usize;
        if gx0 > gx1 || gy0 > gy1 {
            continue;
        }
        let rw_f = r_wire as f64 + 500.0;
        let rv_f = r_via as f64 + 500.0;
        for y in gy0..=gy1 {
            let yn = grid.origin_y_nm + y as i64 * pitch;
            for x in gx0..=gx1 {
                let xn = grid.origin_x_nm + x as i64 * pitch;
                let d = ((xn - v.x_nm) as f64).hypot((yn - v.y_nm) as f64);
                if d <= rw_f {
                    for l in 0..grid.layers {
                        scratch.dyn_stamp[grid.cell_idx(x, y, l)] = dgen;
                    }
                }
                if d <= rv_f {
                    scratch.dyn_via_stamp[grid.col_idx(x, y)] = dgen;
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn route_task_drc_clean(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    task: &RouteTask,
    tap_ports: &[Vec<TapPort>],
    scratch: &mut AStarScratch,
    constraints: &CompiledConstraints,
    via_cost: u32,
    plane_layer_mult: u32,
    round: usize,
    dogbone_penalty: u32,
    force_layer: Option<usize>,
    smd_via_pen: u32,
    fast_mode: bool,
) -> Option<(Vec<SegmentIR>, Vec<ViaIR>, Vec<(usize, usize, usize)>)> {
    let bgen = scratch.next_ban_gen();
    let dgen = scratch.dyn_gen;
    let slack = if matches!(task.goal, TaskGoal::PlaneDrop { .. }) {
        if round < 3 { 3_500_000 } else { 8_000_000 }
    } else if round < 2 {
        5_000_000
    } else if round < 5 {
        14_000_000
    } else {
        i64::MAX / 4
    };
    let tries = if fast_mode || round < 2 { 4 } else { 8 };

    for _attempt in 0..tries {
        let gpath = astar_hard_blocked(
            board,
            grid,
            task,
            tap_ports,
            scratch,
            constraints,
            dgen,
            bgen,
            via_cost,
            plane_layer_mult,
            slack,
            dogbone_penalty,
            force_layer,
            smd_via_pen,
            if fast_mode { Some(220_000) } else { None },
        )?;
        if let Some((segs, vias)) = path_to_geometry_ex(
            board,
            grid,
            task,
            &gpath,
            tap_ports,
            Some(&*drc),
            &scratch.steiner_goal_pads,
            &scratch.steiner_goals,
        ) {
            let mut bad_seg_idx = None;
            let mut bad_via_idx = None;
            for (i, s) in segs.iter().enumerate() {
                if !drc.is_segment_legal(s, None) {
                    bad_seg_idx = Some(i);
                    break;
                }
            }
            if bad_seg_idx.is_none() {
                for (i, v) in vias.iter().enumerate() {
                    if !drc.is_via_legal(v, None) {
                        bad_via_idx = Some(i);
                        break;
                    }
                }
            }
            if bad_via_idx.is_none() {
                bad_via_idx =
                    intra_path_bad_via(&vias, board.rules.min_hole_to_hole_nm);
            }
            if bad_seg_idx.is_none() && bad_via_idx.is_none() {
                return Some((segs, vias, gpath));
            }
            if let Some(vi) = bad_via_idx {
                let v = &vias[vi];
                let (cx, cy) = grid.nm_to_cell_clamped(v.x_nm, v.y_nm);
                scratch.ban_via_stamp[grid.col_idx(cx, cy)] = bgen;
            } else if let Some(si) = bad_seg_idx {
                let s = &segs[si];
                let mx = (s.ax_nm + s.bx_nm) / 2;
                let my = (s.ay_nm + s.by_nm) / 2;
                let (cx, cy) = grid.nm_to_cell_clamped(mx, my);
                let idx = grid.cell_idx(cx, cy, s.layer_idx);
                if scratch.ban_stamp[idx] == bgen {
                    let (ax, ay) = grid.nm_to_cell_clamped(s.ax_nm, s.ay_nm);
                    let (bx, by) = grid.nm_to_cell_clamped(s.bx_nm, s.by_nm);
                    scratch.ban_stamp[grid.cell_idx(ax, ay, s.layer_idx)] = bgen;
                    scratch.ban_stamp[grid.cell_idx(bx, by, s.layer_idx)] = bgen;
                } else {
                    scratch.ban_stamp[idx] = bgen;
                }
            }
        } else {
            return None;
        }
    }
    None
}

#[allow(clippy::too_many_arguments)]
fn astar_hard_blocked(
    board: &BoardIR,
    grid: &RoutingGrid,
    task: &RouteTask,
    tap_ports: &[Vec<TapPort>],
    scratch: &mut AStarScratch,
    constraints: &CompiledConstraints,
    dgen: u32,
    bgen: u32,
    via_cost: u32,
    plane_layer_mult: u32,
    bbox_slack_nm: i64,
    dogbone_penalty: u32,
    force_layer: Option<usize>,
    smd_via_pen: u32,
    max_expand_override: Option<usize>,
) -> Option<Vec<(usize, usize, usize)>> {
    let starts = &tap_ports[task.src_pad_id];
    if starts.is_empty() {
        return None;
    }

    let ggen = scratch.next_goal_gen();
    let is_plane_drop = matches!(task.goal, TaskGoal::PlaneDrop { .. });
    let drop_layer = match task.goal {
        TaskGoal::PlaneDrop { layer_idx } => layer_idx,
        _ => usize::MAX,
    };
    let has_inner_planes =
        grid.layers >= 4 && board.dominant_inner_plane_net.iter().any(|o| o.is_some());
    let xtalk_weight = net_crosstalk_weight(board, task, constraints);
    let (target_x, target_y) = match task.goal {
        TaskGoal::Pad(dst_id) => {
            let goals = &tap_ports[dst_id];
            if goals.is_empty() {
                return None;
            }
            for gp in goals {
                if force_layer.map_or(true, |fl| gp.layer == fl) {
                    scratch.goal_stamp[grid.cell_idx(gp.gx, gp.gy, gp.layer)] = ggen;
                }
            }
            for &cidx in &scratch.steiner_goals {
                if cidx < scratch.goal_stamp.len() {
                    scratch.goal_stamp[cidx] = ggen;
                }
            }

            let p = &board.pads[dst_id];
            grid.nm_to_cell_clamped(p.x_nm, p.y_nm)
        }
        TaskGoal::PlaneDrop { .. } => {
            let p = &board.pads[task.src_pad_id];
            grid.nm_to_cell_clamped(p.x_nm, p.y_nm)
        }
    };

    let gx0 = (((task.bbox_nm.0.saturating_sub(bbox_slack_nm) - grid.origin_x_nm) / grid.pitch_nm)
        .max(0)) as usize;
    let gy0 = (((task.bbox_nm.1.saturating_sub(bbox_slack_nm) - grid.origin_y_nm) / grid.pitch_nm)
        .max(0)) as usize;
    let gx1 = (((task.bbox_nm.2.saturating_add(bbox_slack_nm) - grid.origin_x_nm) / grid.pitch_nm
        + 1)
    .min(grid.width as i64 - 1)) as usize;
    let gy1 = (((task.bbox_nm.3.saturating_add(bbox_slack_nm) - grid.origin_y_nm) / grid.pitch_nm
        + 1)
    .min(grid.height as i64 - 1)) as usize;

    let gen = scratch.next_gen();
    let pi = grid.net_to_profile[(task.net_id as usize - 1).min(grid.net_to_profile.len() - 1)];
    let pad_owner = &grid.profile_pad_owner[pi];
    let via_owner = &grid.profile_via_owner[pi];

    let net_c = if constraints.active {
        constraints.for_net(task.net_id)
    } else {
        None
    };
    let eff_via_cost = net_c
        .map(|nc| nc.via_cost_override.unwrap_or_else(|| via_cost.saturating_mul(nc.via_cost_mult)))
        .unwrap_or(via_cost);
    let max_vias_zero = net_c.and_then(|nc| nc.max_vias) == Some(0);
    let src_pad_ref = &board.pads[task.src_pad_id];
    let dst_pad_opt = match task.goal {
        TaskGoal::Pad(pid) => Some(&board.pads[pid]),
        TaskGoal::PlaneDrop { .. } => None,
    };
    let escape_r_nm = (grid.pitch_nm * 2) as f64;
    let in_pad_escape = |gx: usize, gy: usize, l: usize| -> bool {
        let (xn, yn) = grid.cell_to_nm(gx, gy);
        let check_pad = |p: &PadIR| -> bool {
            let has_allowed = (0..board.num_layers()).any(|al| {
                (p.layer_mask & (1u64 << al)) != 0 && constraints.is_layer_allowed(task.net_id, al)
            });
            !has_allowed
                && (p.layer_mask & (1u64 << l)) != 0
                && ((xn - p.x_nm) as f64).hypot((yn - p.y_nm) as f64) <= escape_r_nm
        };
        check_pad(src_pad_ref) || dst_pad_opt.map_or(false, check_pad)
    };
    let any_allowed_start = starts
        .iter()
        .any(|sp| force_layer.map_or(true, |fl| sp.layer == fl) && (!constraints.active || constraints.is_layer_allowed(task.net_id, sp.layer)));

    let mut seeded = 0usize;
    for sp in starts {
        if force_layer.map_or(false, |fl| sp.layer != fl) {
            continue;
        }
        if any_allowed_start && constraints.active && !constraints.is_layer_allowed(task.net_id, sp.layer) {
            continue;
        }
        let idx = grid.cell_idx(sp.gx, sp.gy, sp.layer);
        if scratch.dyn_stamp[idx] == dgen && !is_plane_drop && sp.tap_dist_nm > grid.pitch_nm {
            continue;
        }
        let init_g = (sp.tap_dist_nm / (grid.pitch_nm / 10).max(1)) as u32;
        if scratch.seen_gen[idx] != gen || init_g < scratch.g_score[idx] {
            scratch.seen_gen[idx] = gen;
            scratch.g_score[idx] = init_g;
            scratch.parent[idx] = u32::MAX;
            let h = if is_plane_drop {
                0
            } else {
                octile_heuristic(sp.gx, sp.gy, target_x, target_y)
            };
            scratch.heap.push(HeapEntry {
                f: init_g.saturating_add(h),
                g: init_g,
                idx,
                dir: 255,
            });
            seeded += 1;
        }
    }
    if seeded == 0 {
        return None;
    }

    let w = grid.width;
    let h_grid = grid.height;
    let plane_sz = w * h_grid;
    let mut expanded = 0usize;
    let roi_cells = (gx1 - gx0 + 1) * (gy1 - gy0 + 1) * grid.layers;
    let computed_max_expand = if is_plane_drop {
        (roi_cells / 2).clamp(30_000, 120_000)
    } else {
        (roi_cells * 2).clamp(180_000, 420_000)
    };
    let max_expand = max_expand_override.map_or(computed_max_expand, |cap| cap.min(computed_max_expand));

    while let Some(cur) = scratch.heap.pop() {
        if scratch.closed_gen[cur.idx] == gen {
            continue;
        }
        scratch.closed_gen[cur.idx] = gen;
        expanded += 1;
        if expanded > max_expand {
            return None;
        }

        let l = cur.idx / plane_sz;
        let rem = cur.idx % plane_sz;
        let y = rem / w;
        let x = rem % w;
        let col = y * w + x;

        if is_plane_drop {
            if l == drop_layer
                && grid.plane_net[cur.idx] == task.net_id
                && !grid.is_via_blocked(x, y)
                && (via_owner[col] == 0 || via_owner[col] == task.net_id)
                && scratch.dyn_via_stamp[col] != dgen
                && scratch.ban_via_stamp[col] != bgen
            {
                return Some(reconstruct_path(cur.idx, w, h_grid, &scratch.parent));
            }
        } else if scratch.goal_stamp[cur.idx] == ggen {
            return Some(reconstruct_path(cur.idx, w, h_grid, &scratch.parent));
        }

        for (dir_i, &(dx, dy, base_step)) in DIRS_8.iter().enumerate() {
            let nx = x as i32 + dx;
            let ny = y as i32 + dy;
            if nx < gx0 as i32 || nx > gx1 as i32 || ny < gy0 as i32 || ny > gy1 as i32 {
                continue;
            }
            let (nxu, nyu) = (nx as usize, ny as usize);
            let nidx = grid.cell_idx(nxu, nyu, l);
            if scratch.closed_gen[nidx] == gen {
                continue;
            }
            let is_goal = !is_plane_drop && scratch.goal_stamp[nidx] == ggen;
            if !is_plane_drop
                && constraints.active
                && !constraints.is_layer_allowed(task.net_id, l)
                && !in_pad_escape(nxu, nyu, l)
            {
                continue;
            }
            let po = pad_owner[nidx];
            if !is_goal
                && (grid.is_blocked(nxu, nyu, l)
                    || (po != 0 && po != task.net_id)
                    || scratch.dyn_stamp[nidx] == dgen
                    || scratch.ban_stamp[nidx] == bgen)
            {
                continue;
            }
            let skip_own_prox = is_plane_drop
                && dogbone_penalty > 0
                && !board.pads[task.src_pad_id].is_through_hole
                && board.outer_pour_covers_pad(&board.pads[task.src_pad_id])
                && {
                    let sp = &board.pads[task.src_pad_id];
                    let (nxn, nyn) = grid.cell_to_nm(nxu, nyu);
                    (nxn - sp.x_nm).abs() <= 1_200_000 && (nyn - sp.y_nm).abs() <= 1_200_000
                };
            let mut step = base_step
                + if skip_own_prox || grid.plane_net[nidx] == task.net_id {
                    0
                } else {
                    grid.pad_proximity_penalty[nidx] as u32
                };
            if cur.dir != 255 && cur.dir != dir_i as u8 {
                step += 2;
            }
            let p_owner = grid.plane_net[nidx];
            let plane_pen_applies = (p_owner != 0 && p_owner != task.net_id && board.layers[l].is_power_plane)
                || (constraints.active
                    && constraints.layer_foreign_mult[l] > 1
                    && constraints.layer_ref_net[l] != Some(task.net_id));
            if plane_pen_applies {
                let lm = if constraints.active {
                    plane_layer_mult.max(constraints.layer_foreign_mult[l])
                } else {
                    plane_layer_mult
                };
                let plane_floor = if plane_layer_mult <= 2 { 30 } else { 60 };
                step = step.saturating_add((base_step * lm).max(plane_floor));
            }
            if has_inner_planes && !is_plane_drop && (l == 0 || l + 1 == grid.layers)
                && !grid.has_solid_ref_plane(nxu, nyu, l)
            {
                step += if xtalk_weight >= 2 { 40 } else { 10 };
            }
            if let Some(nc) = net_c {
                if (nc.preferred_layer_mask & (1u64 << l)) == 0 {
                    step += nc.non_preferred_penalty;
                }
            }
            if constraints.active {
                match constraints.layer_pref_dir[l] {
                    PreferredDir::Horizontal if dy != 0 && dx == 0 => step += 4,
                    PreferredDir::Vertical if dx != 0 && dy == 0 => step += 4,
                    _ => {}
                }
            }
            let ng = cur.g.saturating_add(step);
            if scratch.seen_gen[nidx] != gen || ng < scratch.g_score[nidx] {
                scratch.seen_gen[nidx] = gen;
                scratch.g_score[nidx] = ng;
                scratch.parent[nidx] = cur.idx as u32;
                let h = if is_plane_drop {
                    0
                } else {
                    octile_heuristic(nxu, nyu, target_x, target_y)
                };
                scratch.heap.push(HeapEntry {
                    f: ng.saturating_add(h),
                    g: ng,
                    idx: nidx,
                    dir: dir_i as u8,
                });
            }
        }

        if force_layer.is_none()
            && !max_vias_zero
            && !grid.is_via_blocked(x, y)
            && (via_owner[col] == 0 || via_owner[col] == task.net_id)
            && scratch.dyn_via_stamp[col] != dgen
            && scratch.ban_via_stamp[col] != bgen
        {
            let (vx, vy) = grid.cell_to_nm(x, y);
            let soft_db_pen = if is_plane_drop
                && dogbone_penalty > 0
                && !board.pads[task.src_pad_id].is_through_hole
                && board.outer_pour_covers_pad(&board.pads[task.src_pad_id])
                && !is_dogbone_ok(board, task.src_pad_id, task.via_dia_nm, vx, vy)
            {
                dogbone_penalty
            } else {
                0
            };
            let smd_p = grid.is_smd_via_penalized(x, y);
            let smd_add = if smd_p >= 2 {
                smd_via_pen
            } else if smd_p == 1 {
                smd_via_pen / 2
            } else {
                0
            };
            let v_step = eff_via_cost.saturating_add(soft_db_pen).saturating_add(smd_add);
            for nl in 0..grid.layers {
                if nl == l {
                    continue;
                }
                if is_plane_drop && nl != drop_layer {
                    continue;
                }
                if !is_plane_drop && constraints.active && !constraints.is_layer_allowed(task.net_id, nl) {
                    continue;
                }
                let nidx = grid.cell_idx(x, y, nl);
                if scratch.closed_gen[nidx] == gen {
                    continue;
                }
                let is_plane_goal =
                    is_plane_drop && nl == drop_layer && grid.plane_net[nidx] == task.net_id;
                let is_goal =
                    (!is_plane_drop && scratch.goal_stamp[nidx] == ggen) || is_plane_goal;
                let po = pad_owner[nidx];
                if !is_goal
                    && (grid.is_blocked(x, y, nl)
                        || (po != 0 && po != task.net_id)
                        || scratch.dyn_stamp[nidx] == dgen
                        || scratch.ban_stamp[nidx] == bgen)
                {
                    continue;
                }
                let ng = cur.g.saturating_add(v_step);
                if scratch.seen_gen[nidx] != gen || ng < scratch.g_score[nidx] {
                    scratch.seen_gen[nidx] = gen;
                    scratch.g_score[nidx] = ng;
                    scratch.parent[nidx] = cur.idx as u32;
                    let h = if is_plane_drop {
                        0
                    } else {
                        octile_heuristic(x, y, target_x, target_y)
                    };
                    scratch.heap.push(HeapEntry {
                        f: ng.saturating_add(h),
                        g: ng,
                        idx: nidx,
                        dir: 255,
                    });
                }
            }
        }
    }
    None
}

#[derive(Debug, Clone)]
enum BlockerProbe {
    Blockers(Vec<usize>),
    StaticBlocked,
    Capped,
}

#[allow(clippy::too_many_arguments)]
fn find_blocking_tasks(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    task: &RouteTask,
    tap_ports: &[Vec<TapPort>],
    scratch: &mut AStarScratch,
    constraints: &CompiledConstraints,
    seg_to_task: &[usize],
    via_owners: &[Vec<usize>],
    via_cost: u32,
    plane_layer_mult: u32,
    bbox_slack_nm: i64,
    dogbone_penalty: u32,
    smd_via_pen: u32,
    enable_crosstalk_halo: bool,
) -> BlockerProbe {
    let Some(gpath) = astar_pathfinder(
        board,
        grid,
        task,
        tap_ports,
        scratch,
        constraints,
        0.0,
        via_cost,
        plane_layer_mult,
        bbox_slack_nm,
        dogbone_penalty,
        smd_via_pen,
        enable_crosstalk_halo,
    ) else {
        return BlockerProbe::Capped;
    };
    let Some((segs, vias)) =
        path_to_geometry(board, grid, task, &gpath, tap_ports, Some(&*drc))
    else {
        return BlockerProbe::Capped;
    };
    let mut blockers: Vec<usize> = Vec::new();
    let push_owner = |tid: usize, blockers: &mut Vec<usize>| {
        if tid != usize::MAX && !blockers.contains(&tid) && blockers.len() < 12 {
            blockers.push(tid);
        }
    };
    for s in &segs {
        for (bs, bv, _kind) in drc.find_all_segment_conflicts(s, None) {
            match (bs, bv) {
                (None, None) => return BlockerProbe::StaticBlocked,
                (Some(sid), _) => {
                    if sid < drc.fixed_seg_count {
                        return BlockerProbe::StaticBlocked;
                    }
                    match seg_to_task.get(sid) {
                        Some(&tid) if tid != usize::MAX => push_owner(tid, &mut blockers),
                        _ => return BlockerProbe::StaticBlocked,
                    }
                }
                (None, Some(vid)) => {
                    if vid < drc.fixed_via_count {
                        return BlockerProbe::StaticBlocked;
                    }
                    match via_owners.get(vid) {
                        Some(owners) if !owners.is_empty() => {
                            for &tid in owners {
                                push_owner(tid, &mut blockers);
                            }
                        }
                        _ => return BlockerProbe::StaticBlocked,
                    }
                }
            }
        }
    }
    for v in &vias {
        for (bs, bv, _kind) in drc.find_all_via_conflicts(v, None) {
            match (bs, bv) {
                (None, None) => return BlockerProbe::StaticBlocked,
                (Some(sid), _) => {
                    if sid < drc.fixed_seg_count {
                        return BlockerProbe::StaticBlocked;
                    }
                    match seg_to_task.get(sid) {
                        Some(&tid) if tid != usize::MAX => push_owner(tid, &mut blockers),
                        _ => return BlockerProbe::StaticBlocked,
                    }
                }
                (None, Some(vid)) => {
                    if vid < drc.fixed_via_count {
                        return BlockerProbe::StaticBlocked;
                    }
                    match via_owners.get(vid) {
                        Some(owners) if !owners.is_empty() => {
                            for &tid in owners {
                                push_owner(tid, &mut blockers);
                            }
                        }
                        _ => return BlockerProbe::StaticBlocked,
                    }
                }
            }
        }
    }
    BlockerProbe::Blockers(blockers)
}

fn path_to_geometry(
    board: &BoardIR,
    grid: &RoutingGrid,
    task: &RouteTask,
    gpath: &[(usize, usize, usize)],
    tap_ports: &[Vec<TapPort>],
    drc: Option<&DrcEngine>,
) -> Option<(Vec<SegmentIR>, Vec<ViaIR>)> {
    path_to_geometry_ex(board, grid, task, gpath, tap_ports, drc, &[], &[])
}

/// `path_to_geometry` with an explicit goal component: `goal_pads` are the
/// pads of the component the path may terminate on (component B in
/// `final_connectivity_rescue`; empty means just the task destination pad)
/// and `goal_cells` are that component's rasterized tap/copper cells, used
/// to restrict the bare-pad snap to component-B copper only.
#[allow(clippy::too_many_arguments)]
fn path_to_geometry_ex(
    board: &BoardIR,
    grid: &RoutingGrid,
    task: &RouteTask,
    gpath: &[(usize, usize, usize)],
    tap_ports: &[Vec<TapPort>],
    drc: Option<&DrcEngine>,
    goal_pads: &[usize],
    goal_cells: &[usize],
) -> Option<(Vec<SegmentIR>, Vec<ViaIR>)> {
    if gpath.is_empty() {
        return None;
    }
    let src_pad: &PadIR = &board.pads[task.src_pad_id];
    let mut segs = Vec::new();
    let mut vias = Vec::new();

    let (fx, fy, fl) = gpath[0];
    let (fnx, fny) = grid.cell_to_nm(fx, fy);
    if fnx != src_pad.x_nm || fny != src_pad.y_nm {
        segs.push(SegmentIR {
            net_id: task.net_id,
            layer_idx: fl,
            width_nm: task.width_nm,
            ax_nm: src_pad.x_nm,
            ay_nm: src_pad.y_nm,
            bx_nm: fnx,
            by_nm: fny,
        });
    }

    for w in gpath.windows(2) {
        let (x0, y0, l0) = w[0];
        let (x1, y1, l1) = w[1];
        if l0 != l1 {
            let (vx, vy) = grid.cell_to_nm(x0, y0);
            vias.push(ViaIR {
                net_id: task.net_id,
                x_nm: vx,
                y_nm: vy,
                diameter_nm: task.via_dia_nm,
                drill_nm: task.via_drill_nm,
                via_def_idx: task.via_def_idx,
                top_layer: 0,
                bottom_layer: board.num_layers().saturating_sub(1),
            });
        } else if x0 != x1 || y0 != y1 {
            let (ax, ay) = grid.cell_to_nm(x0, y0);
            let (bx, by) = grid.cell_to_nm(x1, y1);
            segs.push(SegmentIR {
                net_id: task.net_id,
                layer_idx: l0,
                width_nm: task.width_nm,
                ax_nm: ax,
                ay_nm: ay,
                bx_nm: bx,
                by_nm: by,
            });
        }
    }

    if let TaskGoal::Pad(dst_id) = task.goal {
        let dst_pad = &board.pads[dst_id];
        let (lx, ly, ll) = *gpath.last().unwrap();
        let (lnx, lny) = grid.cell_to_nm(lx, ly);
        // Goal component: the dst pad alone for ordinary tasks, or every
        // component-B pad in connectivity rescue. Steiner tap: terminated
        // on existing same-net copper rather than a dst tap port.
        let goal_pad_vec: Vec<usize>;
        let goal_pads_slice: &[usize] = if goal_pads.is_empty() {
            goal_pad_vec = vec![dst_id];
            &goal_pad_vec
        } else {
            goal_pads
        };
        // Bare-pad tap: if the termination cell is a tap port of ANY goal
        // pad, connect straight to that pad (not just the dst pad).
        let tap_hit_pad = goal_pads_slice.iter().copied().find(|&pid| {
            tap_ports.get(pid).map_or(false, |ps| {
                ps.iter()
                    .any(|p| p.gx == lx && p.gy == ly && p.layer == ll)
            })
        });
        let mut target = (dst_pad.x_nm, dst_pad.y_nm);
        if let Some(pb_hit) = tap_hit_pad {
            let hit_pad = &board.pads[pb_hit];
            target = (hit_pad.x_nm, hit_pad.y_nm);
        } else if let Some(engine) = drc {
            {
                // Restrict the snap to goal-component copper when goal
                // cells are known (rescue): never snap back to source-side
                // (component A) copper, which would leave the net split.
                let goal_set: HashSet<usize> = if goal_cells.is_empty() {
                    HashSet::new()
                } else {
                    goal_cells.iter().copied().collect()
                };
                let seg_belongs = |seg: &SegmentIR| -> bool {
                    if goal_cells.is_empty() {
                        return true;
                    }
                    let (ax, ay) = grid.nm_to_cell_clamped(seg.ax_nm, seg.ay_nm);
                    let (bx, by) = grid.nm_to_cell_clamped(seg.bx_nm, seg.by_nm);
                    goal_set.contains(&grid.cell_idx(ax, ay, seg.layer_idx))
                        || goal_set.contains(&grid.cell_idx(bx, by, seg.layer_idx))
                };
                let via_belongs = |via: &ViaIR| -> bool {
                    if goal_cells.is_empty() {
                        return true;
                    }
                    let lo = via.top_layer.min(via.bottom_layer);
                    let hi = via.top_layer.max(via.bottom_layer);
                    let (cx, cy) = grid.nm_to_cell_clamped(via.x_nm, via.y_nm);
                    (lo..=hi).any(|l| goal_set.contains(&grid.cell_idx(cx, cy, l)))
                };
                let mut best: Option<(f64, i64, i64)> = None;
                for seg in engine.segs.iter().flatten() {
                    if seg.net_id != task.net_id || seg.layer_idx != ll || !seg_belongs(seg) {
                        continue;
                    }
                    let vx = (seg.bx_nm - seg.ax_nm) as f64;
                    let vy = (seg.by_nm - seg.ay_nm) as f64;
                    let len2 = vx * vx + vy * vy;
                    let t = if len2 > 0.0 {
                        (((lnx - seg.ax_nm) as f64 * vx
                            + (lny - seg.ay_nm) as f64 * vy)
                            / len2)
                            .clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    let px = (seg.ax_nm as f64 + vx * t).round() as i64;
                    let py = (seg.ay_nm as f64 + vy * t).round() as i64;
                    let d = ((px - lnx) as f64).hypot((py - lny) as f64);
                    if best.map_or(true, |(bd, _, _)| d < bd) {
                        best = Some((d, px, py));
                    }
                }
                for via in engine.vias.iter().flatten() {
                    if via.net_id != task.net_id || !via_belongs(via) {
                        continue;
                    }
                    let lo = via.top_layer.min(via.bottom_layer);
                    let hi = via.top_layer.max(via.bottom_layer);
                    if ll < lo || ll > hi {
                        continue;
                    }
                    let d = ((via.x_nm - lnx) as f64).hypot((via.y_nm - lny) as f64);
                    if best.map_or(true, |(bd, _, _)| d < bd) {
                        best = Some((d, via.x_nm, via.y_nm));
                    }
                }
                if let Some((d, px, py)) = best {
                    if d <= (grid.pitch_nm * 4) as f64 {
                        target = (px, py);
                    }
                }
                if target == (dst_pad.x_nm, dst_pad.y_nm) && !goal_cells.is_empty() {
                    // No goal-component copper within reach: fall back to
                    // the nearest goal-component pad on this layer.
                    let mut best_pad: Option<(f64, i64, i64)> = None;
                    for &pid in goal_pads_slice {
                        let gp = &board.pads[pid];
                        if (gp.layer_mask & (1u64 << ll)) == 0 {
                            continue;
                        }
                        let d =
                            ((gp.x_nm - lnx) as f64).hypot((gp.y_nm - lny) as f64);
                        if best_pad.map_or(true, |(bd, _, _)| d < bd) {
                            best_pad = Some((d, gp.x_nm, gp.y_nm));
                        }
                    }
                    if let Some((_, px, py)) = best_pad {
                        target = (px, py);
                    }
                }
            }
        }
        if (lnx, lny) != target {
            segs.push(SegmentIR {
                net_id: task.net_id,
                layer_idx: ll,
                width_nm: task.width_nm,
                ax_nm: lnx,
                ay_nm: lny,
                bx_nm: target.0,
                by_nm: target.1,
            });
        }
    }

    Some((merge_collinear_segments(segs), vias))
}

/// Grid cells of same-net committed copper connected to the task's dst pad
/// (BFS over segments/vias touching the pad), for Steiner goal tapping.
fn steiner_goal_cells(
    grid: &RoutingGrid,
    board: &BoardIR,
    drc: &DrcEngine,
    task: &RouteTask,
) -> Vec<usize> {
    let dst_id = match task.goal {
        TaskGoal::Pad(id) => id,
        _ => return Vec::new(),
    };
    let dst = &board.pads[dst_id];
    let tol = 1_500.0f64;
    let seg_ids: Vec<usize> = drc
        .segs
        .iter()
        .enumerate()
        .filter_map(|(sid, o)| {
            o.as_ref()
                .filter(|s| s.net_id == task.net_id)
                .map(|_| sid)
        })
        .collect();
    let via_ids: Vec<usize> = drc
        .vias
        .iter()
        .enumerate()
        .filter_map(|(vid, o)| {
            o.as_ref()
                .filter(|v| v.net_id == task.net_id)
                .map(|_| vid)
        })
        .collect();
    let ns = seg_ids.len();
    let nv = via_ids.len();
    // Node 0 = dst pad, 1..=ns segs, ns+1.. vias.
    let seg_at = |i: usize| -> &SegmentIR { drc.segs[seg_ids[i]].as_ref().unwrap() };
    let via_at = |i: usize| -> &ViaIR { drc.vias[via_ids[i]].as_ref().unwrap() };
    let pad_touches_seg = |s: &SegmentIR| -> bool {
        if (dst.layer_mask & (1u64 << s.layer_idx)) == 0 {
            return false;
        }
        // Sample exact pad copper distance at endpoints and closest point (never coarse bound_r_nm!).
        let dx = (s.bx_nm - s.ax_nm) as f64;
        let dy = (s.by_nm - s.ay_nm) as f64;
        let l2 = dx * dx + dy * dy;
        let t = if l2 > 1.0 {
            (((dst.x_nm - s.ax_nm) as f64 * dx + (dst.y_nm - s.ay_nm) as f64 * dy) / l2)
                .clamp(0.0, 1.0)
        } else {
            0.0
        };
        let cx = (s.ax_nm as f64 + t * dx).round() as i64;
        let cy = (s.ay_nm as f64 + t * dy).round() as i64;
        let req = (s.width_nm / 2) as f64 + tol;
        pad_to_point_dist(dst, cx, cy) <= req
            || pad_to_point_dist(dst, s.ax_nm, s.ay_nm) <= req
            || pad_to_point_dist(dst, s.bx_nm, s.by_nm) <= req
    };
    let pad_touches_via = |v: &ViaIR| -> bool {
        let lo = v.top_layer.min(board.num_layers().saturating_sub(1));
        let hi = v.bottom_layer.min(board.num_layers().saturating_sub(1));
        (lo..=hi).any(|l| (dst.layer_mask & (1u64 << l)) != 0)
            && pad_to_point_dist(dst, v.x_nm, v.y_nm) <= (v.diameter_nm / 2) as f64 + tol
    };
    let mut visited = vec![false; 1 + ns + nv];
    let mut stack = vec![0usize];
    visited[0] = true;
    while let Some(node) = stack.pop() {
        for si in 0..ns {
            let nidx = 1 + si;
            if visited[nidx] {
                continue;
            }
            let s = seg_at(si);
            let touch = if node == 0 {
                pad_touches_seg(s)
            } else if node <= ns {
                let o = seg_at(node - 1);
                o.layer_idx == s.layer_idx
                    && dist_seg_seg(
                        o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm, s.ax_nm, s.ay_nm, s.bx_nm,
                        s.by_nm,
                    ) <= ((o.width_nm + s.width_nm) / 2) as f64 + tol
            } else {
                let v = via_at(node - 1 - ns);
                s.layer_idx >= v.top_layer.min(v.bottom_layer)
                    && s.layer_idx <= v.top_layer.max(v.bottom_layer)
                    && dist_pt_seg(v.x_nm, v.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
                        <= (v.diameter_nm / 2 + s.width_nm / 2) as f64 + tol
            };
            if touch {
                visited[nidx] = true;
                stack.push(nidx);
            }
        }
        for vi in 0..nv {
            let nidx = 1 + ns + vi;
            if visited[nidx] {
                continue;
            }
            let v = via_at(vi);
            let touch = if node == 0 {
                pad_touches_via(v)
            } else if node <= ns {
                let s = seg_at(node - 1);
                s.layer_idx >= v.top_layer.min(v.bottom_layer)
                    && s.layer_idx <= v.top_layer.max(v.bottom_layer)
                    && dist_pt_seg(v.x_nm, v.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
                        <= (v.diameter_nm / 2 + s.width_nm / 2) as f64 + tol
            } else {
                let o = via_at(node - 1 - ns);
                let overlap = !(v.bottom_layer < o.top_layer
                    || o.bottom_layer < v.top_layer);
                overlap
                    && ((v.x_nm - o.x_nm) as f64).hypot((v.y_nm - o.y_nm) as f64)
                        <= ((v.diameter_nm + o.diameter_nm) / 2) as f64 + tol
            };
            if touch {
                visited[nidx] = true;
                stack.push(nidx);
            }
        }
    }
    let mut cells: Vec<usize> = Vec::new();
    for si in 0..ns {
        if !visited[1 + si] {
            continue;
        }
        let s = seg_at(si);
        let (ax, ay) = grid.nm_to_cell_clamped(s.ax_nm, s.ay_nm);
        let (bx, by) = grid.nm_to_cell_clamped(s.bx_nm, s.by_nm);
        let steps = ax.abs_diff(bx).max(ay.abs_diff(by)).max(1);
        for k in 0..=steps {
            let x = (ax as f64 + (bx as f64 - ax as f64) * (k as f64 / steps as f64))
                .round() as usize;
            let y = (ay as f64 + (by as f64 - ay as f64) * (k as f64 / steps as f64))
                .round() as usize;
            cells.push(grid.cell_idx(
                x.min(grid.width - 1),
                y.min(grid.height - 1),
                s.layer_idx,
            ));
        }
    }
    for vi in 0..nv {
        if !visited[1 + ns + vi] {
            continue;
        }
        let v = via_at(vi);
        let (cx, cy) = grid.nm_to_cell_clamped(v.x_nm, v.y_nm);
        let lo = v.top_layer.min(grid.layers.saturating_sub(1));
        let hi = v.bottom_layer.min(grid.layers.saturating_sub(1));
        for l in lo..=hi {
            cells.push(grid.cell_idx(cx, cy, l));
        }
    }
    cells.sort_unstable();
    cells.dedup();
    cells
}

fn try_commit_geometry(drc: &mut DrcEngine, segs: &[SegmentIR], vias: &[ViaIR]) -> bool {
    for s in segs {
        if !drc.is_segment_legal(s, None) {
            return false;
        }
    }
    for (i, v) in vias.iter().enumerate() {
        if !drc.is_via_legal(v, None) {
            return false;
        }
        // Check candidate-to-candidate drill spacing (regardless of net identity!).
        for o in &vias[(i + 1)..] {
            let dc = ((v.x_nm - o.x_nm) as f64).hypot((v.y_nm - o.y_nm) as f64);
            let same_net = v.net_id == o.net_id && v.net_id != 0;
            if same_net && dc <= 1_000.0 {
                continue;
            }
            if v.drill_nm > 0 && o.drill_nm > 0 {
                let hh = v.drill_nm / 2 + o.drill_nm / 2 + drc.board.rules.min_hole_to_hole_nm;
                if dc < hh as f64 - 0.5 {
                    return false;
                }
            }
        }
    }
    true
}

fn commit_geometry(
    drc: &mut DrcEngine,
    segs: &[SegmentIR],
    vias: &[ViaIR],
) -> (Vec<usize>, Vec<usize>) {
    let mut sids = Vec::with_capacity(segs.len());
    let mut vids = Vec::with_capacity(vias.len());
    for s in segs {
        sids.push(drc.add_segment(s.clone()));
    }
    for v in vias {
        // Share an existing coincident same-net via (<= 1 um): return its id
        // so ownership is reference-counted instead of skipping/duplicating.
        let existing = drc.vias.iter().position(|o| {
            o.as_ref().map_or(false, |o| {
                o.net_id == v.net_id
                    && ((o.x_nm - v.x_nm) as f64).hypot((o.y_nm - v.y_nm) as f64) <= 1_000.0
            })
        });
        match existing {
            Some(vid) => vids.push(vid),
            None => vids.push(drc.add_via(v.clone())),
        }
    }
    (sids, vids)
}

fn merge_collinear_segments(segs: Vec<SegmentIR>) -> Vec<SegmentIR> {
    let mut out: Vec<SegmentIR> = Vec::with_capacity(segs.len());
    for s in segs {
        if s.ax_nm == s.bx_nm && s.ay_nm == s.by_nm {
            continue;
        }
        if let Some(prev) = out.last_mut() {
            if prev.net_id == s.net_id
                && prev.layer_idx == s.layer_idx
                && prev.width_nm == s.width_nm
                && prev.bx_nm == s.ax_nm
                && prev.by_nm == s.ay_nm
            {
                let d1x = (prev.bx_nm - prev.ax_nm) as i128;
                let d1y = (prev.by_nm - prev.ay_nm) as i128;
                let d2x = (s.bx_nm - s.ax_nm) as i128;
                let d2y = (s.by_nm - s.ay_nm) as i128;
                let cross = d1x * d2y - d1y * d2x;
                let dot = d1x * d2x + d1y * d2y;
                if cross == 0 && dot >= 0 {
                    prev.bx_nm = s.bx_nm;
                    prev.by_nm = s.by_nm;
                    continue;
                }
            }
        }
        out.push(s);
    }
    out
}

/// Pad-component groups for one net over pads, planes, and active copper
/// (1.5 um / half-width tolerance, matching `build_fixed_connectivity`).
fn net_pad_components(board: &BoardIR, drc: &DrcEngine, net_id: NetId) -> Vec<Vec<usize>> {
    let net = board.net(net_id);
    let pad_ids = net.pad_ids.clone();
    let np = pad_ids.len();
    if np < 2 {
        return Vec::new();
    }
    let planes: Vec<usize> = board
        .planes
        .iter()
        .enumerate()
        .filter(|(_, p)| p.net_id == net_id)
        .map(|(i, _)| i)
        .collect();
    let segs: Vec<&SegmentIR> = drc
        .segs
        .iter()
        .flatten()
        .filter(|s| s.net_id == net_id)
        .collect();
    let vias: Vec<&ViaIR> = drc
        .vias
        .iter()
        .flatten()
        .filter(|v| v.net_id == net_id)
        .collect();
    let npl = planes.len();
    let ns = segs.len();
    let nv = vias.len();
    let off_pl = np;
    let off_seg = np + npl;
    let off_via = off_seg + ns;
    let mut dsu = Dsu::new(np + npl + ns + nv);
    let tol = 1_500.0f64;
    let nl = board.num_layers();
    // Pad <-> pad
    for i in 0..np {
        let pa = &board.pads[pad_ids[i]];
        for j in (i + 1)..np {
            let pb = &board.pads[pad_ids[j]];
            if (pa.layer_mask & pb.layer_mask) == 0 {
                continue;
            }
            if pad_to_point_dist(pa, pb.x_nm, pb.y_nm) - pb.bound_r_nm as f64 <= tol {
                dsu.union(i, j);
            }
        }
    }
    // Pad <-> plane / seg / via
    for (pi, &pid) in pad_ids.iter().enumerate() {
        let pad = &board.pads[pid];
        for (li, &pl) in planes.iter().enumerate() {
            let p = &board.planes[pl];
            if (pad.layer_mask & (1u64 << p.layer_idx)) != 0
                && point_in_polygon(pad.x_nm, pad.y_nm, &p.polygon_nm)
            {
                dsu.union(pi, off_pl + li);
            }
        }
        for (si, s) in segs.iter().enumerate() {
            if (pad.layer_mask & (1u64 << s.layer_idx)) == 0 {
                continue;
            }
            if dist_pt_seg(pad.x_nm, pad.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
                <= (pad.bound_r_nm + s.width_nm / 2) as f64 + tol
            {
                dsu.union(pi, off_seg + si);
            }
        }
        for (vi, v) in vias.iter().enumerate() {
            let lo = v.top_layer.min(nl.saturating_sub(1));
            let hi = v.bottom_layer.min(nl.saturating_sub(1));
            let shares = (lo..=hi).any(|l| (pad.layer_mask & (1u64 << l)) != 0);
            if shares
                && pad_to_point_dist(pad, v.x_nm, v.y_nm)
                    <= (v.diameter_nm / 2) as f64 + tol
            {
                dsu.union(pi, off_via + vi);
            }
        }
    }
    // Seg <-> plane, seg <-> seg, seg <-> via
    for (si, s) in segs.iter().enumerate() {
        for (li, &pl) in planes.iter().enumerate() {
            let p = &board.planes[pl];
            if p.layer_idx != s.layer_idx {
                continue;
            }
            if point_in_polygon(s.ax_nm, s.ay_nm, &p.polygon_nm)
                || point_in_polygon(s.bx_nm, s.by_nm, &p.polygon_nm)
                || point_in_polygon(
                    (s.ax_nm + s.bx_nm) / 2,
                    (s.ay_nm + s.by_nm) / 2,
                    &p.polygon_nm,
                )
            {
                dsu.union(off_seg + si, off_pl + li);
            }
        }
        for (sj, o) in segs.iter().enumerate().skip(si + 1) {
            if o.layer_idx != s.layer_idx {
                continue;
            }
            let reach = ((s.width_nm + o.width_nm) / 2) as f64 + tol;
            let margin = reach as i64;
            if s.ax_nm.min(s.bx_nm) - margin > o.ax_nm.max(o.bx_nm)
                || o.ax_nm.min(o.bx_nm) - margin > s.ax_nm.max(s.bx_nm)
                || s.ay_nm.min(s.by_nm) - margin > o.ay_nm.max(o.by_nm)
                || o.ay_nm.min(o.by_nm) - margin > s.ay_nm.max(s.by_nm)
            {
                continue;
            }
            if dist_seg_seg(s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm, o.ax_nm, o.ay_nm, o.bx_nm, o.by_nm)
                <= reach
            {
                dsu.union(off_seg + si, off_seg + sj);
            }
        }
        for (vi, v) in vias.iter().enumerate() {
            let lo = v.top_layer.min(v.bottom_layer);
            let hi = v.top_layer.max(v.bottom_layer);
            if s.layer_idx < lo || s.layer_idx > hi {
                continue;
            }
            if dist_pt_seg(v.x_nm, v.y_nm, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm)
                <= (v.diameter_nm / 2 + s.width_nm / 2) as f64 + tol
            {
                dsu.union(off_seg + si, off_via + vi);
            }
        }
    }
    // Via <-> plane, via <-> via
    for (vi, v) in vias.iter().enumerate() {
        let lo = v.top_layer.min(v.bottom_layer);
        let hi = v.top_layer.max(v.bottom_layer);
        for (li, &pl) in planes.iter().enumerate() {
            let p = &board.planes[pl];
            if p.layer_idx >= lo
                && p.layer_idx <= hi
                && point_in_polygon(v.x_nm, v.y_nm, &p.polygon_nm)
            {
                dsu.union(off_via + vi, off_pl + li);
            }
        }
        for (vj, o) in vias.iter().enumerate().skip(vi + 1) {
            let olo = o.top_layer.min(o.bottom_layer);
            let ohi = o.top_layer.max(o.bottom_layer);
            if hi < olo || ohi < lo {
                continue;
            }
            let d = ((v.x_nm - o.x_nm) as f64).hypot((v.y_nm - o.y_nm) as f64);
            if d <= ((v.diameter_nm + o.diameter_nm) / 2) as f64 + tol {
                dsu.union(off_via + vi, off_via + vj);
            }
        }
    }
    let mut groups: Vec<Vec<usize>> = Vec::new();
    let mut roots: Vec<usize> = Vec::new();
    for (pi, &pid) in pad_ids.iter().enumerate() {
        let root = dsu.find(pi);
        match roots.iter().position(|&r| r == root) {
            Some(gi) => groups[gi].push(pid),
            None => {
                roots.push(root);
                groups.push(vec![pid]);
            }
        }
    }
    groups
}

/// Final union-find connectivity rescue: bridge any net still split into
/// >= 2 pad components with bounded hard-blocked A* attempts (all of
/// component B's tap ports + connected copper seeded as goals).
#[allow(clippy::too_many_arguments)]
fn final_connectivity_rescue(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    tap_ports: &[Vec<TapPort>],
    constraints: &CompiledConstraints,
    via_cost: u32,
    scratch: &mut AStarScratch,
) -> usize {
    let mut bridges = 0usize;
    if board.via_defs.is_empty() {
        return 0;
    }
    let net_ids: Vec<NetId> = board.nets.iter().map(|n| n.id).collect();
    for net_id in net_ids {
        let net = board.net(net_id);
        if net.pad_ids.len() < 2 {
            continue;
        }
        for _attempt in 0..32 {
            let comps = net_pad_components(board, drc, net_id);
            if comps.len() < 2 {
                break;
            }
            let comp_a: Vec<usize> = comps[0].clone();
            let comp_b: Vec<usize> = comps[1].clone();
            // `max_vias` budget for this net: active mutable vias already
            // committed count against it; rescue must never exceed it.
            let rem_vias: Option<usize> =
                constraints.for_net(net_id).and_then(|nc| nc.max_vias).map(|mv| {
                    let used_vias = drc.vias[drc.fixed_via_count..]
                        .iter()
                        .flatten()
                        .filter(|v| v.net_id == net_id)
                        .count();
                    mv.saturating_sub(used_vias)
                });
            // Goal cells: all tap ports of B plus copper connected to B pads.
            let mut goal_cells: Vec<usize> = Vec::new();
            for &pb in &comp_b {
                if pb < tap_ports.len() {
                    for tp in &tap_ports[pb] {
                        goal_cells.push(grid.cell_idx(tp.gx, tp.gy, tp.layer));
                    }
                }
                let vd_idx = net.via_def_idx.min(board.via_defs.len() - 1);
                let vd = &board.via_defs[vd_idx];
                let synth_goal = RouteTask {
                    id: 0,
                    net_id,
                    class_id: net.class_id,
                    width_nm: net.width_nm,
                    via_dia_nm: vd.diameter_nm,
                    via_drill_nm: vd.drill_nm,
                    via_def_idx: vd_idx,
                    src_pad_id: pb,
                    goal: TaskGoal::Pad(pb),
                    est_dist_nm: 0,
                    bbox_nm: board.bbox_nm,
                };
                goal_cells.extend(steiner_goal_cells(grid, board, drc, &synth_goal));
            }
            goal_cells.sort_unstable();
            goal_cells.dedup();
            let mut pairs: Vec<(i64, usize, usize)> = Vec::new();
            for &pa in &comp_a {
                for &pb in &comp_b {
                    let a = &board.pads[pa];
                    let b = &board.pads[pb];
                    let d = (((b.x_nm - a.x_nm) as f64).hypot((b.y_nm - a.y_nm) as f64)) as i64;
                    pairs.push((d, pa, pb));
                }
            }
            pairs.sort_unstable();
            let mut bridged = false;
            for &(dist, pa, pb) in pairs.iter().take(8) {
                let vd_idx = net.via_def_idx.min(board.via_defs.len() - 1);
                let vd = &board.via_defs[vd_idx];
                let a = &board.pads[pa];
                let b = &board.pads[pb];
                let synth = RouteTask {
                    id: 0,
                    net_id,
                    class_id: net.class_id,
                    width_nm: net.width_nm,
                    via_dia_nm: vd.diameter_nm,
                    via_drill_nm: vd.drill_nm,
                    via_def_idx: vd_idx,
                    src_pad_id: pa,
                    goal: TaskGoal::Pad(pb),
                    est_dist_nm: dist,
                    bbox_nm: (
                        a.x_nm.min(b.x_nm),
                        a.y_nm.min(b.y_nm),
                        a.x_nm.max(b.x_nm),
                        a.y_nm.max(b.y_nm),
                    ),
                };
                stamp_committed_into_dyn(grid, board, drc, &synth, scratch, 0);
                scratch.steiner_goals = goal_cells.clone();
                scratch.steiner_goal_pads = comp_b.clone();
                let route = route_task_drc_clean(
                    board,
                    grid,
                    drc,
                    &synth,
                    tap_ports,
                    scratch,
                    constraints,
                    via_cost,
                    4,
                    12,
                    0,
                    None,
                    180,
                    false,
                );
                scratch.steiner_goals.clear();
                scratch.steiner_goal_pads.clear();
                if let Some((segs, vias, _gpath)) = route {
                    // Reject candidates whose newly added (non-coincident)
                    // vias would exceed the net's remaining `max_vias`
                    // budget; with rem_vias == 0 only zero-via candidates
                    // may commit, so the budget is never exceeded.
                    if let Some(rem) = rem_vias {
                        let mut new_positions: HashSet<(i64, i64)> = HashSet::new();
                        for v in &vias {
                            let coincident = drc.vias.iter().flatten().any(|o| {
                                o.net_id == v.net_id
                                    && ((o.x_nm - v.x_nm) as f64)
                                        .hypot((o.y_nm - v.y_nm) as f64)
                                        <= 1_000.0
                            });
                            if !coincident {
                                new_positions.insert((v.x_nm, v.y_nm));
                            }
                        }
                        if new_positions.len() > rem {
                            continue;
                        }
                    }
                    if try_commit_geometry(drc, &segs, &vias) {
                        commit_geometry(drc, &segs, &vias);
                        bridges += 1;
                        bridged = true;
                        break;
                    }
                }
            }
            if !bridged {
                break;
            }
        }
    }
    bridges
}

fn deduplicate_vias(vias: Vec<ViaIR>) -> Vec<ViaIR> {
    let mut seen: HashSet<(NetId, i64, i64, usize)> = HashSet::with_capacity(vias.len());
    let mut out = Vec::with_capacity(vias.len());
    for v in vias {
        if seen.insert((v.net_id, v.x_nm, v.y_nm, v.via_def_idx)) {
            out.push(v);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use dsn_ses_io::parse_dsn;

    #[test]
    fn incremental_skips_connected_net_and_emits_only_new_copper() {
        let dsn = r#"
        (pcb inc_test
          (resolution um 10)
          (structure
            (layer F.Cu (type signal))
            (layer B.Cu (type signal))
            (boundary (path pcb 0 0 0 20000 0 20000 -10000 0 -10000 0 0))
            (rule (width 200) (clearance 150))
          )
          (library
            (image P (pin P1 1 0 0))
            (padstack P1 (shape (circle F.Cu 600)))
          )
          (placement
            (component P (place J1 3000 -3000 front 0))
            (component P (place J2 15000 -3000 front 0))
            (component P (place J3 3000 -7000 front 0))
            (component P (place J4 15000 -7000 front 0))
          )
          (network
            (net NET_FIXED (pins J1-1 J2-1))
            (net NET_NEW (pins J3-1 J4-1))
          )
          (wiring
            (wire (path F.Cu 200 3000 -3000 15000 -3000) (net NET_FIXED))
          )
        )
        "#;
        let parsed = parse_dsn(dsn).unwrap();
        let board = BoardIR::from_dsn_with_wiring(&parsed, None, None, true);
        assert_eq!(board.fixed_segments.len(), 1);
        let res = route_board(&board, &RouterConfig { threads: 1, portfolio_size: 1, ..Default::default() });
        assert_eq!(res.metrics.tasks_skipped_already_connected, 1);
        assert_eq!(res.metrics.routed_tasks, 1);
        assert_eq!(res.metrics.internal_drc_violations, 0);
        // Must only emit NEW copper (NET_NEW), never duplicate NET_FIXED.
        let fixed_nid = board.nets.iter().find(|n| n.name == "NET_FIXED").unwrap().id;
        assert!(res.segments.iter().all(|s| s.net_id != fixed_nid));
    }

    #[test]
    fn outer_pour_smd_pad_starved_thermals_add_risk() {
        use grid_core::{
            LayerIR, NetClassIR, NetIR, PadShape, PlaneIR,
        };
        let w: i64 = 200_000;
        let mk_seg = |net: NetId, a: (i64, i64), b: (i64, i64)| SegmentIR {
            net_id: net,
            layer_idx: 0,
            width_nm: w,
            ax_nm: a.0,
            ay_nm: a.1,
            bx_nm: b.0,
            by_nm: b.1,
        };
        let smd = PadIR {
            id: 0,
            reference: "U6".into(),
            pad_num: "1".into(),
            net_id: 1,
            x_nm: 5_000_000,
            y_nm: 5_000_000,
            layer_mask: 0b01, // F.Cu only
            shape: PadShape::Circle,
            hx_nm: 400_000,
            hy_nm: 400_000,
            corner_r_nm: 400_000,
            angle_deg: 0.0,
            is_through_hole: false,
            drill_nm: 0,
            bound_r_nm: 400_000,
        };
        let pour = |id: usize, net_id: NetId, half: i64| PlaneIR {
            id,
            net_id,
            layer_idx: 0,
            polygon_nm: vec![
                (5_000_000 - half, 5_000_000 - half),
                (5_000_000 + half, 5_000_000 - half),
                (5_000_000 + half, 5_000_000 + half),
                (5_000_000 - half, 5_000_000 + half),
            ],
            bbox_nm: (5_000_000 - half, 5_000_000 - half, 5_000_000 + half, 5_000_000 + half),
            area_nm2: 1e12,
            clearance_nm: 250_000,
            is_inner: false,
        };
        // Smaller foreign polygon listed first would shadow `plane_owner_at`;
        // the explicit per-layer outer-pour check must still see the SMD pad.
        let board = BoardIR {
            name: "thermal_smd_test".into(),
            layers: (0..2)
                .map(|i| LayerIR {
                    index: i,
                    name: if i == 0 { "F.Cu".into() } else { "B.Cu".into() },
                    is_power_plane: false,
                })
                .collect(),
            outline_nm: vec![(0, 0), (10_000_000, 0), (10_000_000, 10_000_000), (0, 10_000_000)],
            bbox_nm: (0, 0, 10_000_000, 10_000_000),
            rules: grid_core::DesignRules::default(),
            netclasses: vec![NetClassIR {
                id: 0,
                name: "Default".into(),
                width_nm: w,
                clearance_nm: 200_000,
                via_def_idx: 0,
            }],
            nets: vec![
                NetIR { id: 1, name: "SIG".into(), class_id: 0, width_nm: w, clearance_nm: 200_000, via_def_idx: 0, pad_ids: vec![0] },
                NetIR { id: 2, name: "OTHER".into(), class_id: 0, width_nm: w, clearance_nm: 200_000, via_def_idx: 0, pad_ids: vec![] },
            ],
            pads: vec![smd],
            keepouts: vec![],
            planes: vec![pour(0, 2, 600_000), pour(1, 1, 3_000_000)],
            via_defs: vec![dsn_ses_io::dsn::DsnViaDef {
                name: "V".into(),
                diameter_nm: 600_000,
                drill_nm: 300_000,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
            }],
            dominant_inner_plane_net: vec![None; 2],
            ref_pad_pair_clearance_nm: Default::default(),
            stackup: grid_core::StackupIR::default_fr4(&["F.Cu".to_string(), "B.Cu".to_string()]),
            fixed_segments: vec![],
            fixed_vias: vec![],
        };
        // Clean arm: no foreign copper near the four cardinal spokes.
        assert_eq!(compute_thermal_and_split_risk(&board, &[], &[]), 0);
        // Foreign segs blocking east/west/north spokes (south stays clear):
        // clear_spokes = 1 < 2, so the outer-pour SMD pad must add risk.
        let blocking = vec![
            mk_seg(2, (5_600_000, 4_500_000), (5_600_000, 5_500_000)),
            mk_seg(2, (4_400_000, 4_500_000), (4_400_000, 5_500_000)),
            mk_seg(2, (4_500_000, 5_600_000), (5_500_000, 5_600_000)),
        ];
        assert!(compute_thermal_and_split_risk(&board, &blocking, &[]) >= 4);
    }

    fn minimal_board() -> BoardIR {
        use grid_core::{LayerIR, NetClassIR, NetIR, StackupIR};
        BoardIR {
            name: "minimal_test".into(),
            layers: (0..2)
                .map(|i| LayerIR {
                    index: i,
                    name: if i == 0 { "F.Cu".into() } else { "B.Cu".into() },
                    is_power_plane: false,
                })
                .collect(),
            outline_nm: vec![(0, 0), (20_000_000, 0), (20_000_000, 20_000_000), (0, 20_000_000)],
            bbox_nm: (0, 0, 20_000_000, 20_000_000),
            rules: grid_core::DesignRules::default(),
            netclasses: vec![NetClassIR {
                id: 0,
                name: "Default".into(),
                width_nm: 200_000,
                clearance_nm: 200_000,
                via_def_idx: 0,
            }],
            nets: vec![
                NetIR { id: 1, name: "SIG".into(), class_id: 0, width_nm: 200_000, clearance_nm: 200_000, via_def_idx: 0, pad_ids: vec![] },
                NetIR { id: 2, name: "OTHER".into(), class_id: 0, width_nm: 200_000, clearance_nm: 200_000, via_def_idx: 0, pad_ids: vec![] },
            ],
            pads: vec![],
            keepouts: vec![],
            planes: vec![],
            via_defs: vec![dsn_ses_io::dsn::DsnViaDef {
                name: "V".into(),
                diameter_nm: 600_000,
                drill_nm: 300_000,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
            }],
            dominant_inner_plane_net: vec![None; 2],
            ref_pad_pair_clearance_nm: Default::default(),
            stackup: StackupIR::default_fr4(&["F.Cu".into(), "B.Cu".into()]),
            fixed_segments: vec![],
            fixed_vias: vec![],
        }
    }

    fn mk_via(net_id: NetId, x: i64, y: i64) -> ViaIR {
        ViaIR {
            net_id,
            x_nm: x,
            y_nm: y,
            diameter_nm: 600_000,
            drill_nm: 300_000,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 1,
        }
    }

    #[test]
    fn shared_via_refcounting_keeps_via_until_last_owner_removed() {
        let board = minimal_board();
        let mut drc = DrcEngine::new(&board);
        let via = mk_via(1, 5_000_000, 5_000_000);
        let seg1 = SegmentIR {
            net_id: 1,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: 1_000_000,
            ay_nm: 5_000_000,
            bx_nm: 5_000_000,
            by_nm: 5_000_000,
        };
        let seg2 = SegmentIR {
            net_id: 1,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: 5_000_000,
            ay_nm: 5_000_000,
            bx_nm: 9_000_000,
            by_nm: 5_000_000,
        };
        let (sids1, vids1) = commit_geometry(&mut drc, &[seg1], &[via.clone()]);
        let (sids2, vids2) = commit_geometry(&mut drc, &[seg2], &[via]);
        assert_eq!(vids1.len(), 1);
        assert_eq!(vids2, vids1, "coincident same-net via must be shared");
        let vid = vids1[0];
        let mut seg_to_task = vec![usize::MAX; drc.segs.len()];
        let mut via_owners: Vec<Vec<usize>> = vec![Vec::new(); drc.vias.len()];
        record_owner(&mut seg_to_task, &mut via_owners, &sids1, &vids1, 0);
        record_owner(&mut seg_to_task, &mut via_owners, &sids2, &vids2, 1);
        assert_eq!(via_owners[vid], vec![0, 1]);
        remove_task_copper(&mut drc, &mut seg_to_task, &mut via_owners, &sids1, &vids1, 0);
        assert!(drc.segs[sids1[0]].is_none());
        assert!(drc.vias[vid].is_some(), "shared via must survive first owner removal");
        assert_eq!(via_owners[vid], vec![1]);
        remove_task_copper(&mut drc, &mut seg_to_task, &mut via_owners, &sids2, &vids2, 1);
        assert!(drc.vias[vid].is_none(), "via removed only when last owner removed");
        assert!(via_owners[vid].is_empty());
    }

    #[test]
    fn intra_path_candidate_drill_overlap_rejected() {
        // route_task_drc_clean calls intra_path_bad_via right after the
        // is_via_legal loop and bans the returned cell, so overlapping
        // candidate drills are never committed.
        let v0 = mk_via(1, 5_000_000, 5_000_000);
        let close = mk_via(1, 5_200_000, 5_000_000); // 200 um apart, drills overlap
        assert_eq!(intra_path_bad_via(&[v0.clone(), close], 150_000), Some(1));
        let coincident = mk_via(1, 5_000_500, 5_000_000); // <= 1 um: exempt
        assert_eq!(intra_path_bad_via(&[v0.clone(), coincident], 150_000), None);
        let far = mk_via(1, 7_000_000, 5_000_000);
        assert_eq!(intra_path_bad_via(&[v0, far], 150_000), None);
    }

    #[test]
    fn final_connectivity_rescue_respects_max_vias_budget() {
        use grid_core::{CompiledConstraints, PadIR, PadShape};
        fn rescue_board() -> BoardIR {
            let mut board = minimal_board();
            let mk_pad = |id: usize, x: i64, layer_mask: u64| PadIR {
                id,
                reference: format!("J{}", id + 1),
                pad_num: "1".into(),
                net_id: 1,
                x_nm: x,
                y_nm: 10_000_000,
                layer_mask,
                shape: PadShape::Circle,
                hx_nm: 400_000,
                hy_nm: 400_000,
                corner_r_nm: 400_000,
                angle_deg: 0.0,
                is_through_hole: false,
                drill_nm: 0,
                bound_r_nm: 400_000,
            };
            // A on F.Cu only, B on B.Cu only: any bridge needs >= 1 via.
            board.pads = vec![mk_pad(0, 2_000_000, 0b01), mk_pad(1, 18_000_000, 0b10)];
            board.nets[0].pad_ids = vec![0, 1];
            board
        }
        fn scenario(max_vias: Option<usize>) -> (usize, usize) {
            let board = rescue_board();
            let grid = RoutingGrid::build(&board, 250_000);
            let mut tap_drc = DrcEngine::new(&board);
            let tap_ports = build_tap_ports(&board, &grid, &mut tap_drc);
            let mut drc = DrcEngine::new(&board);
            // One pre-existing mutable via on net 1 already uses the budget.
            drc.add_via(mk_via(1, 2_000_000, 2_000_000));
            let mut constraints = CompiledConstraints::empty(&board);
            if let Some(mv) = max_vias {
                constraints.net_constraints[0].max_vias = Some(mv);
            }
            let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
            let bridges = final_connectivity_rescue(
                &board,
                &grid,
                &mut drc,
                &tap_ports,
                &constraints,
                65,
                &mut scratch,
            );
            let via_count = drc.vias[drc.fixed_via_count..]
                .iter()
                .flatten()
                .filter(|v| v.net_id == 1)
                .count();
            (bridges, via_count)
        }
        // max_vias=1 already spent by the pre-existing via: rescue must
        // reject its 1-via candidate and commit nothing.
        assert_eq!(scenario(Some(1)), (0, 1));
        // Control: max_vias=2 leaves room for exactly the rescue via.
        let (bridges, via_count) = scenario(Some(2));
        assert!(bridges >= 1, "control rescue should bridge");
        assert_eq!(via_count, 2);
    }

    #[test]
    fn impedance_verification_is_net_specific() {
        let mk_seg = |net_id: NetId, layer_idx: usize, width_nm: i64| SegmentIR {
            net_id,
            layer_idx,
            width_nm,
            ax_nm: 0,
            ay_nm: 0,
            bx_nm: 5_000_000,
            by_nm: 0,
        };
        let mut sol = ImpedanceSolution {
            name: "Z1".into(),
            kind: "single_ended".into(),
            layer: "F.Cu".into(),
            geometry: String::new(),
            h_um: 0.0,
            er: 4.0,
            width_nm: 200_000,
            gap_nm: None,
            target_ohm: 50.0,
            achieved_ohm: 50.0,
            error_ohm: 0.0,
            clamped: false,
            verified: false,
            status: "planned".into(),
            net_ids: vec![2],
        };
        let unrelated = mk_seg(1, 0, 200_000);
        assert!(
            !sol_copper_matches(&sol, 0, &[unrelated], &[]),
            "matching-width copper of an unrelated net must not verify"
        );
        let target_fixed = mk_seg(2, 0, 205_000);
        assert!(sol_copper_matches(&sol, 0, &[], &[target_fixed.clone()]));
        assert!(!sol_copper_matches(&sol, 1, &[target_fixed], &[]));
        sol.net_ids = Vec::new();
        assert!(!sol_copper_matches(&sol, 0, &[mk_seg(2, 0, 200_000)], &[]));
    }
}
