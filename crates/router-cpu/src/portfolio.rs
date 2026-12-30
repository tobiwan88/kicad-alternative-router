use crate::config::round2;
use crate::config::BackendMode;
use crate::config::RouteResult;
use crate::config::RouterConfig;
use crate::escape::augment_tap_ports;
use crate::escape::AugmentCtx;
use crate::phase6::AccessMode;
use crate::phase6::Phase6Stats;
use crate::pipeline::route_single_arm;
use crate::post::is_via_in_smd_pad;
use crate::tasks::build_tap_ports;
use crate::types::RouteTask;
use drc_check::DrcEngine;
use grid_core::choose_grid_pitch_nm;
use grid_core::grid_snap::{snap_grid, snap_grid_tracks};
use grid_core::package::detect_arrays;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::NetId;
use grid_core::RoutingGrid;
use policy_api::build_policy_request;
use policy_api::HeuristicPolicy;
use policy_api::PolicyResponse;
use policy_api::PortfolioArmPolicy;
use rayon::prelude::*;
use router_metal::MetalBackend;
use std::collections::HashMap;
use std::collections::HashSet;
use std::time::Instant;
/// Deterministic greedy BBox-overlap coloring into independent batches (max 64 tasks per batch).
/// Tasks of the same `net_id` or with overlapping dilated bounding boxes go into separate batches.
pub(crate) fn partition_independent_batches(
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
    let (mut base_grid, grid_snapped) = if cfg.phase6.grid_snap || cfg.phase6.snap_tracks {
        let arrays = detect_arrays(board);
        let spec = if cfg.phase6.snap_tracks {
            snap_grid_tracks(board, pitch_nm, &arrays)
        } else {
            snap_grid(board, pitch_nm, &arrays)
        };
        let snapped =
            spec.pitch_nm != pitch_nm || spec.origin_nm != (board.bbox_nm.0, board.bbox_nm.1);
        let grid = if let Some(ref p) = pool {
            p.install(|| RoutingGrid::build_at(board, spec))
        } else {
            RoutingGrid::build_at(board, spec)
        };
        (grid, snapped)
    } else if let Some(ref p) = pool {
        (p.install(|| RoutingGrid::build(board, pitch_nm)), false)
    } else {
        (RoutingGrid::build(board, pitch_nm), false)
    };
    crate::plane::reserve_thermal_exits(
        board,
        &mut base_grid,
        cfg.phase6.thermal_exit_cost,
        &cfg.focus_windows,
    );
    let mut tap_drc = DrcEngine::new(board);
    let mut tap_ports = build_tap_ports(board, &base_grid, &mut tap_drc);
    let mut base_p6_stats = if cfg.phase6.access != AccessMode::Off {
        augment_tap_ports(
            &AugmentCtx {
                allow_via_in_pad: cfg.allow_via_in_pad,
                board,
                grid: &base_grid,
                constraints,
                cfg: &cfg.phase6,
                via_cost: cfg.via_cost,
            },
            &mut tap_drc,
            &mut tap_ports,
        )
    } else {
        Phase6Stats::default()
    };
    base_p6_stats.grid_snapped = grid_snapped;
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
            if board.pads.len() >= 1_800 {
                1
            } else if board.pads.len() >= 1_000 {
                arms_source.len().min(2)
            } else {
                arms_source.len().min(4)
            }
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
            intra_pass_batching: cfg.intra_pass_batching
                || use_metal_arm
                || (n_arms == 1 && threads_used > 1 && board.pads.len() >= 1_200),
            policy_arms: None,
            threads: if n_arms > 1 { 1 } else { threads_used },
            backend: if use_metal_arm {
                BackendMode::Metal
            } else if cfg.backend == BackendMode::Auto && metal_available {
                BackendMode::Auto
            } else {
                BackendMode::Cpu
            },
            metal_min_batch: cfg.metal_min_batch,
            metal_min_cells: cfg.metal_min_cells,
            allow_via_in_pad: cfg.allow_via_in_pad,
            enable_crosstalk_halo: cfg.enable_crosstalk_halo,
            enable_return_vias: cfg.enable_return_vias,
            enable_window_opt: cfg.enable_window_opt,
            focus_windows: cfg.focus_windows.clone(),
            window_ranker_url: cfg.window_ranker_url.clone(),
            phase6: cfg.phase6.clone(),
        }
    };

    let mut arm_results: Vec<(usize, RouteResult)> = if n_arms == 1 {
        let arm = &arms_source[0];
        let arm_cfg = make_arm_cfg(arm);
        let res = crate::diff_pair::with_hs_pairs(arm_cfg.phase6.hs_pairs, || {
            route_single_arm(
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
                base_p6_stats.clone(),
            )
        });
        vec![(0, res)]
    } else {
        let run_arms = || {
            (0..n_arms)
                .into_par_iter()
                .map(|ai| {
                    let arm = &arms_source[ai];
                    let arm_cfg = make_arm_cfg(arm);
                    let g = base_grid.clone_clean();
                    let res = crate::diff_pair::with_hs_pairs(arm_cfg.phase6.hs_pairs, || {
                        route_single_arm(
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
                            base_p6_stats.clone(),
                        )
                    });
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

    if cfg.phase6.hs_pairs {
        for (_, r) in &mut arm_results {
            crate::diff_pair::refresh(board, constraints, r);
        }
    }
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
                        Some(((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64) / 1e6)
                    } else {
                        None
                    }
                })
                .sum()
        };
        let inner_plane_foreign_mm_bucket = (inner_foreign_mm / 2.0).round() as usize;
        // Array key: 13 fields exceed tuple `Ord` arity (12).
        let (rank_open, rank_unrouted, rank_uncoupled) = if cfg.phase6.hs_pairs {
            (
                r.metrics.open_components_final,
                r.metrics.unrouted_tasks,
                uncoupled_dp,
            )
        } else {
            (
                uncoupled_dp,
                r.metrics.open_components_final,
                r.metrics.unrouted_tasks,
            )
        };
        [
            r.metrics.internal_drc_violations,
            r.metrics.constraint_violations,
            rank_open,
            rank_unrouted,
            rank_uncoupled,
            r.metrics.strict_plane_foreign_segs,
            unmatched_lg,
            r.metrics.estimated_thermal_risk,
            inner_plane_foreign_mm_bucket,
            smd_vip_count,
            r.metrics.total_vias,
            (r.metrics.total_wirelength_mm * 1000.0).round() as usize,
            *ai,
        ]
    });

    let (_, mut winner) = arm_results.into_iter().next().expect("at least one arm");
    if cfg.phase6.trace_thermals {
        winner.metrics.phase6.thermal_trace = Some(crate::plane::trace::compare(board, &winner));
    }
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
