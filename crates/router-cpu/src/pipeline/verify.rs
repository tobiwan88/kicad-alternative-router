use crate::config::RouteResult;
use crate::config::RouterConfig;
use crate::phase6::Phase6Stats;
use crate::types::AStarScratch;
use crate::types::CommittedTask;
use crate::types::RouteTask;
use crate::types::TapPort;
use drc_check::DrcEngine;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::RoutingGrid;
use grid_core::ViaIR;
use policy_api::WindowRanker;
use router_metal::MetalBackend;
use std::time::Instant;

pub(crate) struct FinalizeArgs<'a, 'd> {
    pub(crate) board: &'a BoardIR,
    pub(crate) grid: &'a RoutingGrid,
    pub(crate) drc: &'a mut DrcEngine<'d>,
    pub(crate) tasks: &'a [RouteTask],
    pub(crate) tap_ports: &'a [Vec<TapPort>],
    pub(crate) cfg: &'a RouterConfig,
    pub(crate) constraints: &'a CompiledConstraints,
    pub(crate) main_scratch: &'a mut AStarScratch,
    pub(crate) committed: Vec<Option<CommittedTask>>,
    pub(crate) seg_to_task: Vec<usize>,
    pub(crate) via_owners: Vec<Vec<usize>>,
    pub(crate) repair_rounds_used: usize,
    pub(crate) t_rep_start: Instant,
    pub(crate) diff_pair_results: Vec<crate::diff_pair::DiffPairResult>,
    pub(crate) arm_warnings: Vec<String>,
    pub(crate) arm_name: &'a str,
    pub(crate) plane_drop_count: usize,
    pub(crate) mst_count: usize,
    pub(crate) skipped_already_connected: usize,
    pub(crate) pf_iters: usize,
    pub(crate) t_pf: f64,
    pub(crate) metal_batches: usize,
    pub(crate) metal_ms: f64,
    pub(crate) used_rayon: bool,
    pub(crate) t_arm_start: Instant,
    pub(crate) t_grid: f64,
    pub(crate) threads_used: usize,
    pub(crate) via_cost: u32,
    pub(crate) smd_via_pen_pf: u32,
    pub(crate) metal_backend: Option<&'a mut MetalBackend>,
    pub(crate) window_ranker: &'a dyn WindowRanker,
    pub(crate) p6_stats: Phase6Stats,
}

fn count_access_vias(final_vias: &[ViaIR], tap_ports: &[Vec<TapPort>]) -> usize {
    final_vias
        .iter()
        .filter(|v| {
            tap_ports.iter().flatten().any(|p| {
                p.access.as_deref().is_some_and(|a| {
                    a.geom.via.net_id == v.net_id
                        && ((a.geom.via.x_nm - v.x_nm) as f64)
                            .hypot((a.geom.via.y_nm - v.y_nm) as f64)
                            <= 1_000.0
                })
            })
        })
        .count()
}

pub(super) fn finalize_route(args: FinalizeArgs<'_, '_>) -> RouteResult {
    let FinalizeArgs {
        board,
        grid,
        drc,
        tasks,
        tap_ports,
        cfg,
        constraints,
        main_scratch,
        mut committed,
        mut seg_to_task,
        mut via_owners,
        repair_rounds_used,
        t_rep_start,
        mut diff_pair_results,
        mut arm_warnings,
        arm_name,
        plane_drop_count,
        mst_count,
        skipped_already_connected,
        pf_iters,
        t_pf,
        mut metal_batches,
        mut metal_ms,
        used_rayon,
        t_arm_start,
        t_grid,
        threads_used,
        via_cost,
        smd_via_pen_pf,
        metal_backend,
        window_ranker,
        mut p6_stats,
    } = args;
    use crate::config::round2;
    use crate::config::ConstraintReport;
    use crate::config::RouteMetrics;
    use crate::config::RouteResult;
    use crate::geometry::deduplicate_vias;
    use crate::geometry::final_connectivity_rescue;
    use crate::post::eliminate_unnecessary_vias_2l;
    use crate::post::polish_via_in_pad_thermals;
    use crate::post::relocate_smd_via_in_pads;
    use crate::post::stitch_small_outer_pours;
    use grid_core::CompiledLengthGroup;

    use grid_core::NetId;
    use grid_core::SegmentIR;
    use grid_core::ViaIR;
    use std::collections::HashSet;
    use std::time::Instant;
    // Monotone Post-Phase-C thermal polish: relocate only outer-pour SMD PlaneDrop via-in-pads
    // off-pad with atomic rollback (zero connectivity risk!).
    if cfg.dogbone_penalty > 0 {
        let _ = polish_via_in_pad_thermals(
            board,
            grid,
            drc,
            tasks,
            tap_ports,
            &mut committed,
            &mut seg_to_task,
            &mut via_owners,
            main_scratch,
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
            grid,
            drc,
            tasks,
            tap_ports,
            &mut committed,
            &mut seg_to_task,
            &mut via_owners,
            main_scratch,
            constraints,
            via_cost,
            cfg.plane_layer_mult.max(4),
        )
    } else {
        0
    };

    // Fix C: Stitch small outer-layer copper pours containing a PTH pad + overlapping inner plane.
    let mut stitch_vias_added = if cfg.phase6.plane_islands {
        0
    } else {
        stitch_small_outer_pours(board, grid, drc, constraints)
    };

    // Fix D: 2-layer via-elimination polish (deterministic `tid` order).
    let vias_eliminated_2l = if board.num_layers() == 2 {
        eliminate_unnecessary_vias_2l(
            board,
            grid,
            drc,
            tasks,
            tap_ports,
            &mut committed,
            &mut seg_to_task,
            &mut via_owners,
            main_scratch,
            constraints,
            smd_via_pen_pf,
        )
    } else {
        0
    };

    let fsc = drc.fixed_seg_count;
    let fvc = drc.fixed_via_count;
    let exempt_diff_nets: HashSet<NetId> = constraints
        .diff_pairs
        .iter()
        .flat_map(|dp| [dp.pos_net, dp.neg_net])
        .collect();
    let vias_pruned_ml = if board.num_layers() >= 2 {
        super::route_norm::normalize_routes(drc, fsc, fvc);
        crate::polish::prune_short_hop_vias_ml(board, drc, constraints, &exempt_diff_nets)
    } else {
        0
    };

    // Phase D: Deterministic DRC-clean serpentine length matching (explicit groups + coupled diff-pair intra-pair skew).
    let mut lm_groups: Vec<CompiledLengthGroup> = constraints.length_groups.clone();
    for (dp_spec, dp_res) in constraints.diff_pairs.iter().zip(diff_pair_results.iter()) {
        if dp_res.coupled {
            let exists = lm_groups.iter().any(|g| {
                g.net_ids.contains(&dp_spec.pos_net) && g.net_ids.contains(&dp_spec.neg_net)
            });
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
    //   3. Final connectivity rescue, then window optimization BEFORE
    //      acute-angle polish & Phase D (window-opt must never invalidate
    //      acute chamfers or length-match meanders).
    //   4. Chamfer acute angles BEFORE Phase D, so length matching measures
    //      true post-chamfer copper (meanders already use 45°-chamfered
    //      135° corners, so they need no second acute pass).
    //   5. Phase D length matching on the normalized, chamfered geometry.
    //   6. Normalize/merge again (without re-running acute-angle elimination
    //      on length-matched traces), then return-path vias.
    super::route_norm::normalize_routes(drc, fsc, fvc);
    let _rescue_bridges = final_connectivity_rescue(
        board,
        grid,
        drc,
        tap_ports,
        constraints,
        via_cost,
        main_scratch,
    );
    let wo_out = super::metrics::run_window_opt(super::metrics::WindowOptArgs {
        board,
        grid,
        drc,
        tap_ports,
        constraints,
        cfg,
        metal_backend,
        task_count: tasks.len(),
        window_ranker,
    });
    metal_batches += wo_out.metal_batches;
    metal_ms += wo_out.metal_ms;
    let window_opt_windows_tried = wo_out.windows_tried;
    let window_opt_attempted = wo_out.window_opt_attempted;
    let window_opt_accepted = wo_out.accepted;
    let window_opt_rejects = wo_out.rejects;
    let window_opt_ms = wo_out.ms;
    let acute_angles_fixed = crate::polish::eliminate_acute_angles(board, drc, &exempt_diff_nets);
    if cfg.phase6.spur_prune {
        p6_stats.spurs_pruned = crate::polish::prune_spurs(board, drc);
    }
    let length_match_results = if !lm_groups.is_empty() {
        crate::length_match::apply_length_matching_ps(
            board,
            drc,
            &lm_groups,
            cfg.phase6.dru_hs,
            cfg.phase6.tuning_delay,
        )
    } else {
        Vec::new()
    };
    super::route_norm::normalize_routes(drc, fsc, fvc);
    let return_vias_added = if cfg.enable_return_vias {
        crate::polish::insert_return_path_vias(board, drc, constraints)
    } else {
        0
    };

    if cfg.phase6.plane_islands && !cfg.phase6.skip_island_stitching {
        let start = Instant::now();
        for n in &board.nets {
            stitch_vias_added += crate::plane::stitch_orphan_islands(
                board,
                drc,
                constraints,
                n.id,
                cfg.allow_via_in_pad,
            );
        }
        p6_stats.plane_islands_stitched = stitch_vias_added;
        p6_stats.finalize_ms += start.elapsed().as_secs_f64() * 1000.0;
    }

    // Emit ONLY newly routed segments/vias (never duplicate preserved fixed copper into .ses!).
    let final_segs: Vec<SegmentIR> = drc.segs[fsc..].iter().filter_map(|s| s.clone()).collect();
    let final_vias: Vec<ViaIR> =
        deduplicate_vias(drc.vias[fvc..].iter().filter_map(|v| v.clone()).collect());
    if cfg.phase6.access == crate::phase6::AccessMode::Off {
        p6_stats.access_vias_used = 0;
    } else if p6_stats.access_vias_used == 0 {
        p6_stats.access_vias_used = count_access_vias(&final_vias, tap_ports);
    }
    let t_rep = t_rep_start.elapsed().as_secs_f64() * 1000.0;

    let t_drc_start = Instant::now();
    let (internal_drc_violations, mut estimated_thermal_risk) =
        super::metrics::reload_and_check(board, drc, &final_segs, &final_vias);
    let routed_count = committed.iter().filter(|c| c.is_some()).count();
    let mut pv = super::metrics::post_verify(super::metrics::PostVerifyArgs {
        board,
        grid,
        constraints,
        drc,
        final_segs: &final_segs,
        final_vias: &final_vias,
        diff_pair_results: &mut diff_pair_results,
        arm_warnings: &mut arm_warnings,
        routed_tasks: routed_count,
        total_tasks: tasks.len(),
        metal_batches,
        used_rayon,
    });
    if cfg.phase6.plane_islands {
        use crate::geometry::connectivity::{net_pad_components, NetPartition};
        let start = Instant::now();
        let mut starved = 0;
        for n in &board.nets {
            if !board.planes.iter().any(|p| p.net_id == n.id) {
                continue;
            }
            let map = crate::plane::Islands::build(board, drc, n.id);
            starved += map.starved;
            pv.open_components_final -=
                net_pad_components(board, drc, n.id).len().saturating_sub(1);
            pv.open_components_final += NetPartition::of_with_islands(board, drc, n.id, &map)
                .len()
                .saturating_sub(1);
        }
        estimated_thermal_risk =
            starved + crate::post::thermal_risk::split_risk(board, &final_segs);
        if starved > 0 {
            arm_warnings.push(format!("{starved} starved thermal sites"));
        }
        p6_stats.finalize_ms += start.elapsed().as_secs_f64() * 1000.0;
    }
    let t_drc = t_drc_start.elapsed().as_secs_f64() * 1000.0;

    let total_ms = t_arm_start.elapsed().as_secs_f64() * 1000.0 + t_grid;

    let constraint_report = ConstraintReport {
        active: constraints.active,
        stackup_source: board.stackup.source.clone(),
        fixed_segments_preserved: fsc,
        fixed_vias_preserved: fvc,
        tasks_skipped_already_connected: skipped_already_connected,
        strict_plane_foreign_segs: pv.strict_plane_foreign_segs,
        impedance_solutions: pv.verified_imp,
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
            routed_tasks: pv.routed_tasks,
            unrouted_tasks: pv.unrouted_tasks,
            open_components_final: pv.open_components_final,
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
            strict_plane_foreign_segs: pv.strict_plane_foreign_segs,
            constraint_violations: pv.constraint_violations,
            total_segs: final_segs.len(),
            total_vias: final_vias.len(),
            total_wirelength_mm: (pv.total_wirelength_nm / 1e6 * 1000.0).round() / 1000.0,
            internal_drc_violations,
            estimated_thermal_risk,
            portfolio_arms_run: 1,
            winning_arm: arm_name.to_string(),
            policy_provider: "heuristic".to_string(),
            policy_fallback: None,
            threads_used,
            backend_used: pv.backend_used,
            metal_batches,
            metal_ms: round2(metal_ms),
            window_opt_windows_tried,
            window_opt_accepted,
            window_opt_attempted,
            window_opt_rejects,
            window_opt_shove_diagnostics: wo_out.shove_diagnostics,
            window_opt_unique_blocking_vias: wo_out.unique_blocking_vias,
            window_opt_ms: round2(window_opt_ms),
            grid_ms: round2(t_grid),
            pathfinder_ms: round2(t_pf),
            repair_polish_ms: round2(t_rep),
            drc_ms: round2(t_drc),
            total_ms: round2(total_ms),
            phase6: p6_stats,
        },
        segments: final_segs,
        vias: final_vias,
        constraint_report,
    }
}
