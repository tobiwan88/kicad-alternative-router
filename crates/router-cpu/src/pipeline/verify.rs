use super::sol::sol_copper_matches;
use crate::config::RouteResult;
use crate::config::RouterConfig;
use crate::types::AStarScratch;
use crate::types::CommittedTask;
use crate::types::RouteTask;
use crate::types::TapPort;
use drc_check::DrcEngine;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::RoutingGrid;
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
    } = args;
    use crate::config::round2;
    use crate::config::ConstraintReport;
    use crate::config::RouteMetrics;
    use crate::config::RouteResult;
    use crate::geometry::deduplicate_vias;
    use crate::geometry::final_connectivity_rescue;
    use crate::post::compute_thermal_and_split_risk;
    use crate::post::eliminate_unnecessary_vias_2l;
    use crate::post::polish_via_in_pad_thermals;
    use crate::post::relocate_smd_via_in_pads;
    use crate::post::stitch_small_outer_pours;
    use grid_core::CompiledLengthGroup;

    use grid_core::NetId;
    use grid_core::SegmentIR;
    use grid_core::ViaIR;
    use std::collections::HashMap;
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
    let stitch_vias_added = stitch_small_outer_pours(board, grid, drc, constraints);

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

    let exempt_diff_nets: HashSet<NetId> = constraints
        .diff_pairs
        .iter()
        .flat_map(|dp| [dp.pos_net, dp.neg_net])
        .collect();
    let vias_pruned_ml = if board.num_layers() >= 3 {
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
    let fsc = drc.fixed_seg_count;
    let fvc = drc.fixed_via_count;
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
    let (window_opt_windows_tried, window_opt_accepted, window_opt_ms) = if cfg.enable_window_opt {
        let t_wo = Instant::now();
        let wo_config = crate::window_opt::WindowOptConfig {
            max_windows: if tasks.len() >= 400 { 24 } else { 12 },
            max_elapsed_ms: if tasks.len() >= 400 { 5000 } else { 1800 },
            allow_via_in_pad: cfg.allow_via_in_pad,
        };
        let wo_stats = crate::window_opt::run_window_optimizer(
            board,
            grid,
            drc,
            tap_ports,
            constraints,
            metal_backend,
            &wo_config,
            &cfg.focus_windows,
            window_ranker,
        );
        metal_batches += wo_stats.metal_batches;
        metal_ms += wo_stats.metal_ms;
        (
            wo_stats.windows_scanned,
            wo_stats.windows_accepted,
            t_wo.elapsed().as_secs_f64() * 1000.0,
        )
    } else {
        (0, 0, 0.0)
    };
    let acute_angles_fixed = crate::polish::eliminate_acute_angles(board, drc, &exempt_diff_nets);
    let length_match_results = if !lm_groups.is_empty() {
        crate::length_match::apply_length_matching(board, drc, &lm_groups)
    } else {
        Vec::new()
    };
    super::route_norm::normalize_routes(drc, fsc, fvc);
    let return_vias_added = if cfg.enable_return_vias {
        crate::polish::insert_return_path_vias(board, drc, constraints)
    } else {
        0
    };

    // Emit ONLY newly routed segments/vias (never duplicate preserved fixed copper into .ses!).
    let final_segs: Vec<SegmentIR> = drc.segs[fsc..].iter().filter_map(|s| s.clone()).collect();
    let final_vias: Vec<ViaIR> =
        deduplicate_vias(drc.vias[fvc..].iter().filter_map(|v| v.clone()).collect());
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
            constraints
                .strict_no_foreign
                .get(s.layer_idx)
                .copied()
                .unwrap_or(false)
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
        *seg_len_by_net_layer
            .entry((s.net_id, s.layer_idx))
            .or_insert(0.0) += l;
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
                        (p.layer_mask & (1u64 << l)) != 0
                            && constraints.is_layer_allowed(s.net_id, l)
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
    for (dp_spec, dp_res) in constraints
        .diff_pairs
        .iter()
        .zip(diff_pair_results.iter_mut())
    {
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
                        || (sol
                            .name
                            .to_ascii_lowercase()
                            .contains(&sp.name.to_ascii_lowercase()))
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
            window_opt_windows_tried,
            window_opt_accepted,
            window_opt_ms: round2(window_opt_ms),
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
