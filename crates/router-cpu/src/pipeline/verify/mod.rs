mod planes;
mod polish;

use crate::config::{round2, ConstraintReport, RouteMetrics, RouteResult, RouterConfig};
use crate::geometry::{deduplicate_vias, final_connectivity_rescue};
use crate::phase6::Phase6Stats;
use crate::types::{AStarScratch, CommittedTask, RouteTask, TapPort};
use drc_check::DrcEngine;
use grid_core::{BoardIR, CompiledConstraints, NetId, RoutingGrid, SegmentIR, ViaIR};
use policy_api::WindowRanker;
use router_metal::MetalBackend;
use std::collections::HashSet;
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

pub(super) fn finalize_route(mut args: FinalizeArgs<'_, '_>) -> RouteResult {
    let (fsc, fvc) = (args.drc.fixed_seg_count, args.drc.fixed_via_count);
    let exempt_diff_nets: HashSet<NetId> = args
        .constraints
        .diff_pairs
        .iter()
        .flat_map(|dp| [dp.pos_net, dp.neg_net])
        .collect();
    let pre = polish::polish_pre_window(&mut args, fsc, fvc, &exempt_diff_nets);
    let lm_groups = polish::build_lm_groups(args.constraints, &args.diff_pair_results);

    super::route_norm::normalize_routes(args.drc, fsc, fvc);
    let strict_smd = !args.cfg.allow_via_in_pad && args.cfg.phase6.strict_smd_relocate;
    let _rescue_bridges = final_connectivity_rescue(
        args.board,
        args.grid,
        args.drc,
        args.tap_ports,
        args.constraints,
        args.via_cost,
        args.main_scratch,
        strict_smd,
    );
    let wo_out = super::metrics::run_window_opt(super::metrics::WindowOptArgs {
        board: args.board,
        grid: args.grid,
        drc: args.drc,
        tap_ports: args.tap_ports,
        constraints: args.constraints,
        cfg: args.cfg,
        metal_backend: args.metal_backend.take(),
        task_count: args.tasks.len(),
        window_ranker: args.window_ranker,
    });
    let metal_batches = args.metal_batches + wo_out.metal_batches;
    let metal_ms = args.metal_ms + wo_out.metal_ms;
    let post = polish::polish_post_window(&mut args, fsc, fvc, &exempt_diff_nets, &lm_groups);
    let (stitch_vias_added, recovered) = planes::finish_planes(&mut args, pre.stitch_vias_added);

    // Emit ONLY newly routed segments/vias (never duplicate preserved fixed copper into .ses!).
    let final_segs: Vec<SegmentIR> = args.drc.segs[fsc..]
        .iter()
        .filter_map(|s| s.clone())
        .collect();
    let final_vias: Vec<ViaIR> = deduplicate_vias(
        args.drc.vias[fvc..]
            .iter()
            .filter_map(|v| v.clone())
            .collect(),
    );
    if args.cfg.phase6.access == crate::phase6::AccessMode::Off {
        args.p6_stats.access_vias_used = 0;
    } else if args.p6_stats.access_vias_used == 0 {
        args.p6_stats.access_vias_used = planes::count_access_vias(&final_vias, args.tap_ports);
    }
    let t_rep = args.t_rep_start.elapsed().as_secs_f64() * 1000.0;
    let verified = planes::verify_output(
        &mut args,
        &final_segs,
        &final_vias,
        &recovered,
        metal_batches,
    );
    let pv = verified.pv;
    let t_drc = verified.drc_ms;
    let internal_drc_violations = verified.internal_drc_violations;
    let estimated_thermal_risk = verified.estimated_thermal_risk;
    let total_ms = args.t_arm_start.elapsed().as_secs_f64() * 1000.0 + args.t_grid;
    let constraint_report = ConstraintReport {
        active: args.constraints.active,
        stackup_source: args.board.stackup.source.clone(),
        fixed_segments_preserved: fsc,
        fixed_vias_preserved: fvc,
        tasks_skipped_already_connected: args.skipped_already_connected,
        strict_plane_foreign_segs: pv.strict_plane_foreign_segs,
        impedance_solutions: pv.verified_imp,
        diff_pairs: args.diff_pair_results,
        length_match_groups: post.length_match_results,
        warnings: args.arm_warnings,
    };

    RouteResult {
        metrics: RouteMetrics {
            grid_width: args.grid.width,
            grid_height: args.grid.height,
            grid_layers: args.grid.layers,
            grid_pitch_nm: args.grid.pitch_nm,
            grid_cells: args.grid.total_cells(),
            total_tasks: args.tasks.len(),
            plane_drop_tasks: args.plane_drop_count,
            mst_tasks: args.mst_count,
            routed_tasks: pv.routed_tasks,
            unrouted_tasks: pv.unrouted_tasks,
            open_components_final: pv.open_components_final,
            pathfinder_iterations: args.pf_iters,
            repair_rounds: args.repair_rounds_used,
            stitch_vias_added,
            vias_eliminated_2l: pre.vias_eliminated_2l,
            acute_angles_fixed: post.acute_angles_fixed,
            vias_pruned_ml: pre.vias_pruned_ml,
            return_vias_added: post.return_vias_added,
            via_in_smd_pad_relocated: pre.via_in_smd_pad_relocated,
            fixed_segments_preserved: fsc,
            fixed_vias_preserved: fvc,
            tasks_skipped_already_connected: args.skipped_already_connected,
            strict_plane_foreign_segs: pv.strict_plane_foreign_segs,
            constraint_violations: pv.constraint_violations,
            total_segs: final_segs.len(),
            total_vias: final_vias.len(),
            total_wirelength_mm: (pv.total_wirelength_nm / 1e6 * 1000.0).round() / 1000.0,
            internal_drc_violations,
            estimated_thermal_risk,
            portfolio_arms_run: 1,
            winning_arm: args.arm_name.to_string(),
            policy_provider: "heuristic".to_string(),
            policy_fallback: None,
            threads_used: args.threads_used,
            backend_used: pv.backend_used,
            metal_batches,
            metal_ms: round2(metal_ms),
            window_opt_windows_tried: wo_out.windows_tried,
            window_opt_accepted: wo_out.accepted,
            window_opt_attempted: wo_out.window_opt_attempted,
            window_opt_rejects: wo_out.rejects,
            window_opt_shove_diagnostics: wo_out.shove_diagnostics,
            window_opt_unique_blocking_vias: wo_out.unique_blocking_vias,
            window_opt_ms: round2(wo_out.ms),
            grid_ms: round2(args.t_grid),
            pathfinder_ms: round2(args.t_pf),
            repair_polish_ms: round2(t_rep),
            drc_ms: round2(t_drc),
            total_ms: round2(total_ms),
            phase6: args.p6_stats,
        },
        segments: final_segs,
        vias: final_vias,
        constraint_report,
    }
}
