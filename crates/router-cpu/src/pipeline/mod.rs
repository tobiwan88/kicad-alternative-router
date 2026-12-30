pub(crate) mod retry;
use crate::config::BackendMode;
use crate::config::RouteResult;
use crate::config::RouterConfig;
use crate::pipeline::halos::stamp_segment_halo;
use crate::pipeline::halos::stamp_via_halo;
use crate::tasks::build_fixed_connectivity;
use crate::tasks::build_tasks;
use crate::types::profile_index;
use crate::types::AStarScratch;
use crate::types::HaloStampScratch;
use crate::types::TapPort;
use crate::types::TaskGoal;
use drc_check::DrcEngine;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::NetId;
use grid_core::RoutingGrid;
use grid_core::SegmentIR;
use grid_core::ViaIR;
use policy_api::NetOrderMode;
use router_metal::MetalBackend;
use std::collections::HashMap;
use std::time::Instant;
pub(crate) mod dyn_stamp;
pub(crate) mod halos;
pub(crate) mod metrics;
pub(crate) mod pathfinder;
pub(crate) mod repair;
pub(crate) mod ripup;
pub(crate) mod route_norm;
pub(crate) mod sol;
pub(crate) mod verify;

#[allow(clippy::too_many_arguments)]
pub(crate) fn route_single_arm(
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
    base_p6_stats: crate::phase6::Phase6Stats,
) -> RouteResult {
    let t_arm_start = Instant::now();
    let mut drc = DrcEngine::new(board);
    let mut main_scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    let stamps = cfg.phase6.stamps();
    main_scratch.exact_stamps = stamps.radii;
    main_scratch.strict_boundary = stamps.boundary;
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
            "Metal whole-board PathFinder disabled because routing constraints are active; Metal local windows still available"
                .to_string(),
        );
    }
    let mut metal_backend = match cfg.backend {
        BackendMode::Cpu => None,
        BackendMode::Metal => MetalBackend::new().ok(),
        BackendMode::Auto => {
            if cfg.enable_window_opt || cfg.intra_pass_batching {
                MetalBackend::new().ok()
            } else {
                None
            }
        }
    };
    // Phase A.5: Coupled differential-pair routing (saved so Phase C can re-commit after `clear_routes`).
    let fixed_conn = build_fixed_connectivity(board);
    let (diff_pair_results, joined_dp_edges) = if !constraints.diff_pairs.is_empty() {
        crate::diff_pair::route_diff_pairs(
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
            NetOrderMode::LongFirst => (is_plane, 0u8, i64::MAX - t.est_dist_nm, t.net_id, t.id),
            NetOrderMode::CriticalFirst => (is_plane, prio, t.est_dist_nm, t.net_id, t.id),
        }
    });
    for (i, t) in tasks.iter_mut().enumerate() {
        t.id = i;
    }
    let smd_via_pen_pf: u32 = if cfg.allow_via_in_pad { 0 } else { 750 };
    if cfg.phase6.reserve_cost > 0 {
        crate::escape::reserve_sites(&mut grid, tap_ports, cfg.phase6.reserve_cost);
    }
    let pf = pathfinder::run_phase_b(pathfinder::PhaseBArgs {
        board,
        grid: &mut grid,
        halo_sc: &mut halo_sc,
        main_scratch: &mut main_scratch,
        tasks: &tasks,
        tap_ports,
        cfg,
        constraints,
        pool,
        via_cost,
        metal_backend: &mut metal_backend,
    });
    let mut p6_stats = base_p6_stats;
    let repaired = repair::run_phase_c(repair::RepairArgs {
        board,
        grid: &mut grid,
        drc: &mut drc,
        tasks: &mut tasks,
        tap_ports,
        cfg,
        constraints,
        main_scratch: &mut main_scratch,
        pf_paths: &pf.pf_paths,
        dp_segs,
        dp_vias,
        via_cost,
        p6_stats: &mut p6_stats,
    });
    let window_ranker: Box<dyn policy_api::WindowRanker> = match &cfg.window_ranker_url {
        Some(url) => Box::new(policy_api::SidecarWindowRanker::new(url.clone(), 800)),
        None => Box::new(policy_api::HeuristicWindowRanker),
    };
    verify::finalize_route(verify::FinalizeArgs {
        board,
        grid: &grid,
        drc: &mut drc,
        tasks: &tasks,
        tap_ports,
        cfg,
        constraints,
        main_scratch: &mut main_scratch,
        committed: repaired.committed,
        seg_to_task: repaired.seg_to_task,
        via_owners: repaired.via_owners,
        repair_rounds_used: repaired.repair_rounds_used,
        t_rep_start: repaired.t_rep_start,
        diff_pair_results,
        arm_warnings,
        arm_name,
        plane_drop_count,
        mst_count,
        skipped_already_connected,
        pf_iters: pf.pf_iters,
        t_pf: pf.t_pf,
        metal_batches: pf.metal_batches,
        metal_ms: pf.metal_ms,
        used_rayon: pf.used_rayon,
        t_arm_start,
        t_grid,
        threads_used,
        via_cost,
        smd_via_pen_pf,
        metal_backend: metal_backend.as_mut(),
        window_ranker: &*window_ranker,
        p6_stats,
    })
}
