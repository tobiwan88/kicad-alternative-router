use crate::config::RouterConfig;
use crate::types::AStarScratch;
use crate::types::HaloStampScratch;
use crate::types::RouteTask;
use crate::types::TapPort;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::RoutingGrid;
use router_metal::MetalBackend;
pub(crate) struct PhaseBArgs<'a> {
    pub(crate) board: &'a BoardIR,
    pub(crate) grid: &'a mut RoutingGrid,
    pub(crate) halo_sc: &'a mut HaloStampScratch,
    pub(crate) main_scratch: &'a mut AStarScratch,
    pub(crate) tasks: &'a [RouteTask],
    pub(crate) tap_ports: &'a [Vec<TapPort>],
    pub(crate) cfg: &'a RouterConfig,
    pub(crate) constraints: &'a CompiledConstraints,
    pub(crate) pool: Option<&'a rayon::ThreadPool>,
    pub(crate) via_cost: u32,
    pub(crate) metal_backend: &'a mut Option<MetalBackend>,
}

pub(crate) struct PhaseBOut {
    pub(crate) pf_paths: Vec<Option<Vec<(usize, usize, usize)>>>,
    pub(crate) pf_iters: usize,
    pub(crate) t_pf: f64,
    pub(crate) metal_batches: usize,
    pub(crate) metal_ms: f64,
    pub(crate) used_rayon: bool,
}

pub(crate) fn run_phase_b(args: PhaseBArgs<'_>) -> PhaseBOut {
    let PhaseBArgs {
        board,
        grid,
        halo_sc,
        main_scratch,
        tasks,
        tap_ports,
        cfg,
        constraints,
        pool,
        via_cost,
        metal_backend,
    } = args;
    let mut metal_batches = 0usize;
    let mut metal_ms = 0.0f64;
    let mut used_rayon = false;
    use crate::config::BackendMode;
    use crate::pipeline::halos::add_path_crosstalk;
    use crate::pipeline::halos::add_path_occ_halo;
    use crate::pipeline::halos::path_is_overused_halo;
    use crate::pipeline::halos::remove_path_crosstalk;
    use crate::pipeline::halos::remove_path_occ_halo;
    use crate::pipeline::halos::update_history;
    use crate::portfolio::partition_independent_batches;
    use crate::search::astar_pathfinder;
    use crate::search::net_crosstalk_weight;
    use crate::types::profile_index;
    use crate::types::with_tls_scratch;
    use crate::types::TaskGoal;
    use rayon::prelude::*;
    use router_metal::BatchFieldTask;
    use std::time::Instant;
    // Phase B: Negotiated Congestion (PathFinder).
    // Default inside each arm is immediate-commit sequential (matches M1's fast convergence);
    // intra-pass batching is enabled only when Metal is requested or explicitly turned on.
    let t_pf_start = Instant::now();
    let pf_budget_s = (18.0 + (tasks.len() as f64 / 200.0) * 5.0).clamp(18.0, 50.0);
    let mut pf_paths: Vec<Option<Vec<(usize, usize, usize)>>> = vec![None; tasks.len()];
    let mut pf_iters = 0usize;
    let task_order: Vec<usize> = (0..tasks.len()).collect();

    let mut pres_fac = cfg.present_start;
    let mut best_overused = usize::MAX;
    let mut stagnant = 0usize;
    let total_cells = grid.total_cells();
    let plane_cells = grid.width * grid.height;
    let smd_via_pen_pf: u32 = if cfg.allow_via_in_pad { 0 } else { 750 };
    for iter in 0..cfg.max_iterations {
        let elapsed_pf = t_pf_start.elapsed().as_secs_f64();
        if (iter >= 2 && elapsed_pf > pf_budget_s) || (iter == 1 && elapsed_pf > pf_budget_s * 0.9)
        {
            break;
        }
        pf_iters = iter + 1;
        let to_reroute: Vec<usize> = if iter == 0 {
            task_order.clone()
        } else {
            let mut list = Vec::new();
            for &tid in &task_order {
                let needs = match &pf_paths[tid] {
                    None => true,
                    Some(path) => path_is_overused_halo(
                        grid,
                        halo_sc,
                        profile_index(grid, tasks[tid].net_id),
                        path,
                        matches!(tasks[tid].goal, TaskGoal::PlaneDrop { .. }),
                    ),
                };
                if needs {
                    if let Some(old) = pf_paths[tid].take() {
                        let pi = profile_index(grid, tasks[tid].net_id);
                        remove_path_occ_halo(grid, halo_sc, pi, &old);
                        if cfg.enable_crosstalk_halo {
                            let w = net_crosstalk_weight(board, &tasks[tid], constraints);
                            remove_path_crosstalk(
                                grid,
                                &old,
                                tasks[tid].net_id,
                                tasks[tid].width_nm,
                                w,
                            );
                        }
                    }
                    list.push(tid);
                }
            }
            if list.is_empty() {
                break;
            }
            update_history(grid);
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

        let use_batching =
            cfg.intra_pass_batching && (pool.is_some() || cfg.backend == BackendMode::Metal);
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
                let batches = partition_independent_batches(tasks, group, default_slack, 64);
                for batch in batches {
                    // Estimate padded ROI tile volume for Metal crossover gate.
                    let mut tile_w = 1usize;
                    let mut tile_h = 1usize;
                    let mut batch_tasks_m: Vec<BatchFieldTask> = Vec::new();
                    let can_try_metal = metal_backend.is_some()
                        && cfg.backend != BackendMode::Cpu
                        && !constraints.active;

                    let metal_paths: Option<Vec<Option<crate::types::GridPath>>> =
                        if can_try_metal && batch.len() >= 8 && default_slack < i64::MAX / 8 {
                            for &tid in &batch {
                                let t = &tasks[tid];
                                let is_plane = matches!(t.goal, TaskGoal::PlaneDrop { .. });
                                let slack = if is_plane {
                                    if iter < 5 {
                                        3_000_000
                                    } else {
                                        6_000_000
                                    }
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
                                .min(grid.width as i64 - 1))
                                    as usize;
                                let gy1 = (((t.bbox_nm.3.saturating_add(slack) - grid.origin_y_nm)
                                    / grid.pitch_nm
                                    + 1)
                                .min(grid.height as i64 - 1))
                                    as usize;
                                tile_w = tile_w.max(gx1 - gx0 + 1);
                                tile_h = tile_h.max(gy1 - gy0 + 1);
                                let starts: Vec<_> = tap_ports[t.src_pad_id]
                                    .iter()
                                    .map(|p| (p.gx, p.gy, p.layer))
                                    .collect();
                                let (goals, drop_layer) = match t.goal {
                                    TaskGoal::Pad(dst) => (
                                        tap_ports[dst]
                                            .iter()
                                            .map(|p| (p.gx, p.gy, p.layer))
                                            .collect(),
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
                                    grid,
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

                    let mut results: Vec<(usize, Option<crate::types::GridPath>)> =
                        if let Some(mpaths) = metal_paths {
                            batch.iter().copied().zip(mpaths).collect()
                        } else if let (Some(p), true) = (pool, batch.len() >= 4) {
                            used_rayon = true;
                            p.install(|| {
                                batch
                                    .par_iter()
                                    .map(|&tid| {
                                        let task = &tasks[tid];
                                        let is_plane =
                                            matches!(task.goal, TaskGoal::PlaneDrop { .. });
                                        let slack = if is_plane {
                                            if iter < 5 {
                                                3_000_000
                                            } else {
                                                6_000_000
                                            }
                                        } else {
                                            default_slack
                                        };
                                        let path =
                                            with_tls_scratch(total_cells, plane_cells, |sc| {
                                                astar_pathfinder(
                                                    board,
                                                    grid,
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
                                            });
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
                                        if iter < 5 {
                                            3_000_000
                                        } else {
                                            6_000_000
                                        }
                                    } else {
                                        default_slack
                                    };
                                    let path = astar_pathfinder(
                                        board,
                                        grid,
                                        task,
                                        tap_ports,
                                        main_scratch,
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
                            let pi = profile_index(grid, tasks[tid].net_id);
                            add_path_occ_halo(grid, halo_sc, pi, &path);
                            if cfg.enable_crosstalk_halo {
                                let w = net_crosstalk_weight(board, &tasks[tid], constraints);
                                add_path_crosstalk(
                                    grid,
                                    &path,
                                    tasks[tid].net_id,
                                    tasks[tid].width_nm,
                                    w,
                                );
                            }
                            if path_is_overused_halo(grid, halo_sc, pi, &path, is_plane) {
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
                    if iter < 5 {
                        3_000_000i64
                    } else {
                        6_000_000i64
                    }
                } else {
                    default_slack
                };
                if let Some(path) = astar_pathfinder(
                    board,
                    grid,
                    task,
                    tap_ports,
                    main_scratch,
                    constraints,
                    pres_fac,
                    via_cost,
                    cfg.plane_layer_mult,
                    bbox_slack,
                    0,
                    smd_via_pen_pf,
                    cfg.enable_crosstalk_halo,
                ) {
                    let pi = profile_index(grid, tasks[tid].net_id);
                    add_path_occ_halo(grid, halo_sc, pi, &path);
                    if cfg.enable_crosstalk_halo {
                        let w = net_crosstalk_weight(board, &tasks[tid], constraints);
                        add_path_crosstalk(grid, &path, tasks[tid].net_id, tasks[tid].width_nm, w);
                    }
                    if path_is_overused_halo(grid, halo_sc, pi, &path, is_plane) {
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
    PhaseBOut {
        pf_paths,
        pf_iters,
        t_pf,
        metal_batches,
        metal_ms,
        used_rayon,
    }
}
