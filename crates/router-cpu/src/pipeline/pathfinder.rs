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

pub(crate) type PfPaths = [Option<Vec<(usize, usize, usize)>>];
pub(crate) fn select_and_evict_overused(
    grid: &mut RoutingGrid,
    halo_sc: &mut HaloStampScratch,
    tasks: &[RouteTask],
    task_order: &[usize],
    pf_paths: &mut PfPaths,
    enable_crosstalk_halo: bool,
    crosstalk_weights: &[u16],
) -> Vec<usize> {
    use crate::pipeline::halos::path_is_overused_halo;
    use crate::pipeline::halos::remove_path_crosstalk;
    use crate::pipeline::halos::remove_path_occ_halo;
    use crate::pipeline::halos::update_history;
    use crate::types::profile_index;
    use crate::types::TaskGoal;
    let mut list = Vec::new();
    for &tid in task_order {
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
            list.push(tid);
        }
    }
    if list.is_empty() {
        return list;
    }
    update_history(grid);
    for &tid in &list {
        if let Some(old) = pf_paths[tid].take() {
            let pi = profile_index(grid, tasks[tid].net_id);
            remove_path_occ_halo(grid, halo_sc, pi, &old);
            if enable_crosstalk_halo {
                let w = crosstalk_weights.get(tid).copied().unwrap_or(1);
                remove_path_crosstalk(grid, &old, tasks[tid].net_id, tasks[tid].width_nm, w);
            }
        }
    }
    list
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
        let elapsed_pf = cfg.phase6.clock_s(t_pf_start);
        if (iter >= 2 && elapsed_pf > pf_budget_s) || (iter == 1 && elapsed_pf > pf_budget_s * 0.9)
        {
            break;
        }
        pf_iters = iter + 1;
        let to_reroute: Vec<usize> = if iter == 0 {
            task_order.clone()
        } else {
            let weights: Vec<u16> = if cfg.enable_crosstalk_halo {
                tasks
                    .iter()
                    .map(|t| net_crosstalk_weight(board, t, constraints))
                    .collect()
            } else {
                Vec::new()
            };
            let list = select_and_evict_overused(
                grid,
                halo_sc,
                tasks,
                &task_order,
                &mut pf_paths,
                cfg.enable_crosstalk_halo,
                &weights,
            );
            if list.is_empty() {
                break;
            }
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

        let slack_for = |is_plane: bool| {
            if is_plane && iter < 5 {
                3_000_000
            } else if is_plane {
                6_000_000
            } else {
                default_slack
            }
        };
        let use_batching =
            cfg.intra_pass_batching && (pool.is_some() || cfg.backend == BackendMode::Metal);
        if use_batching && to_reroute.len() >= 2 {
            // Split signal MST and PlaneDrop tasks so flexible PlaneDrops don't box out MST signals.
            let (mst_list, drop_list): (Vec<usize>, Vec<usize>) = to_reroute
                .iter()
                .copied()
                .partition(|&tid| !matches!(tasks[tid].goal, TaskGoal::PlaneDrop { .. }));

            for group in [&mst_list, &drop_list] {
                if group.is_empty() {
                    continue;
                }
                let batches = partition_independent_batches(tasks, group, default_slack, 64);
                for batch in batches {
                    // Estimate padded ROI tile volume for Metal crossover gate.
                    let (mut tile_w, mut tile_h, mut batch_tasks_m) = (1, 1, Vec::new());
                    let can_try_metal = metal_backend.is_some()
                        && cfg.backend != BackendMode::Cpu
                        && !constraints.active
                        && cfg.phase6.access == crate::phase6::AccessMode::Off;

                    let metal_paths: Option<Vec<Option<crate::types::GridPath>>> =
                        if can_try_metal && batch.len() >= 8 && default_slack < i64::MAX / 8 {
                            for &tid in &batch {
                                let t = &tasks[tid];
                                let is_plane = matches!(t.goal, TaskGoal::PlaneDrop { .. });
                                let slack = slack_for(is_plane);
                                let lo = |v: i64, origin: i64| {
                                    (((v.saturating_sub(slack) - origin) / grid.pitch_nm).max(0))
                                        as usize
                                };
                                let hi = |v: i64, lim: i64, origin: i64| {
                                    (((v.saturating_add(slack) - origin) / grid.pitch_nm + 1)
                                        .min(lim)) as usize
                                };
                                let gx0 = lo(t.bbox_nm.0, grid.origin_x_nm);
                                let gy0 = lo(t.bbox_nm.1, grid.origin_y_nm);
                                let gx1 = hi(t.bbox_nm.2, grid.width as i64 - 1, grid.origin_x_nm);
                                let gy1 = hi(t.bbox_nm.3, grid.height as i64 - 1, grid.origin_y_nm);
                                tile_w = tile_w.max(gx1 - gx0 + 1);
                                tile_h = tile_h.max(gy1 - gy0 + 1);
                                let ports = |pad: usize| {
                                    tap_ports[pad]
                                        .iter()
                                        .map(|p| (p.gx, p.gy, p.layer))
                                        .collect::<Vec<_>>()
                                };
                                let starts = ports(t.src_pad_id);
                                let (goals, drop_layer) = match t.goal {
                                    TaskGoal::Pad(dst) => (ports(dst), 0),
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
                            // Explicit-Metal arms must not bypass crossover gates.
                            let in_range = (cfg.metal_min_cells..=40_000_000).contains(&tile_cells);
                            let dispatch_metal = in_range
                                && match cfg.backend {
                                    BackendMode::Metal => batch.len() >= 8,
                                    BackendMode::Auto => batch.len() >= cfg.metal_min_batch,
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
                                        let slack = slack_for(is_plane);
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
                                    let slack = slack_for(is_plane);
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
                let bbox_slack = slack_for(is_plane);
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pipeline::halos::add_path_occ_halo;
    use crate::types::TaskGoal;

    #[test]
    fn pathfinder_updates_history_before_removing_contested_paths() {
        let (w, h, layers) = (5usize, 5usize, 1usize);
        let (plane, total) = (w * h, w * h * layers);
        let mut grid = RoutingGrid {
            width: w,
            height: h,
            layers,
            pitch_nm: 500_000,
            origin_x_nm: 0,
            origin_y_nm: 0,
            static_obs_bits: vec![0u64; total.div_ceil(64)],
            via_block_bits: vec![0u64; plane.div_ceil(64)],
            plane_net: vec![0u32; total],
            occ_count: vec![0u16; total],
            via_occ_count: vec![0u16; plane],
            hist_cost: vec![100u32; total],
            via_hist_cost: vec![100u32; plane],
            wire_halo_stamps: vec![vec![(0, 0)]],
            via_halo_stamps: vec![vec![(0, 0)]],
            class_to_profile: vec![0],
            net_to_profile: vec![0, 0],
            profile_pad_owner: vec![vec![0u32; total]],
            profile_via_owner: vec![vec![0u32; plane]],
            profile_wire_halo_stamps: vec![vec![(0, 0)]],
            profile_via_halo_stamps: vec![vec![(0, 0)]],
            pad_proximity_penalty: vec![0u16; total],
            smd_via_penalty: vec![0u16; plane],
            ref_plane_solid: vec![1u8; total],
            crosstalk_occ: vec![0u16; total],
            crosstalk: grid_core::CrosstalkField::new(w, h, layers),
        };
        let mk = |net_id: u32| RouteTask {
            id: (net_id - 1) as usize,
            net_id,
            class_id: 0,
            width_nm: 200_000,
            via_dia_nm: 600_000,
            via_drill_nm: 300_000,
            via_def_idx: 0,
            src_pad_id: 0,
            goal: TaskGoal::Pad(0),
            est_dist_nm: 0,
            bbox_nm: (0, 0, 0, 0),
        };
        let tasks = vec![mk(1), mk(2)];
        let mut pf_paths = vec![
            Some(vec![(1, 2, 0), (2, 2, 0), (3, 2, 0)]),
            Some(vec![(2, 1, 0), (2, 2, 0), (2, 3, 0)]),
        ];
        let mut halo_sc = HaloStampScratch::new(total, plane);
        for p in pf_paths.iter().flatten() {
            add_path_occ_halo(&mut grid, &mut halo_sc, 0, p);
        }
        let contested = grid.cell_idx(2, 2, 0);
        assert_eq!(grid.occ_count[contested], 2);
        let before = grid.hist_cost[contested];
        let list = select_and_evict_overused(
            &mut grid,
            &mut halo_sc,
            &tasks,
            &[0, 1],
            &mut pf_paths,
            false,
            &[],
        );
        assert_eq!(list, vec![0, 1]);
        assert!(grid.hist_cost[contested] > before);
        assert!(pf_paths.iter().all(|p| p.is_none()));
    }
}
