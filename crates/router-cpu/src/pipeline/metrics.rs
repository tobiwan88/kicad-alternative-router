use super::sol::sol_copper_matches;
use crate::config::RouterConfig;
use crate::diff_pair::DiffPairResult;
use crate::geometry::connectivity::net_pad_components;
use crate::post::compute_thermal_and_split_risk;
use crate::types::TapPort;
use drc_check::DrcEngine;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::ImpedanceSolution;
use grid_core::NetId;
use grid_core::RoutingGrid;
use grid_core::SegmentIR;
use grid_core::ViaIR;
use policy_api::WindowRanker;
use router_metal::MetalBackend;
use std::collections::BTreeMap;
use std::collections::HashMap;
use std::time::Instant;

pub(crate) struct PostVerifyArgs<'a, 'd> {
    pub(crate) board: &'a BoardIR,
    pub(crate) grid: &'a RoutingGrid,
    pub(crate) constraints: &'a CompiledConstraints,
    pub(crate) drc: &'a DrcEngine<'d>,
    pub(crate) final_segs: &'a [SegmentIR],
    pub(crate) final_vias: &'a [ViaIR],
    pub(crate) diff_pair_results: &'a mut [DiffPairResult],
    pub(crate) arm_warnings: &'a mut Vec<String>,
    pub(crate) routed_tasks: usize,
    pub(crate) total_tasks: usize,
    pub(crate) metal_batches: usize,
    pub(crate) used_rayon: bool,
}

pub(crate) struct PostVerifyOut {
    pub(crate) constraint_violations: usize,
    pub(crate) open_components_final: usize,
    pub(crate) strict_plane_foreign_segs: usize,
    pub(crate) verified_imp: Vec<ImpedanceSolution>,
    pub(crate) routed_tasks: usize,
    pub(crate) unrouted_tasks: usize,
    pub(crate) total_wirelength_nm: f64,
    pub(crate) backend_used: String,
}

pub(crate) struct WindowOptArgs<'a, 'd> {
    pub(crate) board: &'a BoardIR,
    pub(crate) grid: &'a RoutingGrid,
    pub(crate) drc: &'a mut DrcEngine<'d>,
    pub(crate) tap_ports: &'a [Vec<TapPort>],
    pub(crate) constraints: &'a CompiledConstraints,
    pub(crate) cfg: &'a RouterConfig,
    pub(crate) metal_backend: Option<&'a mut MetalBackend>,
    pub(crate) task_count: usize,
    pub(crate) window_ranker: &'a dyn WindowRanker,
}

pub(crate) struct WindowOptOut {
    pub(crate) windows_tried: usize,
    pub(crate) window_opt_attempted: usize,
    pub(crate) accepted: usize,
    pub(crate) shove_diagnostics: BTreeMap<String, usize>,
    pub(crate) unique_blocking_vias: usize,
    pub(crate) rejects: BTreeMap<String, usize>,
    pub(crate) ms: f64,
    pub(crate) metal_batches: usize,
    pub(crate) metal_ms: f64,
}

/// Reload only final routed copper into `drc`, then DRC-check it.
/// Returns (violation count, estimated thermal risk).
pub(crate) fn reload_and_check(
    board: &BoardIR,
    drc: &mut DrcEngine<'_>,
    final_segs: &[SegmentIR],
    final_vias: &[ViaIR],
) -> (usize, usize) {
    drc.clear_routes();
    for s in final_segs {
        drc.add_segment(s.clone());
    }
    for v in final_vias {
        drc.add_via(v.clone());
    }
    let violations = drc.check_all();
    let thermal = compute_thermal_and_split_risk(board, final_segs, final_vias);
    (violations.len(), thermal)
}

pub(crate) fn run_window_opt(args: WindowOptArgs<'_, '_>) -> WindowOptOut {
    let WindowOptArgs {
        board,
        grid,
        drc,
        tap_ports,
        constraints,
        cfg,
        metal_backend,
        task_count,
        window_ranker,
    } = args;
    if !cfg.enable_window_opt {
        return WindowOptOut {
            windows_tried: 0,
            window_opt_attempted: 0,
            accepted: 0,
            shove_diagnostics: BTreeMap::new(),
            unique_blocking_vias: 0,
            rejects: BTreeMap::new(),
            ms: 0.0,
            metal_batches: 0,
            metal_ms: 0.0,
        };
    }
    let t_wo = Instant::now();
    let wo_config = crate::window_opt::WindowOptConfig {
        exact_stamps: cfg.phase6.exact_stamps,
        stamp_parts: cfg.phase6.stamp_parts,
        alternate_bend: cfg.phase6.alternate_bend,
        window_pin_vias: cfg.phase6.window_pin_vias,
        window_guard_pairs: cfg.phase6.window_guard_pairs,
        window_soft_cross: cfg.phase6.window_soft_cross,
        window_merge_chains: cfg.phase6.window_merge_chains,
        window_net_evict: cfg.phase6.window_net_evict,
        window_fine_pitch: cfg.phase6.window_fine_pitch,
        plane_contacted_only: cfg.phase6.plane_contacted_only,
        window_v2: cfg.phase6.window_v2,
        max_windows: if task_count >= 400 { 24 } else { 12 },
        max_elapsed_ms: if task_count >= 400 {
            5000
        } else if cfg.phase6.window_fine_pitch {
            3600
        } else {
            1800
        },
        allow_via_in_pad: cfg.allow_via_in_pad,
        forbid_new_smd_vip: !cfg.allow_via_in_pad && cfg.phase6.strict_smd_relocate,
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
    WindowOptOut {
        windows_tried: wo_stats.windows_scanned,
        window_opt_attempted: wo_stats.windows_attempted,
        accepted: wo_stats.windows_accepted,
        unique_blocking_vias: wo_stats.unique_blocking_vias(),
        rejects: wo_stats.rejects.to_map(),
        shove_diagnostics: wo_stats.shove_diagnostics,
        ms: t_wo.elapsed().as_secs_f64() * 1000.0,
        metal_batches: wo_stats.metal_batches,
        metal_ms: wo_stats.metal_ms,
    }
}

fn is_pad_escape(
    board: &BoardIR,
    constraints: &CompiledConstraints,
    s: &SegmentIR,
    escape_r: f64,
) -> bool {
    if board
        .rules
        .dru_disallowed_layers
        .contains(&(s.net_id, s.layer_idx))
    {
        return false;
    }
    board.net(s.net_id).pad_ids.iter().any(|&pid| {
        let p = &board.pads[pid];
        let pad_has_allowed = (0..board.num_layers()).any(|l| {
            (p.layer_mask & (1u64 << l)) != 0 && constraints.is_layer_allowed(s.net_id, l)
        });
        !pad_has_allowed
            && (p.layer_mask & (1u64 << s.layer_idx)) != 0
            && ((s.ax_nm - p.x_nm) as f64).hypot((s.ay_nm - p.y_nm) as f64) <= escape_r
            && ((s.bx_nm - p.x_nm) as f64).hypot((s.by_nm - p.y_nm) as f64) <= escape_r
    })
}

pub(crate) fn post_verify(args: PostVerifyArgs<'_, '_>) -> PostVerifyOut {
    let PostVerifyArgs {
        board,
        grid,
        constraints,
        drc,
        final_segs,
        final_vias,
        diff_pair_results,
        arm_warnings,
        routed_tasks,
        total_tasks,
        metal_batches,
        used_rayon,
    } = args;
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
    // True final connectivity: caller reloaded `drc` with final copper first,
    // so rescue + window-opt + polish changes are reflected.
    let open_components_final: usize = board
        .nets
        .iter()
        .map(|n| net_pad_components(board, drc, n.id).len().saturating_sub(1))
        .sum();
    let mut constraint_violations = 0usize;
    let mut seg_len_by_net: HashMap<NetId, f64> = HashMap::new();
    let mut via_count_by_net: HashMap<NetId, usize> = HashMap::new();
    for s in final_segs {
        let l = ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64);
        *seg_len_by_net.entry(s.net_id).or_insert(0.0) += l;
    }
    for v in final_vias {
        *via_count_by_net.entry(v.net_id).or_insert(0) += 1;
    }
    if constraints.active {
        let escape_r = (grid.pitch_nm * 2 + 100_000) as f64;
        let disallowed_segs = final_segs
            .iter()
            .filter(|s| {
                !constraints.is_layer_allowed(s.net_id, s.layer_idx)
                    && !is_pad_escape(board, constraints, s, escape_r)
            })
            .count();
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
                sol_copper_matches(sol, li, final_segs, &board.fixed_segments);
            if has_matching_layer_copper {
                sol.verified = true;
                sol.status = "verified".to_string();
            } else {
                sol.verified = false;
                sol.status = "layer_or_width_mismatch".to_string();
            }
        }
    }
    let backend_used = if metal_batches > 0 && used_rayon {
        "hybrid_metal+rayon".to_string()
    } else if metal_batches > 0 {
        "metal".to_string()
    } else if used_rayon {
        "cpu_rayon".to_string()
    } else {
        "cpu_st".to_string()
    };
    PostVerifyOut {
        constraint_violations,
        open_components_final,
        strict_plane_foreign_segs,
        verified_imp,
        routed_tasks,
        unrouted_tasks: total_tasks - routed_tasks,
        total_wirelength_nm: final_segs
            .iter()
            .map(|s| ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64))
            .sum(),
        backend_used,
    }
}
