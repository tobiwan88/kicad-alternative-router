use super::FinalizeArgs;
use crate::diff_pair::DiffPairResult;
use crate::post::{
    eliminate_unnecessary_vias_2l, polish_via_in_pad_thermals, relocate_smd_via_in_pads,
    relocate_smd_via_in_pads_strict, stitch_small_outer_pours, StrictRelocateCtx,
};
use grid_core::{CompiledConstraints, CompiledLengthGroup, NetId};
use std::collections::HashSet;

pub(super) struct PrePolishOut {
    pub via_in_smd_pad_relocated: usize,
    pub stitch_vias_added: usize,
    pub vias_eliminated_2l: usize,
    pub vias_pruned_ml: usize,
}

pub(super) struct PostPolishOut {
    pub acute_angles_fixed: usize,
    pub length_match_results: Vec<crate::length_match::LengthMatchResult>,
    pub return_vias_added: usize,
}

pub(super) fn polish_pre_window(
    args: &mut FinalizeArgs<'_, '_>,
    fsc: usize,
    fvc: usize,
    exempt_diff_nets: &HashSet<NetId>,
) -> PrePolishOut {
    if args.cfg.dogbone_penalty > 0 {
        let _ = polish_via_in_pad_thermals(
            args.board,
            args.grid,
            args.drc,
            args.tasks,
            args.tap_ports,
            &mut args.committed,
            &mut args.seg_to_task,
            &mut args.via_owners,
            args.main_scratch,
            args.constraints,
            args.via_cost,
            args.cfg.dogbone_penalty,
            args.smd_via_pen_pf,
        );
    }

    let strict_smd = !args.cfg.allow_via_in_pad && args.cfg.phase6.strict_smd_relocate;
    let via_in_smd_pad_relocated = if strict_smd {
        let rctx = StrictRelocateCtx {
            board: args.board,
            grid: args.grid,
            tasks: args.tasks,
            tap_ports: args.tap_ports,
            constraints: args.constraints,
            cfg: args.cfg,
            via_cost: args.via_cost,
            plane_layer_mult: args.cfg.plane_layer_mult.max(4),
        };
        relocate_smd_via_in_pads_strict(
            &rctx,
            args.drc,
            &mut args.committed,
            &mut args.seg_to_task,
            &mut args.via_owners,
            args.main_scratch,
        )
    } else if !args.cfg.allow_via_in_pad {
        relocate_smd_via_in_pads(
            args.board,
            args.grid,
            args.drc,
            args.tasks,
            args.tap_ports,
            &mut args.committed,
            &mut args.seg_to_task,
            &mut args.via_owners,
            args.main_scratch,
            args.constraints,
            args.via_cost,
            args.cfg.plane_layer_mult.max(4),
        )
    } else {
        0
    };

    let stitch_vias_added = if args.cfg.phase6.plane_islands {
        0
    } else {
        stitch_small_outer_pours(
            args.board,
            args.grid,
            args.drc,
            args.constraints,
            strict_smd,
        )
    };

    let vias_eliminated_2l = if args.board.num_layers() == 2 {
        let single = eliminate_unnecessary_vias_2l(
            args.board,
            args.grid,
            args.drc,
            args.tasks,
            args.tap_ports,
            &mut args.committed,
            &mut args.seg_to_task,
            &mut args.via_owners,
            args.main_scratch,
            args.constraints,
            args.smd_via_pen_pf,
        );
        if args.cfg.phase6.layer_swap_2l {
            let mut protected = exempt_diff_nets.clone();
            protected.extend(
                args.constraints
                    .length_groups
                    .iter()
                    .flat_map(|g| g.net_ids.iter().copied()),
            );
            let swap_ctx = crate::post::Swap2lCtx {
                board: args.board,
                grid: args.grid,
                tap_ports: args.tap_ports,
                constraints: args.constraints,
                exempt_nets: &protected,
                smd_via_pen: args.smd_via_pen_pf,
                allow_via_in_pad: args.cfg.allow_via_in_pad,
            };
            single + crate::post::polish_2l_layer_swaps(&swap_ctx, args.drc, args.main_scratch)
        } else {
            single
        }
    } else {
        0
    };

    let vias_pruned_ml = if args.board.num_layers() >= 2 {
        super::super::route_norm::normalize_routes(args.drc, fsc, fvc);
        crate::polish::prune_short_hop_vias_ml(
            args.board,
            args.drc,
            args.constraints,
            exempt_diff_nets,
        )
    } else {
        0
    };

    PrePolishOut {
        via_in_smd_pad_relocated,
        stitch_vias_added,
        vias_eliminated_2l,
        vias_pruned_ml,
    }
}

pub(super) fn build_lm_groups(
    constraints: &CompiledConstraints,
    diff_pair_results: &[DiffPairResult],
) -> Vec<CompiledLengthGroup> {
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
    lm_groups
}

pub(super) fn polish_post_window(
    args: &mut FinalizeArgs<'_, '_>,
    fsc: usize,
    fvc: usize,
    exempt_diff_nets: &HashSet<NetId>,
    lm_groups: &[CompiledLengthGroup],
) -> PostPolishOut {
    let acute_angles_fixed =
        crate::polish::eliminate_acute_angles(args.board, args.drc, exempt_diff_nets);
    if args.cfg.phase6.spur_prune {
        args.p6_stats.spurs_pruned = crate::polish::prune_spurs(args.board, args.drc);
    }
    let length_match_results = if !lm_groups.is_empty() {
        crate::length_match::apply_length_matching_ps(
            args.board,
            args.drc,
            lm_groups,
            args.cfg.phase6.dru_hs,
            args.cfg.phase6.tuning_delay,
        )
    } else {
        Vec::new()
    };
    super::super::route_norm::normalize_routes(args.drc, fsc, fvc);
    let return_vias_added = if args.cfg.enable_return_vias {
        crate::polish::insert_return_path_vias(args.board, args.drc, args.constraints)
    } else {
        0
    };
    PostPolishOut {
        acute_angles_fixed,
        length_match_results,
        return_vias_added,
    }
}
