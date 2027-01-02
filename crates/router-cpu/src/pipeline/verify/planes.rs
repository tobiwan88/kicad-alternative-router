mod stitch;
use super::FinalizeArgs;
use crate::geometry::connectivity::{net_pad_components, NetPartition};
use crate::types::TapPort;
use grid_core::{SegmentIR, ViaIR};
use std::time::Instant;
use stitch::{stitch_islands, stitch_stage, StitchStage};

pub(super) fn count_access_vias(final_vias: &[ViaIR], tap_ports: &[Vec<TapPort>]) -> usize {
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

pub(super) fn finish_planes(
    args: &mut FinalizeArgs<'_, '_>,
    mut stitch_vias_added: usize,
) -> (usize, Vec<usize>) {
    let stitch = stitch_stage(&args.cfg.phase6);
    if stitch == Some(StitchStage::BeforeRepair) {
        stitch_vias_added = stitch_islands(args, stitch_vias_added);
    }

    let guard_mode = args.cfg.phase6.plane_guard_mode();
    if args.cfg.phase6.plane_reconnect && !args.cfg.phase6.skip_island_stitching {
        let pending = args
            .tasks
            .iter()
            .zip(&args.committed)
            .filter_map(|(task, route)| route.is_none().then_some(task.src_pad_id))
            .collect();
        args.p6_stats.plane_reconnects = crate::plane::reconnect_split_planes(
            &crate::plane::ReconnectCtx {
                board: args.board,
                cfg: args.cfg,
                constraints: args.constraints,
                via_cost: args.via_cost,
                mode: guard_mode,
            },
            args.drc,
            &pending,
        );
    }

    let mut recovered = if args.cfg.phase6.retry_unrouted {
        super::super::retry::Retry {
            board: args.board,
            cfg: args.cfg,
            constraints: args.constraints,
            via_cost: args.via_cost,
        }
        .run(args.drc, args.tasks, &mut args.p6_stats.unrouted_retries)
    } else {
        Vec::new()
    };

    if args.cfg.phase6.escape_repair || args.cfg.phase6.qfn_repair {
        let ctx = super::super::retry::route::LocalRouteCtx {
            board: args.board,
            cfg: args.cfg,
            constraints: args.constraints,
            via_cost: args.via_cost,
            main: Some((args.grid, args.tap_ports)),
        };
        recovered.extend(super::super::retry::escape_repair::run_escape_repair(
            &ctx,
            args.drc,
            args.tasks,
            &mut args.p6_stats.escape_repairs,
        ));
    }

    if stitch == Some(StitchStage::AfterRepair) {
        stitch_vias_added = stitch_islands(args, stitch_vias_added);
    }

    if args.cfg.phase6.thermal_bridge && !args.cfg.phase6.skip_island_stitching {
        args.p6_stats.thermal_bridges =
            crate::plane::bridge_isolated(args.board, args.drc, args.constraints, guard_mode);
    }

    if args.cfg.phase6.thermal_relief {
        args.p6_stats.relief_detours = crate::plane::repair(
            args.board,
            args.drc,
            args.constraints,
            guard_mode,
            &mut args.p6_stats.relief_rejections,
        );
    }

    if args.cfg.phase6.thermal_anchor && !args.cfg.phase6.skip_island_stitching {
        args.p6_stats.thermal_anchors = crate::plane::anchor_isolated(
            args.board,
            args.drc,
            args.constraints,
            guard_mode,
            args.cfg.phase6.trace_thermals.then_some((
                &mut args.p6_stats.anchor_rejections,
                &mut args.p6_stats.joint_rejections,
            )),
        );
        stitch_vias_added += args.p6_stats.thermal_anchors;
    }

    (stitch_vias_added, recovered)
}

pub(super) struct VerifyOut {
    pub internal_drc_violations: usize,
    pub estimated_thermal_risk: usize,
    pub pv: super::super::metrics::PostVerifyOut,
    pub drc_ms: f64,
}

pub(super) fn verify_output(
    args: &mut FinalizeArgs<'_, '_>,
    final_segs: &[SegmentIR],
    final_vias: &[ViaIR],
    recovered: &[usize],
    metal_batches: usize,
) -> VerifyOut {
    let t_drc_start = Instant::now();
    let (internal_drc_violations, mut estimated_thermal_risk) =
        super::super::metrics::reload_and_check(args.board, args.drc, final_segs, final_vias);
    let routed_count = args
        .committed
        .iter()
        .enumerate()
        .filter(|(i, c)| c.is_some() || recovered.contains(i))
        .count();
    let mut pv = super::super::metrics::post_verify(super::super::metrics::PostVerifyArgs {
        board: args.board,
        grid: args.grid,
        constraints: args.constraints,
        drc: args.drc,
        final_segs,
        final_vias,
        diff_pair_results: &mut args.diff_pair_results,
        arm_warnings: &mut args.arm_warnings,
        routed_tasks: routed_count,
        total_tasks: args.tasks.len(),
        metal_batches,
        used_rayon: args.used_rayon,
    });
    if args.cfg.phase6.plane_islands {
        let start = Instant::now();
        let mut starved = 0;
        for n in &args.board.nets {
            if !args.board.planes.iter().any(|p| p.net_id == n.id) {
                continue;
            }
            let map = crate::plane::Islands::build(args.board, args.drc, n.id);
            starved += map.starved_sites.len();
            pv.open_components_final -= net_pad_components(args.board, args.drc, n.id)
                .len()
                .saturating_sub(1);
            pv.open_components_final +=
                NetPartition::of_with_islands(args.board, args.drc, n.id, &map)
                    .len()
                    .saturating_sub(1);
        }
        estimated_thermal_risk =
            starved + crate::post::thermal_risk::split_risk(args.board, final_segs);
        if starved > 0 {
            args.arm_warnings
                .push(format!("{starved} starved thermal sites"));
        }
        args.p6_stats.finalize_ms += start.elapsed().as_secs_f64() * 1000.0;
    }
    VerifyOut {
        internal_drc_violations,
        estimated_thermal_risk,
        pv,
        drc_ms: t_drc_start.elapsed().as_secs_f64() * 1000.0,
    }
}
