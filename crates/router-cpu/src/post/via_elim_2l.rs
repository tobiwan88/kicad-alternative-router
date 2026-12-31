type ViaElimBest = (
    usize,
    f64,
    Vec<SegmentIR>,
    Vec<ViaIR>,
    crate::types::GridPath,
);

use crate::geometry::commit_geometry;
use crate::geometry::connectivity::{ContactMode, NetPartition};
use crate::geometry::record_owner;
use crate::geometry::remove_task_copper;
use crate::pipeline::ripup::route_task_drc_clean;
use crate::pipeline::ripup::stamp_committed_into_dyn;
use crate::types::AStarScratch;
use crate::types::CommittedTask;
use crate::types::RouteTask;
use crate::types::TapPort;
use drc_check::DrcEngine;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::RoutingGrid;
use grid_core::SegmentIR;
use grid_core::ViaIR;
use std::cmp::Reverse;

const VIA_ELIM_SLACK_NM: i64 = 6_000_000;
const MAX_SWEEPS: usize = 2;

fn segs_wirelength(segs: &[SegmentIR]) -> f64 {
    segs.iter()
        .map(|s| ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64))
        .sum()
}

/// Fix D (Wave 8.3): On 2-layer boards, eliminate unnecessary vias with a generous
/// 6 mm detour slack (so horizontal/vertical pads are not trapped in a 0-margin sliver),
/// reducing routes to 0 vias when possible or strictly fewer vias (`N -> <N`) otherwise,
/// across up to two sweeps while preserving exact net pad partitions.
#[allow(clippy::too_many_arguments)]
pub(crate) fn eliminate_unnecessary_vias_2l(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &mut DrcEngine,
    tasks: &[RouteTask],
    tap_ports: &[Vec<TapPort>],
    committed: &mut [Option<CommittedTask>],
    seg_to_task: &mut Vec<usize>,
    via_owners: &mut Vec<Vec<usize>>,
    scratch: &mut AStarScratch,
    constraints: &CompiledConstraints,
    smd_via_pen: u32,
) -> usize {
    let mut eliminated = 0usize;
    for _sweep in 0..MAX_SWEEPS {
        let mut order: Vec<(Reverse<usize>, usize)> = (0..tasks.len())
            .filter_map(|tid| {
                let n = committed[tid].as_ref()?.via_ids.len();
                (n > 0).then_some((Reverse(n), tid))
            })
            .collect();
        if order.is_empty() {
            break;
        }
        order.sort_unstable();
        let before_sweep = eliminated;

        for (_, tid) in order {
            let has_via = committed[tid]
                .as_ref()
                .is_some_and(|ct| !ct.via_ids.is_empty());
            if !has_via {
                continue;
            }
            let task = &tasks[tid];
            let part_before = NetPartition::of(board, drc, task.net_id, ContactMode::Exact);
            let ct = committed[tid].take().expect("checked above");
            let old_segs: Vec<SegmentIR> = ct
                .seg_ids
                .iter()
                .filter_map(|&sid| drc.segs[sid].clone())
                .collect();
            let old_vias: Vec<ViaIR> = ct
                .via_ids
                .iter()
                .filter_map(|&vid| drc.vias[vid].clone())
                .collect();
            let old_via_count = old_vias.len();
            if old_via_count == 0 {
                committed[tid] = Some(ct);
                continue;
            }
            let old_wl = segs_wirelength(&old_segs);

            let mut wide_task = task.clone();
            wide_task.bbox_nm = (
                task.bbox_nm.0 - VIA_ELIM_SLACK_NM,
                task.bbox_nm.1 - VIA_ELIM_SLACK_NM,
                task.bbox_nm.2 + VIA_ELIM_SLACK_NM,
                task.bbox_nm.3 + VIA_ELIM_SLACK_NM,
            );

            remove_task_copper(drc, seg_to_task, via_owners, &ct.seg_ids, &ct.via_ids, tid);
            stamp_committed_into_dyn(grid, board, drc, &wide_task, scratch, 0);

            let mut best_new: Option<ViaElimBest> = None;
            for layer_only in 0..2usize {
                if !constraints.is_layer_allowed(task.net_id, layer_only) {
                    continue;
                }
                if let Some((segs, vias, gpath)) = route_task_drc_clean(
                    board,
                    grid,
                    drc,
                    &wide_task,
                    tap_ports,
                    scratch,
                    constraints,
                    1000,
                    0,
                    4,
                    0,
                    Some(layer_only),
                    smd_via_pen,
                    false,
                    true,
                ) {
                    if !vias.is_empty() {
                        continue;
                    }
                    let wl = segs_wirelength(&segs);
                    if wl <= old_wl * 1.35 + 2_000_000.0
                        && best_new.as_ref().is_none_or(|b| (0, wl) < (b.0, b.1))
                    {
                        best_new = Some((0, wl, segs, vias, gpath));
                    }
                }
            }

            if best_new.is_none() && old_via_count >= 2 {
                if let Some((segs, vias, gpath)) = route_task_drc_clean(
                    board,
                    grid,
                    drc,
                    &wide_task,
                    tap_ports,
                    scratch,
                    constraints,
                    950,
                    0,
                    4,
                    0,
                    None,
                    smd_via_pen,
                    false,
                    true,
                ) {
                    let vc = vias.len();
                    let wl = segs_wirelength(&segs);
                    if vc < old_via_count && wl <= old_wl * 1.25 + 1_500_000.0 {
                        best_new = Some((vc, wl, segs, vias, gpath));
                    }
                }
            }

            if let Some((new_vc, _, nsegs, nvias, ngpath)) = best_new {
                let (sids, vids) = commit_geometry(drc, &nsegs, &nvias);
                record_owner(seg_to_task, via_owners, &sids, &vids, tid);
                if NetPartition::of(board, drc, task.net_id, ContactMode::Exact)
                    .preserves(&part_before)
                {
                    eliminated += old_via_count - new_vc;
                    committed[tid] = Some(CommittedTask {
                        seg_ids: sids,
                        via_ids: vids,
                        grid_path: ngpath,
                    });
                    continue;
                }
                remove_task_copper(drc, seg_to_task, via_owners, &sids, &vids, tid);
            }

            let (sids, vids) = commit_geometry(drc, &old_segs, &old_vias);
            record_owner(seg_to_task, via_owners, &sids, &vids, tid);
            committed[tid] = Some(CommittedTask {
                seg_ids: sids,
                via_ids: vids,
                grid_path: ct.grid_path,
            });
        }

        if eliminated == before_sweep {
            break;
        }
    }
    eliminated
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tasks::build_tap_ports;
    use crate::types::TaskGoal;
    use dsn_ses_io::dsn::DsnViaDef;
    use grid_core::{DesignRules, LayerIR, NetClassIR, NetIR, PadIR, PadShape, StackupIR};

    fn pad_2l(id: usize, net_id: u32, x_nm: i64, y_nm: i64, layer_mask: u64) -> PadIR {
        PadIR {
            id,
            reference: format!("P{id}"),
            pad_num: "1".into(),
            net_id,
            x_nm,
            y_nm,
            layer_mask,
            shape: PadShape::Circle,
            hx_nm: 250_000,
            hy_nm: 250_000,
            corner_r_nm: 250_000,
            angle_deg: 0.0,
            is_through_hole: layer_mask == 0b11,
            is_npth: false,
            drill_nm: if layer_mask == 0b11 { 250_000 } else { 0 },
            bound_r_nm: 250_000,
            local_clearance_nm: 0,
        }
    }

    #[test]
    fn slacked_via_elim_detours_around_collinear_blocker_to_drop_two_vias() {
        let names = vec!["F.Cu".to_string(), "B.Cu".to_string()];
        let board = BoardIR {
            pad_zone_connections: Vec::new(),
            pad_thermals: Default::default(),
            name: "elim2l_test".into(),
            layers: vec![
                LayerIR {
                    index: 0,
                    name: "F.Cu".into(),
                    is_power_plane: false,
                },
                LayerIR {
                    index: 1,
                    name: "B.Cu".into(),
                    is_power_plane: false,
                },
            ],
            outline_nm: vec![
                (0, 0),
                (12_000_000, 0),
                (12_000_000, 10_000_000),
                (0, 10_000_000),
            ],
            bbox_nm: (0, 0, 12_000_000, 10_000_000),
            rules: DesignRules::default(),
            netclasses: vec![NetClassIR {
                id: 0,
                name: "Default".into(),
                width_nm: 200_000,
                clearance_nm: 200_000,
                via_def_idx: 0,
            }],
            nets: vec![
                NetIR {
                    id: 1,
                    name: "SIG".into(),
                    class_id: 0,
                    width_nm: 200_000,
                    clearance_nm: 200_000,
                    via_def_idx: 0,
                    pad_ids: vec![0, 1],
                },
                NetIR {
                    id: 2,
                    name: "OBS".into(),
                    class_id: 0,
                    width_nm: 200_000,
                    clearance_nm: 200_000,
                    via_def_idx: 0,
                    pad_ids: vec![2],
                },
            ],
            // Horizontal pad pair at y = 5.0 mm (zero-height task bbox!) with a foreign F.Cu pad at (6.0, 5.0).
            // With 0 bbox slack, 0-via F.Cu detour failed; with 6 mm slack, it detours cleanly on F.Cu with 0 vias!
            pads: vec![
                pad_2l(0, 1, 2_000_000, 5_000_000, 0b01),
                pad_2l(1, 1, 10_000_000, 5_000_000, 0b01),
                pad_2l(2, 2, 6_000_000, 5_000_000, 0b01),
            ],
            keepouts: vec![],
            planes: vec![],
            via_defs: vec![DsnViaDef {
                name: "V".into(),
                diameter_nm: 500_000,
                drill_nm: 250_000,
                layers: names.clone(),
            }],
            dominant_inner_plane_net: vec![None, None],
            ref_pad_pair_clearance_nm: Default::default(),
            stackup: StackupIR::default_fr4(&names),
            fixed_segments: vec![],
            fixed_vias: vec![],
            tuning_profiles: Default::default(),
        };
        let grid = RoutingGrid::build(&board, 250_000);
        let mut drc = DrcEngine::new(&board);
        let ports = build_tap_ports(&board, &grid, &mut drc);
        let constraints = CompiledConstraints::empty(&board);
        let task = RouteTask {
            id: 0,
            net_id: 1,
            class_id: 0,
            width_nm: 200_000,
            via_dia_nm: 500_000,
            via_drill_nm: 250_000,
            via_def_idx: 0,
            src_pad_id: 0,
            goal: TaskGoal::Pad(1),
            est_dist_nm: 8_000_000,
            bbox_nm: (2_000_000, 5_000_000, 10_000_000, 5_000_000),
        };
        let old_segs = vec![
            SegmentIR {
                net_id: 1,
                layer_idx: 0,
                width_nm: 200_000,
                ax_nm: 2_000_000,
                ay_nm: 5_000_000,
                bx_nm: 4_500_000,
                by_nm: 5_000_000,
            },
            SegmentIR {
                net_id: 1,
                layer_idx: 1,
                width_nm: 200_000,
                ax_nm: 4_500_000,
                ay_nm: 5_000_000,
                bx_nm: 7_500_000,
                by_nm: 5_000_000,
            },
            SegmentIR {
                net_id: 1,
                layer_idx: 0,
                width_nm: 200_000,
                ax_nm: 7_500_000,
                ay_nm: 5_000_000,
                bx_nm: 10_000_000,
                by_nm: 5_000_000,
            },
        ];
        let old_vias = vec![
            ViaIR {
                net_id: 1,
                x_nm: 4_500_000,
                y_nm: 5_000_000,
                diameter_nm: 500_000,
                drill_nm: 250_000,
                via_def_idx: 0,
                top_layer: 0,
                bottom_layer: 1,
            },
            ViaIR {
                net_id: 1,
                x_nm: 7_500_000,
                y_nm: 5_000_000,
                diameter_nm: 500_000,
                drill_nm: 250_000,
                via_def_idx: 0,
                top_layer: 0,
                bottom_layer: 1,
            },
        ];
        let (sids, vids) = commit_geometry(&mut drc, &old_segs, &old_vias);
        let mut seg_to_task = Vec::new();
        let mut via_owners = Vec::new();
        record_owner(&mut seg_to_task, &mut via_owners, &sids, &vids, 0);
        let mut committed = vec![Some(CommittedTask {
            seg_ids: sids,
            via_ids: vids,
            grid_path: Vec::new(),
        })];
        let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);

        let elim = eliminate_unnecessary_vias_2l(
            &board,
            &grid,
            &mut drc,
            &[task],
            &ports,
            &mut committed,
            &mut seg_to_task,
            &mut via_owners,
            &mut scratch,
            &constraints,
            750,
        );
        assert_eq!(elim, 2);
        assert_eq!(drc.vias.iter().flatten().count(), 0);
        assert!(drc.check_all().is_empty());
    }
}
