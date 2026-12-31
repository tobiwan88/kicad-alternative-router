use crate::types::RouteTask;
use crate::types::TapPort;
use crate::types::TaskGoal;
use drc_check::DrcEngine;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::NetId;
use grid_core::PadIR;
use grid_core::RoutingGrid;
use grid_core::SegmentIR;
use grid_core::ViaIR;
pub(crate) const DIRS_8: [(i32, i32, u32); 8] = [
    (1, 0, 10),
    (-1, 0, 10),
    (0, 1, 10),
    (0, -1, 10),
    (1, 1, 14),
    (1, -1, 14),
    (-1, 1, 14),
    (-1, -1, 14),
];

pub(crate) const TURN_PENALTY: [[u32; 8]; 8] = [
    [0, u32::MAX, 10, 10, 2, 2, 240, 240],
    [u32::MAX, 0, 10, 10, 240, 240, 2, 2],
    [10, 10, 0, u32::MAX, 2, 240, 2, 240],
    [10, 10, u32::MAX, 0, 240, 2, 240, 2],
    [2, 240, 2, 240, 0, 10, 10, u32::MAX],
    [2, 240, 240, 2, 10, 0, u32::MAX, 10],
    [240, 2, 2, 240, 10, u32::MAX, 0, 10],
    [240, 2, 240, 2, u32::MAX, 10, 10, 0],
];

fn near_pad(x: i64, y: i64, pad: &PadIR) -> bool {
    ((x - pad.x_nm) as f64).hypot((y - pad.y_nm) as f64) <= 1_500.0
}

pub(crate) fn committed_pad_exit_stems(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &DrcEngine,
    pad_id: usize,
    net_id: NetId,
) -> Vec<TapPort> {
    let Some(pad) = board.pads.get(pad_id) else {
        return Vec::new();
    };
    let min_far = (grid.pitch_nm / 2) as f64;
    let mut out: Vec<TapPort> = Vec::new();
    for seg in drc.segs.iter().flatten() {
        if seg.net_id != net_id || (pad.layer_mask & (1u64 << seg.layer_idx)) == 0 {
            continue;
        }
        let far = if near_pad(seg.ax_nm, seg.ay_nm, pad) {
            Some((seg.bx_nm, seg.by_nm))
        } else if near_pad(seg.bx_nm, seg.by_nm, pad) {
            Some((seg.ax_nm, seg.ay_nm))
        } else {
            None
        };
        let Some((ox, oy)) = far else { continue };
        if ((ox - pad.x_nm) as f64).hypot((oy - pad.y_nm) as f64) < min_far {
            continue;
        }
        let (gx, gy) = grid.nm_to_cell_clamped(ox, oy);
        let port = TapPort::plain(gx, gy, seg.layer_idx, 0);
        if !out
            .iter()
            .any(|p| (p.gx, p.gy, p.layer) == (gx, gy, port.layer))
        {
            out.push(port);
            if out.len() >= 8 {
                break;
            }
        }
    }
    out
}

pub(crate) fn pad_exit_stem_is_legal(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &DrcEngine,
    pad_id: usize,
    seg: &SegmentIR,
) -> bool {
    let Some(pad) = board.pads.get(pad_id) else {
        return false;
    };
    if seg.net_id != pad.net_id || (pad.layer_mask & (1u64 << seg.layer_idx)) == 0 {
        return false;
    }
    let far = if near_pad(seg.ax_nm, seg.ay_nm, pad) {
        (seg.bx_nm, seg.by_nm)
    } else if near_pad(seg.bx_nm, seg.by_nm, pad) {
        (seg.ax_nm, seg.ay_nm)
    } else {
        return false;
    };
    let grid_stem = committed_pad_exit_stems(board, grid, drc, pad_id, seg.net_id)
        .iter()
        .any(|p| p.layer == seg.layer_idx && grid.cell_to_nm(p.gx, p.gy) == far);
    if !grid_stem {
        return false;
    }
    let (gx_nm, gy_nm) = far;
    drc.segs.iter().flatten().any(|active| {
        active.net_id == seg.net_id
            && active.layer_idx == seg.layer_idx
            && (near_pad(active.ax_nm, active.ay_nm, pad)
                || near_pad(active.bx_nm, active.by_nm, pad))
            && grid_core::geom::dist_pt_seg(
                gx_nm,
                gy_nm,
                active.ax_nm,
                active.ay_nm,
                active.bx_nm,
                active.by_nm,
            ) <= (active.width_nm / 2 + 1_000) as f64
    })
}

pub(crate) fn remaining_via_budget(
    drc: &DrcEngine,
    constraints: &CompiledConstraints,
    net_id: NetId,
) -> Option<usize> {
    if !constraints.is_via_allowed(net_id) {
        return Some(0);
    }
    let mv = constraints.for_net(net_id).and_then(|nc| nc.max_vias)?;
    let used = drc.vias[drc.fixed_via_count..]
        .iter()
        .flatten()
        .filter(|v| v.net_id == net_id)
        .count();
    Some(mv.saturating_sub(used))
}

pub(crate) fn via_budget_excess_idx(
    drc: &DrcEngine,
    vias: &[ViaIR],
    remaining: Option<usize>,
) -> Option<usize> {
    let rem = remaining?;
    let mut counted: Vec<(i64, i64)> = Vec::new();
    for (i, v) in vias.iter().enumerate() {
        let coincident =
            |x: i64, y: i64| ((x - v.x_nm) as f64).hypot((y - v.y_nm) as f64) <= 1_000.0;
        let existing = drc
            .vias
            .iter()
            .flatten()
            .any(|o| o.net_id == v.net_id && coincident(o.x_nm, o.y_nm));
        if existing || counted.iter().any(|&(x, y)| coincident(x, y)) {
            continue;
        }
        counted.push((v.x_nm, v.y_nm));
        if counted.len() > rem {
            return Some(i);
        }
    }
    None
}

/// First index `j > i` of a candidate via drill-overlapping an earlier
/// candidate via in the same path (coincident same-net `<= 1 um` exempt).
pub(crate) fn intra_path_bad_via(vias: &[ViaIR], min_hole_to_hole_nm: i64) -> Option<usize> {
    for i in 0..vias.len() {
        for j in (i + 1)..vias.len() {
            let v = &vias[i];
            let o = &vias[j];
            let dc = ((v.x_nm - o.x_nm) as f64).hypot((v.y_nm - o.y_nm) as f64);
            if v.net_id == o.net_id && v.net_id != 0 && dc <= 1_000.0 {
                continue;
            }
            if v.drill_nm > 0 && o.drill_nm > 0 {
                let req = (v.drill_nm / 2 + o.drill_nm / 2 + min_hole_to_hole_nm) as f64;
                if dc < req - 0.5 {
                    return Some(j);
                }
            }
        }
    }
    None
}

pub(crate) fn net_crosstalk_weight(
    board: &BoardIR,
    task: &RouteTask,
    constraints: &CompiledConstraints,
) -> u16 {
    if matches!(task.goal, TaskGoal::PlaneDrop { .. }) {
        return 0;
    }
    let net = board.net(task.net_id);
    let tag = grid_core::net_tag(&net.name);
    if tag == "clock" || tag == "diff_pair" {
        return 2;
    }
    let upper = net.name.to_ascii_uppercase();
    if [
        "SW", "BUCK", "BOOST", "MOSI", "MISO", "SCK", "USB", "PWM", "TX", "RX",
    ]
    .iter()
    .any(|k| upper.contains(k))
    {
        return 2;
    }
    if constraints
        .diff_pairs
        .iter()
        .any(|dp| dp.pos_net == task.net_id || dp.neg_net == task.net_id)
    {
        return 2;
    }
    1
}

#[inline]
pub(crate) fn octile_heuristic(x: usize, y: usize, tx: usize, ty: usize) -> u32 {
    let dx = x.abs_diff(tx) as u32;
    let dy = y.abs_diff(ty) as u32;
    let (mn, mx) = if dx < dy { (dx, dy) } else { (dy, dx) };
    mn * 14 + (mx - mn) * 10
}

pub(crate) fn reconstruct_path(
    mut idx: usize,
    w: usize,
    h: usize,
    parent: &[u32],
) -> Vec<(usize, usize, usize)> {
    let plane_sz = w * h;
    let mut rev = Vec::new();
    while idx != u32::MAX as usize {
        let l = idx / plane_sz;
        let rem = idx % plane_sz;
        let y = rem / w;
        let x = rem % w;
        rev.push((x, y, l));
        let p = parent[idx];
        if p == u32::MAX {
            break;
        }
        idx = p as usize;
    }
    rev.reverse();
    rev
}

pub(crate) fn smd_pen_for_round(allow_via_in_pad: bool, round: usize) -> u32 {
    if allow_via_in_pad {
        0
    } else if round < 6 {
        750
    } else {
        180
    }
}

pub(crate) mod astar_drc;
mod astar_drc_expand;
pub(crate) mod astar_pf;
pub(crate) mod expand_budget;
pub(crate) mod seeding;
#[cfg(test)]
mod tests_access;
#[cfg(test)]
pub(crate) use astar_drc::astar_hard_blocked;
pub(crate) use astar_drc::astar_shielded;
pub(crate) use astar_drc::HardBlockedOpts;
pub(crate) use astar_pf::astar_pathfinder;

#[cfg(test)]
mod tests {
    use super::*;
    use grid_core::LayerIR;
    use grid_core::NetClassIR;
    use grid_core::NetIR;
    use grid_core::PadIR;
    use grid_core::PadShape;
    use grid_core::StackupIR;

    fn test_board() -> BoardIR {
        let mk_pad = |id: usize, net_id: NetId, x: i64, y: i64| PadIR {
            id,
            reference: format!("J{}", id + 1),
            pad_num: "1".into(),
            net_id,
            x_nm: x,
            y_nm: y,
            layer_mask: 0b01,
            shape: PadShape::Circle,
            hx_nm: 400_000,
            hy_nm: 400_000,
            corner_r_nm: 400_000,
            angle_deg: 0.0,
            is_through_hole: false,
            is_npth: false,
            drill_nm: 0,
            bound_r_nm: 400_000,
            local_clearance_nm: 0,
        };
        BoardIR {
            pad_zone_connections: Vec::new(),
            pad_thermals: Default::default(),
            name: "search_test".into(),
            layers: (0..2)
                .map(|i| LayerIR {
                    index: i,
                    name: if i == 0 { "F.Cu".into() } else { "B.Cu".into() },
                    is_power_plane: false,
                })
                .collect(),
            outline_nm: vec![
                (0, 0),
                (20_000_000, 0),
                (20_000_000, 20_000_000),
                (0, 20_000_000),
            ],
            bbox_nm: (0, 0, 20_000_000, 20_000_000),
            rules: grid_core::DesignRules::default(),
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
                    name: "OTHER".into(),
                    class_id: 0,
                    width_nm: 200_000,
                    clearance_nm: 200_000,
                    via_def_idx: 0,
                    pad_ids: vec![2],
                },
            ],
            pads: vec![
                mk_pad(0, 1, 2_000_000, 2_000_000),
                mk_pad(1, 1, 18_000_000, 2_000_000),
                mk_pad(2, 2, 2_000_000, 18_000_000),
            ],
            keepouts: vec![],
            planes: vec![],
            via_defs: vec![dsn_ses_io::dsn::DsnViaDef {
                name: "V".into(),
                diameter_nm: 600_000,
                drill_nm: 300_000,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
            }],
            dominant_inner_plane_net: vec![None; 2],
            ref_pad_pair_clearance_nm: Default::default(),
            stackup: StackupIR::default_fr4(&["F.Cu".into(), "B.Cu".into()]),
            fixed_segments: vec![],
            fixed_vias: vec![],
            tuning_profiles: Default::default(),
        }
    }

    fn mk_seg(net_id: NetId, a: (i64, i64), b: (i64, i64)) -> SegmentIR {
        SegmentIR {
            net_id,
            layer_idx: 0,
            width_nm: 200_000,
            ax_nm: a.0,
            ay_nm: a.1,
            bx_nm: b.0,
            by_nm: b.1,
        }
    }

    fn mk_via(net_id: NetId, x: i64, y: i64) -> ViaIR {
        ViaIR {
            net_id,
            x_nm: x,
            y_nm: y,
            diameter_nm: 600_000,
            drill_nm: 300_000,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 1,
        }
    }

    #[test]
    fn turn_penalty_matches_true_angles() {
        assert_eq!(TURN_PENALTY[0][0], 0);
        assert_eq!(TURN_PENALTY[0][4], 2);
        assert_eq!(TURN_PENALTY[0][2], 10);
        assert_eq!(TURN_PENALTY[0][6], 240);
        assert_eq!(TURN_PENALTY[0][1], u32::MAX);
        for i in 0..8 {
            for j in 0..8 {
                assert_eq!(TURN_PENALTY[i][j], TURN_PENALTY[j][i], "symmetric {i} {j}");
                let (ax, ay, _) = DIRS_8[i];
                let (bx, by, _) = DIRS_8[j];
                let cos = (ax * bx + ay * by) as f64
                    / ((ax.pow(2) + ay.pow(2)) as f64).sqrt()
                    / ((bx.pow(2) + by.pow(2)) as f64).sqrt();
                let expected = if cos > 0.999 {
                    0
                } else if cos > 0.7 {
                    2
                } else if cos > -0.01 {
                    10
                } else if cos > -0.71 {
                    240
                } else {
                    u32::MAX
                };
                assert_eq!(TURN_PENALTY[i][j], expected, "i={i} j={j} cos={cos}");
            }
        }
    }

    #[test]
    fn committed_pad_exit_stems_uses_attached_same_net_far_endpoint() {
        let board = test_board();
        let grid = RoutingGrid::build(&board, 250_000);
        let mut drc = DrcEngine::new(&board);
        drc.add_segment(mk_seg(1, (2_000_000, 2_000_000), (5_000_000, 2_000_000)));
        drc.add_segment(mk_seg(2, (2_000_000, 2_000_000), (8_000_000, 2_000_000)));
        drc.add_segment(mk_seg(
            1,
            (10_000_000, 10_000_000),
            (13_000_000, 10_000_000),
        ));
        drc.add_segment(mk_seg(1, (2_000_000, 2_000_000), (2_100_000, 2_000_000)));
        let stems = committed_pad_exit_stems(&board, &grid, &drc, 0, 1);
        assert_eq!(stems.len(), 1);
        let (gx, gy) = grid.nm_to_cell_clamped(5_000_000, 2_000_000);
        assert_eq!(
            (
                stems[0].gx,
                stems[0].gy,
                stems[0].layer,
                stems[0].tap_dist_nm
            ),
            (gx, gy, 0, 0)
        );
        let on_stem = mk_seg(1, (2_000_000, 2_000_000), (5_000_000, 2_000_000));
        assert!(pad_exit_stem_is_legal(&board, &grid, &drc, 0, &on_stem));
        let off_stem = mk_seg(1, (2_000_000, 2_000_000), (6_000_000, 2_000_000));
        assert!(!pad_exit_stem_is_legal(&board, &grid, &drc, 0, &off_stem));
    }

    #[test]
    fn remaining_via_budget_rejects_two_via_candidate_over_budget() {
        let board = test_board();
        let mut constraints = CompiledConstraints::empty(&board);
        let candidate = [
            mk_via(1, 6_000_000, 6_000_000),
            mk_via(1, 9_000_000, 9_000_000),
        ];
        let mut drc = DrcEngine::new(&board);
        constraints.net_constraints[0].max_vias = Some(1);
        let rem = remaining_via_budget(&drc, &constraints, 1);
        assert_eq!(rem, Some(1));
        assert_eq!(via_budget_excess_idx(&drc, &candidate, rem), Some(1));
        constraints.net_constraints[0].max_vias = Some(2);
        let rem = remaining_via_budget(&drc, &constraints, 1);
        assert_eq!(rem, Some(2));
        assert_eq!(via_budget_excess_idx(&drc, &candidate, rem), None);
        constraints.net_constraints[0].max_vias = None;
        assert_eq!(remaining_via_budget(&drc, &constraints, 1), None);
        assert_eq!(via_budget_excess_idx(&drc, &candidate, None), None);
        drc.add_via(mk_via(1, 3_000_000, 3_000_000));
        constraints.net_constraints[0].max_vias = Some(1);
        let rem = remaining_via_budget(&drc, &constraints, 1);
        assert_eq!(rem, Some(0));
        assert_eq!(
            via_budget_excess_idx(&drc, &[mk_via(1, 3_000_500, 3_000_000)], rem),
            None
        );
        assert_eq!(via_budget_excess_idx(&drc, &candidate, rem), Some(0));
    }
}
