use super::*;
use crate::{
    escape::tests::{ball_grid, board, segment},
    geometry::connectivity::ContactMode,
    plane::{make_pair_task, protected_copper, GuardMode},
    RouterConfig,
};
use grid_core::{BoardIR, CompiledConstraints, PadShape, ViaIR};

const AT: (i64, i64) = (6_200_000, 5_430_000);

fn fixture() -> BoardIR {
    let mut pads = ball_grid(2, 4_000_000, 100_000);
    pads[0].shape = PadShape::Obb;
    pads[0].hx_nm = 440_000;
    pads[0].bound_r_nm = 452_000;
    pads[1].net_id = 1;
    pads[1].hx_nm = 900_000;
    pads[1].hy_nm = 900_000;
    pads[1].corner_r_nm = 900_000;
    pads[1].bound_r_nm = 900_000;
    pads[2].net_id = 2;
    pads[2].x_nm = 3_000_000;
    pads[2].y_nm = AT.1;
    pads[3].net_id = 2;
    pads[3].layer_mask = 2;
    pads[3].y_nm = AT.1;
    board(2, (500_000, 250_000), pads)
}

fn neighbor(b: &BoardIR, branch_y: i64) -> DrcEngine<'_> {
    let mut d = DrcEngine::new(b);
    d.add_via(ViaIR {
        net_id: 2,
        x_nm: AT.0,
        y_nm: AT.1,
        diameter_nm: 500_000,
        drill_nm: 250_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 1,
    });
    d.add_segment(segment(2, 0, (3_000_000, AT.1), AT));
    d.add_segment(segment(2, 1, AT, (9_000_000, AT.1)));
    d.add_segment(segment(2, 1, (6_000_000, branch_y), (6_400_000, branch_y)));
    d
}

fn attempt(b: &BoardIR, d: &mut DrcEngine, c: &CompiledConstraints) -> bool {
    let ctx = ReconnectCtx {
        board: b,
        cfg: &RouterConfig::default(),
        constraints: c,
        via_cost: 500,
        mode: GuardMode::AllFragments,
    };
    let task = make_pair_task(b, 1, 100_000, (0, 1, 4_000_000));
    let before = NetPartition::of(b, d, 1, ContactMode::Exact);
    try_exit(&ctx, d, &task, 1, &before, &protected_copper(b, c))
}

#[test]
fn full_width_exit_preserves_both_ends_and_crossing_track() {
    let b = fixture();
    let mut d = neighbor(&b, AT.1 + 200_000);
    assert!(attempt(&b, &mut d, &CompiledConstraints::empty(&b)));
    let via = d.vias.iter().flatten().next().unwrap();
    assert!((1..=100_000).contains(&(via.y_nm - AT.1)));
    assert!(via::gap_nm(via, d.segs[2].as_ref().unwrap()) <= 0.0);
    for n in [1, 2] {
        assert_eq!(NetPartition::of(&b, &d, n, ContactMode::Exact).len(), 1);
    }
    let path: Vec<_> = d.segs.iter().flatten().filter(|s| s.net_id == 1).collect();
    assert_eq!(path.len(), 3);
    assert!(path.iter().all(|s| s.width_nm == 100_000));
}

#[test]
fn rollback_if_shift_loses_a_branch_without_pads() {
    let b = fixture();
    let mut d = neighbor(&b, AT.1 - 295_000);
    let before = format!("{:?} {:?}", d.vias, d.segs);
    let probe = jog(&b.pads[0], &b.pads[1], 100_000, 40_000).unwrap();
    let hit = d.find_all_segment_conflicts(&probe[2], None);
    assert!(!hit.is_empty());
    assert!(!attempt(&b, &mut d, &CompiledConstraints::empty(&b)));
    assert_eq!(format!("{:?} {:?}", d.vias, d.segs), before);
    assert_eq!(d.find_all_segment_conflicts(&probe[2], None), hit);
}

#[test]
fn skips_oscillators_fixed_copper_and_forbidden_layers() {
    assert!(!oscillator("MIXING"));
    for case in ["Net-(U1-XIN)", "/xtal/xout", "fixed", "restricted"] {
        let mut b = fixture();
        b.nets[1].name = case.to_owned();
        let mut d = neighbor(&b, AT.1 + 200_000);
        let mut c = CompiledConstraints::empty(&b);
        match case {
            "fixed" => d.fixed_via_count = 1,
            "restricted" => c.net_constraints[1].allowed_layer_mask = 1,
            _ => assert!(oscillator(case)),
        }
        let before = format!("{:?} {:?}", d.vias, d.segs);
        assert!(!attempt(&b, &mut d, &c));
        assert_eq!(format!("{:?} {:?}", d.vias, d.segs), before);
    }
}

#[test]
fn rotated_lead_turns_toward_pad_on_same_layer_only() {
    let mut b = fixture();
    b.pads[0].angle_deg = 90.0;
    b.pads[1].x_nm = b.pads[0].x_nm;
    b.pads[1].y_nm = 2_000_000;
    let path = jog(&b.pads[0], &b.pads[1], 100_000, -40_000).unwrap();
    assert_eq!(path[0].ax_nm, path[0].bx_nm);
    assert!(path[0].by_nm < path[0].ay_nm - b.pads[0].hx_nm);
    assert_eq!(path[1].by_nm - path[1].ay_nm, -40_000);
    assert_eq!(path[2].bx_nm, b.pads[0].x_nm - 40_000);
    assert_eq!(path[2].by_nm, b.pads[1].y_nm);
    b.pads[1].layer_mask = 2;
    assert!(jog(&b.pads[0], &b.pads[1], 100_000, -40_000).is_none());
}

#[test]
fn two_vias_in_the_lane_are_out_of_scope() {
    let b = fixture();
    let mut d = neighbor(&b, AT.1 + 200_000);
    d.add_via(ViaIR {
        x_nm: AT.0 + 1_000_000,
        ..d.vias[0].clone().unwrap()
    });
    let before = format!("{:?} {:?}", d.vias, d.segs);
    assert!(!attempt(&b, &mut d, &CompiledConstraints::empty(&b)));
    assert_eq!(format!("{:?} {:?}", d.vias, d.segs), before);
}
