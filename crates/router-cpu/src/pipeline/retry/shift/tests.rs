use super::*;
use crate::{
    escape::tests::{ball_grid, board, segment},
    tasks::{build_fixed_connectivity, build_tasks},
};

fn fixture(sealed: bool) -> BoardIR {
    let mut pads = ball_grid(2, 4_000_000, 250_000);
    pads[1].net_id = 1;
    pads[2].net_id = 2;
    pads[3].net_id = 2;
    pads[3].layer_mask = 2;
    pads[3].x_nm = 3_000_000;
    pads[3].y_nm = 5_800_000;
    let mut b = board(2, (500_000, 250_000), pads);
    if sealed {
        b.keepouts.push(grid_core::KeepoutIR {
            layer_mask: 3,
            polygon_nm: vec![
                (6_500_000, 0),
                (7_500_000, 0),
                (7_500_000, 14_000_000),
                (6_500_000, 14_000_000),
            ],
            holes_nm: vec![],
            circle: None,
            bbox_nm: (6_500_000, 0, 7_500_000, 14_000_000),
            clearance_nm: 100_000,
            block_tracks: true,
            block_vias: true,
            is_board_cutout: false,
        });
    }
    b
}

fn connected_neighbor(b: &BoardIR) -> DrcEngine<'_> {
    let mut d = DrcEngine::new(b);
    let at = (5_000_000, 5_800_000);
    d.add_via(ViaIR {
        net_id: 2,
        x_nm: at.0,
        y_nm: at.1,
        diameter_nm: 500_000,
        drill_nm: 250_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 1,
    });
    d.add_segment(segment(2, 0, (5_000_000, 9_000_000), at));
    d.add_segment(segment(2, 1, at, (3_000_000, 5_800_000)));
    assert_eq!(NetPartition::of(b, &d, 2, ContactMode::Exact).len(), 1);
    d
}

fn attempt(b: &BoardIR, d: &mut DrcEngine, protected: HashSet<NetId>) -> (usize, bool) {
    let (tasks, ..) = build_tasks(b, &build_fixed_connectivity(b), &[]);
    let task = tasks.iter().find(|t| t.net_id == 1).unwrap();
    let TaskGoal::Pad(dst) = task.goal else {
        panic!("expected a two-pad task")
    };
    Retry {
        board: b,
        cfg: &RouterConfig::default(),
        constraints: &CompiledConstraints::empty(b),
        via_cost: 500,
    }
    .shift(d, task, dst, &protected, 50_000, &mut [0; 5])
}

#[test]
fn failed_search_restores_via_both_attachments_and_index() {
    let b = fixture(true);
    let mut d = connected_neighbor(&b);
    let before = format!("{:?} {:?}", d.vias, d.segs);
    let probe = ViaIR {
        net_id: 1,
        ..d.vias[0].clone().unwrap()
    };
    let conflict = d.find_via_conflict(&probe, None).unwrap();
    let (tries, connected) = attempt(&b, &mut d, HashSet::new());
    assert!(tries > 0);
    assert!(!connected);
    assert_eq!(format!("{:?} {:?}", d.vias, d.segs), before);
    assert_eq!(d.find_via_conflict(&probe, None), Some(conflict));
    assert_eq!(NetPartition::of(&b, &d, 2, ContactMode::Exact).len(), 1);
}

#[test]
fn protected_neighbor_is_never_shifted() {
    let b = fixture(false);
    let mut d = connected_neighbor(&b);
    let before = format!("{:?} {:?}", d.vias, d.segs);
    assert_eq!(attempt(&b, &mut d, HashSet::from([2])), (0, false));
    assert_eq!(format!("{:?} {:?}", d.vias, d.segs), before);
}

#[test]
fn shift_commits_new_route_with_connected_neighbor() {
    let b = fixture(false);
    let mut d = connected_neighbor(&b);
    let (tries, connected) = attempt(&b, &mut d, HashSet::new());
    assert!(tries > 0 && connected);
    let shifted: Vec<_> = d.vias.iter().flatten().filter(|v| v.net_id == 2).collect();
    assert_eq!(shifted.len(), 1);
    assert!(shifted[0].y_nm > 5_800_000);
    for n in [1, 2] {
        assert_eq!(NetPartition::of(&b, &d, n, ContactMode::Exact).len(), 1);
    }
}

#[test]
fn off_center_branch_must_not_be_stranded() {
    let b = fixture(false);
    let mut d = connected_neighbor(&b);
    d.add_segment(segment(
        2,
        0,
        (4_500_000, 5_650_000),
        (5_500_000, 5_650_000),
    ));
    let before = format!("{:?} {:?}", d.vias, d.segs);
    assert_eq!(attempt(&b, &mut d, HashSet::new()), (0, false));
    assert_eq!(format!("{:?} {:?}", d.vias, d.segs), before);
}
