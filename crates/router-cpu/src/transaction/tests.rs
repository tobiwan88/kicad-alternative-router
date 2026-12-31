use super::*;
use crate::types::RouteTask;
use crate::types::TapPort;
use crate::types::TaskGoal;
use drc_check::DrcEngine;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::DesignRules;
use grid_core::LayerIR;
use grid_core::NetClassIR;
use grid_core::NetIR;
use grid_core::PadIR;
use grid_core::PadShape;
use grid_core::RoutingGrid;
use grid_core::SegmentIR;
use grid_core::StackupIR;
use grid_core::ViaIR;
use std::sync::Arc;

pub(crate) const MM: i64 = 1_000_000;

pub(crate) fn seg(net: u32, layer: usize, ax: i64, ay: i64, bx: i64, by: i64) -> SegmentIR {
    SegmentIR {
        net_id: net,
        layer_idx: layer,
        width_nm: 200_000,
        ax_nm: ax * MM,
        ay_nm: ay * MM,
        bx_nm: bx * MM,
        by_nm: by * MM,
    }
}

fn via(net: u32, x: i64, y: i64) -> ViaIR {
    ViaIR {
        net_id: net,
        x_nm: x * MM,
        y_nm: y * MM,
        diameter_nm: 600_000,
        drill_nm: 300_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 1,
    }
}

pub(crate) fn board(n_nets: u32) -> BoardIR {
    BoardIR {
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
        name: "txn".into(),
        layers: (0..2)
            .map(|i| LayerIR {
                index: i,
                name: format!("L{i}"),
                is_power_plane: false,
            })
            .collect(),
        outline_nm: vec![(0, 0), (20 * MM, 0), (20 * MM, 20 * MM), (0, 20 * MM)],
        bbox_nm: (0, 0, 20 * MM, 20 * MM),
        rules: DesignRules::default(),
        netclasses: vec![NetClassIR {
            id: 0,
            name: "Default".into(),
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_def_idx: 0,
        }],
        nets: (1..=n_nets)
            .map(|id| NetIR {
                id,
                name: format!("N{id}"),
                class_id: 0,
                width_nm: 200_000,
                clearance_nm: 200_000,
                via_def_idx: 0,
                pad_ids: vec![],
            })
            .collect(),
        pads: vec![],
        keepouts: vec![],
        planes: vec![],
        via_defs: vec![dsn_ses_io::dsn::DsnViaDef {
            name: "V".into(),
            diameter_nm: 600_000,
            drill_nm: 300_000,
            layers: vec!["L0".into(), "L1".into()],
        }],
        dominant_inner_plane_net: vec![None; 2],
        ref_pad_pair_clearance_nm: Default::default(),
        stackup: StackupIR::default_fr4(&["L0".into(), "L1".into()]),
        fixed_segments: vec![],
        fixed_vias: vec![],
        tuning_profiles: Default::default(),
    }
}

pub(crate) fn task(id: usize, net: u32, src: usize, goal: TaskGoal, est: i64) -> RouteTask {
    RouteTask {
        id,
        net_id: net,
        class_id: 0,
        width_nm: 200_000,
        via_dia_nm: 600_000,
        via_drill_nm: 300_000,
        via_def_idx: 0,
        src_pad_id: src,
        goal,
        est_dist_nm: est,
        bbox_nm: (0, 0, 20 * MM, 20 * MM),
    }
}

pub(crate) fn pad(id: usize, net: u32, x: i64, y: i64) -> PadIR {
    PadIR {
        id,
        reference: format!("J{id}"),
        pad_num: "1".into(),
        net_id: net,
        x_nm: x * MM,
        y_nm: y * MM,
        layer_mask: 0b01,
        shape: PadShape::Circle,
        hx_nm: 300_000,
        hy_nm: 300_000,
        corner_r_nm: 300_000,
        angle_deg: 0.0,
        is_through_hole: false,
        is_npth: false,
        drill_nm: 0,
        bound_r_nm: 300_000,
        local_clearance_nm: 0,
    }
}

fn access_port(segs: Vec<SegmentIR>, v: ViaIR) -> TapPort {
    TapPort {
        gx: 8,
        gy: 8,
        layer: 1,
        tap_dist_nm: MM,
        shape: crate::types::TapShape::Direct,
        access: Some(Arc::new(crate::escape::AccessPort {
            geom: Arc::new(crate::escape::AccessGeom {
                pad_id: 0,
                segs,
                via: v,
            }),
            stub: vec![],
            assigned: false,
        })),
    }
}

type XtalkSnap = (Vec<u16>, Vec<u16>, Vec<u32>, Vec<u32>);

fn xtalk(g: &RoutingGrid) -> XtalkSnap {
    (
        g.crosstalk.h_occ.clone(),
        g.crosstalk.v_occ.clone(),
        g.crosstalk.h_owner.clone(),
        g.crosstalk.v_owner.clone(),
    )
}

type Snap = (String, String, String, String, XtalkSnap);

fn snap(drc: &mut DrcEngine, st: &CopperState, grid: &RoutingGrid) -> Snap {
    (
        format!("{:?}", drc.segs),
        format!("{:?}", drc.vias),
        format!("{:?}", drc.check_all()),
        format!("{:?}", st),
        xtalk(grid),
    )
}

#[test]
fn route_txn_shared_via() {
    let board = board(1);
    let constraints = CompiledConstraints::empty(&board);
    let mut grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    let mut state = CopperState::default();
    let shared = via(1, 5, 5);
    {
        let mut txn = RouteTxn::begin(&mut drc, &mut state, &mut grid, &board, &constraints, true);
        txn.commit_task(
            0,
            &[seg(1, 0, 1, 5, 5, 5)],
            std::slice::from_ref(&shared),
            vec![(4, 20, 0), (20, 20, 0)],
        );
        txn.commit_task(
            1,
            &[seg(1, 0, 5, 5, 9, 5)],
            &[shared],
            vec![(20, 20, 0), (36, 20, 0)],
        );
        txn.commit();
    }
    let before = snap(&mut drc, &state, &grid);
    let vid = state.committed[0].as_ref().unwrap().via_ids[0];
    assert_eq!(state.via_owners[vid], vec![0, 1]);
    assert_eq!(
        state.committed[1].as_ref().unwrap().via_ids[0],
        vid,
        "coincident same-net via shared"
    );

    let mut txn = RouteTxn::begin(&mut drc, &mut state, &mut grid, &board, &constraints, true);
    let sp0 = txn.savepoint();
    assert!(txn.remove_task(0));
    {
        let (g, e) = txn.parts();
        assert!(e.vias[vid].is_some(), "shared via survives one removal");
        assert!(g.crosstalk.h_occ.iter().any(|&v| v != 0));
    }
    assert_eq!(txn.state().via_owners[vid], vec![1]);
    assert!(txn.state().committed[0].is_none());
    let sp_mid = txn.savepoint();
    assert!(txn.remove_task(1));
    assert!(txn.parts().1.vias[vid].is_none(), "via gone at last owner");
    txn.rollback_to(sp_mid);
    assert_eq!(txn.state().via_owners[vid], vec![1]);
    assert!(txn.state().committed[1].is_some());
    txn.rollback_to(sp0);
    txn.commit();

    let after = snap(&mut drc, &state, &grid);
    assert_eq!(after, before, "rollback restores slots, owners, crosstalk");
    assert_eq!(state.via_owners[vid], vec![0, 1]);
    assert!(drc.vias[vid].is_some());
}

fn evict_setup<'b>(
    board: &'b BoardIR,
    drc: &mut DrcEngine<'b>,
    grid: &mut RoutingGrid,
    state: &mut CopperState,
    constraints: &CompiledConstraints,
) -> (Vec<RouteTask>, Vec<Vec<TapPort>>) {
    let site1_segs = vec![seg(1, 0, 2, 2, 8, 2)];
    let site1_via = via(1, 8, 2);
    let site2_segs = vec![seg(1, 0, 2, 5, 8, 5)];
    let site2_via = via(1, 8, 5);
    let tasks = vec![
        task(0, 1, 0, TaskGoal::PlaneDrop { layer_idx: 1 }, 1_000),
        task(1, 2, 10, TaskGoal::Pad(20), 9_000),
        task(2, 2, 11, TaskGoal::Pad(21), 8_000),
        task(3, 2, 12, TaskGoal::Pad(22), 7_000),
        task(4, 3, 13, TaskGoal::Pad(23), 500),
    ];
    let ports = vec![vec![
        access_port(site1_segs, site1_via),
        access_port(site2_segs, site2_via),
    ]];
    {
        let mut txn = RouteTxn::begin(drc, state, grid, board, constraints, true);
        // Blockers 1/2 sit 200um from site1's y=2mm line.
        txn.commit_task(
            1,
            &[SegmentIR {
                ay_nm: 2_200_000,
                by_nm: 2_200_000,
                ..seg(2, 0, 2, 2, 8, 2)
            }],
            &[],
            vec![(8, 9, 0), (32, 9, 0)],
        );
        txn.commit_task(
            2,
            &[SegmentIR {
                ay_nm: 1_800_000,
                by_nm: 1_800_000,
                ..seg(2, 0, 2, 2, 8, 2)
            }],
            &[],
            vec![(8, 7, 0)],
        );
        txn.commit_task(3, &[], &[via(2, 8, 2)], vec![(32, 8, 0)]);
        txn.commit_task(
            4,
            &[SegmentIR {
                ay_nm: 5_200_000,
                by_nm: 5_200_000,
                ..seg(3, 0, 2, 5, 8, 5)
            }],
            &[],
            vec![(8, 21, 0)],
        );
        txn.commit();
    }
    (tasks, ports)
}

#[test]
fn evict_prefers_single_blocker() {
    let board = board(3);
    let constraints = CompiledConstraints::empty(&board);
    let mut grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    let mut state = CopperState::default();
    let (tasks, ports) = evict_setup(&board, &mut drc, &mut grid, &mut state, &constraints);

    assert_eq!(
        owners_of(
            &mut drc,
            &state,
            &ports[0][0].access.as_ref().unwrap().geom.segs,
            &[ports[0][0].access.as_ref().unwrap().geom.via.clone()]
        ),
        OwnerSet::Tasks(vec![1, 2, 3]),
    );
    assert_eq!(
        min_access_blockers(&mut drc, &state, &tasks, &ports, 0, 3),
        EvictPlan::Blocked(vec![4]),
        "size-1 site beats size-3 site even when max allows both"
    );
    assert_eq!(
        min_access_blockers(&mut drc, &state, &tasks, &ports, 0, 2),
        EvictPlan::Blocked(vec![4])
    );

    let site2 = ports[0][1].access.clone().unwrap();
    let mut txn = RouteTxn::begin(&mut drc, &mut state, &mut grid, &board, &constraints, true);
    assert!(txn.remove_task(4));
    txn.commit_task(
        0,
        &site2.geom.segs,
        std::slice::from_ref(&site2.geom.via),
        vec![(8, 20, 0), (32, 20, 0)],
    );
    txn.commit_task(
        4,
        &[seg(3, 0, 2, 15, 8, 15)],
        &[],
        vec![(8, 60, 0), (32, 60, 0)],
    );
    txn.commit();

    assert!(state.committed[0].is_some() && state.committed[4].is_some());
    assert!(drc.check_all().is_empty(), "{:?}", drc.check_all());
}

#[test]
fn evict_leaves_copper_alone_when_both_ends_are_live() {
    let board = board(3);
    let constraints = CompiledConstraints::empty(&board);
    let mut grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    let mut state = CopperState::default();
    let (mut tasks, mut ports) = evict_setup(&board, &mut drc, &mut grid, &mut state, &constraints);
    let before = snap(&mut drc, &state, &grid);
    let free = |y: i64| access_port(vec![seg(1, 0, 2, y, 8, y)], via(1, 8, y));
    let blocked = ports[0].clone();

    // Only the goal end is live: the source's cheapest blocker must still go.
    tasks[0].goal = TaskGoal::Pad(1);
    ports.push(vec![blocked[0].clone(), free(12)]);
    assert_eq!(
        min_access_blockers(&mut drc, &state, &tasks, &ports, 0, 2),
        EvictPlan::Blocked(vec![4])
    );
    let preferred = prefer_freed_ports(&mut drc, &state, &ports, &tasks[0], &[4]);
    assert_eq!(preferred[0][0].tap_dist_nm, ports[0][0].tap_dist_nm);
    assert_eq!(preferred[0][1].tap_dist_nm, 0, "freed port seeded for free");
    assert_eq!(preferred[1][1].tap_dist_nm, ports[1][1].tap_dist_nm);

    ports[0].push(free(9));
    assert_eq!(
        min_access_blockers(&mut drc, &state, &tasks, &ports, 0, 2),
        EvictPlan::EndsLive
    );
    assert_eq!(snap(&mut drc, &state, &grid), before, "copper untouched");

    ports[1] = vec![blocked[0].clone()];
    assert_eq!(
        min_access_blockers(&mut drc, &state, &tasks, &ports, 0, 2),
        EvictPlan::Hopeless,
        "three blockers exceed the limit"
    );
}

#[test]
fn evict_failure_restores() {
    let board = board(3);
    let constraints = CompiledConstraints::empty(&board);
    let mut grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    let mut state = CopperState::default();
    let (_tasks, _ports) = evict_setup(&board, &mut drc, &mut grid, &mut state, &constraints);
    let before = snap(&mut drc, &state, &grid);

    // Dropped txn (reroute never happens) restores exact original state.
    {
        let mut txn = RouteTxn::begin(&mut drc, &mut state, &mut grid, &board, &constraints, true);
        assert!(txn.remove_task(4));
        assert!(txn.state().committed[4].is_none());
    }
    assert_eq!(snap(&mut drc, &state, &grid), before, "drop restores");

    // Explicit rollback restores the same state.
    {
        let mut txn = RouteTxn::begin(&mut drc, &mut state, &mut grid, &board, &constraints, true);
        let sp = txn.savepoint();
        assert!(txn.remove_task(1));
        assert!(txn.remove_task(4));
        txn.rollback_to(sp);
        txn.commit();
    }
    assert_eq!(snap(&mut drc, &state, &grid), before, "rollback restores");
}
