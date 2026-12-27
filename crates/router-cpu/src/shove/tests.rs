use super::*;
use crate::geometry::connectivity::{ContactMode, NetPartition};
use crate::transaction::{
    tests::{board, pad, seg, MM},
    CopperState, RouteTxn,
};
use drc_check::DrcEngine;
use grid_core::RoutingGrid;

fn fixture(shared: bool) -> BoardIR {
    let mut b = board(3);
    b.pads = vec![pad(0, 1, 2, 5), pad(1, 1, 12, 5)];
    if shared {
        b.pads[1].layer_mask = 2;
    }
    b.nets[0].pad_ids = vec![0, 1];
    b
}

fn horizontal(net: u32, y: i64) -> SegmentIR {
    SegmentIR {
        ay_nm: y,
        by_nm: y,
        ..seg(net, 0, 4, 0, 10, 0)
    }
}

fn run_segment() -> (String, u32) {
    let b = fixture(false);
    let mut d = DrcEngine::new(&b);
    let s = seg(1, 0, 2, 5, 12, 5);
    d.add_segment(s.clone());
    let before = NetPartition::of(&b, &d, 1, ContactMode::Exact);
    assert_eq!(before.len(), 1);
    let c = CompiledConstraints::empty(&b);
    let mut env = ShoveEnv {
        board: &b,
        constraints: &c,
        protected_nets: &HashSet::from([1]),
        allow_via_in_pad: false,
    };
    let route = horizontal(2, 5_300_000);
    let intruder = [Copper::Segment(route.clone())];
    let mut t = DrcTxn::begin(&mut d);
    let lim = ShoveLimits::default();
    assert_eq!(
        try_shove(&mut t, &env, &intruder, &lim).unwrap_err(),
        ShoveFail::Protected
    );
    let empty = HashSet::new();
    env.protected_nets = &empty;
    t.query().fixed_seg_count = 1;
    assert_eq!(
        try_shove(&mut t, &env, &intruder, &lim).unwrap_err(),
        ShoveFail::Fixed
    );
    t.query().fixed_seg_count = 0;
    assert_eq!(
        format!("{:?}", t.query().segs),
        format!("{:?}", vec![Some(s)])
    );
    let stats = try_shove(&mut t, &env, &intruder, &lim).unwrap();
    assert_eq!(stats.moved_segs, 1);
    let d = t.query();
    let pieces: Vec<_> = d.segs.iter().flatten().collect();
    assert_eq!(pieces.len(), 3);
    assert_eq!((pieces[0].ax_nm, pieces[0].ay_nm), (2 * MM, 5 * MM));
    assert_eq!(pieces[1].ay_nm, 4_899_000);
    assert_eq!((pieces[2].bx_nm, pieces[2].by_nm), (12 * MM, 5 * MM));
    assert_eq!(before, NetPartition::of(&b, d, 1, ContactMode::Exact));
    t.add_segment(route);
    let d = t.query();
    assert!(d.check_all().is_empty());
    (format!("{:?}", d.segs), stats.queries)
}

#[test]
fn t47_segment_jogs_are_deterministic() {
    assert_eq!(run_segment(), run_segment());
}

fn snapshot(d: &mut DrcEngine, state: &CopperState, g: &RoutingGrid) -> String {
    let f = &g.crosstalk;
    let errors = d.check_all();
    format!(
        "{:?}",
        (&d.segs, &d.vias, errors, state, &f.h_occ, &f.v_occ, &f.h_owner, &f.v_owner)
    )
}

fn run_shared() -> (String, u32) {
    let mut b = fixture(true);
    for (id, x) in [(2, 4), (3, 10)] {
        let mut p = pad(id, 2, x, 5);
        p.y_nm = 5_450_000;
        p.hx_nm = 100_000;
        p.hy_nm = 100_000;
        p.bound_r_nm = 100_000;
        p.corner_r_nm = 100_000;
        b.pads.push(p);
        b.nets[1].pad_ids.push(id);
    }
    let c = CompiledConstraints::empty(&b);
    let mut d = DrcEngine::new(&b);
    let mut g = RoutingGrid::build(&b, 250_000);
    let mut state = CopperState::default();
    let via = shared_via();
    let mut t = RouteTxn::begin(&mut d, &mut state, &mut g, &b, &c, true);
    t.commit_task(
        0,
        &[seg(1, 0, 2, 5, 7, 5)],
        std::slice::from_ref(&via),
        vec![],
    );
    t.commit_task(1, &[seg(1, 1, 7, 5, 12, 5)], &[via], vec![]);
    t.commit();
    let env = ShoveEnv {
        board: &b,
        constraints: &c,
        protected_nets: &HashSet::new(),
        allow_via_in_pad: false,
    };
    let route = horizontal(2, 5_450_000);
    let intruder = [Copper::Segment(route.clone())];
    let before = snapshot(&mut d, &state, &g);
    let part = NetPartition::of(&b, &d, 1, ContactMode::Exact);
    assert_eq!(part.len(), 1);
    for budget in [1, 2000] {
        let mut t = RouteTxn::begin(&mut d, &mut state, &mut g, &b, &c, true);
        let sp = t.savepoint();
        let result = try_shove_route_txn(
            &mut t,
            &env,
            &intruder,
            &ShoveLimits {
                max_queries: budget,
                ..Default::default()
            },
        );
        if budget == 1 {
            assert_eq!(result.unwrap_err(), ShoveFail::Budget)
        } else {
            result.unwrap();
            t.rollback_to(sp);
        }
        t.commit();
        assert_eq!(before, snapshot(&mut d, &state, &g));
    }
    let mut t = RouteTxn::begin(&mut d, &mut state, &mut g, &b, &c, true);
    let stats = try_shove_route_txn(&mut t, &env, &intruder, &Default::default()).unwrap();
    assert_eq!((stats.moved_segs, stats.moved_vias), (2, 1));
    t.commit_task(2, &[route], &[], vec![]);
    t.commit();
    assert_eq!(NetPartition::of(&b, &d, 2, ContactMode::Exact).len(), 1);
    let vid = state.committed[0].as_ref().unwrap().via_ids[0];
    assert_eq!(state.via_owners[vid], vec![0, 1]);
    assert!(state.via_owners[0].is_empty());
    assert_eq!(d.vias[vid].as_ref().unwrap().y_nm, 4_850_000);
    for i in 0..2 {
        let task = state.committed[i].as_ref().unwrap();
        assert_eq!(task.via_ids, [vid]);
        for &id in &task.seg_ids {
            assert_eq!(state.seg_to_task[id], i);
            assert!(d.segs[id].is_some());
        }
    }
    assert_eq!(part, NetPartition::of(&b, &d, 1, ContactMode::Exact));
    assert!(d.check_all().is_empty());
    (snapshot(&mut d, &state, &g), stats.queries)
}

#[test]
fn t48_shared_via_owners_and_rollback() {
    assert_eq!(run_shared(), run_shared());
}

#[test]
fn cascade_respects_depth_move_and_displacement_limits() {
    let b = board(3);
    let mut d = DrcEngine::new(&b);
    d.add_segment(horizontal(1, 5 * MM));
    d.add_segment(SegmentIR {
        ay_nm: 4_550_000,
        by_nm: 4_550_000,
        ..seg(3, 0, 2, 0, 12, 0)
    });
    let c = CompiledConstraints::empty(&b);
    let env = ShoveEnv {
        board: &b,
        constraints: &c,
        protected_nets: &HashSet::new(),
        allow_via_in_pad: false,
    };
    let route = [Copper::Segment(SegmentIR {
        ay_nm: 5_300_000,
        by_nm: 5_300_000,
        ..seg(2, 0, 5, 0, 9, 0)
    })];
    let mut t = DrcTxn::begin(&mut d);
    let before = format!("{:?}", t.query().segs);
    for (limits, error) in [
        (
            ShoveLimits {
                depth: 1,
                ..Default::default()
            },
            ShoveFail::Depth,
        ),
        (
            ShoveLimits {
                max_moved: 1,
                ..Default::default()
            },
            ShoveFail::Budget,
        ),
        (
            ShoveLimits {
                max_disp_nm: 100_000,
                ..Default::default()
            },
            ShoveFail::Displacement,
        ),
    ] {
        assert_eq!(try_shove(&mut t, &env, &route, &limits).unwrap_err(), error);
        assert_eq!(before, format!("{:?}", t.query().segs));
    }
    assert_eq!(
        try_shove(&mut t, &env, &route, &Default::default())
            .unwrap()
            .moved_segs,
        2
    );
    assert!(t.query().check_all().is_empty());
}

fn shared_via() -> ViaIR {
    ViaIR {
        net_id: 1,
        x_nm: 7 * MM,
        y_nm: 5 * MM,
        diameter_nm: 600_000,
        drill_nm: 300_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 1,
    }
}

#[test]
fn via_rejects_forbidden_net_and_layer() {
    let mut b = board(2);
    let mut c = CompiledConstraints::empty(&b);
    for forbidden_net in [true, false] {
        if forbidden_net {
            b.rules.dru_disallowed_via_nets.push(1)
        } else {
            b.rules.dru_disallowed_via_nets.clear();
            c.strict_no_foreign[1] = true;
        }
        let mut d = DrcEngine::new(&b);
        d.add_via(shared_via());
        let env = ShoveEnv {
            board: &b,
            constraints: &c,
            protected_nets: &HashSet::new(),
            allow_via_in_pad: false,
        };
        let mut t = DrcTxn::begin(&mut d);
        let intruder = [Copper::Segment(horizontal(2, 5_450_000))];
        assert_eq!(
            try_shove(&mut t, &env, &intruder, &Default::default()).unwrap_err(),
            ShoveFail::Fixed
        );
        assert_eq!(t.query().vias.len(), 1);
        assert!(t.query().vias[0].is_some());
    }
}

#[test]
fn interior_branch_disconnect_rolls_back() {
    let mut b = fixture(false);
    b.pads.push(pad(2, 1, 7, 2));
    b.nets[0].pad_ids.push(2);
    let c = CompiledConstraints::empty(&b);
    let env = ShoveEnv {
        board: &b,
        constraints: &c,
        protected_nets: &HashSet::new(),
        allow_via_in_pad: false,
    };
    let mut d = DrcEngine::new(&b);
    d.add_segment(seg(1, 0, 2, 5, 12, 5));
    d.add_segment(seg(1, 0, 7, 2, 7, 5));
    let before = format!("{:?}", d.segs);
    let intruder = [Copper::Segment(SegmentIR {
        bx_nm: 6 * MM,
        ..horizontal(2, 4_900_000)
    })];
    let mut t = DrcTxn::begin(&mut d);
    assert_eq!(
        try_shove(&mut t, &env, &intruder, &Default::default()).unwrap_err(),
        ShoveFail::Partition
    );
    assert_eq!(before, format!("{:?}", t.query().segs));
}

#[test]
fn zero_net_obstacle_is_fixed_not_panic() {
    let b = fixture(false);
    let c = CompiledConstraints::empty(&b);
    let env = ShoveEnv {
        board: &b,
        constraints: &c,
        protected_nets: &HashSet::new(),
        allow_via_in_pad: false,
    };
    let mut d = DrcEngine::new(&b);
    d.add_segment(seg(0, 0, 2, 5, 12, 5));
    let before = format!("{:?}", d.segs);
    let intruder = [Copper::Segment(horizontal(2, 5_300_000))];
    let mut t = DrcTxn::begin(&mut d);
    assert_eq!(
        try_shove(&mut t, &env, &intruder, &Default::default()).unwrap_err(),
        ShoveFail::Fixed
    );
    assert_eq!(before, format!("{:?}", t.query().segs));
}

#[test]
fn alternate_bend_clears_parallel_intruder_without_losing_via_contacts() {
    let b = fixture(true);
    let c = CompiledConstraints::empty(&b);
    let env = ShoveEnv {
        board: &b,
        constraints: &c,
        protected_nets: &HashSet::new(),
        allow_via_in_pad: false,
    };
    let mut d = DrcEngine::new(&b);
    d.add_segment(seg(1, 0, 2, 5, 7, 5));
    d.add_segment(seg(1, 1, 7, 5, 12, 5));
    d.add_via(shared_via());
    let before = NetPartition::of(&b, &d, 1, ContactMode::Exact);
    let initial = format!("{:?} {:?}", d.segs, d.vias);
    let intruder = [Copper::Segment(horizontal(2, 5_250_000))];
    for (alternate_bend, max_queries) in [(false, 2000), (true, 2), (true, 2000)] {
        let limits = ShoveLimits {
            alternate_bend,
            max_queries,
            ..Default::default()
        };
        let mut t = DrcTxn::begin(&mut d);
        let result = try_shove(&mut t, &env, &intruder, &limits);
        if !alternate_bend || max_queries == 2 {
            if alternate_bend {
                assert_eq!(result.unwrap_err(), ShoveFail::Budget);
            } else {
                assert!(result.is_err());
            }
            let state = t.query();
            assert_eq!(initial, format!("{:?} {:?}", state.segs, state.vias));
        } else {
            assert_eq!(result.unwrap().moved_vias, 1);
            t.add_segment(horizontal(2, 5_250_000));
            assert!(t.query().check_all().is_empty());
            assert_eq!(
                before,
                NetPartition::of(&b, t.query(), 1, ContactMode::Exact)
            );
        }
    }
}

#[test]
fn axial_first_uses_only_nonempty_orthogonal_and_diagonal_legs() {
    let b = board(1);
    let v = shared_via();
    for (x, y, n) in [(7, 8, 1), (4, 2, 1), (5, 9, 2), (12, 4, 2)] {
        let s = seg(1, 0, 7, 5, x, y);
        let path = via::follow(&b, &s, true, &v, true);
        assert_eq!(path.len(), n);
        let mut start = (v.x_nm, v.y_nm);
        for (i, p) in path.iter().enumerate() {
            assert_eq!(start, (p.ax_nm, p.ay_nm));
            let (dx, dy) = ((p.bx_nm - p.ax_nm).abs(), (p.by_nm - p.ay_nm).abs());
            assert!(dx + dy > 0);
            if n == 2 && i == 0 {
                assert_eq!(dx.min(dy), 0);
            } else {
                assert!(dx == dy || dx.min(dy) == 0);
            }
            start = (p.bx_nm, p.by_nm);
        }
        assert_eq!(start, (s.bx_nm, s.by_nm));
    }
}
