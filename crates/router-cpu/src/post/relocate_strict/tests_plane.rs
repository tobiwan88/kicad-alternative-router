use super::{
    search::affected_plane_nets,
    tests::{drop_task, drop_task_net, keepout, plane, smd_pad, via_at, StrictFixture},
};
use crate::{
    escape::tests::board,
    plane::{GuardMode, PlaneGuard},
    tasks::build_tap_ports,
    types::CommittedTask,
};
use drc_check::DrcEngine;
use grid_core::{RoutingGrid, SegmentIR};
use std::collections::BTreeSet;

#[test]
fn incremental_plane_guard_matches_fresh_capture_after_update() {
    let mut b = board(
        4,
        (500_000, 250_000),
        vec![
            smd_pad(1, 5_000_000, 5_000_000, 1),
            smd_pad(1, 14_000_000, 5_000_000, 2),
        ],
    );
    b.planes
        .push(plane(1, 1, true, (0, 0, 20_000_000, 12_000_000)));
    let mut d = DrcEngine::new(&b);
    let v1 = d.add_via(via_at(1, 5_000_000, 5_000_000, 4));
    let mut pg = PlaneGuard::capture_with(&b, &d, GuardMode::ContactedCopper);
    d.remove_via(v1);
    d.add_segment(SegmentIR {
        net_id: 1,
        layer_idx: 0,
        width_nm: 200_000,
        ax_nm: 5_000_000,
        ay_nm: 5_000_000,
        bx_nm: 6_000_000,
        by_nm: 5_000_000,
    });
    d.add_via(via_at(1, 6_000_000, 5_000_000, 4));
    let affected = BTreeSet::from([1u32]);
    let updates = pg.check_and_prepare(&b, &d, &affected).unwrap();
    pg.apply_updates(updates);
    let fresh = PlaneGuard::capture_with(&b, &d, GuardMode::ContactedCopper);
    assert_eq!(pg.regression(&b, &d), fresh.regression(&b, &d));
    d.add_segment(SegmentIR {
        net_id: 2,
        layer_idx: 1,
        width_nm: 300_000,
        ax_nm: 10_000_000,
        ay_nm: 0,
        bx_nm: 10_000_000,
        by_nm: 12_000_000,
    });
    assert_eq!(pg.regression(&b, &d), fresh.regression(&b, &d));
}

fn build_rollback_board(with_p1: bool) -> grid_core::BoardIR {
    let mut b = board(
        4,
        (500_000, 250_000),
        vec![
            smd_pad(1, 3_000_000, 5_000_000, 0b1000),
            smd_pad(2, 5_500_000, 5_000_000, 0b0001),
        ],
    );
    if with_p1 {
        let mut p1 = plane(1, 1, true, (2_500_000, 4_500_000, 12_000_000, 5_500_000));
        p1.pad_connection = grid_core::ZoneConnection::Solid;
        p1.clearance_nm = 1_200_000;
        b.planes.push(p1);
    }
    b.planes
        .push(plane(2, 2, true, (0, 0, 14_000_000, 10_000_000)));
    // Box in task 0 (net 1) on layer 3 only; leave layer 0 and through-vias open.
    for (x0, y0, x1, y1) in [
        (0, 0, 2_900_000, 10_000_000),
        (3_100_000, 0, 14_000_000, 10_000_000),
        (0, 0, 14_000_000, 4_900_000),
        (0, 5_100_000, 14_000_000, 10_000_000),
    ] {
        let mut k = keepout(x0, y0, x1, y1, 0b1000);
        k.block_vias = false;
        b.keepouts.push(k);
    }
    // Leave only (3.7..4.7, 4.4..5.6) open for vias so task 1 targets ~4.25 mm.
    for (x0, y0, x1, y1) in [
        (0, 0, 3_700_000, 10_000_000),
        (4_700_000, 0, 14_000_000, 10_000_000),
        (0, 0, 14_000_000, 4_400_000),
        (0, 5_600_000, 14_000_000, 10_000_000),
    ] {
        let mut k = keepout(x0, y0, x1, y1, 0b1111);
        k.block_tracks = false;
        b.keepouts.push(k);
    }
    b
}

#[test]
fn rollback_preserves_slot_ids_for_subsequent_contacted_copper_guard() {
    let tasks = [drop_task(0, 0), drop_task_net(1, 2, 1, 2)];

    // Positive control without p1: task 0 rolls back, task 1 relocates cleanly to ~4.25 mm.
    let b_ctrl = build_rollback_board(false);
    let g_ctrl = RoutingGrid::build_roi(&b_ctrl, (0, 0), 250_000, 56, 40, 20_000).unwrap();
    let mut d_ctrl = DrcEngine::new(&b_ctrl);
    let t_ctrl = build_tap_ports(&b_ctrl, &g_ctrl, &mut d_ctrl);
    let v0_c = d_ctrl.add_via(via_at(1, 3_000_000, 5_000_000, 4));
    let _v1_c = d_ctrl.add_via(via_at(1, 11_500_000, 5_000_000, 4));
    let v2_c = d_ctrl.add_via(via_at(2, 5_500_000, 5_000_000, 4));
    let mut fx_ctrl = StrictFixture {
        board: &b_ctrl,
        grid: &g_ctrl,
        taps: &t_ctrl,
        drc: &mut d_ctrl,
        committed: vec![
            Some(CommittedTask {
                seg_ids: vec![],
                via_ids: vec![v0_c],
                grid_path: vec![],
            }),
            Some(CommittedTask {
                seg_ids: vec![],
                via_ids: vec![v2_c],
                grid_path: vec![],
            }),
        ],
        s2t: vec![],
        vo: vec![vec![0], vec![], vec![1]],
    };
    assert_eq!(fx_ctrl.run(&tasks, GuardMode::ContactedCopper), 1);
    let moved_v2 = fx_ctrl
        .drc
        .vias
        .iter()
        .flatten()
        .find(|v| v.net_id == 2)
        .unwrap()
        .clone();

    // Guarded case with p1: task 0 rolls back keeping exact slot v0, rejecting task 1 by ID.
    let b_guard = build_rollback_board(true);
    let g_guard = RoutingGrid::build_roi(&b_guard, (0, 0), 250_000, 56, 40, 20_000).unwrap();
    let mut d_guard = DrcEngine::new(&b_guard);
    let t_guard = build_tap_ports(&b_guard, &g_guard, &mut d_guard);
    let v0 = d_guard.add_via(via_at(1, 3_000_000, 5_000_000, 4));
    let v1_remote = d_guard.add_via(via_at(1, 11_500_000, 5_000_000, 4));
    let v2 = d_guard.add_via(via_at(2, 5_500_000, 5_000_000, 4));
    let pg = PlaneGuard::capture_with(&b_guard, &d_guard, GuardMode::ContactedCopper);
    let mut fx = StrictFixture {
        board: &b_guard,
        grid: &g_guard,
        taps: &t_guard,
        drc: &mut d_guard,
        committed: vec![
            Some(CommittedTask {
                seg_ids: vec![],
                via_ids: vec![v0],
                grid_path: vec![],
            }),
            Some(CommittedTask {
                seg_ids: vec![],
                via_ids: vec![v2],
                grid_path: vec![],
            }),
        ],
        s2t: vec![],
        vo: vec![vec![0], vec![], vec![1]],
    };
    assert_eq!(fx.run(&tasks, GuardMode::ContactedCopper), 0);
    assert!(fx.drc.vias[v0].is_some());
    assert!(fx.drc.vias[v1_remote].is_some());
    assert!(fx.drc.vias[v2].is_some());

    // Prove directly that the cached slot ID v0 triggers `copper_lost N1` (not group count).
    fx.drc.remove_via(v2);
    fx.drc.add_via(moved_v2);
    assert_eq!(
        pg.regression(&b_guard, fx.drc).as_deref(),
        Some("copper_lost N1")
    );
}

#[test]
fn affected_plane_nets_covers_foreign_pour_clearance_over_2mm() {
    let mut b = board(
        4,
        (500_000, 250_000),
        vec![
            smd_pad(1, 5_000_000, 5_000_000, 1),
            smd_pad(2, 8_500_000, 5_000_000, 2),
            smd_pad(2, 15_000_000, 5_000_000, 2),
        ],
    );
    let mut p2 = plane(2, 1, true, (8_000_000, 4_000_000, 16_000_000, 6_000_000));
    p2.clearance_nm = 3_000_000;
    b.planes.push(p2);
    // Candidate via at (5.5, 5.0) is 2.5 mm from net 2's pour bbox, inside its 3 mm clearance.
    let cand_via = via_at(1, 5_500_000, 5_000_000, 4);
    let nets = affected_plane_nets(&b, 1, &[], &[], &[], std::slice::from_ref(&cand_via));
    assert!(nets.contains(&2));
    for (x0, y0, x1, y1) in [
        (0, 0, 5_100_000, 12_000_000),
        (5_900_000, 0, 20_000_000, 12_000_000),
        (0, 0, 20_000_000, 4_500_000),
        (0, 5_500_000, 20_000_000, 12_000_000),
    ] {
        let mut k = keepout(x0, y0, x1, y1, 0b1111);
        k.block_tracks = false;
        b.keepouts.push(k);
    }
    b.planes
        .push(plane(1, 2, true, (0, 0, 20_000_000, 12_000_000)));
    let grid = RoutingGrid::build_roi(&b, (0, 0), 250_000, 80, 48, 20_000).unwrap();
    let mut d = DrcEngine::new(&b);
    let taps = build_tap_ports(&b, &grid, &mut d);
    let v0 = d.add_via(via_at(1, 5_000_000, 5_000_000, 4));
    let mut fx = StrictFixture {
        board: &b,
        grid: &grid,
        taps: &taps,
        drc: &mut d,
        committed: vec![Some(CommittedTask {
            seg_ids: vec![],
            via_ids: vec![v0],
            grid_path: vec![],
        })],
        s2t: vec![],
        vo: vec![vec![0]],
    };
    assert_eq!(
        fx.run(&[drop_task_net(0, 1, 0, 2)], GuardMode::ContactedCopper),
        0
    );
    assert!(fx.drc.vias[v0].is_some());
}
