use super::tests::{drop_task, keepout, plane, smd_pad, via_at, StrictFixture};
use crate::{
    escape::{tests::board, AccessGeom, AccessPort},
    geometry::{connectivity::final_connectivity_rescue, remove_task_copper},
    plane::GuardMode,
    post::is_via_in_smd_pad,
    tasks::build_tap_ports,
    types::{AStarScratch, CommittedTask, TapPort},
};
use drc_check::DrcEngine;
use grid_core::{CompiledConstraints, PadIR, RoutingGrid, SegmentIR};
use std::sync::Arc;

fn smd_access_port(grid: &RoutingGrid, pad: &PadIR, layer: usize, vx: i64, vy: i64) -> TapPort {
    let (gx, gy) = grid.nm_to_cell_clamped(vx, vy);
    let mut p = TapPort::plain(gx, gy, layer, 0);
    p.access = Some(Arc::new(AccessPort {
        geom: Arc::new(AccessGeom {
            pad_id: pad.id,
            segs: vec![SegmentIR {
                net_id: pad.net_id,
                layer_idx: pad.layer_mask.trailing_zeros() as usize,
                width_nm: 200_000,
                ax_nm: pad.x_nm,
                ay_nm: pad.y_nm,
                bx_nm: vx,
                by_nm: vy,
            }],
            via: via_at(pad.net_id, vx, vy, grid.layers),
        }),
        stub: vec![],
        assigned: false,
    }));
    p
}

#[test]
fn strict_relocate_excludes_smd_access_port_and_routes_off_pad() {
    let mut p0 = smd_pad(1, 5_000_000, 5_000_000, 1);
    p0.id = 0;
    let mut b = board(
        4,
        (500_000, 250_000),
        vec![p0, smd_pad(1, 14_000_000, 5_000_000, 2)],
    );
    b.planes
        .push(plane(1, 1, true, (0, 0, 20_000_000, 12_000_000)));
    let grid = RoutingGrid::build_roi(&b, (0, 0), 250_000, 80, 48, 20_000).unwrap();
    let mut d = DrcEngine::new(&b);
    let mut taps = build_tap_ports(&b, &grid, &mut d);
    taps[0].insert(
        0,
        smd_access_port(&grid, &b.pads[0], 1, 5_000_000, 5_000_000),
    );
    let vid = d.add_via(via_at(1, 5_000_000, 5_000_000, 4));
    let mut fx = StrictFixture {
        board: &b,
        grid: &grid,
        taps: &taps,
        drc: &mut d,
        committed: vec![Some(CommittedTask {
            seg_ids: vec![],
            via_ids: vec![vid],
            grid_path: vec![],
        })],
        s2t: vec![],
        vo: vec![vec![0]],
    };
    assert_eq!(fx.run(&[drop_task(0, 0)], GuardMode::AllFragments), 1);
    assert!(fx.drc.vias.iter().flatten().all(|v| !is_via_in_smd_pad(
        &b,
        v.x_nm,
        v.y_nm,
        v.diameter_nm
    )));
}

#[test]
fn rescue_strict_excludes_explicit_smd_access_port() {
    let mut p0 = smd_pad(1, 2_000_000, 5_000_000, 1);
    p0.id = 0;
    let b = board(
        2,
        (500_000, 250_000),
        vec![p0, smd_pad(1, 8_000_000, 5_000_000, 2)],
    );
    let grid = RoutingGrid::build_roi(&b, (0, 0), 250_000, 44, 40, 10_000).unwrap();
    let mut d = DrcEngine::new(&b);
    let mut taps = build_tap_ports(&b, &grid, &mut d);
    taps[0].insert(
        0,
        smd_access_port(&grid, &b.pads[0], 1, 2_000_000, 5_000_000),
    );
    let mut sc = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    assert_eq!(
        final_connectivity_rescue(
            &b,
            &grid,
            &mut d,
            &taps,
            &CompiledConstraints::empty(&b),
            65,
            &mut sc,
            true
        ),
        1
    );
    assert!(d
        .vias
        .iter()
        .flatten()
        .all(|v| !is_via_in_smd_pad(&b, v.x_nm, v.y_nm, v.diameter_nm)));
}

#[test]
fn strict_relocate_records_owner_on_reused_existing_via() {
    let mut b = board(
        4,
        (500_000, 250_000),
        vec![
            smd_pad(1, 4_500_000, 5_000_000, 1),
            smd_pad(1, 7_000_000, 5_000_000, 1),
        ],
    );
    b.planes
        .push(plane(1, 1, true, (0, 0, 16_000_000, 12_000_000)));
    for (x0, y0, x1, y1) in [
        (0, 0, 5_200_000, 12_000_000),
        (6_300_000, 0, 16_000_000, 12_000_000),
        (0, 0, 16_000_000, 4_450_000),
        (0, 5_550_000, 16_000_000, 12_000_000),
    ] {
        let mut k = keepout(x0, y0, x1, y1, 0b1111);
        k.block_tracks = false;
        b.keepouts.push(k);
    }
    let grid = RoutingGrid::build_roi(&b, (0, 0), 250_000, 64, 48, 20_000).unwrap();
    let mut d = DrcEngine::new(&b);
    let taps = build_tap_ports(&b, &grid, &mut d);
    let v_smd = d.add_via(via_at(1, 4_500_000, 5_000_000, 4));
    let v_off = d.add_via(via_at(1, 5_750_000, 5_000_000, 4));
    let mut fx = StrictFixture {
        board: &b,
        grid: &grid,
        taps: &taps,
        drc: &mut d,
        committed: vec![
            Some(CommittedTask {
                seg_ids: vec![],
                via_ids: vec![v_smd],
                grid_path: vec![],
            }),
            Some(CommittedTask {
                seg_ids: vec![],
                via_ids: vec![v_off],
                grid_path: vec![],
            }),
        ],
        s2t: vec![],
        vo: vec![vec![0], vec![1]],
    };
    assert_eq!(
        fx.run(&[drop_task(0, 0), drop_task(1, 1)], GuardMode::AllFragments),
        1
    );
    assert_eq!(fx.drc.vias.iter().flatten().count(), 1);
    assert!(fx.vo[v_off].contains(&0) && fx.vo[v_off].contains(&1));
    let ct1 = fx.committed[1].take().unwrap();
    remove_task_copper(
        fx.drc,
        &mut fx.s2t,
        &mut fx.vo,
        &ct1.seg_ids,
        &ct1.via_ids,
        1,
    );
    assert!(fx.drc.vias[v_off].is_some());
}

#[test]
fn strict_relocate_counts_physical_shared_via_removal_only_once() {
    let mut b1 = board(
        4,
        (500_000, 250_000),
        vec![
            smd_pad(1, 5_000_000, 5_000_000, 1),
            smd_pad(1, 5_000_000, 5_000_000, 4),
        ],
    );
    b1.planes
        .push(plane(1, 1, true, (0, 0, 12_000_000, 12_000_000)));
    for (x0, y0, x1, y1) in [
        (0, 0, 4_900_000, 12_000_000),
        (5_100_000, 0, 12_000_000, 12_000_000),
        (0, 0, 12_000_000, 4_900_000),
        (0, 5_100_000, 12_000_000, 12_000_000),
    ] {
        let mut k = keepout(x0, y0, x1, y1, 0b0100);
        k.block_vias = false;
        b1.keepouts.push(k);
    }
    let g1 = RoutingGrid::build_roi(&b1, (0, 0), 250_000, 48, 48, 10_000).unwrap();
    let mut d1 = DrcEngine::new(&b1);
    let t1 = build_tap_ports(&b1, &g1, &mut d1);
    let vid1 = d1.add_via(via_at(1, 5_000_000, 5_000_000, 4));
    let ct1 = CommittedTask {
        seg_ids: vec![],
        via_ids: vec![vid1],
        grid_path: vec![],
    };
    let mut fx1 = StrictFixture {
        board: &b1,
        grid: &g1,
        taps: &t1,
        drc: &mut d1,
        committed: vec![Some(ct1.clone()), Some(ct1)],
        s2t: vec![],
        vo: vec![vec![0, 1]],
    };
    assert_eq!(
        fx1.run(&[drop_task(0, 0), drop_task(1, 1)], GuardMode::AllFragments),
        0
    );
    assert!(fx1.drc.vias[vid1].is_some());
    assert_eq!(fx1.vo[vid1], vec![1]);
    assert!(fx1.committed[0]
        .as_ref()
        .unwrap()
        .via_ids
        .iter()
        .all(|&v| v != vid1));

    let mut b2 = board(
        4,
        (500_000, 250_000),
        vec![
            smd_pad(1, 5_000_000, 5_000_000, 1),
            smd_pad(1, 5_000_000, 5_000_000, 2),
        ],
    );
    b2.planes
        .push(plane(1, 1, true, (0, 0, 12_000_000, 12_000_000)));
    let g2 = RoutingGrid::build_roi(&b2, (0, 0), 250_000, 48, 48, 10_000).unwrap();
    let mut d2 = DrcEngine::new(&b2);
    let t2 = build_tap_ports(&b2, &g2, &mut d2);
    let vid2 = d2.add_via(via_at(1, 5_000_000, 5_000_000, 4));
    let ct2 = CommittedTask {
        seg_ids: vec![],
        via_ids: vec![vid2],
        grid_path: vec![],
    };
    let mut fx2 = StrictFixture {
        board: &b2,
        grid: &g2,
        taps: &t2,
        drc: &mut d2,
        committed: vec![Some(ct2.clone()), Some(ct2)],
        s2t: vec![],
        vo: vec![vec![0, 1]],
    };
    assert_eq!(
        fx2.run(&[drop_task(0, 0), drop_task(1, 1)], GuardMode::AllFragments),
        1
    );
    assert!(fx2.drc.vias.iter().flatten().all(|v| !is_via_in_smd_pad(
        &b2,
        v.x_nm,
        v.y_nm,
        v.diameter_nm
    )));
}

#[test]
fn strict_relocate_multi_via_task_counts_only_unshared_removed_smd_via() {
    let mut b = board(
        4,
        (500_000, 250_000),
        vec![
            smd_pad(1, 5_000_000, 5_000_000, 1),
            smd_pad(1, 7_000_000, 5_000_000, 4),
        ],
    );
    b.planes
        .push(plane(1, 1, true, (0, 0, 14_000_000, 12_000_000)));
    for (x0, y0, x1, y1) in [
        (0, 0, 6_900_000, 12_000_000),
        (7_100_000, 0, 14_000_000, 12_000_000),
        (0, 0, 14_000_000, 4_900_000),
        (0, 5_100_000, 14_000_000, 12_000_000),
    ] {
        let mut k = keepout(x0, y0, x1, y1, 0b0100);
        k.block_vias = false;
        b.keepouts.push(k);
    }
    let g = RoutingGrid::build_roi(&b, (0, 0), 250_000, 56, 48, 20_000).unwrap();
    let mut d = DrcEngine::new(&b);
    let taps = build_tap_ports(&b, &g, &mut d);
    let v_sole = d.add_via(via_at(1, 5_000_000, 5_000_000, 4));
    let v_shared = d.add_via(via_at(1, 7_000_000, 5_000_000, 4));
    let mut fx = StrictFixture {
        board: &b,
        grid: &g,
        taps: &taps,
        drc: &mut d,
        committed: vec![
            Some(CommittedTask {
                seg_ids: vec![],
                via_ids: vec![v_sole, v_shared],
                grid_path: vec![],
            }),
            Some(CommittedTask {
                seg_ids: vec![],
                via_ids: vec![v_shared],
                grid_path: vec![],
            }),
        ],
        s2t: vec![],
        vo: vec![vec![0], vec![0, 1]],
    };
    assert_eq!(
        fx.run(&[drop_task(0, 0), drop_task(1, 1)], GuardMode::AllFragments),
        1
    );
    assert!(fx.drc.vias[v_sole].is_none());
    assert!(fx.drc.vias[v_shared].is_some());
    assert_eq!(fx.vo[v_shared], vec![1]);
}
