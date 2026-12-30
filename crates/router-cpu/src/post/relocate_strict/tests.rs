use super::{relocate_smd_via_in_pads_strict, StrictRelocateCtx};
use crate::{
    config::RouterConfig,
    escape::tests::{ball_grid, board},
    geometry::connectivity::{final_connectivity_rescue, ContactMode, NetPartition},
    plane::GuardMode,
    post::{is_via_in_smd_pad, stitch_small_outer_pours},
    tasks::build_tap_ports,
    types::{AStarScratch, CommittedTask, RouteTask, TapPort, TaskGoal},
};
use drc_check::DrcEngine;
use grid_core::{BoardIR, CompiledConstraints, KeepoutIR, PadIR, PlaneIR, RoutingGrid, ViaIR};

pub(super) fn smd_pad(net_id: u32, x_nm: i64, y_nm: i64, layer_mask: u64) -> PadIR {
    let mut p = ball_grid(1, 0, 200_000).remove(0);
    (p.net_id, p.x_nm, p.y_nm, p.layer_mask) = (net_id, x_nm, y_nm, layer_mask);
    p
}

pub(super) fn via_at(net_id: u32, x_nm: i64, y_nm: i64, layers: usize) -> ViaIR {
    ViaIR {
        net_id,
        x_nm,
        y_nm,
        diameter_nm: 500_000,
        drill_nm: 250_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: layers.saturating_sub(1),
    }
}

pub(super) fn plane(
    net_id: u32,
    layer_idx: usize,
    is_inner: bool,
    b: (i64, i64, i64, i64),
) -> PlaneIR {
    PlaneIR {
        id: layer_idx,
        net_id,
        layer_idx,
        is_inner,
        polygon_nm: vec![(b.0, b.1), (b.2, b.1), (b.2, b.3), (b.0, b.3)],
        bbox_nm: b,
        area_nm2: ((b.2 - b.0) as f64) * ((b.3 - b.1) as f64),
        clearance_nm: 100_000,
        min_thickness_nm: 100_000,
        pad_connection: Default::default(),
        thermal_gap_nm: 200_000,
        thermal_bridge_width_nm: 200_000,
        thermal_min_spokes: 2,
        priority: 0,
    }
}

pub(super) fn drop_task(id: usize, src_pad_id: usize) -> RouteTask {
    drop_task_net(id, 1, src_pad_id, 1)
}

pub(super) fn drop_task_net(
    id: usize,
    net_id: u32,
    src_pad_id: usize,
    layer_idx: usize,
) -> RouteTask {
    RouteTask {
        id,
        net_id,
        class_id: 0,
        width_nm: 200_000,
        via_dia_nm: 500_000,
        via_drill_nm: 250_000,
        via_def_idx: 0,
        src_pad_id,
        goal: TaskGoal::PlaneDrop { layer_idx },
        est_dist_nm: 0,
        bbox_nm: (3_000_000, 3_000_000, 7_000_000, 7_000_000),
    }
}

pub(super) fn keepout(x0: i64, y0: i64, x1: i64, y1: i64, mask: u64) -> KeepoutIR {
    KeepoutIR {
        layer_mask: mask,
        block_tracks: true,
        block_vias: true,
        polygon_nm: vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)],
        holes_nm: vec![],
        circle: None,
        bbox_nm: (x0, y0, x1, y1),
        is_board_cutout: false,
        clearance_nm: 0,
    }
}

pub(super) struct StrictFixture<'a> {
    pub board: &'a BoardIR,
    pub grid: &'a RoutingGrid,
    pub taps: &'a [Vec<TapPort>],
    pub drc: &'a mut DrcEngine<'a>,
    pub committed: Vec<Option<CommittedTask>>,
    pub s2t: Vec<usize>,
    pub vo: Vec<Vec<usize>>,
}

impl StrictFixture<'_> {
    pub(super) fn run(&mut self, tasks: &[RouteTask], mode: GuardMode) -> usize {
        let c = CompiledConstraints::empty(self.board);
        let mut cfg = RouterConfig::default();
        cfg.phase6.plane_contacted_only = mode == GuardMode::ContactedCopper;
        let ctx = StrictRelocateCtx {
            board: self.board,
            grid: self.grid,
            tasks,
            tap_ports: self.taps,
            constraints: &c,
            cfg: &cfg,
            via_cost: 500,
            plane_layer_mult: 4,
        };
        let mut sc = AStarScratch::new(self.grid.total_cells(), self.grid.width * self.grid.height);
        relocate_smd_via_in_pads_strict(
            &ctx,
            self.drc,
            &mut self.committed,
            &mut self.s2t,
            &mut self.vo,
            &mut sc,
        )
    }
}

#[test]
fn strict_relocate_moves_plane_drop_via_off_small_smd_pad() {
    let pads = vec![
        smd_pad(1, 5_000_000, 5_000_000, 1),
        smd_pad(1, 14_000_000, 5_000_000, 2),
    ];
    let mut b = board(4, (500_000, 250_000), pads);
    b.planes
        .push(plane(1, 1, true, (0, 0, 20_000_000, 12_000_000)));
    let grid = RoutingGrid::build_roi(&b, (0, 0), 250_000, 80, 48, 20_000).unwrap();
    let mut d = DrcEngine::new(&b);
    let taps = build_tap_ports(&b, &grid, &mut d);
    let vid = d.add_via(via_at(1, 5_000_000, 5_000_000, 4));
    assert!(is_via_in_smd_pad(&b, 5_000_000, 5_000_000, 500_000));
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
    assert_eq!(NetPartition::of(&b, fx.drc, 1, ContactMode::Exact).len(), 1);
    assert!(fx.drc.check_all().is_empty());
}

#[test]
fn strict_relocate_rolls_back_and_keeps_shared_vias_unique() {
    let pads = vec![
        smd_pad(1, 5_000_000, 5_000_000, 1),
        smd_pad(1, 5_000_000, 5_000_000, 2),
    ];
    let mut b = board(4, (500_000, 250_000), pads);
    b.planes
        .push(plane(1, 1, true, (0, 0, 12_000_000, 12_000_000)));
    b.keepouts.extend([
        keepout(0, 0, 4_700_000, 12_000_000, 0b1111),
        keepout(5_300_000, 0, 12_000_000, 12_000_000, 0b1111),
        keepout(0, 0, 12_000_000, 4_700_000, 0b1111),
        keepout(0, 5_300_000, 12_000_000, 12_000_000, 0b1111),
    ]);
    let grid = RoutingGrid::build_roi(&b, (0, 0), 250_000, 48, 48, 10_000).unwrap();
    let mut d = DrcEngine::new(&b);
    let taps = build_tap_ports(&b, &grid, &mut d);
    let vid = d.add_via(via_at(1, 5_000_000, 5_000_000, 4));
    let ct = CommittedTask {
        seg_ids: vec![],
        via_ids: vec![vid],
        grid_path: vec![],
    };
    let mut fx = StrictFixture {
        board: &b,
        grid: &grid,
        taps: &taps,
        drc: &mut d,
        committed: vec![Some(ct.clone()), Some(ct)],
        s2t: vec![],
        vo: vec![vec![0, 1]],
    };
    assert_eq!(
        fx.run(&[drop_task(0, 0), drop_task(1, 1)], GuardMode::AllFragments),
        0
    );
    assert_eq!(fx.drc.vias.iter().flatten().count(), 1);
    assert_eq!(fx.vo[vid].len(), 2);
}

#[test]
fn stitch_small_outer_pours_skips_small_smd_pad_when_forbid_smd_true() {
    let mut pth = smd_pad(1, 2_000_000, 2_000_000, 0b1111);
    (pth.is_through_hole, pth.drill_nm) = (true, 300_000);
    let mut b = board(
        4,
        (500_000, 250_000),
        vec![pth, smd_pad(1, 3_000_000, 2_000_000, 1)],
    );
    b.bbox_nm = (0, 0, 20_000_000, 20_000_000);
    b.planes.push(plane(
        1,
        0,
        false,
        (1_000_000, 1_000_000, 5_000_000, 5_000_000),
    ));
    b.planes
        .push(plane(1, 1, true, (0, 0, 20_000_000, 20_000_000)));
    let grid = RoutingGrid::build(&b, 250_000);
    let mut d = DrcEngine::new(&b);
    assert_eq!(
        stitch_small_outer_pours(&b, &grid, &mut d, &CompiledConstraints::empty(&b), true),
        1
    );
    assert!(d
        .vias
        .iter()
        .flatten()
        .all(|v| !is_via_in_smd_pad(&b, v.x_nm, v.y_nm, v.diameter_nm)));
}

#[test]
fn rescue_prefers_off_pad_via_when_strict_smd_enabled() {
    let b = board(
        2,
        (500_000, 250_000),
        vec![
            smd_pad(1, 2_000_000, 5_000_000, 1),
            smd_pad(1, 8_000_000, 5_000_000, 2),
        ],
    );
    let grid = RoutingGrid::build_roi(&b, (0, 0), 250_000, 44, 40, 10_000).unwrap();
    let mut d = DrcEngine::new(&b);
    let taps = build_tap_ports(&b, &grid, &mut d);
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
    assert_eq!(NetPartition::of(&b, &d, 1, ContactMode::Exact).len(), 1);
}
