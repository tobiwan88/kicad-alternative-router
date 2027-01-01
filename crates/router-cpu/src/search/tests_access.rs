use super::astar_drc::astar_hard_blocked_exact;
use super::{astar_hard_blocked, astar_pathfinder, HardBlockedOpts};
use crate::escape::{port_cost, AccessGeom, AccessPort};
use crate::geometry::connectivity::{ContactMode, NetPartition};
use crate::geometry::{commit_geometry, path_to_geometry};
use crate::pipeline::ripup::{
    access_landings, route_task_drc_clean_seeded, seg_matches, stamp_committed_into_dyn,
};
use crate::types::{AStarScratch, GridPath, RouteTask, TapPort, TaskGoal};
use drc_check::DrcEngine;
use dsn_ses_io::parse_dsn;
use grid_core::{BoardIR, CompiledConstraints, RoutingGrid, SegmentIR, ViaIR};
use std::sync::Arc;

const VIA_COST: u32 = 80;
const PRES_FAC: f32 = 2.0;
const INNER: usize = 2;
const SITE: (i64, i64) = (653_000, 571_000);
const MIRRORED: (i64, i64) = (-SITE.0, SITE.1);

#[derive(Clone, Copy, Debug, PartialEq)]
enum Engine {
    PathFinder,
    HardBlocked,
    Exact,
}

const ENGINES: [Engine; 2] = [Engine::PathFinder, Engine::HardBlocked];

struct Fixture {
    board: BoardIR,
    grid: RoutingGrid,
    task: RouteTask,
    ports: Vec<Vec<TapPort>>,
    sc: AStarScratch,
    remaining_vias: Option<usize>,
    constraints: CompiledConstraints,
}

/// Two SMD pads of one net, 12 mm apart, on a 4-layer board. Tests add the ports.
fn fixture() -> Fixture {
    let dsn = r#"
    (pcb access_4l
      (resolution um 10)
      (structure
        (layer F.Cu (type signal)) (layer In1.Cu (type signal))
        (layer In2.Cu (type signal)) (layer B.Cu (type signal))
        (boundary (path pcb 0 0 0 20000 0 20000 -10000 0 -10000 0 0))
        (rule (width 200) (clearance 150)))
      (library
        (image P (pin P1 1 0 0))
        (padstack P1 (shape (circle F.Cu 500)))
        (padstack V1 (shape (circle F.Cu 500)) (shape (circle B.Cu 500)) (hole 250)))
      (placement
        (component P (place A1 4000 -5000 front 0) (place A2 16000 -5000 front 0)))
      (network (net SIG_A (pins A1-1 A2-1))))
    "#;
    let parsed = parse_dsn(dsn).expect("valid access DSN");
    let board = BoardIR::from_dsn_with_wiring(&parsed, None, None, true);
    let grid = RoutingGrid::build(&board, 125_000);
    let net = board.net(1);
    let via = &board.via_defs[net.via_def_idx];
    let task = RouteTask {
        id: 0,
        net_id: 1,
        class_id: net.class_id,
        width_nm: net.width_nm,
        via_dia_nm: via.diameter_nm,
        via_drill_nm: via.drill_nm,
        via_def_idx: net.via_def_idx,
        src_pad_id: 0,
        goal: TaskGoal::Pad(1),
        est_dist_nm: 12_000_000,
        bbox_nm: board.bbox_nm,
    };
    let sc = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    Fixture {
        ports: vec![vec![]; board.pads.len()],
        remaining_vias: None,
        constraints: CompiledConstraints::empty(&board),
        board,
        grid,
        task,
        sc,
    }
}

impl Fixture {
    /// Access port whose via sits at `offset` from the pad centre.
    fn access(&self, pad_id: usize, offset: (i64, i64)) -> TapPort {
        let pad = &self.board.pads[pad_id];
        let at = (pad.x_nm + offset.0, pad.y_nm + offset.1);
        let (gx, gy) = self.grid.nm_to_cell_clamped(at.0, at.1);
        let landing = self.grid.cell_to_nm(gx, gy);
        let seg = |layer_idx, a: (i64, i64), b: (i64, i64)| SegmentIR {
            net_id: pad.net_id,
            layer_idx,
            width_nm: self.task.width_nm,
            ax_nm: a.0,
            ay_nm: a.1,
            bx_nm: b.0,
            by_nm: b.1,
        };
        TapPort {
            gx,
            gy,
            layer: INNER,
            tap_dist_nm: 900_000,
            shape: crate::types::TapShape::Direct,
            access: Some(Arc::new(AccessPort {
                geom: Arc::new(AccessGeom {
                    pad_id,
                    segs: vec![seg(0, (pad.x_nm, pad.y_nm), at)],
                    via: ViaIR {
                        net_id: pad.net_id,
                        x_nm: at.0,
                        y_nm: at.1,
                        diameter_nm: self.task.via_dia_nm,
                        drill_nm: self.task.via_drill_nm,
                        via_def_idx: self.task.via_def_idx,
                        top_layer: 0,
                        bottom_layer: self.board.num_layers() - 1,
                    },
                }),
                stub: if landing == at {
                    vec![]
                } else {
                    vec![seg(INNER, at, landing)]
                },
                assigned: true,
            })),
        }
    }

    fn cell(&self, p: &TapPort) -> usize {
        self.grid.cell_idx(p.gx, p.gy, p.layer)
    }

    fn search(&mut self, engine: Engine, extra_starts: &[TapPort]) -> Option<GridPath> {
        let (board, grid, task, ports) = (&self.board, &self.grid, &self.task, &self.ports);
        let constraints = &self.constraints;
        let hard = match engine {
            Engine::PathFinder => {
                return astar_pathfinder(
                    board,
                    grid,
                    task,
                    ports,
                    &mut self.sc,
                    constraints,
                    PRES_FAC,
                    VIA_COST,
                    4,
                    5_000_000,
                    0,
                    0,
                    false,
                )
            }
            Engine::HardBlocked => astar_hard_blocked,
            Engine::Exact => astar_hard_blocked_exact,
        };
        let (dgen, bgen) = (self.sc.next_dyn_gen(), self.sc.next_ban_gen());
        let opts = HardBlockedOpts {
            enable_crosstalk_halo: false,
            extra_starts,
            remaining_vias: self.remaining_vias,
        };
        hard(
            board,
            grid,
            task,
            ports,
            &mut self.sc,
            constraints,
            dgen,
            bgen,
            VIA_COST,
            4,
            5_000_000,
            0,
            None,
            0,
            None,
            opts,
        )
    }

    fn convert(&self, path: &GridPath, drc: Option<&DrcEngine>) -> (Vec<SegmentIR>, Vec<ViaIR>) {
        path_to_geometry(&self.board, &self.grid, &self.task, path, &self.ports, drc).unwrap()
    }

    fn goal_cost(&mut self, engine: Engine, goal: &TapPort) -> u32 {
        self.ports[1] = vec![goal.clone()];
        self.search(engine, &[]).expect("goal is reachable");
        self.sc.g_score[self.cell(goal)]
    }
}

/// T15
#[test]
fn access_both_ends_converts() {
    for engine in ENGINES {
        let mut f = fixture();
        f.ports = vec![vec![f.access(0, SITE)], vec![f.access(1, MIRRORED)]];
        let [src, dst] = [0, 1].map(|pad| f.ports[pad][0].access.clone().unwrap());
        assert!(
            !src.stub.is_empty() && !dst.stub.is_empty(),
            "sites are off-grid"
        );

        let path = f.search(engine, &[]).unwrap();
        assert_eq!((path[0].2, path[1].2), (0, INNER));
        assert_eq!((path[path.len() - 2].2, path[path.len() - 1].2), (INNER, 0));

        let mut drc = DrcEngine::new(&f.board);
        let (segs, vias) = f.convert(&path, Some(&drc));
        let at = |v: &ViaIR| (v.x_nm, v.y_nm);
        assert_eq!(vias.len(), 2, "{engine:?}");
        assert_eq!(
            [at(&vias[0]), at(&vias[1])],
            [at(&src.geom.via), at(&dst.geom.via)]
        );
        assert_eq!(segs.iter().filter(|s| s.layer_idx == 0).count(), 2);
        for w in segs.windows(2) {
            assert_eq!((w[0].bx_nm, w[0].by_nm), (w[1].ax_nm, w[1].ay_nm));
        }

        commit_geometry(&mut drc, &segs, &vias);
        assert_eq!(
            NetPartition::of(&f.board, &drc, 1, ContactMode::Exact).len(),
            1
        );
        assert_eq!(drc.check_all().len(), 0);
    }
}

/// T16
#[test]
fn dead_goal_access_not_reachable() {
    for engine in ENGINES {
        let mut f = fixture();
        let (near, far) = (f.access(1, MIRRORED), f.access(1, SITE));
        let (dead_start, start) = (f.access(0, SITE), f.access(0, MIRRORED));
        f.ports = vec![
            vec![dead_start.clone(), start.clone()],
            vec![near.clone(), far.clone()],
        ];
        f.sc.dead_access.insert(f.cell(&dead_start));
        let end = |path: &GridPath| path[path.len() - 2];
        let path = f.search(engine, &[]).unwrap();
        assert_eq!(end(&path), (near.gx, near.gy, INNER));

        f.sc.dead_access.insert(f.cell(&near));
        // Connectivity rescue also lists every tap port of the goal component.
        f.sc.steiner_goals = vec![f.cell(&near)];
        let path = f.search(engine, &[]).unwrap();
        assert_eq!(end(&path), (far.gx, far.gy, INNER), "{engine:?}");
        assert_eq!(path[1], (start.gx, start.gy, INNER));

        f.sc.dead_access.insert(f.cell(&far));
        assert_eq!(f.search(engine, &[]), None);
        assert!(f.sc.goal_extra.is_empty(), "stale surcharges are cleared");
    }
}

#[test]
fn goal_extra_is_paid_on_wire_and_via_entry() {
    for engine in ENGINES {
        for via_entry in [true, false] {
            let mut f = fixture();
            let goal = f.access(1, SITE);
            let twin = TapPort::plain(goal.gx, goal.gy, goal.layer, goal.tap_dist_nm);
            f.ports[0] = vec![if via_entry {
                TapPort::plain(goal.gx, goal.gy, 0, 0)
            } else {
                TapPort::plain(goal.gx - 3, goal.gy, INNER, 0)
            }];
            f.grid.via_occ_count.fill(1);
            let pathfinder = engine == Engine::PathFinder;
            let extra = port_cost(&f.grid, &goal, if pathfinder { PRES_FAC } else { 0.0 });
            assert_eq!(extra, if pathfinder { 216 } else { 72 });
            let plain = f.goal_cost(engine, &twin);
            assert!(!via_entry || plain >= VIA_COST);
            assert_eq!(f.goal_cost(engine, &goal) - plain, extra, "{engine:?}");
            assert_eq!(f.goal_cost(engine, &twin), plain);
        }
    }
}

#[test]
fn searches_that_may_not_use_access_ports_ignore_them() {
    let mut f = fixture();
    let (a, b) = (f.access(0, SITE), f.access(1, SITE));
    f.ports = vec![vec![a.clone()], vec![b.clone()]];
    f.sc.steiner_goals = vec![f.cell(&b)];
    assert!(f.search(Engine::HardBlocked, &[]).is_some());
    f.remaining_vias = Some(0);
    assert_eq!(f.search(Engine::HardBlocked, &[]), None);

    f.remaining_vias = None;
    f.sc.dead_access.insert(f.cell(&b));
    assert_eq!(f.search(Engine::Exact, &[]), None);
    let start = TapPort::plain(a.gx, a.gy, INNER, 0);
    let path = f.search(Engine::Exact, &[start]).unwrap();
    let ends = (path[0], path[path.len() - 1]);
    assert_eq!(ends, ((a.gx, a.gy, INNER), (b.gx, b.gy, INNER)));
    assert!(path.iter().all(|c| c.2 == INNER));
}

#[test]
fn plane_drop_prefers_free_live_access() {
    for engine in ENGINES {
        let mut f = fixture();
        f.task.goal = TaskGoal::PlaneDrop { layer_idx: INNER };
        let plane = f.grid.width * f.grid.height;
        f.grid.plane_net[INNER * plane..(INNER + 1) * plane].fill(1);
        let a = f.access(0, SITE);
        f.ports[0] = vec![TapPort::plain(a.gx - 4, a.gy, 0, 0), a.clone()];
        let col = f.grid.col_idx(a.gx, a.gy);
        let direct = vec![(a.gx, a.gy, 0), (a.gx, a.gy, INNER)];
        assert_eq!(f.search(engine, &[]), Some(direct.clone()));
        assert_eq!(f.convert(&direct, None).1.len(), 1);
        match engine {
            Engine::PathFinder => f.grid.via_occ_count[col] = 1,
            _ => drop(f.sc.dead_access.insert(f.cell(&a))),
        }
        assert!(f.search(engine, &[]).is_some_and(|p| p != direct));
    }
}

#[test]
fn merged_collinear_access_stub_maps_to_dead_access() {
    let mut f = fixture();
    f.ports[0] = vec![f.access(0, SITE)];
    let ap_seg = f.ports[0][0].access.as_deref().unwrap().geom.segs[0].clone();
    let (dx, dy) = (ap_seg.bx_nm - ap_seg.ax_nm, ap_seg.by_nm - ap_seg.ay_nm);
    let merged = SegmentIR {
        ax_nm: ap_seg.ax_nm - dx / 4,
        ay_nm: ap_seg.ay_nm - dy / 4,
        bx_nm: ap_seg.bx_nm + dx / 2,
        by_nm: ap_seg.by_nm + dy / 2,
        ..ap_seg.clone()
    };
    assert!(seg_matches(&merged, &ap_seg));
    assert_eq!(
        access_landings(&f.grid, &f.task, &f.ports, Some(&merged), None),
        vec![f.cell(&f.ports[0][0])]
    );
    let other_layer = SegmentIR {
        layer_idx: INNER,
        ..merged
    };
    assert!(access_landings(&f.grid, &f.task, &f.ports, Some(&other_layer), None).is_empty());
}

#[test]
fn via_budget_rejection_marks_access_landing_dead() {
    let mut f = fixture();
    f.ports = vec![vec![f.access(0, SITE)], vec![f.access(1, MIRRORED)]];
    let dst_cell = f.cell(&f.ports[1][0]);
    let constraints = CompiledConstraints::empty(&f.board);
    let mut drc = DrcEngine::new(&f.board);
    stamp_committed_into_dyn(&f.grid, &f.board, &drc, &f.task, &mut f.sc, 0);
    let res = route_task_drc_clean_seeded(
        &f.board,
        &f.grid,
        &mut drc,
        &f.task,
        &f.ports,
        &mut f.sc,
        &constraints,
        VIA_COST,
        4,
        0,
        0,
        None,
        0,
        false,
        &[],
        Some(1),
        false,
        None,
    );
    assert!(res.is_none(), "two access vias exceed the budget of one");
    assert!(
        f.sc.dead_access.contains(&dst_cell),
        "budget rejection marks the dst access landing dead"
    );
}

/// T31
#[test]
fn via_forbidden_nets_never_change_layer() {
    for engine in ENGINES {
        let mut f = fixture();
        let same_layer = TapPort::plain(20, 40, INNER, 0);
        let across = TapPort::plain(60, 40, 0, 0);
        let near = TapPort::plain(60, 40, INNER, 900_000);
        f.ports = vec![vec![same_layer.clone()], vec![across]];
        let path = f.search(engine, &[]).unwrap();
        assert!(path.windows(2).any(|w| w[0].2 != w[1].2));

        f.constraints.via_forbidden[0] = true;
        assert_eq!(f.search(engine, &[]), None, "{engine:?}");
        f.ports[1].push(near);
        let path = f.search(engine, &[]).unwrap();
        assert!(path.iter().all(|c| c.2 == INNER));

        f.ports = vec![vec![f.access(0, SITE)], vec![f.access(1, MIRRORED)]];
        assert_eq!(f.search(engine, &[]), None, "access ports need a via");
        f.task.goal = TaskGoal::PlaneDrop { layer_idx: INNER };
        let plane = f.grid.width * f.grid.height;
        f.grid.plane_net[INNER * plane..(INNER + 1) * plane].fill(1);
        f.ports[0].push(TapPort::plain(20, 40, 0, 0));
        assert_eq!(f.search(engine, &[]), None, "plane drops need a via");
        f.constraints.via_forbidden[0] = false;
        assert!(f.search(engine, &[]).is_some());
    }
}

#[test]
fn stale_scores_and_parents_do_not_affect_paths_or_expansion_counts() {
    for engine in ENGINES {
        let mut f = fixture();
        f.ports = vec![vec![f.access(0, SITE)], vec![f.access(1, MIRRORED)]];
        let path = f.search(engine, &[]).unwrap();
        let expanded = f.sc.expanded;
        assert!(expanded > 1);
        for epoch in [1, u32::MAX] {
            f.sc.gen = epoch;
            f.sc.g_score.fill(0);
            f.sc.parent.fill(u32::MAX);
            assert_eq!(f.search(engine, &[]).unwrap(), path);
            let counted = f.sc.closed_gen.iter().filter(|&&e| e == f.sc.gen).count();
            assert_eq!(f.sc.expanded, counted);
            assert_eq!(counted, expanded);
        }
    }
}
