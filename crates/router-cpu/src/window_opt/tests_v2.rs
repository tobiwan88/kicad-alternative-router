use super::{fixtures::*, oracle::WindowOracle, *};
use crate::{
    escape::{AccessGeom, AccessPort},
    geometry::connectivity::{ContactMode, NetPartition},
};
use grid_core::ViaIR;
use std::{collections::HashSet, sync::Arc};

const M: i64 = 1_000_000;
fn via(net_id: u32, x_nm: i64, y_nm: i64) -> ViaIR {
    ViaIR {
        net_id,
        x_nm,
        y_nm,
        diameter_nm: 600_000,
        drill_nm: 300_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 1,
    }
}
#[test]
fn blocking_vias_use_physical_sites_instead_of_candidate_hits() {
    let mut stats = WindowOptStats::default();
    let mut v = via(2, M, M);
    for _ in 0..5 {
        stats.blocking_sites.insert((&v).into());
    }
    std::mem::swap(&mut v.top_layer, &mut v.bottom_layer);
    stats.blocking_sites.insert((&v).into());
    assert_eq!(stats.unique_blocking_vias(), 1);
    v.top_layer = 2;
    stats.blocking_sites.insert((&v).into());
    v.x_nm += M;
    stats.blocking_sites.insert((&v).into());
    assert_eq!(stats.unique_blocking_vias(), 3);
}

fn context<'a>(
    board: &'a BoardIR,
    grid: &'a RoutingGrid,
    constraints: &'a CompiledConstraints,
    tap_ports: &'a [Vec<TapPort>],
    cache: &'a WindowOracle,
) -> WindowCtx<'a> {
    WindowCtx {
        board,
        grid,
        constraints,
        tap_ports,
        alternate_bend: false,
        window_pin_vias: false,
        window_soft_cross: false,
        window_merge_chains: false,
        window_v2: Some(cache),
        allow_via_in_pad: false,
        t0: Instant::now(),
        max_elapsed_ms: 10000,
    }
}

#[test]
fn t49_raster_agrees_with_drc() {
    let b = mk_board(
        2,
        vec![net(1, "A", vec![]), net(2, "B", vec![])],
        vec![],
        vec![],
    );
    let g = RoutingGrid::build(&b, 50_000);
    let c = CompiledConstraints::empty(&b);
    for is_via in [false, true] {
        let mut d = DrcEngine::new(&b);
        if is_via {
            d.add_via(via(2, 5 * M, 5 * M));
        } else {
            d.add_segment(seg(2, 0, (3 * M, 5 * M), (7 * M, 5 * M), 200_000));
        }
        let cache = WindowOracle::new(&b, &d);
        let (x, y) = g.nm_to_cell_clamped(5 * M, 5 * M);
        let roi = (x - 2, y - 22, x + 2, y + 22);
        let r = raster::raster(
            context(&b, &g, &c, &[], &cache),
            &d,
            roi,
            1,
            &HashSet::new(),
        );
        assert!(r.fixed.cells.is_empty() && r.fixed.vias.is_empty());
        for gy in y..=y + 22 {
            let p = g.cell_to_nm(x, gy);
            assert_eq!(
                r.movable.vias.contains(&(x, gy)),
                !d.is_via_legal(&via(1, p.0, p.1), None),
                "{is_via} {p:?}"
            );
            assert_eq!(
                r.movable.cells.contains(&(x, gy, 0)),
                !d.is_segment_legal(&seg(1, 0, p, p, 200_000), None)
            );
        }
        let mut pinned_ctx = context(&b, &g, &c, &[], &cache);
        pinned_ctx.window_pin_vias = true;
        let pinned = raster::raster(pinned_ctx, &d, roi, 1, &HashSet::new());
        let (active, empty) = if is_via {
            (&pinned.fixed, &pinned.movable)
        } else {
            (&pinned.movable, &pinned.fixed)
        };
        assert_eq!(active.cells, r.movable.cells);
        assert_eq!(active.vias, r.movable.vias);
        assert!(empty.cells.is_empty() && empty.vias.is_empty());
        let protected = raster::raster(
            context(&b, &g, &c, &[], &cache),
            &d,
            roi,
            1,
            &HashSet::from([2]),
        );
        assert_eq!(protected.fixed.vias, r.movable.vias);
    }
    let mut b2 = mk_board(
        2,
        vec![net(1, "A", vec![]), net(2, "B", vec![])],
        vec![],
        vec![],
    );
    b2.via_defs[0].drill_nm = 500_000;
    let g2 = RoutingGrid::build(&b2, 50_000);
    let c2 = CompiledConstraints::empty(&b2);
    let mut d2 = DrcEngine::new(&b2);
    d2.add_via(ViaIR {
        diameter_nm: 400_000,
        drill_nm: 200_000,
        ..via(2, 5 * M, 5 * M)
    });
    let cache2 = WindowOracle::new(&b2, &d2);
    let (x, y) = g2.nm_to_cell_clamped(5 * M, 5 * M);
    let roi = (x - 2, y - 22, x + 2, y + 22);
    let r = raster::raster(
        context(&b2, &g2, &c2, &[], &cache2),
        &d2,
        roi,
        1,
        &HashSet::new(),
    );
    for gy in y..=y + 22 {
        let p = g2.cell_to_nm(x, gy);
        let cand = ViaIR {
            diameter_nm: 600_000,
            drill_nm: 500_000,
            ..via(1, p.0, p.1)
        };
        assert_eq!(
            r.movable.vias.contains(&(x, gy)),
            !d2.is_via_legal(&cand, None),
            "asymmetric {p:?}"
        );
    }
    assert!(r.movable.vias.contains(&(x, y + 15)));
}

fn route(b: &BoardIR, g: &RoutingGrid, d: &mut DrcEngine, ports: &[Vec<TapPort>]) {
    let c = CompiledConstraints::empty(b);
    let cache = WindowOracle::new(b, d);
    let ctx = context(b, g, &c, ports, &cache);
    let mut hot = discover_hot_windows(b, g, d, &[], &policy_api::HeuristicWindowRanker)
        .into_iter()
        .find(|h| h.kind == "open")
        .unwrap();
    let (a, y) = g.nm_to_cell_clamped(M, b.pads[hot.src_pad_ids[0]].y_nm);
    let (z, _) = g.nm_to_cell_clamped(9 * M, 5 * M);
    hot.roi_cells = (a, y, z, y);
    let mut best = evaluate_board_oracle(b, d, &c);
    let mut stats = WindowOptStats::default();
    let mut sc = AStarScratch::new(g.total_cells(), g.width * g.height);
    assert!(
        optimize_hot_window(ctx, d, &hot, None, &mut stats, &mut sc, &mut best),
        "{stats:?}"
    );
    assert_eq!(sc.dyn_gen, 1);
    assert_eq!(best, evaluate_board_oracle(b, d, &c));
    assert_eq!(best.hard_drc, 0);
    for n in &b.nets {
        assert_eq!(NetPartition::of(b, d, n.id, ContactMode::Exact).len(), 1);
    }
}

#[test]
fn t49_access_only_window_splices_both_ends() {
    let b = mk_board(
        4,
        vec![net(1, "A", vec![0, 1])],
        vec![
            pad(0, 1, 2 * M, 5 * M, 1, false),
            pad(1, 1, 8 * M, 5 * M, 1, false),
        ],
        vec![],
    );
    let g = RoutingGrid::build(&b, 250_000);
    let mut d = DrcEngine::new(&b);
    let ports: Vec<_> = b
        .pads
        .iter()
        .zip([3 * M, 7 * M])
        .map(|(p, x)| {
            let (gx, gy) = g.nm_to_cell_clamped(x, 5 * M);
            let mut t = TapPort::plain(gx, gy, 2, M);
            t.access = Some(Arc::new(AccessPort {
                geom: Arc::new(AccessGeom {
                    pad_id: p.id,
                    segs: vec![seg(1, 0, (p.x_nm, p.y_nm), (x, 5 * M), 200_000)],
                    via: ViaIR {
                        bottom_layer: 3,
                        ..via(1, x, 5 * M)
                    },
                }),
                stub: vec![],
                assigned: false,
            }));
            vec![t]
        })
        .collect();
    route(&b, &g, &mut d, &ports);
    assert_eq!(d.vias.iter().flatten().count(), 2);
    assert_eq!(
        d.segs.iter().flatten().filter(|s| s.layer_idx == 0).count(),
        2
    );
    assert!(d
        .segs
        .iter()
        .flatten()
        .filter(|s| s.layer_idx == 2)
        .all(|s| s.ax_nm.min(s.bx_nm) >= 3 * M && s.ax_nm.max(s.bx_nm) <= 7 * M));
}

#[test]
fn t49_open_window_shoves_via_and_preserves_attached_net() {
    let y = 5_500_000;
    let mut pads = vec![
        pad(0, 1, M, 5 * M, 1, false),
        pad(1, 1, 9 * M, 5 * M, 2, false),
        pad(2, 2, 3 * M, y, 1, false),
        pad(3, 2, 7 * M, y, 1, false),
    ];
    for p in &mut pads[2..] {
        p.hx_nm = 100_000;
        p.hy_nm = 100_000;
        p.bound_r_nm = 100_000;
    }
    let b = mk_board(
        2,
        vec![net(1, "A", vec![0, 1]), net(2, "B", vec![2, 3])],
        pads,
        vec![],
    );
    let g = RoutingGrid::build(&b, 250_000);
    let mut d = DrcEngine::new(&b);
    d.add_segment(seg(1, 0, (M, 5 * M), (5 * M, 5 * M), 200_000));
    d.add_segment(seg(1, 1, (5 * M, 5 * M), (9 * M, 5 * M), 200_000));
    d.add_via(via(1, 5 * M, 5 * M));
    let ports: Vec<_> = b
        .pads
        .iter()
        .map(|p| {
            let (x, y) = g.nm_to_cell_clamped(p.x_nm, p.y_nm);
            vec![TapPort::plain(x, y, 0, 0)]
        })
        .collect();
    assert!(!d.is_segment_legal(&seg(2, 0, (3 * M, y), (7 * M, y), 200_000), None));
    route(&b, &g, &mut d, &ports);
    assert!(d.vias[0].is_some());
    assert_eq!(d.vias.iter().flatten().count(), 1);
}

#[test]
fn t49_oracle_rejection_does_not_change_cache() {
    let b = mk_board(
        2,
        vec![net(1, "A", vec![0, 1])],
        vec![
            pad(0, 1, 2 * M, 5 * M, 1, false),
            pad(1, 1, 8 * M, 5 * M, 1, false),
        ],
        vec![],
    );
    let mut d = DrcEngine::new(&b);
    let c = CompiledConstraints::empty(&b);
    let cache = WindowOracle::new(&b, &d);
    let mut best = evaluate_board_oracle(&b, &mut d, &c);
    for (end, accept) in [(3 * M, false), (8 * M, true)] {
        let id = d.add_segment(seg(1, 0, (2 * M, 5 * M), (end, 5 * M), 200_000));
        let full = evaluate_board_oracle(&b, &mut d, &c);
        assert_eq!(full < best, accept);
        assert_eq!(
            cache.accept(&b, &mut d, HashSet::from([1]), None, &mut best),
            accept
        );
        if accept {
            assert_eq!(best, full);
        } else {
            d.remove_segment(id);
        }
    }
}

#[test]
fn repeated_crossings_count_the_same_foreign_via_once() {
    let board = mk_board(
        2,
        vec![net(1, "A", vec![]), net(2, "B", vec![])],
        vec![],
        vec![],
    );
    let grid = RoutingGrid::build(&board, 50_000);
    let mut drc = DrcEngine::new(&board);
    drc.add_via(via(2, M, M));
    let blocker = via(2, 5 * M, 5 * M);
    drc.add_via(blocker.clone());
    let cache = WindowOracle::new(&board, &drc);
    let constraints = CompiledConstraints::empty(&board);
    let ctx = context(&board, &grid, &constraints, &[], &cache);
    let mut hot = super::tests::hot_window();
    hot.kind = "open".into();
    let mut stats = WindowOptStats::default();
    let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    let mut best = evaluate_board_oracle(&board, &mut drc, &constraints);
    let protected = HashSet::new();
    for y in [5 * M, 5 * M + 50_000] {
        let candidate = seg(1, 0, (3 * M, y), (7 * M, y), 200_000);
        let crossing = crossing::Crossing {
            ctx,
            hot: &hot,
            protected: &protected,
            stats: &mut stats,
            scratch: &mut scratch,
            best_score: &mut best,
        };
        assert!(!crossing.reroute(&mut drc, None, &[candidate], &[]));
    }
    assert_eq!(stats.rejects.via_blocker, 2);
    assert_eq!(stats.shove_diagnostics["single_via_only"], 2);
    assert_eq!(stats.unique_blocking_vias(), 1);
    assert!(stats.blocking_sites.contains(&ViaSite::from(&blocker)));
}

#[test]
fn pin_filter_checks_off_grid_leads_and_fixed_landing_cells() {
    let board = mk_board(
        2,
        vec![net(1, "A", vec![0, 1]), net(2, "B", vec![])],
        vec![
            pad(0, 1, 2 * M, 5 * M, 1, false),
            pad(1, 1, 8 * M, 5 * M, 1, false),
        ],
        vec![],
    );
    let grid = RoutingGrid::build(&board, 250_000);
    let task = metal_dispatch::synth_task_for_pads(&board, 1, 0, 1).unwrap();
    let (x, y) = grid.nm_to_cell_clamped(4 * M, 5 * M);
    let mut access = TapPort::plain(x, y, 1, 0);
    access.access = Some(Arc::new(AccessPort {
        geom: Arc::new(AccessGeom {
            pad_id: 0,
            segs: vec![seg(1, 0, (2 * M, 5 * M), (4 * M, 5 * M), 200_000)],
            via: via(1, 4 * M, 5 * M),
        }),
        stub: vec![],
        assigned: false,
    }));
    let ports = vec![vec![access, TapPort::plain(x, y, 0, 0)]];
    let c = CompiledConstraints::empty(&board);
    for net_id in [1, 2] {
        let mut d = DrcEngine::new(&board);
        d.add_via(via(net_id, 3 * M, 5 * M));
        let cache = WindowOracle::new(&board, &d);
        let ctx = context(&board, &grid, &c, &ports, &cache);
        let hot = super::tests::hot_window();
        let mut best = evaluate_board_oracle(&board, &mut d, &c);
        let mut stats = WindowOptStats::default();
        let mut window = v2::Window {
            ctx,
            hot: &hot,
            cache: &cache,
            stats: &mut stats,
            best: &mut best,
        };
        let raw = vec![(x, y, 1), (x + 1, y, 1)];
        let access = ports[0][0].access.as_ref().unwrap();
        window.audit_path(
            &mut d,
            &task,
            &raw,
            (&access.geom.segs, std::slice::from_ref(&access.geom.via)),
            false,
        );
        let expected = if net_id == 1 {
            "cpu_foreign_none"
        } else {
            "cpu_foreign_conversion_only"
        };
        assert_eq!(stats.shove_diagnostics[expected], 1);
        let mut ends = vec![(x, y, 1), (x, y, 0)];
        path_audit::screen_terminals(ctx, &mut d, &task, &[0, 1], &mut ends, &[(x, y, 0)]);
        if net_id == 1 {
            assert_eq!(ends, vec![(x, y, 1)]);
        } else {
            assert!(ends.is_empty());
        }
    }
}
