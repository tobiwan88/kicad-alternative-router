use super::{mask::AvoidZone, search_local_roi_fast, LocalRouteCtx, TargetGrids};
use crate::{
    config::RouterConfig, escape::tests::segment, pipeline::retry::axial_tests::leads,
    plane::make_pair_task,
};
use drc_check::{edit::DrcTxn, DrcEngine};
use grid_core::CompiledConstraints;

#[test]
fn target_reuse_sees_eviction_and_rollback() {
    let board = leads();
    let mut cfg = RouterConfig::default();
    cfg.phase6.qfn_repair = true;
    let ctx = LocalRouteCtx {
        board: &board,
        cfg: &cfg,
        constraints: &CompiledConstraints::empty(&board),
        via_cost: 500,
        main: None,
    };
    let task = make_pair_task(&board, 1, 100_000, (0, 1, 2_000_000));
    let cache = TargetGrids::default();
    let mut d = DrcEngine::new(&board);
    let blocker = d.add_segment(segment(
        2,
        0,
        (6_000_000, 4_000_000),
        (6_000_000, 6_000_000),
    ));
    let route = |d: &mut DrcEngine, grids| {
        let out = search_local_roi_fast(&ctx, d, &task, 1, 75_000, grids, &[]).unwrap();
        assert!(out.0.iter().all(|s| d.is_segment_legal(s, None)));
        format!("{out:?}")
    };
    let blocked = route(&mut d, Some(&cache));
    assert_eq!(blocked, route(&mut d, None));
    {
        let mut tx = DrcTxn::begin(&mut d);
        tx.remove_segment(blocker);
        let clear = route(tx.query(), Some(&cache));
        assert_ne!(clear, blocked);
        assert_eq!(clear, route(tx.query(), None));
    }
    assert_eq!(blocked, route(&mut d, Some(&cache)));
}

#[test]
fn each_pitch_is_independent_and_avoidance_bypasses_the_cache() {
    let mut board = leads();
    board.pads[2].x_nm = 6_000_000;
    board.pads[2].y_nm = 5_000_000;
    let mut cfg = RouterConfig::default();
    cfg.phase6.qfn_repair = true;
    let ctx = LocalRouteCtx {
        board: &board,
        cfg: &cfg,
        constraints: &CompiledConstraints::empty(&board),
        via_cost: 500,
        main: None,
    };
    let mut d = DrcEngine::new(&board);
    let grids = TargetGrids::default();
    let mut run = |src, dst, pitch, zones: &[AvoidZone]| {
        let task = make_pair_task(&board, 1, 100_000, (src, dst, 2_000_000));
        let mut search = |cache| {
            let result =
                search_local_roi_fast(&ctx, &mut d, &task, dst, pitch, cache, zones).unwrap();
            format!("{result:?}")
        };
        let cached = search(Some(&grids));
        assert_eq!(cached, search(None));
        cached
    };
    let avoid = [AvoidZone {
        pad_id: 2,
        radius_nm: 900_000,
    }];
    let detour = run(0, 1, 75_000, &avoid);
    assert!(grids.normal.get().is_none());
    assert_ne!(detour, run(0, 1, 75_000, &[]));
    assert!(grids.fine.get().is_none());
    run(1, 0, 75_000, &[]);
    run(0, 1, 50_000, &[]);
    assert_eq!(detour, run(0, 1, 75_000, &avoid));
    assert_eq!(grids.normal.get().unwrap().pitch_nm, 75_000);
    assert_eq!(grids.fine.get().unwrap().pitch_nm, 50_000);
}

#[test]
fn oversized_fine_grid_routes_at_full_resolution_without_being_retained() {
    let mut pads = leads().pads;
    pads.truncate(2);
    pads[1].x_nm = pads[0].x_nm + 20_000_000;
    pads[1].y_nm = pads[0].y_nm + 20_000_000;
    let board = crate::escape::tests::board(2, (500_000, 250_000), pads);
    let mut cfg = RouterConfig::default();
    cfg.phase6.qfn_repair = true;
    let ctx = LocalRouteCtx {
        board: &board,
        cfg: &cfg,
        constraints: &CompiledConstraints::empty(&board),
        via_cost: 500,
        main: None,
    };
    let task = make_pair_task(&board, 1, 100_000, (0, 1, 28_284_271));
    let mut d = DrcEngine::new(&board);
    let cache = TargetGrids::default();
    let mut run = |pitch, grids| {
        let path = search_local_roi_fast(&ctx, &mut d, &task, 1, pitch, grids, &[]).unwrap();
        assert!(!path.0.is_empty());
        format!("{path:?}")
    };
    run(75_000, Some(&cache));
    assert!(cache.normal.get().is_some());
    assert_eq!(run(50_000, Some(&cache)), run(50_000, None));
    assert!(cache.fine.get().is_none());
    assert!(cache.normal.get().is_some());
}
