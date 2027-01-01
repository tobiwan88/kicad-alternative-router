use super::{mask::AvoidZone, search_local_roi_fast, LocalRouteCtx, RepairPair, TargetGrids};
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
        let out = search_local_roi_fast(&ctx, d, &task, 1, 75_000, RepairPair::Target(grids), &[])
            .unwrap();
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
fn avoidance_is_local_to_one_trial_at_each_pitch() {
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
            let pair = RepairPair::Target(cache);
            let result =
                search_local_roi_fast(&ctx, &mut d, &task, dst, pitch, pair, zones).unwrap();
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
    for (pitch, slot) in [(75_000, &grids.normal), (50_000, &grids.fine)] {
        let detour = run(0, 1, pitch, &avoid);
        assert!(slot.get().is_none());
        let direct = run(0, 1, pitch, &[]);
        assert_ne!(detour, direct);
        let grid = slot.get().unwrap();
        assert_eq!(grid.pitch_nm, pitch);
        let wire = grid.static_obs_bits.clone();
        let via = grid.via_block_bits.clone();
        assert_eq!(detour, run(0, 1, pitch, &avoid));
        run(1, 0, pitch, &avoid);
        assert_eq!(wire, grid.static_obs_bits);
        assert_eq!(via, grid.via_block_bits);
        assert_eq!(direct, run(0, 1, pitch, &[]));
    }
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
        let pair = RepairPair::Target(grids);
        let path = search_local_roi_fast(&ctx, &mut d, &task, 1, pitch, pair, &[]).unwrap();
        assert!(!path.0.is_empty());
        format!("{path:?}")
    };
    run(75_000, Some(&cache));
    assert!(cache.normal.get().is_some());
    assert_eq!(run(50_000, Some(&cache)), run(50_000, None));
    assert!(cache.fine.get().is_none());
    assert!(cache.normal.get().is_some());
}

#[test]
fn qfn_uses_separate_copper_and_drill_radii_for_live_vias() {
    use crate::escape::tests::{ball_grid, board};
    use grid_core::ViaIR;
    let mut pads = ball_grid(2, 4_000_000, 100_000);
    pads[1].net_id = 1;
    pads[2].net_id = 2;
    let b = board(2, (500_000, 250_000), pads);
    let task = make_pair_task(&b, 1, 100_000, (0, 1, 4_000_000));
    let constraints = CompiledConstraints::empty(&b);
    let route = |qfn_repair, gap: i64| {
        let mut cfg = RouterConfig::default();
        cfg.phase6.qfn_repair = qfn_repair;
        let ctx = LocalRouteCtx {
            board: &b,
            cfg: &cfg,
            constraints: &constraints,
            via_cost: 500,
            main: None,
        };
        let mut d = DrcEngine::new(&b);
        // Only the center gap can admit a 100 µm trace between the two via fences.
        for sign in [-1, 1] {
            for i in 0..6 {
                let v = ViaIR {
                    net_id: 2,
                    x_nm: 7_000_000,
                    y_nm: 5_000_000 + sign * (gap + i * 770_000),
                    diameter_nm: 500_000,
                    drill_nm: 250_000,
                    via_def_idx: 0,
                    top_layer: 0,
                    bottom_layer: 1,
                };
                assert!(d.is_via_legal(&v, None));
                d.add_via(v);
            }
        }
        let across = segment(1, 0, (5_000_000, 5_000_000), (9_000_000, 5_000_000));
        assert_eq!(d.is_segment_legal(&across, None), gap >= 400_000);
        let pair = RepairPair::Target(None);
        let Ok((segs, vias)) = search_local_roi_fast(&ctx, &mut d, &task, 1, 50_000, pair, &[])
        else {
            return false;
        };
        assert!(vias.is_empty() && !segs.is_empty());
        assert!(segs.iter().all(|s| d.is_segment_legal(s, None)));
        true
    };
    assert!(!route(false, 425_000));
    assert!(route(true, 425_000));
    assert!(!route(true, 390_000));
}
