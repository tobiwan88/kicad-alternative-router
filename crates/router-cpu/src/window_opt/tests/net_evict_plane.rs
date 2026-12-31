use super::super::net_evict::NetEvict;
use super::*;
use crate::geometry::connectivity::{ContactMode, NetPartition};
use crate::plane::Islands;
use crate::tasks::build_tap_ports;

fn smd_pad(id: usize, net_id: u32, x_nm: i64, y_nm: i64, layer_mask: u64) -> PadIR {
    PadIR {
        id,
        reference: format!("U{id}"),
        pad_num: "1".to_string(),
        net_id,
        x_nm,
        y_nm,
        layer_mask,
        shape: PadShape::Circle,
        hx_nm: 150_000,
        hy_nm: 150_000,
        corner_r_nm: 0,
        angle_deg: 0.0,
        is_through_hole: false,
        is_npth: false,
        drill_nm: 0,
        bound_r_nm: 150_000,
        local_clearance_nm: 0,
    }
}

fn peninsula_board() -> grid_core::BoardIR {
    let mut board = make_board(false);
    board.nets.truncate(2);
    board.pads = vec![
        smd_pad(0, 1, 2_500_000, 5_000_000, 0b01),
        smd_pad(1, 1, 8_800_000, 5_000_000, 0b01),
        smd_pad(2, 2, 8_200_000, 2_000_000, 0b01),
        smd_pad(3, 2, 8_200_000, 8_000_000, 0b01),
    ];
    board.nets[0].pad_ids = vec![0, 1];
    board.nets[1].pad_ids = vec![2, 3];
    // Main pour (3 mm x 8 mm) survives min_thickness = 600 um; the 300 um-tall peninsula is eroded away.
    board.planes.push(PlaneIR {
        pad_connection: Default::default(),
        id: 0,
        net_id: 1,
        layer_idx: 0,
        polygon_nm: vec![
            (1_000_000, 1_000_000),
            (4_000_000, 1_000_000),
            (4_000_000, 4_850_000),
            (8_000_000, 4_850_000),
            (8_000_000, 5_150_000),
            (4_000_000, 5_150_000),
            (4_000_000, 9_000_000),
            (1_000_000, 9_000_000),
        ],
        bbox_nm: (1_000_000, 1_000_000, 8_000_000, 9_000_000),
        area_nm2: 2.52e13,
        clearance_nm: 200_000,
        is_inner: false,
        thermal_gap_nm: 0,
        thermal_bridge_width_nm: 0,
        min_thickness_nm: 600_000,
        priority: 0,
        thermal_min_spokes: 2,
    });
    board
}

#[test]
fn net_evict_rejects_eroded_peninsula_and_accepts_real_copper() {
    let board = peninsula_board();
    let grid = RoutingGrid::build(&board, 250_000);
    let constraints = CompiledConstraints::empty(&board);
    let hot = hot_window();
    let blocker = seg(2, (8_200_000, 2_000_000), (8_200_000, 8_000_000));

    // Negative test: candidate reaches only the eroded peninsula.
    let mut drc = DrcEngine::new(&board);
    let bsid = drc.add_segment(blocker.clone());
    assert!(drc.check_all().is_empty());
    let ports = build_tap_ports(&board, &grid, &mut drc);
    let peninsula_cand = [seg(1, (7_800_000, 5_000_000), (8_800_000, 5_000_000))];

    // Confirm precondition: polygon-level drops 2 -> 1 while island-aware stays 2 -> 2.
    {
        let mut probe = DrcEngine::new(&board);
        probe.add_segment(peninsula_cand[0].clone());
        assert_eq!(
            NetPartition::of(&board, &probe, 1, ContactMode::Exact).len(),
            1
        );
        let isl = Islands::build(&board, &probe, 1);
        assert_eq!(
            NetPartition::of_with_islands(&board, &probe, 1, &isl).len(),
            2
        );
    }

    let before_segs = format!("{:?}", drc.segs);
    let before_vias = format!("{:?}", drc.vias);
    let mut ctx = WindowCtx::test_default(&board, &grid, &ports, &constraints, None);
    ctx.window_net_evict = true;
    let mut stats = WindowOptStats::default();
    let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    let mut best = evaluate_board_oracle(&board, &mut drc, &constraints);
    let seed_vids = std::collections::HashSet::new();
    let ok = NetEvict {
        ctx,
        hot: &hot,
        blocker_net: 2,
        seed_sids: &[bsid],
        seed_vids: &seed_vids,
        stats: &mut stats,
        scratch: &mut scratch,
        best_score: &mut best,
    }
    .reroute(&mut drc, &peninsula_cand, &[]);
    assert!(!ok, "{stats:?}");
    assert_eq!(
        stats.shove_diagnostics.get("net_evict_plane_open"),
        Some(&1),
        "{stats:?}"
    );
    assert_eq!(format!("{:?}", drc.segs), before_segs);
    assert_eq!(format!("{:?}", drc.vias), before_vias);

    // Positive control: candidate reaches real raster copper inside the main pour body.
    let real_cand = [seg(1, (3_500_000, 5_000_000), (8_800_000, 5_000_000))];
    let mut best_pos = evaluate_board_oracle(&board, &mut drc, &constraints);
    let mut stats_pos = WindowOptStats::default();
    let ok_pos = NetEvict {
        ctx,
        hot: &hot,
        blocker_net: 2,
        seed_sids: &[bsid],
        seed_vids: &seed_vids,
        stats: &mut stats_pos,
        scratch: &mut scratch,
        best_score: &mut best_pos,
    }
    .reroute(&mut drc, &real_cand, &[]);
    assert!(ok_pos, "{stats_pos:?}");
    let isl_after = Islands::build(&board, &drc, 1);
    assert_eq!(
        NetPartition::of_with_islands(&board, &drc, 1, &isl_after).len(),
        1
    );
    assert!(drc.check_all().is_empty());
}
