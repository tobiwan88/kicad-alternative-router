use super::*;

#[test]
fn profile_halo_stamps_match_profiles_and_survive_clone_clean() {
    let board = make_board(
        2,
        vec![pad(0, 5_000_000, 5_000_000, 200_000, 200_000, false)],
        vec![outer_plane()],
    );
    let grid = RoutingGrid::build(&board, 100_000);
    assert_eq!(
        grid.profile_wire_halo_stamps.len(),
        grid.profile_pad_owner.len()
    );
    assert_eq!(
        grid.profile_via_halo_stamps.len(),
        grid.profile_via_owner.len()
    );
    assert!(!grid.profile_wire_halo_stamps.is_empty());
    assert!(grid.profile_wire_halo_stamps.iter().all(|s| !s.is_empty()));
    assert!(grid.profile_via_halo_stamps.iter().all(|s| !s.is_empty()));
    let clean = grid.clone_clean();
    assert_eq!(
        clean.profile_wire_halo_stamps,
        grid.profile_wire_halo_stamps
    );
    assert_eq!(clean.profile_via_halo_stamps, grid.profile_via_halo_stamps);
}

#[test]
fn default_corridor_uses_own_clearance_not_class_pair_max() {
    // Default<->PoE = 0.50 mm but Default own clearance = 0.125 mm.
    // Row A (y=3mm): two Default pads, 0.30 mm edge gap; the midpoint cell is
    // 0.15 mm from each edge = track_half(0.025) + own(0.125) => not blocked.
    // Row B (y=7mm): Default/PoE pads, 0.35 mm edge gap; midpoint cell is
    // 0.175 mm from the PoE edge < 0.025 + 0.50 => blocked for Default.
    let mut a1 = pad(0, 4_750_000, 3_000_000, 100_000, 100_000, false);
    a1.net_id = 1;
    let mut a2 = pad(1, 5_250_000, 3_000_000, 100_000, 100_000, false);
    a2.net_id = 2;
    let mut b1 = pad(2, 4_625_000, 7_000_000, 100_000, 100_000, false);
    b1.net_id = 1;
    let mut b2 = pad(3, 5_175_000, 7_000_000, 100_000, 100_000, false);
    b2.net_id = 3;
    let mut board = make_board(2, vec![a1, a2, b1, b2], Vec::new());
    board.rules.min_clearance_nm = 125_000;
    board.rules.min_track_width_nm = 50_000;
    board.rules.class_pair_clearances.insert((0, 1), 500_000);
    board.netclasses = vec![
        NetClassIR {
            id: 0,
            name: "Default".to_string(),
            width_nm: 50_000,
            clearance_nm: 125_000,
            via_def_idx: 0,
        },
        NetClassIR {
            id: 1,
            name: "PoE".to_string(),
            width_nm: 50_000,
            clearance_nm: 125_000,
            via_def_idx: 0,
        },
    ];
    board.nets = vec![
        NetIR {
            id: 1,
            name: "SIG_A".to_string(),
            class_id: 0,
            width_nm: 50_000,
            clearance_nm: 125_000,
            via_def_idx: 0,
            pad_ids: vec![0, 2],
        },
        NetIR {
            id: 2,
            name: "SIG_B".to_string(),
            class_id: 0,
            width_nm: 50_000,
            clearance_nm: 125_000,
            via_def_idx: 0,
            pad_ids: vec![1],
        },
        NetIR {
            id: 3,
            name: "POE_NET".to_string(),
            class_id: 1,
            width_nm: 50_000,
            clearance_nm: 125_000,
            via_def_idx: 0,
            pad_ids: vec![3],
        },
    ];
    assert_eq!(board.pair_clearance_nm(1, 2), 125_000);
    assert_eq!(board.pair_clearance_nm(1, 3), 500_000);
    let grid = RoutingGrid::build(&board, 100_000);
    let mid_a = grid.cell_idx(50, 30, 0);
    assert!(
        !grid.is_pad_blocked_for(0, 1, mid_a),
        "midpoint of 0.30mm Default-Default gap must not be blocked"
    );
    let mid_b = grid.cell_idx(49, 70, 0);
    assert!(
        grid.is_pad_blocked_for(0, 1, mid_b),
        "midpoint of 0.35mm Default-PoE gap must be blocked"
    );
}

#[test]
fn npth_local_clearance_blocks_static_and_via_on_all_layers() {
    let mut npth = pad(0, 5_000_000, 5_000_000, 1_600_000, 1_600_000, true);
    npth.net_id = 0;
    npth.layer_mask = 0;
    npth.drill_nm = 3_200_000;
    npth.local_clearance_nm = 1_550_000;
    let board = make_board(4, vec![npth], Vec::new());
    let grid = RoutingGrid::build(&board, 100_000);
    // Cell (80,50) is 3.0 mm from the pad center: inside drill/2 + track_half + 1.55 mm.
    for l in 0..4 {
        assert!(grid.is_blocked(80, 50, l), "layer {l}");
    }
    assert!(grid.is_via_blocked(80, 50));
    // Cell (86,50) is 3.6 mm away: clear on every layer.
    for l in 0..4 {
        assert!(!grid.is_blocked(86, 50, l), "layer {l}");
    }
    assert!(!grid.is_via_blocked(86, 50));
}

#[test]
fn choose_grid_pitch_uses_100um_floor_on_compact_fine_pitch_board() {
    let mut board = make_board(4, Vec::new(), Vec::new());
    board.rules.min_track_width_nm = 100_000;
    board.rules.min_clearance_nm = 100_000;
    assert_eq!(choose_grid_pitch_nm(&board, None), 100_000);
}

#[test]
fn choose_grid_pitch_stays_within_cell_budget_on_12_layer_board() {
    let mut board = make_board(12, Vec::new(), Vec::new());
    board.rules.min_track_width_nm = 100_000;
    board.rules.min_clearance_nm = 100_000;
    board.outline_nm = vec![
        (0, 0),
        (100_000_000, 0),
        (100_000_000, 100_000_000),
        (0, 100_000_000),
    ];
    board.bbox_nm = (0, 0, 100_000_000, 100_000_000);
    let pitch = choose_grid_pitch_nm(&board, None);
    let cells = ((100_000_000 / pitch) + 2) * ((100_000_000 / pitch) + 2) * 12;
    assert!(cells <= 4_000_000, "pitch {pitch} cells {cells}");
}

#[test]
fn choose_grid_pitch_uses_125um_floor_on_mega_board_within_cell_budget() {
    let pads: Vec<PadIR> = (0..1_201)
        .map(|i| pad(i, 1_000_000, 1_000_000, 200_000, 200_000, false))
        .collect();
    let mut board = make_board(14, pads, Vec::new());
    board.rules.min_track_width_nm = 100_000;
    board.rules.min_clearance_nm = 100_000;
    board.outline_nm = vec![
        (0, 0),
        (55_000_000, 0),
        (55_000_000, 40_000_000),
        (0, 40_000_000),
    ];
    board.bbox_nm = (0, 0, 55_000_000, 40_000_000);
    let pitch = choose_grid_pitch_nm(&board, None);
    assert_eq!(pitch, 125_000);
    let cells = ((55_000_000 / pitch) + 2) * ((40_000_000 / pitch) + 2) * 14;
    assert!(cells <= 2_400_000, "pitch {pitch} cells {cells}");
}
