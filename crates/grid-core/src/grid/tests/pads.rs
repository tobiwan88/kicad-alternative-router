use super::*;

#[test]
fn thermal_spoke_corridor_penalized_more_than_diagonal() {
    // Pitch 100_000: pad at cell (50,50), hx=hy=200_000, clr=200_000 => spoke_hw=400_000.
    // Spoke cell (55,50): dx=500_000, dy=0 (in corridor), d_cu=300_000 => bump 24 (cap 54 < +65 plane floor).
    // Diagonal cell (55,55): dx=dy=500_000 (outside corridor), d_cu~507_106 => bump 6.
    let board = make_board(
        2,
        vec![pad(0, 5_000_000, 5_000_000, 200_000, 200_000, false)],
        vec![outer_plane()],
    );
    assert!(board.outer_pour_covers_pad(&board.pads[0]));
    let grid = RoutingGrid::build(&board, 100_000);
    let spoke = grid.pad_proximity_penalty[grid.cell_idx(55, 50, 0)];
    let diag = grid.pad_proximity_penalty[grid.cell_idx(55, 55, 0)];
    assert_eq!(spoke, 24, "cardinal spoke cell");
    assert_eq!(diag, 6, "off-axis diagonal cell");
    assert!(spoke > diag);
}

#[test]
fn ordinary_pad_after_outer_pads_never_lowers_spoke_penalty() {
    // Two outer-pour pads 400_000 apart in y both stamp cell (55,52) at pitch 100_000:
    // offsets (500_000,+-200_000), d_cu~338_000, in spoke corridor => 24+24 = 48 (cap 54).
    // A later ordinary (net 2, no outer pour) pad stamps the same cell with bump 10 cap 28;
    // order-safe combine must keep 48.
    let mut ordinary = pad(2, 6_000_000, 5_200_000, 200_000, 200_000, false);
    ordinary.net_id = 2;
    let mut board = make_board(
        2,
        vec![
            pad(0, 5_000_000, 5_000_000, 200_000, 200_000, false),
            pad(1, 5_000_000, 5_400_000, 200_000, 200_000, false),
            ordinary,
        ],
        vec![outer_plane()],
    );
    board.nets.push(NetIR {
        id: 2,
        name: "/SIG".to_string(),
        class_id: 0,
        width_nm: 200_000,
        clearance_nm: 200_000,
        via_def_idx: 0,
        pad_ids: vec![2],
    });
    let grid = RoutingGrid::build(&board, 100_000);
    assert_eq!(grid.pad_proximity_penalty[grid.cell_idx(55, 52, 0)], 48);
}
