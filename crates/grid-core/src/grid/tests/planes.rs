use super::*;

#[test]
fn smd_via_penalty_marks_inside_and_collar_but_skips_pth_and_large_thermal() {
    let board = make_board(
        2,
        vec![
            // Small SMD pad centered exactly on cell (10, 10): radius 400_000 nm.
            pad(0, 5_000_000, 5_000_000, 400_000, 400_000, false),
            // Through-hole pad of the same size at cell (4, 4): never penalized.
            pad(1, 2_000_000, 2_000_000, 400_000, 400_000, true),
            // Large exposed thermal pad (2 mm min dimension) at cell (16, 16): exempt.
            pad(2, 8_000_000, 8_000_000, 1_000_000, 1_000_000, false),
        ],
        Vec::new(),
    );
    let grid = RoutingGrid::build(&board, PITCH);
    assert_eq!(grid.smd_via_penalty.len(), grid.width * grid.height);
    // Via center strictly inside the small SMD pad copper.
    assert_eq!(grid.is_smd_via_penalized(10, 10), 2);
    // Cell (11, 10) is 500_000 nm from pad center => 100_000 nm from copper edge,
    // exactly the edge_margin collar boundary (min_via_r 300_000 capped at 100_000).
    assert_eq!(grid.is_smd_via_penalized(11, 10), 1);
    // Cell (12, 10) is 600_000 nm from the copper edge: clear.
    assert_eq!(grid.is_smd_via_penalized(12, 10), 0);
    // PTH pads are ignored even at their center.
    assert_eq!(grid.is_smd_via_penalized(4, 4), 0);
    // Large thermal pads (>= 2 mm min dimension) are exempt, center included.
    assert_eq!(grid.is_smd_via_penalized(16, 16), 0);
}

fn half_plane_board() -> BoardIR {
    // GND plane on In1.Cu covering the left half (x <= 5_000_000) only,
    // plus a PTH pad at cell (8, 10) whose column is via-blocked.
    make_board(
        4,
        vec![pad(0, 4_000_000, 5_000_000, 400_000, 400_000, true)],
        vec![PlaneIR {
            pad_connection: Default::default(),
            id: 0,
            net_id: 1,
            layer_idx: 1,
            polygon_nm: vec![
                (0, 0),
                (5_000_000, 0),
                (5_000_000, 10_000_000),
                (0, 10_000_000),
            ],
            bbox_nm: (0, 0, 5_000_000, 10_000_000),
            area_nm2: 5e13,
            clearance_nm: 250_000,
            is_inner: true,
            thermal_gap_nm: 0,
            thermal_bridge_width_nm: 0,
            min_thickness_nm: 0,
            priority: 0,
            thermal_min_spokes: 2,
        }],
    )
}

#[test]
fn ref_plane_solid_two_layer_is_all_solid() {
    let board = make_board(2, Vec::new(), Vec::new());
    let grid = RoutingGrid::build(&board, PITCH);
    assert_eq!(grid.ref_plane_solid.len(), grid.total_cells());
    assert!(grid.ref_plane_solid.iter().all(|&v| v == 1));
    assert!(grid.has_solid_ref_plane(0, 0, 0));
    assert!(grid.has_solid_ref_plane(10, 10, 1));
}

#[test]
fn ref_plane_solid_four_layer_adjacent_only_and_via_blocked_columns_clear() {
    let board = half_plane_board();
    let grid = RoutingGrid::build(&board, PITCH);
    assert_eq!(grid.ref_plane_solid.len(), grid.total_cells());
    // Outer layer F.Cu (0) adjacent to the In1.Cu GND plane, inside plane extent.
    assert!(grid.has_solid_ref_plane(4, 10, 0));
    // In2.Cu (2) is also adjacent to In1.Cu.
    assert!(grid.has_solid_ref_plane(4, 10, 2));
    // The plane layer itself has no plane on an adjacent layer.
    assert!(!grid.has_solid_ref_plane(4, 10, 1));
    // B.Cu (3) borders only In2.Cu (no plane).
    assert!(!grid.has_solid_ref_plane(4, 10, 3));
    // Cell (16, 10) lies outside the half-plane extent.
    assert!(!grid.has_solid_ref_plane(16, 10, 0));
    // Cell (8, 10) is inside the plane extent but via-blocked by the PTH pad.
    assert!(grid.is_via_blocked(8, 10));
    assert!(!grid.has_solid_ref_plane(8, 10, 0));
}

#[test]
fn crosstalk_occ_add_remove_symmetry_and_clone_clean_zeroes_it() {
    let board = half_plane_board();
    let mut grid = RoutingGrid::build(&board, PITCH);
    assert!(grid.crosstalk_occ.iter().all(|&v| v == 0));

    grid.add_crosstalk_occ(10, 10, 0, 1, 5);
    // Radius-1 circle: center + 4 axial neighbours; corners untouched.
    assert_eq!(grid.crosstalk_occ[grid.cell_idx(10, 10, 0)], 5);
    assert_eq!(grid.crosstalk_occ[grid.cell_idx(11, 10, 0)], 5);
    assert_eq!(grid.crosstalk_occ[grid.cell_idx(10, 9, 0)], 5);
    assert_eq!(grid.crosstalk_occ[grid.cell_idx(11, 11, 0)], 0);
    assert_eq!(grid.crosstalk_occ[grid.cell_idx(10, 10, 1)], 0);

    grid.remove_crosstalk_occ(10, 10, 0, 1, 3);
    assert_eq!(grid.crosstalk_occ[grid.cell_idx(10, 10, 0)], 2);
    // Removing more than present saturates at 0 (never wraps).
    grid.remove_crosstalk_occ(10, 10, 0, 1, u16::MAX);
    assert!(grid.crosstalk_occ.iter().all(|&v| v == 0));

    // Add/remove symmetry over a larger circle, clamped at the grid corner.
    grid.add_crosstalk_occ(0, 0, 2, 2, 7);
    grid.remove_crosstalk_occ(0, 0, 2, 2, 7);
    assert!(grid.crosstalk_occ.iter().all(|&v| v == 0));

    grid.add_crosstalk_occ(10, 10, 0, 2, 9);
    let clean = grid.clone_clean();
    assert!(clean.crosstalk_occ.iter().all(|&v| v == 0));
    // Static buffers survive clone_clean unchanged.
    assert_eq!(clean.smd_via_penalty, grid.smd_via_penalty);
    assert_eq!(clean.ref_plane_solid, grid.ref_plane_solid);
    assert_eq!(clean.plane_net, grid.plane_net);
    // The source grid keeps its dynamic occupancy.
    assert!(grid.crosstalk_occ.iter().any(|&v| v != 0));
}
