use super::*;

#[test]
fn exit_cost_only_protects_locally_constrained_thermal_pads() {
    let mut b = single_pour(ZoneConnection::Thermal, None);
    let mut grid = grid_core::RoutingGrid::build(&b, 100_000);
    let initial = grid.pad_proximity_penalty.clone();
    reserve_thermal_exits(&b, &mut grid, 120, &[]);
    assert_eq!(initial, grid.pad_proximity_penalty);
    b.pad_thermals.insert(
        b.pads[0].id,
        grid_core::PadThermal {
            thermal_gap_nm: Some(300_000),
            ..Default::default()
        },
    );
    reserve_thermal_exits(&b, &mut grid, 0, &[]);
    assert_eq!(initial, grid.pad_proximity_penalty);
    reserve_thermal_exits(&b, &mut grid, 120, &[]);
    let changed: Vec<_> = initial
        .iter()
        .zip(&grid.pad_proximity_penalty)
        .enumerate()
        .filter(|(_, (a, b))| a != b)
        .collect();
    assert!(!changed.is_empty());
    for (idx, (_, value)) in changed {
        assert!(idx < grid.width * grid.height);
        assert_eq!(*value, 120);
        assert_eq!(grid.plane_net[idx], 1);
    }
}

#[test]
fn feedback_targets_inherited_thermal_without_local_metadata() {
    let board = single_pour(ZoneConnection::Thermal, None);
    let mut grid = grid_core::RoutingGrid::build(&board, 100_000);
    let initial = grid.pad_proximity_penalty.clone();
    let mut focus = [crate::FocusWindow {
        kind: "starved_thermal".into(),
        net_id: 2,
        bbox_nm: board.bbox_nm,
    }];
    reserve_thermal_exits(&board, &mut grid, 120, &focus);
    assert_eq!(initial, grid.pad_proximity_penalty);
    focus[0].net_id = 1;
    reserve_thermal_exits(&board, &mut grid, 120, &focus);
    assert_ne!(initial, grid.pad_proximity_penalty);
}
