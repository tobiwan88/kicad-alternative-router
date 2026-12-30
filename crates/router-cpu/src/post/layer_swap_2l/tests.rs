use super::{polish_2l_layer_swaps, Swap2lCtx};
use crate::geometry::commit_geometry;
use crate::geometry::connectivity::net_pad_components;
use crate::tasks::build_tap_ports;
use crate::types::AStarScratch;
use drc_check::DrcEngine;
use dsn_ses_io::dsn::DsnViaDef;
use grid_core::{
    BoardIR, CompiledConstraints, DesignRules, LayerIR, NetClassIR, NetIR, PadIR, PadShape,
    RoutingGrid, SegmentIR, StackupIR, ViaIR,
};
use std::collections::HashSet;

fn pad(id: usize, net_id: u32, x_nm: i64, y_nm: i64, layer_mask: u64) -> PadIR {
    PadIR {
        id,
        reference: format!("P{id}"),
        pad_num: "1".into(),
        net_id,
        x_nm,
        y_nm,
        layer_mask,
        shape: PadShape::Circle,
        hx_nm: 300_000,
        hy_nm: 300_000,
        corner_r_nm: 300_000,
        angle_deg: 0.0,
        is_through_hole: layer_mask == 0b11,
        drill_nm: if layer_mask == 0b11 { 300_000 } else { 0 },
        bound_r_nm: 300_000,
        local_clearance_nm: 0,
    }
}

fn seg(net_id: u32, layer_idx: usize, a: (i64, i64), b: (i64, i64)) -> SegmentIR {
    SegmentIR {
        net_id,
        layer_idx,
        width_nm: 200_000,
        ax_nm: a.0,
        ay_nm: a.1,
        bx_nm: b.0,
        by_nm: b.1,
    }
}

fn via(net_id: u32, x_nm: i64, y_nm: i64) -> ViaIR {
    ViaIR {
        net_id,
        x_nm,
        y_nm,
        diameter_nm: 500_000,
        drill_nm: 250_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 1,
    }
}

fn board_2l(w_nm: i64, h_nm: i64, nets: Vec<NetIR>, pads: Vec<PadIR>) -> BoardIR {
    let names = vec!["F.Cu".to_string(), "B.Cu".to_string()];
    BoardIR {
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
        name: "swap2l_test".into(),
        layers: vec![
            LayerIR {
                index: 0,
                name: "F.Cu".into(),
                is_power_plane: false,
            },
            LayerIR {
                index: 1,
                name: "B.Cu".into(),
                is_power_plane: false,
            },
        ],
        outline_nm: vec![(0, 0), (w_nm, 0), (w_nm, h_nm), (0, h_nm)],
        bbox_nm: (0, 0, w_nm, h_nm),
        rules: DesignRules::default(),
        netclasses: vec![NetClassIR {
            id: 0,
            name: "Default".into(),
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_def_idx: 0,
        }],
        nets,
        pads,
        keepouts: vec![],
        planes: vec![],
        via_defs: vec![DsnViaDef {
            name: "V".into(),
            diameter_nm: 500_000,
            drill_nm: 250_000,
            layers: names.clone(),
        }],
        dominant_inner_plane_net: vec![None, None],
        ref_pad_pair_clearance_nm: Default::default(),
        stackup: StackupIR::default_fr4(&names),
        fixed_segments: vec![],
        fixed_vias: vec![],
        tuning_profiles: Default::default(),
    }
}

fn assert_clean_connected(board: &BoardIR, drc: &mut DrcEngine) {
    assert!(drc.check_all().is_empty());
    for net in &board.nets {
        assert_eq!(
            net_pad_components(board, drc, net.id).len(),
            1,
            "{}",
            net.name
        );
    }
}

#[test]
fn swaps_mutual_crossing_tht_and_smd_nets_to_zero_vias() {
    // Both THT pads touch the edge-clearance boundary, blocking a same-layer detour.
    let nets = vec![
        NetIR {
            id: 1,
            name: "H_SMD".into(),
            class_id: 0,
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_def_idx: 0,
            pad_ids: vec![0, 1],
        },
        NetIR {
            id: 2,
            name: "V_THT".into(),
            class_id: 0,
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_def_idx: 0,
            pad_ids: vec![2, 3],
        },
    ];
    let pads = vec![
        pad(0, 1, 1_500_000, 1_500_000, 0b01),
        pad(1, 1, 8_500_000, 1_500_000, 0b01),
        pad(2, 2, 5_000_000, 600_000, 0b11),
        pad(3, 2, 5_000_000, 2_400_000, 0b11),
    ];
    let board = board_2l(10_000_000, 3_000_000, nets, pads);
    let grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    let ports = build_tap_ports(&board, &grid, &mut drc);
    let constraints = CompiledConstraints::empty(&board);
    let init_segs = vec![
        seg(1, 0, (1_500_000, 1_500_000), (3_750_000, 1_500_000)),
        seg(1, 1, (3_750_000, 1_500_000), (6_250_000, 1_500_000)),
        seg(1, 0, (6_250_000, 1_500_000), (8_500_000, 1_500_000)),
        seg(2, 0, (5_000_000, 600_000), (5_000_000, 2_400_000)),
    ];
    let init_vias = vec![via(1, 3_750_000, 1_500_000), via(1, 6_250_000, 1_500_000)];
    commit_geometry(&mut drc, &init_segs, &init_vias);
    assert_clean_connected(&board, &mut drc);

    let exempt = HashSet::new();
    let ctx = Swap2lCtx {
        board: &board,
        grid: &grid,
        tap_ports: &ports,
        constraints: &constraints,
        exempt_nets: &exempt,
        smd_via_pen: 750,
    };
    let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    let saved = polish_2l_layer_swaps(&ctx, &mut drc, &mut scratch);
    assert_eq!(saved, 2);
    assert_eq!(drc.vias.iter().flatten().count(), 0);
    assert_clean_connected(&board, &mut drc);
}

#[test]
fn swaps_single_fcu_trunk_crossing_two_bcu_jumpers_from_four_vias_to_two() {
    // Pads at all four edge-clearance boundaries rule out planar detours.
    let nets = vec![
        NetIR {
            id: 1,
            name: "H1".into(),
            class_id: 0,
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_def_idx: 0,
            pad_ids: vec![0, 1],
        },
        NetIR {
            id: 2,
            name: "H2".into(),
            class_id: 0,
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_def_idx: 0,
            pad_ids: vec![2, 3],
        },
        NetIR {
            id: 3,
            name: "V_TRUNK".into(),
            class_id: 0,
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_def_idx: 0,
            pad_ids: vec![4, 5],
        },
    ];
    let pads = vec![
        pad(0, 1, 600_000, 1_500_000, 0b01),
        pad(1, 1, 9_400_000, 1_500_000, 0b01),
        pad(2, 2, 600_000, 3_500_000, 0b01),
        pad(3, 2, 9_400_000, 3_500_000, 0b01),
        pad(4, 3, 5_000_000, 600_000, 0b01),
        pad(5, 3, 5_000_000, 4_400_000, 0b01),
    ];
    let board = board_2l(10_000_000, 5_000_000, nets, pads);
    let grid = RoutingGrid::build(&board, 250_000);
    let mut drc = DrcEngine::new(&board);
    let ports = build_tap_ports(&board, &grid, &mut drc);
    let constraints = CompiledConstraints::empty(&board);
    let init_segs = vec![
        seg(1, 0, (600_000, 1_500_000), (3_750_000, 1_500_000)),
        seg(1, 1, (3_750_000, 1_500_000), (6_250_000, 1_500_000)),
        seg(1, 0, (6_250_000, 1_500_000), (9_400_000, 1_500_000)),
        seg(2, 0, (600_000, 3_500_000), (3_750_000, 3_500_000)),
        seg(2, 1, (3_750_000, 3_500_000), (6_250_000, 3_500_000)),
        seg(2, 0, (6_250_000, 3_500_000), (9_400_000, 3_500_000)),
        seg(3, 0, (5_000_000, 600_000), (5_000_000, 4_400_000)),
    ];
    let init_vias = vec![
        via(1, 3_750_000, 1_500_000),
        via(1, 6_250_000, 1_500_000),
        via(2, 3_750_000, 3_500_000),
        via(2, 6_250_000, 3_500_000),
    ];
    commit_geometry(&mut drc, &init_segs, &init_vias);
    assert_clean_connected(&board, &mut drc);

    let exempt = HashSet::new();
    let ctx = Swap2lCtx {
        board: &board,
        grid: &grid,
        tap_ports: &ports,
        constraints: &constraints,
        exempt_nets: &exempt,
        smd_via_pen: 750,
    };
    let mut scratch = AStarScratch::new(grid.total_cells(), grid.width * grid.height);
    let saved = polish_2l_layer_swaps(&ctx, &mut drc, &mut scratch);
    assert_eq!(saved, 2);
    assert_eq!(drc.vias.iter().flatten().count(), 2);
    assert!(drc.vias.iter().flatten().all(|via| via.net_id == 3));
    assert_clean_connected(&board, &mut drc);
}
