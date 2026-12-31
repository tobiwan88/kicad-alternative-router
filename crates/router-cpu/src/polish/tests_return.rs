use super::geom::is_gnd_plane_point;
use super::insert_return_path_vias;
use drc_check::DrcEngine;
use dsn_ses_io::dsn::DsnViaDef;
use grid_core::pad_to_point_dist;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::LayerIR;
use grid_core::NetClassIR;
use grid_core::NetIR;
use grid_core::NetId;
use grid_core::PadIR;
use grid_core::PadShape;
use grid_core::PlaneIR;
use grid_core::ViaIR;

const W: i64 = 200_000;

fn via(net: NetId, x: i64, y: i64, nl: usize) -> ViaIR {
    ViaIR {
        net_id: net,
        x_nm: x,
        y_nm: y,
        diameter_nm: 600_000,
        drill_nm: 300_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: nl - 1,
    }
}

#[allow(clippy::too_many_arguments)]
fn pad(
    id: usize,
    net: NetId,
    x: i64,
    y: i64,
    layer_mask: u64,
    radius: i64,
    through: bool,
    drill: i64,
) -> PadIR {
    PadIR {
        id,
        reference: format!("P{id}"),
        pad_num: "1".into(),
        net_id: net,
        x_nm: x,
        y_nm: y,
        layer_mask,
        shape: PadShape::Circle,
        hx_nm: radius,
        hy_nm: radius,
        corner_r_nm: radius,
        angle_deg: 0.0,
        is_through_hole: through,
        is_npth: false,
        drill_nm: drill,
        bound_r_nm: radius.max(drill / 2),
        local_clearance_nm: 0,
    }
}

fn test_board(num_layers: usize, size_nm: i64) -> BoardIR {
    let names = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"];
    let layer_names: Vec<String> = names[..num_layers].iter().map(|s| s.to_string()).collect();
    let layers: Vec<LayerIR> = (0..num_layers)
        .map(|i| LayerIR {
            index: i,
            name: names[i].into(),
            is_power_plane: false,
        })
        .collect();
    BoardIR {
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
        name: "polish_test".into(),
        layers,
        outline_nm: vec![(0, 0), (size_nm, 0), (size_nm, size_nm), (0, size_nm)],
        bbox_nm: (0, 0, size_nm, size_nm),
        rules: grid_core::DesignRules::default(),
        netclasses: vec![NetClassIR {
            id: 0,
            name: "Default".into(),
            width_nm: W,
            clearance_nm: 200_000,
            via_def_idx: 0,
        }],
        nets: vec![
            NetIR {
                id: 1,
                name: "SIG".into(),
                class_id: 0,
                width_nm: W,
                clearance_nm: 200_000,
                via_def_idx: 0,
                pad_ids: vec![],
            },
            NetIR {
                id: 2,
                name: "/GND".into(),
                class_id: 0,
                width_nm: W,
                clearance_nm: 200_000,
                via_def_idx: 0,
                pad_ids: vec![],
            },
        ],
        pads: vec![],
        keepouts: vec![],
        planes: vec![],
        via_defs: vec![DsnViaDef {
            name: "V".into(),
            diameter_nm: 600_000,
            drill_nm: 300_000,
            layers: names[..num_layers].iter().map(|s| s.to_string()).collect(),
        }],
        dominant_inner_plane_net: vec![None; num_layers],
        ref_pad_pair_clearance_nm: Default::default(),
        stackup: grid_core::StackupIR::default_fr4(&layer_names),
        fixed_segments: vec![],
        fixed_vias: vec![],
        tuning_profiles: Default::default(),
    }
}

fn gnd_plane_board(size_nm: i64) -> BoardIR {
    let mut board = test_board(4, size_nm);
    board.dominant_inner_plane_net = vec![None, Some(2), None, None];
    board.planes.push(PlaneIR {
        pad_connection: Default::default(),
        id: 0,
        net_id: 2,
        layer_idx: 1,
        polygon_nm: vec![
            (1_000_000, 1_000_000),
            (size_nm - 1_000_000, 1_000_000),
            (size_nm - 1_000_000, size_nm - 1_000_000),
            (1_000_000, size_nm - 1_000_000),
        ],
        bbox_nm: (
            1_000_000,
            1_000_000,
            size_nm - 1_000_000,
            size_nm - 1_000_000,
        ),
        area_nm2: 1e12,
        clearance_nm: 200_000,
        is_inner: true,
        thermal_gap_nm: 0,
        thermal_bridge_width_nm: 0,
        min_thickness_nm: 0,
        priority: 0,
        thermal_min_spokes: 2,
    });
    // Second GND inner plane (layer 2) so return vias stitch >= 2 layers.
    board.planes.push(PlaneIR {
        pad_connection: Default::default(),
        id: 1,
        net_id: 2,
        layer_idx: 2,
        polygon_nm: vec![
            (1_000_000, 1_000_000),
            (size_nm - 1_000_000, 1_000_000),
            (size_nm - 1_000_000, size_nm - 1_000_000),
            (1_000_000, size_nm - 1_000_000),
        ],
        bbox_nm: (
            1_000_000,
            1_000_000,
            size_nm - 1_000_000,
            size_nm - 1_000_000,
        ),
        area_nm2: 1e12,
        clearance_nm: 200_000,
        is_inner: true,
        thermal_gap_nm: 0,
        thermal_bridge_width_nm: 0,
        min_thickness_nm: 0,
        priority: 0,
        thermal_min_spokes: 2,
    });
    board
}

#[test]
fn inserts_return_via_near_signal_via_off_smd_pads() {
    let mut board = gnd_plane_board(20_000_000);
    // SMD pad of another net exactly at the first (0 deg, 750 um) ring candidate.
    board
        .pads
        .push(pad(0, 1, 10_750_000, 10_000_000, 1, 200_000, false, 0));
    let mut drc = DrcEngine::new(&board);
    let constraints = CompiledConstraints::empty(&board);
    drc.add_via(via(1, 10_000_000, 10_000_000, 4));
    assert_eq!(insert_return_path_vias(&board, &mut drc, &constraints), 1);
    let gnd_vias: Vec<&ViaIR> = drc
        .vias
        .iter()
        .filter_map(|v| v.as_ref())
        .filter(|v| v.net_id == 2)
        .collect();
    assert_eq!(gnd_vias.len(), 1);
    let gv = gnd_vias[0];
    // Must not be the pad-blocked first candidate, and must be off the SMD pad.
    assert_ne!((gv.x_nm, gv.y_nm), (10_750_000, 10_000_000));
    let smd = &board.pads[0];
    assert!(pad_to_point_dist(smd, gv.x_nm, gv.y_nm) > 100_000.0);
    let dist = ((gv.x_nm - 10_000_000) as f64).hypot((gv.y_nm - 10_000_000) as f64);
    assert!((700_000.0..=1_800_000.0).contains(&dist));
    assert!(drc.check_all().is_empty());
}

#[test]
fn skips_when_gnd_via_already_within_1p8mm() {
    let board = gnd_plane_board(20_000_000);
    let mut drc = DrcEngine::new(&board);
    let constraints = CompiledConstraints::empty(&board);
    drc.add_via(via(1, 10_000_000, 10_000_000, 4));
    drc.add_via(via(2, 10_500_000, 10_000_000, 4)); // 0.5 mm away
    assert_eq!(insert_return_path_vias(&board, &mut drc, &constraints), 0);
    assert_eq!(
        drc.vias
            .iter()
            .filter_map(|v| v.as_ref())
            .filter(|v| v.net_id == 2)
            .count(),
        1
    );
}

#[test]
fn return_vias_respect_48_cap() {
    let board = gnd_plane_board(40_000_000);
    let mut drc = DrcEngine::new(&board);
    let constraints = CompiledConstraints::empty(&board);
    // 8x8 grid of signal vias spaced 4 mm (> 1.8 mm isolation incl. returns).
    for ix in 0..8 {
        for iy in 0..8 {
            drc.add_via(via(
                1,
                2_000_000 + ix * 4_000_000,
                2_000_000 + iy * 4_000_000,
                4,
            ));
        }
    }
    assert_eq!(insert_return_path_vias(&board, &mut drc, &constraints), 48);
    assert_eq!(
        drc.vias
            .iter()
            .filter_map(|v| v.as_ref())
            .filter(|v| v.net_id == 2)
            .count(),
        48
    );
    assert!(drc.check_all().is_empty());
}

#[test]
fn return_vias_respect_net_max_vias_budget() {
    let board = gnd_plane_board(20_000_000);
    let mut drc = DrcEngine::new(&board);
    let mut constraints = CompiledConstraints::empty(&board);
    // GND (net 2, index 1): max_vias=2 with one mutable GND via already
    // present (far from both signal vias) leaves room for exactly one
    // return-via addition.
    constraints.net_constraints[1].max_vias = Some(2);
    drc.add_via(via(2, 1_500_000, 1_500_000, 4));
    drc.add_via(via(1, 10_000_000, 10_000_000, 4));
    drc.add_via(via(1, 10_000_000, 16_000_000, 4));
    assert_eq!(insert_return_path_vias(&board, &mut drc, &constraints), 1);
    assert_eq!(
        drc.vias
            .iter()
            .filter_map(|v| v.as_ref())
            .filter(|v| v.net_id == 2)
            .count(),
        2
    );
    assert!(drc.check_all().is_empty());
}

#[test]
fn return_via_skips_single_layer_gnd_plane() {
    // Only ONE GND plane layer present: no candidate stitches >= 2 layers.
    let mut board = test_board(4, 20_000_000);
    board.dominant_inner_plane_net = vec![None, Some(2), None, None];
    board.planes.push(PlaneIR {
        pad_connection: Default::default(),
        id: 0,
        net_id: 2,
        layer_idx: 1,
        polygon_nm: vec![
            (1_000_000, 1_000_000),
            (19_000_000, 1_000_000),
            (19_000_000, 19_000_000),
            (1_000_000, 19_000_000),
        ],
        bbox_nm: (1_000_000, 1_000_000, 19_000_000, 19_000_000),
        area_nm2: 1e12,
        clearance_nm: 200_000,
        is_inner: true,
        thermal_gap_nm: 0,
        thermal_bridge_width_nm: 0,
        min_thickness_nm: 0,
        priority: 0,
        thermal_min_spokes: 2,
    });
    let mut drc = DrcEngine::new(&board);
    let constraints = CompiledConstraints::empty(&board);
    drc.add_via(via(1, 10_000_000, 10_000_000, 4));
    assert_eq!(insert_return_path_vias(&board, &mut drc, &constraints), 0);
    assert_eq!(
        drc.vias
            .iter()
            .filter_map(|v| v.as_ref())
            .filter(|v| v.net_id == 2)
            .count(),
        0
    );
}

#[test]
fn is_gnd_plane_point_rejects_embedded_foreign_split_plane() {
    let mut board = gnd_plane_board(20_000_000);
    // Smaller foreign (net 1) plane nested inside the GND polygon on
    // layer 1, listed first so plane_owner_at resolves to net 1 there.
    board.planes.insert(
        0,
        PlaneIR {
            pad_connection: Default::default(),
            id: 99,
            net_id: 1,
            layer_idx: 1,
            polygon_nm: vec![
                (9_000_000, 9_000_000),
                (11_000_000, 9_000_000),
                (11_000_000, 11_000_000),
                (9_000_000, 11_000_000),
            ],
            bbox_nm: (9_000_000, 9_000_000, 11_000_000, 11_000_000),
            area_nm2: 4e12,
            clearance_nm: 200_000,
            is_inner: true,
            thermal_gap_nm: 0,
            thermal_bridge_width_nm: 0,
            min_thickness_nm: 0,
            priority: 0,
            thermal_min_spokes: 2,
        },
    );
    // Inside the foreign split: only layer 2 remains GND (< 2) -> false.
    assert!(!is_gnd_plane_point(&board, 2, 10_000_000, 10_000_000));
    // Outside the foreign split but inside both GND planes -> true.
    assert!(is_gnd_plane_point(&board, 2, 5_000_000, 5_000_000));
}
