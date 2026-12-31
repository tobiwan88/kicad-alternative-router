use super::prune_spurs;
use crate::geometry::connectivity::partition::{ContactMode, NetPartition};
use drc_check::DrcEngine;
use dsn_ses_io::dsn::DsnViaDef;
use grid_core::BoardIR;
use grid_core::LayerIR;
use grid_core::NetClassIR;
use grid_core::NetIR;
use grid_core::NetId;
use grid_core::PadIR;
use grid_core::PadShape;
use grid_core::PlaneIR;
use grid_core::SegmentIR;
use grid_core::ViaIR;

const W: i64 = 200_000;

fn seg(net: NetId, layer: usize, a: (i64, i64), b: (i64, i64)) -> SegmentIR {
    SegmentIR {
        net_id: net,
        layer_idx: layer,
        width_nm: W,
        ax_nm: a.0,
        ay_nm: a.1,
        bx_nm: b.0,
        by_nm: b.1,
    }
}

fn pad(id: usize, x: i64, y: i64) -> PadIR {
    PadIR {
        id,
        reference: format!("P{id}"),
        pad_num: "1".into(),
        net_id: 1,
        x_nm: x,
        y_nm: y,
        layer_mask: 0b01,
        shape: PadShape::Circle,
        hx_nm: 400_000,
        hy_nm: 400_000,
        corner_r_nm: 400_000,
        angle_deg: 0.0,
        is_through_hole: false,
        is_npth: false,
        drill_nm: 0,
        bound_r_nm: 400_000,
        local_clearance_nm: 0,
    }
}

fn via(x: i64, y: i64) -> ViaIR {
    ViaIR {
        net_id: 1,
        x_nm: x,
        y_nm: y,
        diameter_nm: 600_000,
        drill_nm: 300_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: 1,
    }
}

fn board() -> BoardIR {
    let names = ["F.Cu", "B.Cu"];
    let layers: Vec<LayerIR> = (0..2)
        .map(|i| LayerIR {
            index: i,
            name: names[i].into(),
            is_power_plane: false,
        })
        .collect();
    BoardIR {
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
        name: "spurs_test".into(),
        layers,
        outline_nm: vec![
            (0, 0),
            (20_000_000, 0),
            (20_000_000, 20_000_000),
            (0, 20_000_000),
        ],
        bbox_nm: (0, 0, 20_000_000, 20_000_000),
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
                pad_ids: vec![0, 1, 2],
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
        pads: vec![
            pad(0, 1_000_000, 5_000_000),
            pad(1, 9_000_000, 5_000_000),
            pad(2, 7_000_000, 9_000_000),
        ],
        keepouts: vec![],
        planes: vec![PlaneIR {
            pad_connection: Default::default(),
            id: 0,
            net_id: 1,
            layer_idx: 0,
            polygon_nm: vec![
                (2_500_000, 1_500_000),
                (3_500_000, 1_500_000),
                (3_500_000, 2_500_000),
                (2_500_000, 2_500_000),
            ],
            bbox_nm: (2_500_000, 1_500_000, 3_500_000, 2_500_000),
            area_nm2: 1e12,
            clearance_nm: 200_000,
            is_inner: false,
            thermal_gap_nm: 0,
            thermal_bridge_width_nm: 0,
            min_thickness_nm: 0,
            priority: 0,
            thermal_min_spokes: 2,
        }],
        via_defs: vec![DsnViaDef {
            name: "V".into(),
            diameter_nm: 600_000,
            drill_nm: 300_000,
            layers: names.iter().map(|s| s.to_string()).collect(),
        }],
        dominant_inner_plane_net: vec![None; 2],
        ref_pad_pair_clearance_nm: Default::default(),
        stackup: grid_core::StackupIR::default_fr4(
            &names.iter().map(|s| s.to_string()).collect::<Vec<_>>(),
        ),
        fixed_segments: vec![],
        fixed_vias: vec![],
        tuning_profiles: Default::default(),
    }
}

// (a) 24 um redundant parallel tap, (b) dangling spur off a via on layer 1,
// (c) legitimate T-junction branch to pad 2, (d) stub ending in a same-net plane.
fn spur_seg() -> SegmentIR {
    seg(1, 1, (5_000_000, 5_000_000), (5_000_000, 8_000_000))
}

fn add_rest(drc: &mut DrcEngine) -> (usize, usize, usize, usize) {
    let main = drc.add_segment(seg(1, 0, (1_000_000, 5_000_000), (9_000_000, 5_000_000)));
    let dup = drc.add_segment(seg(1, 0, (3_000_000, 5_024_000), (7_000_000, 5_024_000)));
    drc.add_via(via(5_000_000, 5_000_000));
    let branch = drc.add_segment(seg(1, 0, (7_000_000, 5_000_000), (7_000_000, 9_000_000)));
    let stub = drc.add_segment(seg(1, 0, (3_000_000, 5_000_000), (3_000_000, 2_000_000)));
    (main, dup, branch, stub)
}

#[test]
fn removes_redundant_tap_and_via_spur_preserves_branch_and_plane_stub() {
    let board = board();
    let mut drc = DrcEngine::new(&board);
    let (main, dup, branch, stub) = add_rest(&mut drc);
    let spur = drc.add_segment(spur_seg());
    let before = NetPartition::of(&board, &drc, 1, ContactMode::Exact);
    assert_eq!(before.groups(), &[vec![0, 1, 2]]);

    assert_eq!(prune_spurs(&board, &mut drc), 2);
    assert!(
        drc.segs[dup].is_none(),
        "redundant 24um tap must be removed"
    );
    assert!(
        drc.segs[spur].is_none(),
        "dangling spur off via must be removed"
    );
    assert!(drc.segs[main].is_some());
    assert!(
        drc.segs[branch].is_some(),
        "T-junction branch to pad must stay"
    );
    assert!(drc.segs[stub].is_some(), "plane-terminating stub must stay");
    let after = NetPartition::of(&board, &drc, 1, ContactMode::Exact);
    assert_eq!(after, before);
}

#[test]
fn fixed_spur_is_never_removed() {
    let mut board = board();
    board.fixed_segments = vec![spur_seg()];
    let mut drc = DrcEngine::new(&board);
    assert_eq!(drc.fixed_seg_count, 1);
    let (_main, dup, _branch, _stub) = add_rest(&mut drc);

    assert_eq!(prune_spurs(&board, &mut drc), 1);
    assert!(drc.segs[0].is_some(), "fixed segment must stay");
    assert!(drc.segs[dup].is_none());
}

#[test]
fn preserves_one_cell_chain_segments_when_width_equals_pitch() {
    let mut board = board();
    board.pads = vec![pad(0, 1_000_000, 5_000_000), pad(1, 1_400_000, 5_300_000)];
    board.nets[0].pad_ids = vec![0, 1];
    board.planes.clear();
    let mut drc = DrcEngine::new(&board);
    let w = 100_000;
    for (a, b) in [
        ((1_000_000, 5_000_000), (1_100_000, 5_100_000)),
        ((1_100_000, 5_100_000), (1_100_000, 5_200_000)),
        ((1_100_000, 5_200_000), (1_200_000, 5_300_000)),
        ((1_200_000, 5_300_000), (1_300_000, 5_300_000)),
        ((1_300_000, 5_300_000), (1_400_000, 5_300_000)),
    ] {
        drc.add_segment(SegmentIR {
            net_id: 1,
            layer_idx: 0,
            width_nm: w,
            ax_nm: a.0,
            ay_nm: a.1,
            bx_nm: b.0,
            by_nm: b.1,
        });
    }
    assert_eq!(prune_spurs(&board, &mut drc), 0);
}

#[test]
fn preserves_short_20um_chamfer_bridge() {
    let mut board = board();
    board.pads = vec![pad(0, 1_000_000, 5_000_000), pad(1, 2_014_000, 6_014_000)];
    board.nets[0].pad_ids = vec![0, 1];
    board.planes.clear();
    let mut drc = DrcEngine::new(&board);
    drc.add_segment(seg(1, 0, (1_000_000, 5_000_000), (2_000_000, 5_000_000)));
    drc.add_segment(seg(1, 0, (2_000_000, 5_000_000), (2_014_000, 5_014_000)));
    drc.add_segment(seg(1, 0, (2_014_000, 5_014_000), (2_014_000, 6_014_000)));
    assert_eq!(prune_spurs(&board, &mut drc), 0);
}
