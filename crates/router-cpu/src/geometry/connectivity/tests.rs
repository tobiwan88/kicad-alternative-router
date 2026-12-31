use super::partition::{ContactMode, NetPartition};
use drc_check::DrcEngine;
use grid_core::{
    BoardIR, DesignRules, LayerIR, NetClassIR, NetIR, PadIR, PadShape, SegmentIR, StackupIR,
};

#[test]
fn equal_count_partition_swap() {
    let before = NetPartition::new(vec![vec![0, 1], vec![2]]);
    let after = NetPartition::new(vec![vec![0], vec![1, 2]]);
    assert_eq!(before.len(), 2);
    assert_eq!(after.len(), 2);
    assert!(!after.preserves(&before));
    assert!(before.preserves(&before));
    assert!(after.preserves(&after));
    let merged = NetPartition::new(vec![vec![0, 1, 2]]);
    assert!(merged.preserves(&before));
    assert!(merged.preserves(&after));
    assert!(!before.preserves(&after));
    let shuffled = NetPartition::new(vec![vec![2], vec![1, 0]]);
    assert_eq!(shuffled.groups(), before.groups());
    assert!(!shuffled.is_empty());
    assert!(NetPartition::new(Vec::new()).is_empty());
}

#[test]
fn long_pad_false_contact() {
    let bound = |hx: i64, hy: i64| ((hx as f64).hypot(hy as f64)).ceil() as i64;
    let long = PadIR {
        id: 0,
        reference: "U1".into(),
        pad_num: "1".into(),
        net_id: 1,
        x_nm: 5_000_000,
        y_nm: 5_000_000,
        layer_mask: 0b01,
        shape: PadShape::Obb,
        hx_nm: 100_000,
        hy_nm: 1_000_000,
        corner_r_nm: 0,
        angle_deg: 90.0,
        is_through_hole: false,
        is_npth: false,
        drill_nm: 0,
        local_clearance_nm: 0,
        bound_r_nm: bound(100_000, 1_000_000),
    };
    let other = PadIR {
        id: 1,
        reference: "U1".into(),
        pad_num: "2".into(),
        net_id: 1,
        x_nm: 5_000_000,
        y_nm: 5_350_000,
        layer_mask: 0b01,
        shape: PadShape::Circle,
        hx_nm: 50_000,
        hy_nm: 50_000,
        corner_r_nm: 50_000,
        angle_deg: 0.0,
        is_through_hole: false,
        is_npth: false,
        drill_nm: 0,
        local_clearance_nm: 0,
        bound_r_nm: bound(50_000, 50_000),
    };
    let board = BoardIR {
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
        name: "long_pad".into(),
        layers: (0..2)
            .map(|i| LayerIR {
                index: i,
                name: if i == 0 { "F.Cu".into() } else { "B.Cu".into() },
                is_power_plane: false,
            })
            .collect(),
        outline_nm: vec![
            (0, 0),
            (10_000_000, 0),
            (10_000_000, 10_000_000),
            (0, 10_000_000),
        ],
        bbox_nm: (0, 0, 10_000_000, 10_000_000),
        rules: DesignRules::default(),
        netclasses: vec![NetClassIR {
            id: 0,
            name: "Default".into(),
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_def_idx: 0,
        }],
        nets: vec![NetIR {
            id: 1,
            name: "SIG".into(),
            class_id: 0,
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_def_idx: 0,
            pad_ids: vec![0, 1],
        }],
        pads: vec![long, other],
        keepouts: vec![],
        planes: vec![],
        via_defs: vec![],
        dominant_inner_plane_net: vec![None; 2],
        ref_pad_pair_clearance_nm: Default::default(),
        stackup: StackupIR::default_fr4(&["F.Cu".into(), "B.Cu".into()]),
        fixed_segments: vec![],
        fixed_vias: vec![],
        tuning_profiles: Default::default(),
    };
    let mut drc = DrcEngine::new(&board);
    drc.add_segment(SegmentIR {
        net_id: 1,
        layer_idx: 0,
        width_nm: 100_000,
        ax_nm: 5_000_000,
        ay_nm: 5_300_000,
        bx_nm: 5_000_000,
        by_nm: 5_400_000,
    });
    let legacy = NetPartition::of(&board, &drc, 1, ContactMode::Legacy);
    let exact = NetPartition::of(&board, &drc, 1, ContactMode::Exact);
    assert_eq!(
        legacy.len(),
        1,
        "legacy bound_r joins: {:?}",
        legacy.groups()
    );
    assert_eq!(exact.len(), 2, "exact splits: {:?}", exact.groups());
    assert_eq!(exact.groups(), &[vec![0], vec![1]]);
}

#[test]
fn tangential_cap_kiss_is_not_connected() {
    let mut board = BoardIR {
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
        name: "cap_kiss".into(),
        layers: (0..2)
            .map(|i| LayerIR {
                index: i,
                name: if i == 0 { "F.Cu".into() } else { "B.Cu".into() },
                is_power_plane: false,
            })
            .collect(),
        outline_nm: vec![
            (0, 0),
            (10_000_000, 0),
            (10_000_000, 10_000_000),
            (0, 10_000_000),
        ],
        bbox_nm: (0, 0, 10_000_000, 10_000_000),
        rules: DesignRules::default(),
        netclasses: vec![NetClassIR {
            id: 0,
            name: "Default".into(),
            width_nm: 100_000,
            clearance_nm: 100_000,
            via_def_idx: 0,
        }],
        nets: vec![NetIR {
            id: 1,
            name: "SIG".into(),
            class_id: 0,
            width_nm: 100_000,
            clearance_nm: 100_000,
            via_def_idx: 0,
            pad_ids: vec![0, 1],
        }],
        pads: vec![
            PadIR {
                id: 0,
                reference: "U1".into(),
                pad_num: "1".into(),
                net_id: 1,
                x_nm: 1_000_000,
                y_nm: 5_000_000,
                layer_mask: 0b01,
                shape: PadShape::Circle,
                hx_nm: 100_000,
                hy_nm: 100_000,
                corner_r_nm: 100_000,
                angle_deg: 0.0,
                is_through_hole: false,
                is_npth: false,
                drill_nm: 0,
                local_clearance_nm: 0,
                bound_r_nm: 100_000,
            },
            PadIR {
                id: 1,
                reference: "U2".into(),
                pad_num: "1".into(),
                net_id: 1,
                x_nm: 7_000_000,
                y_nm: 5_000_000,
                layer_mask: 0b01,
                shape: PadShape::Circle,
                hx_nm: 100_000,
                hy_nm: 100_000,
                corner_r_nm: 100_000,
                angle_deg: 0.0,
                is_through_hole: false,
                is_npth: false,
                drill_nm: 0,
                local_clearance_nm: 0,
                bound_r_nm: 100_000,
            },
        ],
        keepouts: vec![],
        planes: vec![],
        via_defs: vec![],
        dominant_inner_plane_net: vec![None; 2],
        ref_pad_pair_clearance_nm: Default::default(),
        stackup: StackupIR::default_fr4(&["F.Cu".into(), "B.Cu".into()]),
        fixed_segments: vec![],
        fixed_vias: vec![],
        tuning_profiles: Default::default(),
    };
    board.rules.min_track_width_nm = 100_000;
    let mut drc = DrcEngine::new(&board);
    drc.add_segment(SegmentIR {
        net_id: 1,
        layer_idx: 0,
        width_nm: 100_000,
        ax_nm: 1_000_000,
        ay_nm: 5_000_000,
        bx_nm: 4_000_000,
        by_nm: 5_000_000,
    });
    drc.add_segment(SegmentIR {
        net_id: 1,
        layer_idx: 0,
        width_nm: 100_000,
        ax_nm: 4_100_000,
        ay_nm: 5_000_000,
        bx_nm: 7_000_000,
        by_nm: 5_000_000,
    });
    let exact = NetPartition::of(&board, &drc, 1, ContactMode::Exact);
    assert_eq!(
        exact.len(),
        2,
        "cap-kiss gap must be split: {:?}",
        exact.groups()
    );
}
