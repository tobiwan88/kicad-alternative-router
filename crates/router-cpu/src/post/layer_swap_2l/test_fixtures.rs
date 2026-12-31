use crate::geometry::connectivity::net_pad_components;
use drc_check::DrcEngine;
use dsn_ses_io::dsn::DsnViaDef;
use grid_core::{
    BoardIR, DesignRules, LayerIR, NetClassIR, NetIR, PadIR, PadShape, SegmentIR, StackupIR, ViaIR,
};

pub(super) fn pad(id: usize, net_id: u32, x_nm: i64, y_nm: i64, layer_mask: u64) -> PadIR {
    let th = layer_mask == 0b11;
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
        is_through_hole: th,
        is_npth: false,
        drill_nm: if th { 300_000 } else { 0 },
        bound_r_nm: 300_000,
        local_clearance_nm: 0,
    }
}

pub(super) fn net(id: u32, name: &str, pad_ids: Vec<usize>) -> NetIR {
    NetIR {
        id,
        name: name.into(),
        class_id: 0,
        width_nm: 200_000,
        clearance_nm: 200_000,
        via_def_idx: 0,
        pad_ids,
    }
}

pub(super) fn seg(net_id: u32, layer_idx: usize, a: (i64, i64), b: (i64, i64)) -> SegmentIR {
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

pub(super) fn via(net_id: u32, x_nm: i64, y_nm: i64) -> ViaIR {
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

pub(super) fn board_2l(w_nm: i64, h_nm: i64, nets: Vec<NetIR>, pads: Vec<PadIR>) -> BoardIR {
    let names = vec!["F.Cu".to_string(), "B.Cu".to_string()];
    let layers = ["F.Cu", "B.Cu"]
        .into_iter()
        .enumerate()
        .map(|(index, n)| LayerIR {
            index,
            name: n.into(),
            is_power_plane: false,
        })
        .collect();
    BoardIR {
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
        name: "swap2l_test".into(),
        layers,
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

pub(super) fn assert_clean_connected(board: &BoardIR, drc: &mut DrcEngine) {
    assert!(drc.check_all().is_empty());
    for n in &board.nets {
        assert_eq!(net_pad_components(board, drc, n.id).len(), 1, "{}", n.name);
    }
}
