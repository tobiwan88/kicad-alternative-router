use dsn_ses_io::dsn::DsnViaDef;
use grid_core::{
    BoardIR, LayerIR, NetClassIR, NetIR, PadIR, PadShape, PlaneIR, SegmentIR, StackupIR,
};
pub(super) fn pad(id: usize, net_id: u32, x_nm: i64, y_nm: i64, mask: u64, th: bool) -> PadIR {
    PadIR {
        id,
        reference: format!("U{}", id),
        pad_num: "1".to_string(),
        net_id,
        x_nm,
        y_nm,
        layer_mask: mask,
        shape: PadShape::Circle,
        hx_nm: 300_000,
        hy_nm: 300_000,
        corner_r_nm: 0,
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
        name: name.to_string(),
        class_id: 0,
        width_nm: 200_000,
        clearance_nm: 200_000,
        via_def_idx: 0,
        pad_ids,
    }
}
pub(super) fn seg(
    net_id: u32,
    layer: usize,
    a: (i64, i64),
    b: (i64, i64),
    width: i64,
) -> SegmentIR {
    SegmentIR {
        net_id,
        layer_idx: layer,
        width_nm: width,
        ax_nm: a.0,
        ay_nm: a.1,
        bx_nm: b.0,
        by_nm: b.1,
    }
}
pub(super) fn mk_board(
    n_layers: usize,
    nets: Vec<NetIR>,
    pads: Vec<PadIR>,
    planes: Vec<PlaneIR>,
) -> BoardIR {
    let names: Vec<String> = if n_layers >= 4 {
        ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"]
            .iter()
            .map(|s| s.to_string())
            .collect()
    } else {
        vec!["F.Cu".to_string(), "B.Cu".to_string()]
    };
    let layers: Vec<LayerIR> = names
        .iter()
        .enumerate()
        .map(|(i, name)| LayerIR {
            index: i,
            name: name.clone(),
            is_power_plane: n_layers >= 4 && i == 1,
        })
        .collect();
    BoardIR {
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
        name: "w5_test".to_string(),
        layers,
        outline_nm: vec![
            (0, 0),
            (10_000_000, 0),
            (10_000_000, 10_000_000),
            (0, 10_000_000),
        ],
        bbox_nm: (0, 0, 10_000_000, 10_000_000),
        rules: grid_core::DesignRules::default(),
        netclasses: vec![NetClassIR {
            id: 0,
            name: "Default".to_string(),
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_def_idx: 0,
        }],
        nets,
        pads,
        keepouts: Vec::new(),
        planes,
        via_defs: vec![DsnViaDef {
            name: "Via".to_string(),
            diameter_nm: 600_000,
            drill_nm: 300_000,
            layers: names.clone(),
        }],
        dominant_inner_plane_net: vec![None; n_layers],
        ref_pad_pair_clearance_nm: std::collections::HashMap::new(),
        stackup: StackupIR::default_fr4(&names),
        fixed_segments: Vec::new(),
        fixed_vias: Vec::new(),
        tuning_profiles: Default::default(),
    }
}
