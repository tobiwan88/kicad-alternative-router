use super::*;
use crate::impedance::StackupIR;
use crate::ir::{DesignRules, LayerIR, NetClassIR, NetIR, PlaneIR};
use dsn_ses_io::dsn::DsnViaDef;

fn layer_name(idx: usize, n: usize) -> String {
    if idx == 0 {
        "F.Cu".to_string()
    } else if idx + 1 == n {
        "B.Cu".to_string()
    } else {
        format!("In{}.Cu", idx)
    }
}

fn pad(id: usize, x_nm: i64, y_nm: i64, hx_nm: i64, hy_nm: i64, is_through_hole: bool) -> PadIR {
    PadIR {
        id,
        reference: format!("U{}", id),
        pad_num: "1".to_string(),
        net_id: 1,
        x_nm,
        y_nm,
        // SMD pads live only on F.Cu; the penalty must still apply (vias pierce all layers).
        layer_mask: 0b0001,
        shape: PadShape::Circle,
        hx_nm,
        hy_nm,
        corner_r_nm: 0,
        angle_deg: 0.0,
        is_through_hole,
        is_npth: false,
        drill_nm: if is_through_hole { 300_000 } else { 0 },
        local_clearance_nm: 0,
        bound_r_nm: ((hx_nm as f64).hypot(hy_nm as f64)) as i64,
    }
}

fn make_board(n_layers: usize, pads: Vec<PadIR>, planes: Vec<PlaneIR>) -> BoardIR {
    let layer_names: Vec<String> = (0..n_layers).map(|i| layer_name(i, n_layers)).collect();
    BoardIR {
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
        name: "test".to_string(),
        layers: (0..n_layers)
            .map(|i| LayerIR {
                index: i,
                name: layer_names[i].clone(),
                is_power_plane: i == 1 && n_layers >= 4,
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
            name: "Default".to_string(),
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_def_idx: 0,
        }],
        nets: vec![NetIR {
            id: 1,
            name: "/GND".to_string(),
            class_id: 0,
            width_nm: 200_000,
            clearance_nm: 200_000,
            via_def_idx: 0,
            pad_ids: vec![0],
        }],
        pads,
        keepouts: Vec::new(),
        planes,
        via_defs: vec![DsnViaDef {
            name: "Via[0-3]_600:300_um".to_string(),
            diameter_nm: 600_000,
            drill_nm: 300_000,
            layers: layer_names.clone(),
        }],
        dominant_inner_plane_net: vec![None; n_layers],
        ref_pad_pair_clearance_nm: std::collections::HashMap::new(),
        stackup: StackupIR::default_fr4(&layer_names),
        fixed_segments: Vec::new(),
        fixed_vias: Vec::new(),
        tuning_profiles: Default::default(),
    }
}

const PITCH: i64 = 500_000;

fn outer_plane() -> PlaneIR {
    PlaneIR {
        pad_connection: Default::default(),
        id: 0,
        net_id: 1,
        layer_idx: 0,
        polygon_nm: vec![
            (0, 0),
            (10_000_000, 0),
            (10_000_000, 10_000_000),
            (0, 10_000_000),
        ],
        bbox_nm: (0, 0, 10_000_000, 10_000_000),
        area_nm2: 1e14,
        clearance_nm: 250_000,
        is_inner: false,
        thermal_gap_nm: 0,
        thermal_bridge_width_nm: 0,
        min_thickness_nm: 0,
        priority: 0,
        thermal_min_spokes: 2,
    }
}

mod pads;
mod planes;
mod profiles;
