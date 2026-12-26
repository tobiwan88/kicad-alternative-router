use crate::{BoardIR, PadIR};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct PadThermal {
    pub thermal_gap_nm: Option<i64>,
    pub thermal_bridge_width_nm: Option<i64>,
    pub thermal_spoke_angle_deg: Option<f64>,
}

impl BoardIR {
    pub fn pad_thermal(&self, pad: &PadIR) -> PadThermal {
        self.pad_thermals.get(&pad.id).copied().unwrap_or_default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{BoardMetaJson, DesignRules, ZoneConnection};
    use dsn_ses_io::dsn::parse_dsn;
    use serde_json::json;

    #[test]
    fn metadata_keeps_per_pad_thermal_overrides_and_legacy_defaults() {
        let pad = json!({
            "ref": "U1", "pad_num": "1", "net_name": "GND",
            "x_nm": 1_000_000, "y_nm": 2_000_000, "layer_names": ["F.Cu"],
            "shape": "circle", "sx_nm": 800_000, "sy_nm": 800_000,
            "angle_deg": 90.0, "drill_nm": 0, "is_through_hole": false
        });
        let mut explicit = pad.clone();
        explicit["x_nm"] = json!(2_000_000);
        explicit["zone_connection"] = json!("thermal");
        explicit["thermal_gap_nm"] = json!(150_000);
        explicit["thermal_bridge_width_nm"] = json!(210_000);
        explicit["thermal_spoke_angle_deg"] = json!(22.5);
        let mut partial = pad.clone();
        partial["x_nm"] = json!(3_000_000);
        partial["thermal_gap_nm"] = json!(null);
        partial["thermal_spoke_angle_deg"] = json!(0.0);
        let meta: BoardMetaJson = serde_json::from_value(json!({
            "cu_layers":["F.Cu","B.Cu"], "rules": DesignRules::default(),
            "pads": [pad, explicit, partial]
        }))
        .expect("thermal metadata fixture");
        let dsn = parse_dsn(
            "(pcb thermal (resolution um 1)
                (structure (layer F.Cu (type signal)) (layer B.Cu (type signal))
                    (boundary (path pcb 0 0 0 10000 0 10000 10000 0 10000 0 0))))",
        )
        .expect("thermal board");
        let board = BoardIR::from_dsn(&dsn, Some(&meta), None);
        assert_eq!(board.pad_thermals.len(), 2);
        assert_eq!(board.pad_thermal(&board.pads[0]), PadThermal::default());
        assert_eq!(board.pad_zone_connections[1], ZoneConnection::Thermal);
        assert_eq!(
            board.pad_thermal(&board.pads[1]),
            PadThermal {
                thermal_gap_nm: Some(150_000),
                thermal_bridge_width_nm: Some(210_000),
                thermal_spoke_angle_deg: Some(22.5),
            }
        );
        assert_eq!(
            board.pad_thermal(&board.pads[2]),
            PadThermal {
                thermal_spoke_angle_deg: Some(0.0),
                ..PadThermal::default()
            }
        );
        let mut encoded = serde_json::to_value(&board).expect("serialize board");
        let copy: BoardIR = serde_json::from_value(encoded.clone()).expect("read board");
        assert_eq!(copy.pad_thermals, board.pad_thermals);
        encoded
            .as_object_mut()
            .expect("board object")
            .remove("pad_thermals");
        let legacy: BoardIR = serde_json::from_value(encoded).expect("legacy board");
        assert_eq!(legacy.pad_thermal(&legacy.pads[1]), PadThermal::default());
    }
}
