use crate::impedance::TransmissionLineGeom;
use crate::ir::{BoardIR, NetId};
use crate::tuning::{via_z_mm, TuningProfile};
use serde::{Deserialize, Serialize};

const C_M_S: f64 = 299_792_458.0;
const FALLBACK_ER: f64 = 4.2;

#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct DelayTable {
    pub fs_per_mm: Vec<u32>,
    #[serde(default)]
    pub via_delay_fs_per_mm: u32,
    #[serde(default)]
    pub has_profile: bool,
}

fn fs_per_mm_from_ee(ee: f64) -> u32 {
    let ee = ee.max(1.0);
    (ee.sqrt() * 1e12 / C_M_S).round() as u32
}

fn microstrip_ee(er: f64) -> f64 {
    // Hammerstad-Jensen effective permittivity at representative w/h = 1.
    let u = 1.0f64;
    let a = 1.0
        + (1.0 / 49.0) * ((u.powi(4) + (u / 52.0).powi(2)) / (u.powi(4) + 0.432)).ln()
        + (1.0 / 18.7) * (1.0 + (u / 18.1).powi(3)).ln();
    let b = 0.564 * ((er - 0.9) / (er + 3.0)).powf(0.053);
    (er + 1.0) * 0.5 + (er - 1.0) * 0.5 * (1.0 + 10.0 / u).powf(-a * b)
}

fn ee_for_geom(geom: &TransmissionLineGeom) -> f64 {
    match *geom {
        TransmissionLineGeom::Stripline { er, .. } => er.max(1.0),
        TransmissionLineGeom::Microstrip { er, .. } => microstrip_ee(er.max(1.0)),
        TransmissionLineGeom::EmbeddedMicrostrip {
            er,
            h_nm,
            h_above_nm,
            ..
        } => {
            let er = er.max(1.0);
            let surf = microstrip_ee(er);
            let f = 1.0 - (-1.55 * (h_above_nm.max(0) as f64) / (h_nm.max(1) as f64)).exp();
            (surf + (er - surf) * f).clamp(surf, er)
        }
    }
}

impl DelayTable {
    pub fn from_board(board: &BoardIR) -> Self {
        let n = board.layers.len();
        let fs_per_mm = board
            .layers
            .iter()
            .enumerate()
            .map(|(idx, layer)| {
                let geom = if board.stackup.layers.is_empty() {
                    None
                } else {
                    board.stackup.copper_geometry(&layer.name, &[])
                };
                let ee = match &geom {
                    Some(g) => ee_for_geom(g),
                    None => {
                        let inner = idx > 0 && idx + 1 < n;
                        if inner {
                            FALLBACK_ER
                        } else {
                            microstrip_ee(FALLBACK_ER)
                        }
                    }
                };
                fs_per_mm_from_ee(ee)
            })
            .collect();
        Self {
            fs_per_mm,
            via_delay_fs_per_mm: 0,
            has_profile: false,
        }
    }

    pub fn from_board_with_profile(board: &BoardIR, profile: &TuningProfile) -> Self {
        let fs_per_mm = board
            .layers
            .iter()
            .map(|layer| {
                profile
                    .layer_entries
                    .iter()
                    .find(|e| e.signal_layer == layer.name)
                    .map_or(0, |e| e.delay_fs_per_mm)
            })
            .collect();
        Self {
            fs_per_mm,
            via_delay_fs_per_mm: profile.via_prop_delay_fs_per_mm,
            has_profile: true,
        }
    }

    pub fn for_net(board: &BoardIR, net_id: NetId) -> Self {
        let profile = (net_id > 0)
            .then(|| board.nets.get((net_id - 1) as usize))
            .flatten()
            .and_then(|net| board.netclasses.get(net.class_id))
            .and_then(|cls| board.tuning_profiles.profile_for_netclass(&cls.name));
        match profile {
            Some(p) => Self::from_board_with_profile(board, p),
            None => Self::from_board(board),
        }
    }

    pub fn segment_delay_ps(&self, layer: usize, len_nm: i64) -> f64 {
        if self.has_profile {
            let fs = self.fs_per_mm.get(layer).copied().unwrap_or(0) as f64;
            (len_nm as f64 / 1_000_000.0) * fs / 1000.0
        } else {
            self.length_nm_to_ps(layer, len_nm)
        }
    }

    pub fn via_delay_ps(&self, board: &BoardIR, top_layer: usize, bottom_layer: usize) -> f64 {
        (f64::from(self.via_delay_fs_per_mm) * via_z_mm(board, top_layer, bottom_layer)) / 1000.0
    }

    fn fs_at(&self, layer: usize) -> u32 {
        self.fs_per_mm
            .get(layer)
            .copied()
            .filter(|&v| v > 0)
            .unwrap_or_else(|| fs_per_mm_from_ee(FALLBACK_ER))
    }

    pub fn ps_to_nm(&self, layer: usize, ps: f64) -> i64 {
        if !ps.is_finite() || ps <= 0.0 {
            return 0;
        }
        let fs = self.fs_at(layer) as f64;
        ((ps * 1000.0) / fs * 1_000_000.0).round() as i64
    }

    pub fn length_nm_to_ps(&self, layer: usize, len_nm: i64) -> f64 {
        let fs = self.fs_at(layer) as f64;
        (len_nm as f64 / 1_000_000.0) * fs / 1000.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::impedance::StackupIR;
    use crate::ir::{DesignRules, LayerIR, NetClassIR, NetIR};
    use crate::tuning::{TuningLayerEntry, TuningProfile, TuningProfiles};
    use std::collections::BTreeMap;
    use std::collections::HashMap;

    fn board_with_stackup(stackup: StackupIR) -> BoardIR {
        let names = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"];
        BoardIR {
            pad_zone_connections: Vec::new(),
            pad_thermals: Default::default(),
            name: "t".into(),
            layers: names
                .iter()
                .enumerate()
                .map(|(i, n)| LayerIR {
                    index: i,
                    name: n.to_string(),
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
                name: "A".into(),
                class_id: 0,
                width_nm: 200_000,
                clearance_nm: 200_000,
                via_def_idx: 0,
                pad_ids: vec![],
            }],
            pads: Vec::new(),
            keepouts: Vec::new(),
            planes: Vec::new(),
            via_defs: Vec::new(),
            dominant_inner_plane_net: vec![None; 4],
            ref_pad_pair_clearance_nm: HashMap::new(),
            stackup,
            fixed_segments: Vec::new(),
            fixed_vias: Vec::new(),
            tuning_profiles: Default::default(),
        }
    }

    #[test]
    fn stripline_slower_than_microstrip_fr4() {
        let names = vec![
            "F.Cu".to_string(),
            "In1.Cu".into(),
            "In2.Cu".into(),
            "B.Cu".into(),
        ];
        let board = board_with_stackup(StackupIR::default_fr4(&names));
        let dt = DelayTable::from_board(&board);
        assert_eq!(dt.fs_per_mm.len(), 4);
        // Layer 1 (In1.Cu) has planes both sides -> stripline; 0 is microstrip.
        assert!(
            dt.fs_per_mm[1] > dt.fs_per_mm[0],
            "stripline {} should exceed microstrip {}",
            dt.fs_per_mm[1],
            dt.fs_per_mm[0]
        );
        assert!(dt.fs_per_mm[0] > 5_000 && dt.fs_per_mm[0] < 8_000);
    }

    #[test]
    fn fallback_er_when_stackup_missing() {
        let board = board_with_stackup(StackupIR {
            source: "none".into(),
            layers: Vec::new(),
        });
        let dt = DelayTable::from_board(&board);
        assert!(dt.fs_per_mm.iter().all(|&v| v > 0));
        assert!(dt.fs_per_mm[1] > dt.fs_per_mm[0]);
    }

    #[test]
    fn round_trip_ps_and_nm() {
        let names = vec![
            "F.Cu".to_string(),
            "In1.Cu".into(),
            "In2.Cu".into(),
            "B.Cu".into(),
        ];
        let board = board_with_stackup(StackupIR::default_fr4(&names));
        let dt = DelayTable::from_board(&board);
        for layer in 0..4 {
            let len_nm = 12_345_678i64;
            let ps = dt.length_nm_to_ps(layer, len_nm);
            let back = dt.ps_to_nm(layer, ps);
            assert!(
                (back - len_nm).abs() <= 1,
                "layer {layer}: {len_nm} -> {ps}ps -> {back}"
            );
            let nm = dt.ps_to_nm(layer, 12.0);
            let ps2 = dt.length_nm_to_ps(layer, nm);
            assert!(
                (ps2 - 12.0).abs() < 0.01,
                "layer {layer}: 12ps -> {nm}nm -> {ps2}ps"
            );
        }
        assert_eq!(dt.ps_to_nm(0, 0.0), 0);
        assert!(dt.ps_to_nm(99, 10.0) > 0);
    }

    #[test]
    fn t36_tuning_profile_delay_and_vias() {
        let names = vec![
            "F.Cu".to_string(),
            "In1.Cu".into(),
            "In2.Cu".into(),
            "B.Cu".into(),
        ];
        let mut board = board_with_stackup(StackupIR::default_fr4(&names));
        let profile = TuningProfile {
            profile_name: "P".into(),
            enable_time_domain_tuning: true,
            via_prop_delay_fs_per_mm: 7000,
            layer_entries: vec![
                TuningLayerEntry {
                    signal_layer: "F.Cu".into(),
                    delay_fs_per_mm: 6000,
                    width_nm: 107_200,
                    diff_pair_gap_nm: 0,
                },
                TuningLayerEntry {
                    signal_layer: "B.Cu".into(),
                    delay_fs_per_mm: 6000,
                    width_nm: 107_200,
                    diff_pair_gap_nm: 0,
                },
            ],
        };
        board.tuning_profiles = TuningProfiles {
            profiles: vec![profile.clone()],
            netclass_profiles: BTreeMap::from([("Default".to_string(), "P".to_string())]),
        };
        let dt = DelayTable::from_board_with_profile(&board, &profile);
        assert!(dt.has_profile);
        // 31.20 mm on F.Cu at 6000 fs/mm.
        let ps = dt.segment_delay_ps(0, 31_200_000);
        assert!((ps - 187.2).abs() < 1e-6, "{ps}");
        // Absent layer in an active profile means 0 ps (KiCad behaviour).
        assert_eq!(dt.segment_delay_ps(2, 31_200_000), 0.0);
        // Vias add delay.
        assert!(
            dt.via_delay_ps(&board, 0, 3) > 0.0,
            "{}",
            dt.via_delay_ps(&board, 0, 3)
        );
        let via_tp = board.tuning_profiles.via_delay_ps(&profile, &board, 0, 3);
        assert!(via_tp > 0.0);
        assert!((via_tp - dt.via_delay_ps(&board, 0, 3)).abs() < 1e-9);
        // for_net resolves through the netclass map.
        let by_net = DelayTable::for_net(&board, 1);
        assert!(by_net.has_profile);
        assert!((by_net.segment_delay_ps(0, 31_200_000) - 187.2).abs() < 1e-6);
        // Without a profile, from_board keeps fallback behaviour.
        let plain = DelayTable::from_board(&board_with_stackup(StackupIR {
            source: "none".into(),
            layers: Vec::new(),
        }));
        assert!(!plain.has_profile);
        assert!(plain.segment_delay_ps(2, 1_000_000) > 0.0);
        assert_eq!(plain.via_delay_ps(&board, 0, 3), 0.0);
    }
}
