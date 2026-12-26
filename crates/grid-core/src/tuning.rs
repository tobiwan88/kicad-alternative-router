use crate::impedance::StackupLayerKind;
use crate::ir::BoardIR;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct TuningLayerEntry {
    #[serde(default)]
    pub signal_layer: String,
    #[serde(default)]
    pub delay_fs_per_mm: u32,
    #[serde(default)]
    pub width_nm: i64,
    #[serde(default)]
    pub diff_pair_gap_nm: i64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct TuningProfile {
    #[serde(default)]
    pub profile_name: String,
    #[serde(default)]
    pub enable_time_domain_tuning: bool,
    #[serde(default)]
    pub via_prop_delay_fs_per_mm: u32,
    #[serde(default)]
    pub layer_entries: Vec<TuningLayerEntry>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct TuningProfiles {
    #[serde(default)]
    pub profiles: Vec<TuningProfile>,
    #[serde(default)]
    pub netclass_profiles: BTreeMap<String, String>,
}

/// Centre-to-centre z span (mm) between two board layers in the stackup.
pub fn via_z_mm(board: &BoardIR, top_layer: usize, bottom_layer: usize) -> f64 {
    let (Some(top), Some(bottom)) = (board.layers.get(top_layer), board.layers.get(bottom_layer))
    else {
        return 1.0;
    };
    let cu_index = |name: &str| {
        board
            .stackup
            .layers
            .iter()
            .position(|l| l.kind == StackupLayerKind::Copper && l.name == name)
    };
    let (Some(a), Some(b)) = (cu_index(&top.name), cu_index(&bottom.name)) else {
        return 1.0;
    };
    if a == b {
        return 0.0;
    }
    let (lo, hi) = (a.min(b), a.max(b));
    let between: i64 = board.stackup.layers[lo + 1..hi]
        .iter()
        .map(|l| l.thickness_nm.max(0))
        .sum();
    let ends = (board.stackup.layers[lo].thickness_nm.max(0)
        + board.stackup.layers[hi].thickness_nm.max(0)) as f64
        / 2.0;
    let z_nm = between as f64 + ends;
    if z_nm <= 0.0 {
        1.0
    } else {
        z_nm / 1_000_000.0
    }
}

impl TuningProfiles {
    pub fn profile_for_netclass(&self, class_name: &str) -> Option<&TuningProfile> {
        let name = self.netclass_profiles.get(class_name)?;
        self.profiles.iter().find(|p| &p.profile_name == name)
    }

    pub fn layer_delay_fs_per_mm(&self, profile: &TuningProfile, layer_name: &str) -> u32 {
        profile
            .layer_entries
            .iter()
            .find(|e| e.signal_layer == layer_name)
            .map_or(0, |e| e.delay_fs_per_mm)
    }

    pub fn via_delay_ps(
        &self,
        profile: &TuningProfile,
        board: &BoardIR,
        top_layer: usize,
        bottom_layer: usize,
    ) -> f64 {
        (f64::from(profile.via_prop_delay_fs_per_mm) * via_z_mm(board, top_layer, bottom_layer))
            / 1000.0
    }
}
