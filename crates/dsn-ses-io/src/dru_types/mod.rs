mod apply;
mod hole;
mod parse;

pub(crate) use apply::{apply_global_clearance, apply_type_constraint, TypeRulePriorities};
pub(crate) use parse::parse_same_ref_cond;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct DruTypeRules {
    // Clearance leaves (6)
    #[serde(default)]
    pub pad_to_track_clearance_nm: Option<i64>,
    #[serde(default)]
    pub track_to_track_clearance_nm: Option<i64>,
    #[serde(default)]
    pub via_to_track_clearance_nm: Option<i64>,
    #[serde(default)]
    pub pad_to_via_clearance_nm: Option<i64>,
    #[serde(default)]
    pub via_to_via_clearance_nm: Option<i64>,
    #[serde(default)]
    pub zone_clearance_nm: Option<i64>,
    // Hole clearance leaves (14)
    #[serde(default)]
    pub pth_track_inner_nm: Option<i64>,
    #[serde(default)]
    pub pth_track_outer_nm: Option<i64>,
    #[serde(default)]
    pub pth_via_inner_nm: Option<i64>,
    #[serde(default)]
    pub pth_via_outer_nm: Option<i64>,
    #[serde(default)]
    pub npth_track_inner_nm: Option<i64>,
    #[serde(default)]
    pub npth_track_outer_nm: Option<i64>,
    #[serde(default)]
    pub npth_via_inner_nm: Option<i64>,
    #[serde(default)]
    pub npth_via_outer_nm: Option<i64>,
    #[serde(default)]
    pub via_track_inner_nm: Option<i64>,
    #[serde(default)]
    pub via_track_outer_nm: Option<i64>,
    #[serde(default)]
    pub via_pad_inner_nm: Option<i64>,
    #[serde(default)]
    pub via_pad_outer_nm: Option<i64>,
    #[serde(default)]
    pub via_via_inner_nm: Option<i64>,
    #[serde(default)]
    pub via_via_outer_nm: Option<i64>,
    // Edge clearance leaves (3)
    #[serde(default)]
    pub track_edge_clearance_nm: Option<i64>,
    #[serde(default)]
    pub via_edge_clearance_nm: Option<i64>,
    #[serde(default)]
    pub zone_edge_clearance_nm: Option<i64>,
    // Hole-to-hole leaves (5)
    #[serde(default)]
    pub via_same_net_hole_to_hole_nm: Option<i64>,
    #[serde(default)]
    pub via_diff_net_hole_to_hole_nm: Option<i64>,
    #[serde(default)]
    pub via_pth_same_net_hole_to_hole_nm: Option<i64>,
    #[serde(default)]
    pub via_pth_diff_net_hole_to_hole_nm: Option<i64>,
    #[serde(default)]
    pub via_npth_hole_to_hole_nm: Option<i64>,
    // Track/via minimums (3)
    #[serde(default)]
    pub min_track_width_nm: Option<i64>,
    #[serde(default)]
    pub min_via_diameter_nm: Option<i64>,
    #[serde(default)]
    pub min_via_drill_nm: Option<i64>,
}

#[cfg(test)]
mod tests;
