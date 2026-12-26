//! Declarative `constraints.v1` routing constraints: layer/plane roles, signal layer preferences,
//! impedance matching rules, differential pairs, length-match groups, and incremental mode.

use crate::impedance::{
    solve_diff_pair_nm, solve_single_ended_width_nm, ImpedanceSolution, StackupIR, StackupLayer,
};
use crate::ir::{BoardIR, NetId};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashSet};

pub const CONSTRAINTS_SCHEMA_VERSION: &str = "1.0";

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LayerRole {
    #[default]
    Signal,
    GroundPlane,
    PowerPlane,
    Mixed,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PreferredDir {
    #[default]
    Any,
    Horizontal,
    Vertical,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LayerRule {
    pub layer: String,
    #[serde(default)]
    pub role: LayerRole,
    #[serde(default)]
    pub strict: bool,
    #[serde(default)]
    pub ref_net: Option<String>,
    #[serde(default)]
    pub foreign_cost_mult: Option<u32>,
    #[serde(default)]
    pub preferred_dir: PreferredDir,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SignalLayerRule {
    /// Exact net name, glob with `*`, or `tag:<ground|power|clock|diff_pair|analog|signal>`.
    pub net_match: String,
    #[serde(default)]
    pub allowed_layers: Option<Vec<String>>,
    #[serde(default)]
    pub preferred_layers: Vec<String>,
    #[serde(default)]
    pub non_preferred_penalty: Option<u32>,
    /// Keep signal on layers immediately adjacent to a layer carrying this reference plane net (e.g. `"/GND"`).
    #[serde(default)]
    pub require_adjacent_ref_plane: Option<String>,
    #[serde(default)]
    pub max_vias: Option<usize>,
    #[serde(default)]
    pub width_um: Option<f64>,
    #[serde(default)]
    pub clearance_um: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ImpedanceKind {
    SingleEnded,
    Differential,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImpedanceRule {
    pub name: String,
    pub kind: ImpedanceKind,
    pub target_ohm: f64,
    #[serde(default)]
    pub nets: Vec<String>,
    #[serde(default)]
    pub net_match: Option<String>,
    #[serde(default)]
    pub preferred_layers: Vec<String>,
    #[serde(default)]
    pub ref_layer: Option<String>,
    #[serde(default)]
    pub preferred_gap_um: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DiffPairSpec {
    pub name: String,
    pub pos: String,
    pub neg: String,
    #[serde(default)]
    pub width_um: Option<f64>,
    #[serde(default)]
    pub gap_um: Option<f64>,
    #[serde(default)]
    pub max_skew_mm: Option<f64>,
    #[serde(default)]
    pub allowed_layers: Option<Vec<String>>,
    #[serde(default)]
    pub preferred_layers: Vec<String>,
    #[serde(default)]
    pub target_zdiff_ohm: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LengthMatchGroup {
    pub name: String,
    pub nets: Vec<String>,
    #[serde(default)]
    pub target_mm: Option<f64>,
    pub max_skew_mm: f64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum IncrementalMode {
    #[default]
    FullReroute,
    KeepLocked,
    KeepExisting,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RoutingConstraints {
    #[serde(default = "default_schema_version")]
    pub schema_version: String,
    #[serde(default)]
    pub incremental_mode: IncrementalMode,
    #[serde(default)]
    pub auto_diff_pairs: bool,
    #[serde(default)]
    pub stackup_override: Option<Vec<StackupLayer>>,
    #[serde(default)]
    pub layer_rules: Vec<LayerRule>,
    #[serde(default)]
    pub signal_rules: Vec<SignalLayerRule>,
    #[serde(default)]
    pub impedance_rules: Vec<ImpedanceRule>,
    #[serde(default)]
    pub diff_pairs: Vec<DiffPairSpec>,
    #[serde(default)]
    pub length_match_groups: Vec<LengthMatchGroup>,
}

fn default_schema_version() -> String {
    CONSTRAINTS_SCHEMA_VERSION.to_string()
}

impl Default for RoutingConstraints {
    fn default() -> Self {
        Self {
            schema_version: default_schema_version(),
            incremental_mode: IncrementalMode::FullReroute,
            auto_diff_pairs: false,
            stackup_override: None,
            layer_rules: Vec::new(),
            signal_rules: Vec::new(),
            impedance_rules: Vec::new(),
            diff_pairs: Vec::new(),
            length_match_groups: Vec::new(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct NetConstraint {
    pub allowed_layer_mask: u64,
    pub preferred_layer_mask: u64,
    pub non_preferred_penalty: u32,
    pub via_cost_override: Option<u32>,
    pub via_cost_mult: u32,
    pub max_vias: Option<usize>,
    pub width_nm_override: Option<i64>,
    pub clearance_nm_override: Option<i64>,
}

#[derive(Debug, Clone)]
pub struct CompiledDiffPair {
    pub name: String,
    pub pos_net: NetId,
    pub neg_net: NetId,
    pub width_nm: i64,
    pub gap_nm: i64,
    pub layer_gaps_nm: Vec<(usize, i64)>,
    pub max_skew_nm: i64,
    pub allowed_layer_mask: u64,
    pub preferred_layer_mask: u64,
}

impl CompiledDiffPair {
    pub fn gap_for_layer(&self, layer_idx: usize) -> i64 {
        self.layer_gaps_nm
            .iter()
            .find(|&&(l, _)| l == layer_idx)
            .map_or(self.gap_nm, |&(_, g)| g)
    }
}

#[derive(Debug, Clone)]
pub struct CompiledLengthGroup {
    pub name: String,
    pub net_ids: Vec<NetId>,
    pub target_nm: Option<i64>,
    pub max_skew_nm: i64,
}

#[derive(Debug, Clone, Default)]
pub struct CompiledConstraints {
    pub all_layers_mask: u64,
    pub strict_no_foreign: Vec<bool>,
    pub layer_foreign_mult: Vec<u32>,
    pub layer_ref_net: Vec<Option<NetId>>,
    pub layer_pref_dir: Vec<PreferredDir>,
    pub net_constraints: Vec<NetConstraint>, // indexed by `net_id - 1`
    pub diff_pairs: Vec<CompiledDiffPair>,
    pub length_groups: Vec<CompiledLengthGroup>,
    pub impedance_solutions: Vec<ImpedanceSolution>,
    pub via_forbidden: Vec<bool>,
    pub warnings: Vec<String>,
    pub active: bool,
}

impl CompiledConstraints {
    pub fn empty(board: &BoardIR) -> Self {
        let n_l = board.num_layers();
        let all_mask = if n_l >= 64 {
            u64::MAX
        } else {
            (1u64 << n_l) - 1
        };
        let nc = NetConstraint {
            allowed_layer_mask: all_mask,
            preferred_layer_mask: all_mask,
            non_preferred_penalty: 0,
            via_cost_override: None,
            via_cost_mult: 1,
            max_vias: None,
            width_nm_override: None,
            clearance_nm_override: None,
        };
        Self {
            all_layers_mask: all_mask,
            strict_no_foreign: vec![false; n_l],
            layer_foreign_mult: vec![1; n_l],
            layer_ref_net: vec![None; n_l],
            layer_pref_dir: vec![PreferredDir::Any; n_l],
            net_constraints: vec![nc; board.nets.len()],
            diff_pairs: Vec::new(),
            length_groups: Vec::new(),
            impedance_solutions: Vec::new(),
            via_forbidden: {
                let mut v = vec![false; board.nets.len()];
                for &nid in &board.rules.dru_disallowed_via_nets {
                    if nid > 0 && ((nid - 1) as usize) < v.len() {
                        v[(nid - 1) as usize] = true;
                    }
                }
                v
            },
            warnings: Vec::new(),
            active: false,
        }
    }

    #[inline]
    pub fn is_via_allowed(&self, net_id: NetId) -> bool {
        if net_id == 0 {
            return true;
        }
        self.via_forbidden
            .get((net_id - 1) as usize)
            .copied()
            .is_none_or(|f| !f)
    }

    #[inline]
    pub fn for_net(&self, net_id: NetId) -> Option<&NetConstraint> {
        if net_id == 0 {
            return None;
        }
        self.net_constraints.get((net_id - 1) as usize)
    }

    #[inline]
    pub fn is_layer_allowed(&self, net_id: NetId, layer_idx: usize) -> bool {
        if layer_idx >= self.strict_no_foreign.len() {
            return false;
        }
        if self.strict_no_foreign[layer_idx] {
            if let Some(ref_nid) = self.layer_ref_net[layer_idx] {
                if net_id != ref_nid {
                    return false;
                }
            } else {
                // Strict ground/power plane with no explicit ref_net: disallow ordinary routing.
                return false;
            }
        }
        if let Some(nc) = self.for_net(net_id) {
            if (nc.allowed_layer_mask & (1u64 << layer_idx)) == 0 {
                return false;
            }
        }
        true
    }
}

/// Coarse net classification tag matching `policy-api`'s naming conventions.
pub fn net_tag(name: &str) -> &'static str {
    let u = name.to_ascii_uppercase();
    if u == "GND"
        || u == "/GND"
        || u.ends_with("GND")
        || u.contains("AGND")
        || u.contains("DGND")
        || u.contains("PGND")
        || u == "VSS"
        || u == "/VSS"
    {
        return "ground";
    }
    if u.contains("3V3")
        || u.contains("5V")
        || u.contains("1V8")
        || u.contains("2V5")
        || u.contains("12V")
        || u.contains("VCC")
        || u.contains("VDD")
        || u.contains("VBAT")
        || u.contains("VSERVO")
        || u.contains("VBUS")
        || u.contains("V_EAR")
        || u.contains("CELL_NEG")
    {
        return "power";
    }
    if u.ends_with("_P")
        || u.ends_with("_N")
        || u.ends_with("D+")
        || u.ends_with("D-")
        || u.ends_with("_DP")
        || u.ends_with("_DM")
        || u.contains("USB_D")
        || u.contains("DIFF")
    {
        return "diff_pair";
    }
    if u.contains("CLK")
        || u.contains("SCK")
        || u.contains("SCLK")
        || u.contains("MCLK")
        || u.contains("SCL")
        || u.contains("XTAL")
        || u.contains("SWCLK")
    {
        return "clock";
    }
    if u.contains("ADC")
        || u.contains("AIN")
        || u.contains("SENS")
        || u.contains("VREF")
        || u.contains("ANALOG")
        || u.contains("ISNS")
    {
        return "analog";
    }
    "signal"
}

/// Match `net_name` against exact name, glob `*`, or `tag:<class>`.
pub fn matches_pattern(net_name: &str, pattern: &str) -> bool {
    if let Some(tag) = pattern.strip_prefix("tag:") {
        return net_tag(net_name).eq_ignore_ascii_case(tag.trim());
    }
    if !pattern.contains('*') {
        return net_name == pattern;
    }
    let parts: Vec<&str> = pattern.split('*').collect();
    let mut pos = 0usize;
    let starts_wild = pattern.starts_with('*');
    let ends_wild = pattern.ends_with('*');
    for (i, part) in parts.iter().enumerate() {
        if part.is_empty() {
            continue;
        }
        if i == 0 && !starts_wild {
            if !net_name.starts_with(part) {
                return false;
            }
            pos = part.len();
        } else if i + 1 == parts.len() && !ends_wild {
            if !net_name[pos..].ends_with(part) {
                return false;
            }
            return true;
        } else if let Some(found) = net_name[pos..].find(part) {
            pos += found + part.len();
        } else {
            return false;
        }
    }
    true
}

/// Detect standard differential pairs (`_P`/`_N`, `_DP`/`_DM`, `D+`/`D-`, `P`/`N` suffixes on >=2-pad nets).
pub fn detect_auto_diff_pairs(board: &BoardIR) -> Vec<DiffPairSpec> {
    let net_map: BTreeMap<&str, usize> = board
        .nets
        .iter()
        .map(|n| (n.name.as_str(), n.pad_ids.len()))
        .collect();
    let mut seen: HashSet<(String, String)> = HashSet::new();
    let mut out = Vec::new();
    let suffixes = [
        ("_P", "_N"),
        ("_DP", "_DN"),
        ("_DP", "_DM"),
        ("D+", "D-"),
        ("+", "-"),
        ("P", "N"),
    ];
    let power_stems = [
        "BAT", "VBAT", "VCC", "VDD", "VBUS", "VIN", "VOUT", "PWR", "GND", "3V3", "5V", "12V", "1V8",
    ];
    for n in &board.nets {
        if n.pad_ids.len() < 2 {
            continue;
        }
        for (sp, sn) in suffixes {
            if let Some(stem) = n.name.strip_suffix(sp) {
                if stem.is_empty() || stem == "/" {
                    continue;
                }
                let stem_clean = stem.trim_start_matches('/').to_ascii_uppercase();
                if power_stems.iter().any(|p| stem_clean == *p) {
                    continue;
                }
                // Single-char P/N match requires trailing digit or separator before it (e.g. L_P/L_N).
                if sp == "P"
                    && !stem
                        .chars()
                        .last()
                        .is_some_and(|c| c.is_ascii_digit() || c == '_')
                {
                    continue;
                }
                let mate = format!("{stem}{sn}");
                if let Some(&mcnt) = net_map.get(mate.as_str()) {
                    if mcnt >= 2 && seen.insert((n.name.clone(), mate.clone())) {
                        out.push(DiffPairSpec {
                            name: stem.trim_start_matches('/').to_string(),
                            pos: n.name.clone(),
                            neg: mate,
                            width_um: None,
                            gap_um: None,
                            max_skew_mm: Some(0.25),
                            allowed_layers: None,
                            preferred_layers: Vec::new(),
                            target_zdiff_ohm: None,
                        });
                        break;
                    }
                }
            }
        }
    }
    out
}

fn names_to_mask(names: &[String], board: &BoardIR) -> u64 {
    let mut mask = 0u64;
    for ln in names {
        if let Some(li) = board.layers.iter().position(|l| l.name == *ln) {
            mask |= 1u64 << li;
        }
    }
    mask
}

fn net_id_by_name(board: &BoardIR, name: &str) -> Option<NetId> {
    board.nets.iter().find(|n| n.name == name).map(|n| n.id)
}

/// Compile `RoutingConstraints` against `board` and its `stackup` (solving impedance rules).
pub fn compile_constraints(
    board: &BoardIR,
    stackup: &StackupIR,
    c: &RoutingConstraints,
) -> Result<CompiledConstraints, String> {
    if c.schema_version != CONSTRAINTS_SCHEMA_VERSION {
        return Err(format!(
            "unsupported constraints schema_version `{}` (expected `{CONSTRAINTS_SCHEMA_VERSION}`)",
            c.schema_version
        ));
    }

    let mut comp = CompiledConstraints::empty(board);
    comp.active = !c.layer_rules.is_empty()
        || !c.signal_rules.is_empty()
        || !c.impedance_rules.is_empty()
        || !c.diff_pairs.is_empty()
        || !c.length_match_groups.is_empty()
        || c.auto_diff_pairs
        || c.incremental_mode != IncrementalMode::FullReroute;

    // 1. Layer rules
    let mut plane_ref_layers: Vec<String> = Vec::new();
    for lr in &c.layer_rules {
        let Some(li) = board.layers.iter().position(|l| l.name == lr.layer) else {
            return Err(format!("unknown layer `{}` in layer_rules", lr.layer));
        };
        let ref_nid = if let Some(ref rn) = lr.ref_net {
            match net_id_by_name(board, rn) {
                Some(id) => Some(id),
                None => {
                    comp.warnings.push(format!(
                        "layer_rules `{}`: unknown ref_net `{rn}`",
                        lr.layer
                    ));
                    None
                }
            }
        } else if matches!(lr.role, LayerRole::GroundPlane) {
            // Auto-infer GND plane reference net so GND traces are not penalized as foreign on their own plane.
            board
                .dominant_inner_plane_net
                .get(li)
                .copied()
                .flatten()
                .or_else(|| net_id_by_name(board, "/GND"))
                .or_else(|| net_id_by_name(board, "GND"))
        } else {
            board.dominant_inner_plane_net.get(li).copied().flatten()
        };
        comp.layer_ref_net[li] = ref_nid;
        comp.layer_pref_dir[li] = lr.preferred_dir;
        match lr.role {
            LayerRole::GroundPlane | LayerRole::PowerPlane => {
                comp.strict_no_foreign[li] = lr.strict;
                comp.layer_foreign_mult[li] = lr.foreign_cost_mult.unwrap_or(10);
                plane_ref_layers.push(lr.layer.clone());
            }
            LayerRole::Mixed => {
                comp.strict_no_foreign[li] = false;
                comp.layer_foreign_mult[li] = lr.foreign_cost_mult.unwrap_or(4);
            }
            LayerRole::Signal => {
                comp.strict_no_foreign[li] = false;
                comp.layer_foreign_mult[li] = lr.foreign_cost_mult.unwrap_or(1);
            }
        }
    }
    // Fall back to board's detected power planes for impedance ref layers when none listed explicitly.
    if plane_ref_layers.is_empty() {
        for l in &board.layers {
            if l.is_power_plane {
                plane_ref_layers.push(l.name.clone());
            }
        }
    }

    // 2. Signal layer & width/clearance rules
    for sr in &c.signal_rules {
        let allowed_mask = if let Some(ref ls) = sr.allowed_layers {
            for ln in ls {
                if !board.layers.iter().any(|l| l.name == *ln) {
                    return Err(format!(
                        "unknown layer `{ln}` in signal_rules.allowed_layers for `{}`",
                        sr.net_match
                    ));
                }
            }
            let m = names_to_mask(ls, board);
            if m == 0 {
                return Err(format!(
                    "signal_rules.allowed_layers is empty for `{}`",
                    sr.net_match
                ));
            }
            Some(m)
        } else {
            None
        };
        for ln in &sr.preferred_layers {
            if !board.layers.iter().any(|l| l.name == *ln) {
                comp.warnings.push(format!(
                    "signal_rules `{}`: unknown preferred layer `{ln}`",
                    sr.net_match
                ));
            }
        }
        let pref_mask = if !sr.preferred_layers.is_empty() {
            names_to_mask(&sr.preferred_layers, board)
        } else {
            0
        };
        let adj_mask = if let Some(ref ref_name) = sr.require_adjacent_ref_plane {
            let ref_nid = net_id_by_name(board, ref_name);
            let mut m = 0u64;
            for l in 0..board.num_layers() {
                let is_ref_layer = (comp.layer_ref_net[l] == ref_nid && ref_nid.is_some())
                    || (ref_nid.is_some() && board.dominant_inner_plane_net[l] == ref_nid);
                if is_ref_layer {
                    if l > 0 {
                        m |= 1u64 << (l - 1);
                    }
                    if l + 1 < board.num_layers() {
                        m |= 1u64 << (l + 1);
                    }
                }
            }
            if m == 0 {
                return Err(format!(
                    "signal_rules `{}`: no copper layer adjacent to reference plane `{ref_name}`",
                    sr.net_match
                ));
            }
            Some(m)
        } else {
            None
        };

        let mut matched_any = false;
        for (idx, net) in board.nets.iter().enumerate() {
            if !matches_pattern(&net.name, &sr.net_match) {
                continue;
            }
            matched_any = true;
            let nc = &mut comp.net_constraints[idx];
            if let Some(am) = allowed_mask {
                nc.allowed_layer_mask &= am;
                if nc.allowed_layer_mask == 0 {
                    return Err(format!(
                        "net `{}` has empty allowed_layers intersection after signal_rules `{}`",
                        net.name, sr.net_match
                    ));
                }
            }
            if let Some(ad) = adj_mask {
                // Hard requirement: restrict allowed layers to those adjacent to the ref plane!
                nc.allowed_layer_mask &= ad;
                if nc.allowed_layer_mask == 0 {
                    return Err(format!(
                        "net `{}` has no allowed layer adjacent to reference plane required by `{}`",
                        net.name, sr.net_match
                    ));
                }
                let inter = nc.preferred_layer_mask & ad;
                if inter != 0 {
                    nc.preferred_layer_mask = inter;
                } else {
                    nc.preferred_layer_mask = ad;
                }
                nc.non_preferred_penalty = nc
                    .non_preferred_penalty
                    .max(sr.non_preferred_penalty.unwrap_or(28));
            }
            if pref_mask != 0 {
                // Intersect with existing preferred mask (so require_adjacent_ref_plane is preserved!).
                let inter = nc.preferred_layer_mask & pref_mask;
                nc.preferred_layer_mask = if inter != 0 { inter } else { pref_mask };
                nc.non_preferred_penalty = nc
                    .non_preferred_penalty
                    .max(sr.non_preferred_penalty.unwrap_or(24));
            }
            if let Some(mv) = sr.max_vias {
                nc.max_vias = Some(nc.max_vias.map_or(mv, |cur| cur.min(mv)));
                let mult = if mv == 0 {
                    10
                } else if mv <= 2 {
                    4
                } else {
                    2
                };
                nc.via_cost_mult = nc.via_cost_mult.max(mult);
            }
            if let Some(w_um) = sr.width_um {
                if w_um > 0.0 && w_um.is_finite() {
                    nc.width_nm_override = Some((w_um * 1000.0).round() as i64);
                }
            }
            if let Some(c_um) = sr.clearance_um {
                if c_um >= 0.0 && c_um.is_finite() {
                    nc.clearance_nm_override = Some((c_um * 1000.0).round() as i64);
                }
            }
        }
        if !matched_any {
            comp.warnings.push(format!(
                "signal_rules net_match `{}` matched 0 nets",
                sr.net_match
            ));
        }
    }

    // 3. Impedance rules
    if stackup.source == "default_fr4"
        && (!c.impedance_rules.is_empty()
            || c.diff_pairs.iter().any(|d| d.target_zdiff_ohm.is_some()))
    {
        comp.warnings.push(
            "impedance solved using default_fr4 fallback stackup (board has no parsed stackup)"
                .to_string(),
        );
    }
    let min_w = board.rules.min_track_width_nm.max(100_000);
    let min_gap = board.rules.min_clearance_nm.max(100_000);
    let mut solved_imp_by_net: BTreeMap<NetId, (i64, Option<i64>, u64)> = BTreeMap::new();

    for ir in &c.impedance_rules {
        let target_layer = ir
            .preferred_layers
            .first()
            .cloned()
            .unwrap_or_else(|| board.layers[0].name.clone());
        if !board.layers.iter().any(|l| l.name == target_layer) {
            return Err(format!(
                "impedance rule `{}` references unknown layer `{target_layer}`",
                ir.name
            ));
        }
        let refs: Vec<String> = if let Some(ref rl) = ir.ref_layer {
            if !board.layers.iter().any(|l| l.name == *rl) {
                return Err(format!(
                    "impedance rule `{}` references unknown ref_layer `{rl}`",
                    ir.name
                ));
            }
            vec![rl.clone()]
        } else {
            plane_ref_layers.clone()
        };
        let Some(geom) = stackup.copper_geometry(&target_layer, &refs) else {
            comp.warnings.push(format!(
                "impedance rule `{}`: could not resolve reference plane geometry for layer `{target_layer}`",
                ir.name
            ));
            continue;
        };
        let mut eff_min_gap = min_gap;
        if ir.kind == ImpedanceKind::Differential && ir.nets.len() >= 2 {
            if let (Some(pn), Some(nn)) = (
                net_id_by_name(board, &ir.nets[0]),
                net_id_by_name(board, &ir.nets[1]),
            ) {
                eff_min_gap = eff_min_gap.max(board.pair_clearance_nm(pn, nn));
            }
        }
        let mut sol = match ir.kind {
            ImpedanceKind::SingleEnded => solve_single_ended_width_nm(
                &ir.name,
                &target_layer,
                &geom,
                ir.target_ohm,
                min_w,
                1_500_000,
            ),
            ImpedanceKind::Differential => solve_diff_pair_nm(
                &ir.name,
                &target_layer,
                &geom,
                ir.target_ohm,
                ir.preferred_gap_um.map(|g| (g * 1000.0).round() as i64),
                min_w,
                eff_min_gap,
                1_000_000,
            ),
        };
        if sol.clamped {
            comp.warnings.push(format!(
                "impedance rule `{}` clamped to {} um (achieved {:.1} ohm vs target {:.1} ohm)",
                ir.name,
                sol.width_nm / 1000,
                sol.achieved_ohm,
                sol.target_ohm
            ));
        }
        let pref_mask = if !ir.preferred_layers.is_empty() {
            names_to_mask(&ir.preferred_layers, board)
        } else {
            names_to_mask(&[target_layer], board)
        };
        let mut matched_any = false;
        let mut covered_net_ids: Vec<NetId> = Vec::new();
        for net in &board.nets {
            let explicit = ir.nets.iter().any(|n| n == &net.name);
            let pat = ir
                .net_match
                .as_deref()
                .is_some_and(|p| matches_pattern(&net.name, p));
            if explicit || pat {
                matched_any = true;
                covered_net_ids.push(net.id);
                let nc = &mut comp.net_constraints[(net.id - 1) as usize];
                nc.width_nm_override = Some(sol.width_nm);
                if pref_mask != 0 {
                    let inter = nc.preferred_layer_mask & pref_mask;
                    nc.preferred_layer_mask = if inter != 0 { inter } else { pref_mask };
                    nc.non_preferred_penalty = nc.non_preferred_penalty.max(28);
                }
                solved_imp_by_net.insert(net.id, (sol.width_nm, sol.gap_nm, pref_mask));
            }
        }
        if !matched_any {
            comp.warnings
                .push(format!("impedance rule `{}` matched 0 nets", ir.name));
        } else if ir.kind == ImpedanceKind::Differential && !c.auto_diff_pairs {
            let covered = ir.nets.len() >= 2
                && c.diff_pairs.iter().any(|d| {
                    d.pos == ir.nets[0] && d.neg == ir.nets[1]
                        || d.pos == ir.nets[1] && d.neg == ir.nets[0]
                });
            if !covered {
                comp.warnings.push(format!(
                    "impedance rule `{}` is differential but has no matching diff_pairs entry; routing may not stay coupled",
                    ir.name
                ));
            }
        }
        covered_net_ids.sort_unstable();
        covered_net_ids.dedup();
        sol.net_ids = covered_net_ids;
        comp.impedance_solutions.push(sol);
    }

    // 4. Diff-pair specs (+ optional auto detection)
    let mut specs = c.diff_pairs.clone();
    if c.auto_diff_pairs {
        for auto in detect_auto_diff_pairs(board) {
            if !specs.iter().any(|s| s.pos == auto.pos && s.neg == auto.neg) {
                specs.push(auto);
            }
        }
    }
    for sp in specs {
        let (Some(pn), Some(nn)) = (
            net_id_by_name(board, &sp.pos),
            net_id_by_name(board, &sp.neg),
        ) else {
            comp.warnings.push(format!(
                "diff_pair `{}`: net `{}` or `{}` not found",
                sp.name, sp.pos, sp.neg
            ));
            continue;
        };
        let eff_pair_min_gap = min_gap.max(board.pair_clearance_nm(pn, nn));
        let mut width_nm = sp
            .width_um
            .map(|w| (w * 1000.0).round() as i64)
            .or_else(|| solved_imp_by_net.get(&pn).map(|v| v.0))
            .unwrap_or_else(|| board.net(pn).width_nm);
        let mut gap_nm = sp
            .gap_um
            .map(|g| (g * 1000.0).round() as i64)
            .or_else(|| solved_imp_by_net.get(&pn).and_then(|v| v.1))
            .unwrap_or_else(|| eff_pair_min_gap.max(150_000));
        let mut pref_mask = if !sp.preferred_layers.is_empty() {
            names_to_mask(&sp.preferred_layers, board)
        } else if let Some(&(_, _, pm)) = solved_imp_by_net.get(&pn) {
            pm
        } else {
            comp.all_layers_mask
        };
        if let Some(ref ls) = sp.allowed_layers {
            for ln in ls {
                if !board.layers.iter().any(|l| l.name == *ln) {
                    return Err(format!(
                        "diff_pair `{}` references unknown allowed layer `{ln}`",
                        sp.name
                    ));
                }
            }
        }
        if let Some(zdiff) = sp.target_zdiff_ohm {
            let layer_name = sp
                .preferred_layers
                .first()
                .cloned()
                .unwrap_or_else(|| board.layers[0].name.clone());
            if !board.layers.iter().any(|l| l.name == layer_name) {
                return Err(format!(
                    "diff_pair `{}` references unknown preferred layer `{layer_name}`",
                    sp.name
                ));
            }
            if let Some(geom) = stackup.copper_geometry(&layer_name, &plane_ref_layers) {
                let mut sol = solve_diff_pair_nm(
                    &sp.name,
                    &layer_name,
                    &geom,
                    zdiff,
                    Some(gap_nm),
                    min_w,
                    eff_pair_min_gap,
                    1_000_000,
                );
                width_nm = sol.width_nm;
                gap_nm = sol.gap_nm.unwrap_or(gap_nm);
                sol.net_ids = {
                    let mut ids = vec![pn, nn];
                    ids.sort_unstable();
                    ids.dedup();
                    ids
                };
                if pref_mask == comp.all_layers_mask {
                    let lm = names_to_mask(&[layer_name], board);
                    if lm != 0 {
                        pref_mask = lm;
                    }
                }
                comp.impedance_solutions.push(sol);
            }
        }
        let allowed_mask = sp
            .allowed_layers
            .as_deref()
            .map(|ls| names_to_mask(ls, board))
            .unwrap_or(comp.all_layers_mask);
        if allowed_mask == 0 {
            return Err(format!(
                "diff_pair `{}` resolved empty allowed_layers",
                sp.name
            ));
        }
        // Propagate solved width into net constraints for both legs.
        for nid in [pn, nn] {
            let nc = &mut comp.net_constraints[(nid - 1) as usize];
            nc.width_nm_override = Some(width_nm);
            nc.allowed_layer_mask &= allowed_mask;
            if nc.allowed_layer_mask == 0 {
                return Err(format!(
                    "diff_pair `{}` net `{}` has empty allowed_layers intersection",
                    sp.name,
                    board.net(nid).name
                ));
            }
        }
        comp.diff_pairs.push(CompiledDiffPair {
            name: sp.name,
            pos_net: pn,
            neg_net: nn,
            width_nm: width_nm.max(min_w),
            gap_nm: gap_nm.max(eff_pair_min_gap),
            layer_gaps_nm: Vec::new(),
            max_skew_nm: (sp.max_skew_mm.unwrap_or(0.25).max(0.001) * 1e6).round() as i64,
            allowed_layer_mask: allowed_mask,
            preferred_layer_mask: pref_mask,
        });
    }

    // 5. Length-match groups
    for lg in &c.length_match_groups {
        let mut net_ids = Vec::new();
        for nn in &lg.nets {
            if let Some(nid) = net_id_by_name(board, nn) {
                net_ids.push(nid);
            } else {
                comp.warnings
                    .push(format!("length_match `{}`: unknown net `{nn}`", lg.name));
            }
        }
        if net_ids.len() >= 2 || (net_ids.len() == 1 && lg.target_mm.is_some()) {
            comp.length_groups.push(CompiledLengthGroup {
                name: lg.name.clone(),
                net_ids,
                target_nm: lg.target_mm.map(|mm| (mm * 1e6).round() as i64),
                max_skew_nm: (lg.max_skew_mm.max(0.001) * 1e6).round() as i64,
            });
        }
    }

    // 6. DRU disallowed layers (native .kicad_dru `disallow track`).
    if !board.rules.dru_disallowed_layers.is_empty() {
        comp.active = true;
        for &(net_id, layer_idx) in &board.rules.dru_disallowed_layers {
            if net_id == 0 || layer_idx >= 64 {
                continue;
            }
            let idx = (net_id - 1) as usize;
            if idx >= comp.net_constraints.len() {
                comp.net_constraints.resize_with(idx + 1, || NetConstraint {
                    allowed_layer_mask: comp.all_layers_mask,
                    preferred_layer_mask: comp.all_layers_mask,
                    non_preferred_penalty: 0,
                    via_cost_override: None,
                    via_cost_mult: 1,
                    max_vias: None,
                    width_nm_override: None,
                    clearance_nm_override: None,
                });
            }
            comp.net_constraints[idx].allowed_layer_mask &= !(1u64 << layer_idx);
        }
    }

    if !board.rules.dru_disallowed_via_nets.is_empty() {
        comp.active = true;
        if comp.via_forbidden.len() < board.nets.len() {
            comp.via_forbidden.resize(board.nets.len(), false);
        }
        for &nid in &board.rules.dru_disallowed_via_nets {
            if nid > 0 {
                let idx = (nid - 1) as usize;
                if idx >= comp.via_forbidden.len() {
                    comp.via_forbidden.resize(idx + 1, false);
                }
                comp.via_forbidden[idx] = true;
            }
        }
    }

    Ok(comp)
}

fn escape_dq(s: &str) -> String {
    s.replace('\\', "\\\\").replace('"', "\\\"")
}

fn escape_sq(s: &str) -> String {
    s.replace('\\', "\\\\").replace('\'', "\\'")
}

/// Two-level escaping for a KiCad `(condition "...")` expression: the caller
/// first escapes net names for the inner single-quoted literal (`escape_sq`),
/// then the ENTIRE condition string is escaped here for the enclosing
/// S-expression double quotes (`\` -> `\\`, `"` -> `\"`).
fn escape_condition(condition: &str) -> String {
    escape_dq(condition)
}

fn format_mm(nm: i64) -> String {
    format!("{:.4}", nm as f64 / 1e6)
}

fn net_name_by_id(board: &BoardIR, net_id: NetId) -> Option<&str> {
    board
        .nets
        .iter()
        .find(|n| n.id == net_id)
        .map(|n| n.name.as_str())
}

/// Emit KiCad 10 compatible `(version 1)` `.kicad_dru` custom-rules text for the
/// compiled constraints: strict plane-layer exclusions, per-net width/clearance
/// overrides, and compiled differential-pair gap/width rules.
pub fn export_constraints_to_dru(board: &BoardIR, comp: &CompiledConstraints) -> String {
    let mut out = String::from("(version 1)\n");

    // Strict plane layers: no foreign tracks on the plane layer.
    for (l, strict) in comp.strict_no_foreign.iter().enumerate() {
        if !strict {
            continue;
        }
        let Some(layer) = board.layers.get(l) else {
            continue;
        };
        out.push_str(&format!(
            "\n(rule \"strict plane {}\"\n",
            escape_dq(&layer.name)
        ));
        out.push_str(&format!("    (layer \"{}\")\n", escape_dq(&layer.name)));
        if let Some(Some(ref_nid)) = comp.layer_ref_net.get(l) {
            if let Some(ref_name) = net_name_by_id(board, *ref_nid) {
                let condition = format!("A.NetName != '{}'", escape_sq(ref_name));
                out.push_str(&format!(
                    "    (condition \"{}\")\n",
                    escape_condition(&condition)
                ));
            }
        }
        out.push_str("    (constraint disallow track))\n");
    }

    // Per-net width / clearance overrides.
    for (idx, net) in board.nets.iter().enumerate() {
        let Some(nc) = comp.net_constraints.get(idx) else {
            continue;
        };
        if let Some(w) = nc.width_nm_override {
            out.push_str(&format!(
                "\n(rule \"track width {}\"\n",
                escape_dq(&net.name)
            ));
            let condition = format!("A.NetName == '{}'", escape_sq(&net.name));
            out.push_str(&format!(
                "    (condition \"{}\")\n",
                escape_condition(&condition)
            ));
            out.push_str(&format!(
                "    (constraint track_width (min {}mm)))\n",
                format_mm(w)
            ));
        }
        if let Some(c) = nc.clearance_nm_override {
            out.push_str(&format!("\n(rule \"clearance {}\"\n", escape_dq(&net.name)));
            let condition = format!("A.NetName == '{}'", escape_sq(&net.name));
            out.push_str(&format!(
                "    (condition \"{}\")\n",
                escape_condition(&condition)
            ));
            out.push_str(&format!(
                "    (constraint clearance (min {}mm)))\n",
                format_mm(c)
            ));
        }
    }

    // Compiled differential pairs.
    for dp in &comp.diff_pairs {
        let (Some(pos), Some(neg)) = (
            net_name_by_id(board, dp.pos_net),
            net_name_by_id(board, dp.neg_net),
        ) else {
            continue;
        };
        out.push_str(&format!("\n(rule \"diff pair {}\"\n", escape_dq(&dp.name)));
        let condition = format!(
            "A.NetName == '{}' || A.NetName == '{}'",
            escape_sq(pos),
            escape_sq(neg)
        );
        out.push_str(&format!(
            "    (condition \"{}\")\n",
            escape_condition(&condition)
        ));
        if dp.width_nm > 0 {
            out.push_str(&format!(
                "    (constraint diff_pair_gap (opt {}mm))\n",
                format_mm(dp.gap_nm)
            ));
            out.push_str(&format!(
                "    (constraint track_width (min {}mm)))\n",
                format_mm(dp.width_nm)
            ));
        } else {
            out.push_str(&format!(
                "    (constraint diff_pair_gap (opt {}mm)))\n",
                format_mm(dp.gap_nm)
            ));
        }
    }

    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use dsn_ses_io::parse_dsn;

    fn sample_4l_board() -> BoardIR {
        let dsn = r#"
        (pcb hs_test
          (resolution um 10)
          (structure
            (layer F.Cu (type signal))
            (layer In1.Cu (type signal))
            (layer In2.Cu (type signal))
            (layer B.Cu (type signal))
            (boundary (path pcb 0 0 0 30000 0 30000 -20000 0 -20000 0 0))
            (plane /GND (polygon In1.Cu 0 0 0 30000 0 30000 -20000 0 -20000))
            (rule (width 200) (clearance 150))
          )
          (library
            (image R (pin P1 1 0 0) (pin P1 2 1000 0))
            (padstack P1 (shape (circle F.Cu 500)))
          )
          (placement
            (component R (place R1 5000 -5000 front 0))
            (component R (place R2 20000 -5000 front 0))
          )
          (network
            (net /GND (pins R1-1))
            (net /SCL (pins R1-2 R2-2))
            (net /C1P (pins R2-1))
          )
        )
        "#;
        let parsed = parse_dsn(dsn).unwrap();
        BoardIR::from_dsn(&parsed, None, None)
    }

    #[test]
    fn compiles_layer_rules_glob_adjacent_ref_and_impedance() {
        let board = sample_4l_board();
        let stack = StackupIR::default_fr4(
            &board
                .layers
                .iter()
                .map(|l| l.name.clone())
                .collect::<Vec<_>>(),
        );
        let c = RoutingConstraints {
            layer_rules: vec![LayerRule {
                layer: "In1.Cu".into(),
                role: LayerRole::GroundPlane,
                strict: true,
                ref_net: Some("/GND".into()),
                foreign_cost_mult: Some(20),
                preferred_dir: PreferredDir::Any,
            }],
            signal_rules: vec![SignalLayerRule {
                net_match: "/SCL*".into(),
                allowed_layers: None,
                preferred_layers: Vec::new(),
                non_preferred_penalty: Some(30),
                require_adjacent_ref_plane: Some("/GND".into()),
                max_vias: Some(2),
                width_um: None,
                clearance_um: None,
            }],
            impedance_rules: vec![ImpedanceRule {
                name: "rf50".into(),
                kind: ImpedanceKind::SingleEnded,
                target_ohm: 50.0,
                nets: vec!["/SCL".into()],
                net_match: None,
                preferred_layers: vec!["F.Cu".into()],
                ref_layer: Some("In1.Cu".into()),
                preferred_gap_um: None,
            }],
            ..Default::default()
        };
        let json = serde_json::to_string(&c).unwrap();
        let roundtrip: RoutingConstraints = serde_json::from_str(&json).unwrap();
        let comp = compile_constraints(&board, &stack, &roundtrip).unwrap();
        assert!(comp.active);
        assert!(comp.strict_no_foreign[1]);
        let scl_id = board.nets.iter().find(|n| n.name == "/SCL").unwrap().id;
        assert!(!comp.is_layer_allowed(scl_id, 1));
        assert!(comp.is_layer_allowed(scl_id, 0));
        assert_eq!(
            comp.for_net(scl_id).unwrap().preferred_layer_mask,
            1u64 << 0
        );
        assert!(comp.for_net(scl_id).unwrap().width_nm_override.unwrap() >= 320_000);
        assert_eq!(comp.impedance_solutions.len(), 1);
        assert_eq!(comp.impedance_solutions[0].net_ids, vec![scl_id]);
        assert!(!comp.impedance_solutions[0].verified);
        assert_eq!(comp.impedance_solutions[0].status, "planned");
    }

    #[test]
    fn export_constraints_to_dru_emits_rules_and_escapes_names() {
        let mut board = sample_4l_board();
        let gnd_id = board.nets.iter().find(|n| n.name == "/GND").unwrap().id;
        let scl_idx = board.nets.iter().position(|n| n.name == "/SCL").unwrap();
        let scl_id = board.nets[scl_idx].id;
        let c1p_id = board.nets.iter().find(|n| n.name == "/C1P").unwrap().id;

        // Exercise the escapers: quote/backslash in layer and rule names,
        // single-quote/backslash in net names inside `(condition "...")`.
        board.layers[1].name = "In\"1.Cu\\x".to_string();
        board.nets.iter_mut().find(|n| n.id == gnd_id).unwrap().name = "/G'ND\\x".to_string();
        board.nets[scl_idx].name = "/S'CL\\x".to_string();

        let mut comp = CompiledConstraints::empty(&board);
        comp.strict_no_foreign[1] = true;
        comp.layer_ref_net[1] = Some(gnd_id);
        comp.net_constraints[scl_idx].width_nm_override = Some(250_000);
        comp.net_constraints[scl_idx].clearance_nm_override = Some(180_000);
        comp.diff_pairs.push(CompiledDiffPair {
            name: "dp\"tx\\rx".to_string(),
            pos_net: scl_id,
            neg_net: c1p_id,
            width_nm: 200_000,
            gap_nm: 150_000,
            layer_gaps_nm: Vec::new(),
            max_skew_nm: 250_000,
            allowed_layer_mask: comp.all_layers_mask,
            preferred_layer_mask: comp.all_layers_mask,
        });

        let dru = export_constraints_to_dru(&board, &comp);
        assert!(dru.starts_with("(version 1)"), "missing header:\n{dru}");
        assert!(dru.contains("disallow track"), "missing disallow:\n{dru}");
        assert!(dru.contains("track_width"), "missing track_width:\n{dru}");
        assert!(dru.contains("(min 0.2500mm)"), "bad width format:\n{dru}");
        assert!(dru.contains("clearance"), "missing clearance:\n{dru}");
        assert!(
            dru.contains("(min 0.1800mm)"),
            "bad clearance format:\n{dru}"
        );
        assert!(
            dru.contains("diff_pair_gap"),
            "missing diff_pair_gap:\n{dru}"
        );
        assert!(dru.contains("(opt 0.1500mm)"), "bad gap format:\n{dru}");
        // Two-level escaping: inner single-quoted literal (\ -> \\, ' -> \'),
        // then the whole condition escaped for the enclosing double quotes
        // (\ -> \\, " -> \"), so each inner backslash appears doubled again.
        assert!(
            dru.contains(r"A.NetName != '/G\\'ND\\\\x'"),
            "ref net not escaped:\n{dru}"
        );
        assert!(
            dru.contains(r"A.NetName == '/S\\'CL\\\\x'"),
            "net not escaped:\n{dru}"
        );
        assert!(
            dru.contains("(layer \"In\\\"1.Cu\\\\x\")"),
            "layer not escaped:\n{dru}"
        );
        assert!(
            dru.contains("diff pair dp\\\"tx\\\\rx"),
            "diff pair name not escaped:\n{dru}"
        );
    }

    #[test]
    fn export_dru_two_level_escapes_quote_and_backslash_in_net_name() {
        let mut board = sample_4l_board();
        let scl_idx = board.nets.iter().position(|n| n.name == "/SCL").unwrap();
        // Net name containing all of: single quote, double quote, backslash.
        board.nets[scl_idx].name = "/S'\"CL\\x".to_string();
        let mut comp = CompiledConstraints::empty(&board);
        comp.net_constraints[scl_idx].width_nm_override = Some(250_000);
        let dru = export_constraints_to_dru(&board, &comp);
        // Level 1 (single-quoted literal): ' -> \', \ -> \\, " untouched.
        // Level 2 (enclosing "..."): every \ doubled, " -> \".
        // Raw expected condition line (backslashes literal):
        assert!(
            dru.contains(r#"(condition "A.NetName == '/S\\'\"CL\\\\x'")"#),
            "net name with ', \" and \\ not two-level escaped:\n{dru}"
        );
    }

    #[test]
    fn dru_disallowed_layers_compiled_by_apply_constraints() {
        let mut board = sample_4l_board();
        let dram_id = board.nets.iter().find(|n| n.name == "/SCL").unwrap().id;
        let in1 = board
            .layers
            .iter()
            .position(|l| l.name == "In1.Cu")
            .unwrap();
        // Name the layer In6.Cu semantics aside: use the In1 slot as the disallowed layer.
        board.rules.dru_disallowed_layers = vec![(dram_id, in1)];
        let comp = board
            .apply_constraints(&RoutingConstraints::default())
            .unwrap();
        assert!(comp.active);
        assert!(!comp.is_layer_allowed(dram_id, in1));
        assert!(comp.is_layer_allowed(dram_id, 0));
    }
}
