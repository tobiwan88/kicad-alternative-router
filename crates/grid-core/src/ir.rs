use crate::constraints::{compile_constraints, CompiledConstraints, RoutingConstraints};
use crate::geom::{point_in_polygon, point_in_polygon_with_holes, polygon_bbox};
use crate::impedance::{StackupIR, StackupLayer};
use crate::tuning::{TuningProfile, TuningProfiles};
use crate::PadThermal;
use dsn_ses_io::dru::DruRules;
use dsn_ses_io::dsn::{transform_image_point, DsnDesign, DsnShapeGeom, DsnViaDef};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap};

pub type NetId = u32; // 0 = no-net / obstacle

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DesignRules {
    pub default_track_width_nm: i64,
    pub min_track_width_nm: i64,
    pub min_clearance_nm: i64,
    pub min_copper_edge_clearance_nm: i64,
    pub min_hole_clearance_nm: i64,
    pub inner_pth_hole_clearance_nm: i64,
    pub min_hole_to_hole_nm: i64,
    pub min_via_diameter_nm: i64,
    pub min_via_drill_nm: i64,
    #[serde(default)]
    pub min_via_annular_width_nm: i64,
    #[serde(default)]
    pub class_pair_clearances: HashMap<(usize, usize), i64>,
    #[serde(default)]
    pub net_hole_clearances: HashMap<NetId, i64>,
    #[serde(default)]
    pub dru_disallowed_layers: Vec<(NetId, usize)>,
    #[serde(default)]
    pub dru_disallowed_via_nets: Vec<NetId>,
    #[serde(default)]
    pub type_rules: crate::type_rules::TypeRules,
}

impl Default for DesignRules {
    fn default() -> Self {
        Self {
            default_track_width_nm: 200_000,
            min_track_width_nm: 150_000,
            min_clearance_nm: 200_000,
            min_copper_edge_clearance_nm: 300_000,
            min_hole_clearance_nm: 250_000,
            inner_pth_hole_clearance_nm: 250_000,
            min_hole_to_hole_nm: 300_000,
            min_via_diameter_nm: 500_000,
            min_via_drill_nm: 300_000,
            min_via_annular_width_nm: 0,
            class_pair_clearances: HashMap::new(),
            net_hole_clearances: HashMap::new(),
            dru_disallowed_layers: Vec::new(),
            dru_disallowed_via_nets: Vec::new(),
            type_rules: crate::type_rules::TypeRules::default(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum PadShape {
    Circle,
    Obb,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PadIR {
    pub id: usize,
    pub reference: String,
    pub pad_num: String,
    pub net_id: NetId,
    pub x_nm: i64,
    pub y_nm: i64,
    /// Bitmask of copper layers occupied by this pad (bit `l` = layer `l`).
    pub layer_mask: u64,
    pub shape: PadShape,
    /// Half-width in local frame (for Circle: radius).
    pub hx_nm: i64,
    /// Half-height in local frame (for Circle: radius).
    pub hy_nm: i64,
    pub corner_r_nm: i64,
    pub angle_deg: f64,
    pub is_through_hole: bool,
    #[serde(default)]
    pub is_npth: bool,
    pub drill_nm: i64,
    #[serde(default)]
    pub local_clearance_nm: i64,
    /// Conservative bounding radius around `(x_nm, y_nm)` for fast spatial culling.
    pub bound_r_nm: i64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NetIR {
    pub id: NetId,
    pub name: String,
    pub class_id: usize,
    pub width_nm: i64,
    pub clearance_nm: i64,
    pub via_def_idx: usize,
    pub pad_ids: Vec<usize>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NetClassIR {
    pub id: usize,
    pub name: String,
    pub width_nm: i64,
    pub clearance_nm: i64,
    pub via_def_idx: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct KeepoutIR {
    pub layer_mask: u64,
    pub block_tracks: bool,
    pub block_vias: bool,
    pub polygon_nm: Vec<(i64, i64)>,
    #[serde(default)]
    pub holes_nm: Vec<Vec<(i64, i64)>>,
    pub circle: Option<(i64, i64, i64)>, // (cx, cy, radius)
    pub bbox_nm: (i64, i64, i64, i64),
    /// True only for interior board cutouts (Edge.Cuts holes): copper/vias
    /// must additionally keep `min_copper_edge_clearance_nm` from the edge.
    #[serde(default)]
    pub is_board_cutout: bool,
    #[serde(default)]
    pub clearance_nm: i64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ZoneConnection {
    #[default]
    Inherited,
    None,
    Thermal,
    Solid,
    ThtThermal,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PlaneIR {
    pub id: usize,
    pub net_id: NetId,
    pub layer_idx: usize,
    pub polygon_nm: Vec<(i64, i64)>,
    pub bbox_nm: (i64, i64, i64, i64),
    pub area_nm2: f64,
    pub clearance_nm: i64,
    /// True if this is an inner copper layer (`0 < layer_idx < num_layers - 1`).
    pub is_inner: bool,
    #[serde(default)]
    pub thermal_gap_nm: i64,
    #[serde(default)]
    pub thermal_bridge_width_nm: i64,
    #[serde(default)]
    pub min_thickness_nm: i64,
    #[serde(default)]
    pub priority: i32,
    #[serde(default)]
    pub thermal_min_spokes: u8,
    #[serde(default)]
    pub pad_connection: ZoneConnection,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LayerIR {
    pub index: usize,
    pub name: String,
    pub is_power_plane: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SegmentIR {
    pub net_id: NetId,
    pub layer_idx: usize,
    pub width_nm: i64,
    pub ax_nm: i64,
    pub ay_nm: i64,
    pub bx_nm: i64,
    pub by_nm: i64,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ViaIR {
    pub net_id: NetId,
    pub x_nm: i64,
    pub y_nm: i64,
    pub diameter_nm: i64,
    pub drill_nm: i64,
    pub via_def_idx: usize,
    #[serde(default)]
    pub top_layer: usize,
    #[serde(default = "default_via_bottom_layer")]
    pub bottom_layer: usize,
}

fn default_via_bottom_layer() -> usize {
    63
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BoardIR {
    pub name: String,
    pub layers: Vec<LayerIR>,
    pub outline_nm: Vec<(i64, i64)>,
    pub bbox_nm: (i64, i64, i64, i64),
    pub rules: DesignRules,
    pub netclasses: Vec<NetClassIR>,
    pub nets: Vec<NetIR>, // indexed by `net_id - 1`
    pub pads: Vec<PadIR>,
    pub keepouts: Vec<KeepoutIR>,
    pub planes: Vec<PlaneIR>,
    pub via_defs: Vec<DsnViaDef>,
    /// Pre-calculated solid inner plane owner net per layer if a single plane dominates the layer.
    pub dominant_inner_plane_net: Vec<Option<NetId>>,
    /// Map `(reference, pad_num)` or `reference` -> custom pad-pair clearance override from `.kicad_dru`.
    pub ref_pad_pair_clearance_nm: HashMap<String, i64>,
    /// Physical or fallback FR4 dielectric/copper stackup for analytical impedance solving.
    pub stackup: StackupIR,
    /// Pre-existing fixed copper preserved in incremental / keep-locked routing modes.
    pub fixed_segments: Vec<SegmentIR>,
    pub fixed_vias: Vec<ViaIR>,
    #[serde(default)]
    pub tuning_profiles: TuningProfiles,
    #[serde(default)]
    pub pad_zone_connections: Vec<ZoneConnection>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub pad_thermals: BTreeMap<usize, PadThermal>,
}

// Optional KiCad `board_meta.json` deserialization structs.
#[derive(Debug, Deserialize)]
pub struct BoardMetaJson {
    pub cu_layers: Vec<String>,
    pub rules: MetaRulesJson,
    pub pads: Vec<MetaPadJson>,
    #[serde(default)]
    pub zones: Vec<MetaZoneJson>,
    #[serde(default)]
    pub stackup: Vec<StackupLayer>,
    #[serde(default)]
    pub fixed_tracks: Vec<MetaTrackJson>,
    #[serde(default)]
    pub fixed_vias: Vec<MetaViaJson>,
    #[serde(default)]
    pub holes_nm: Vec<Vec<[i64; 2]>>,
    #[serde(default)]
    pub tuning_profiles: Vec<TuningProfile>,
    #[serde(default)]
    pub netclass_tuning_profiles: BTreeMap<String, String>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct MetaTrackJson {
    pub net_name: String,
    pub layer: String,
    pub width_nm: i64,
    pub ax_nm: i64,
    pub ay_nm: i64,
    pub bx_nm: i64,
    pub by_nm: i64,
    #[serde(default)]
    pub locked: bool,
}

#[derive(Debug, Clone, Deserialize)]
pub struct MetaViaJson {
    pub net_name: String,
    pub x_nm: i64,
    pub y_nm: i64,
    pub diameter_nm: i64,
    pub drill_nm: i64,
    #[serde(default)]
    pub top_layer: Option<String>,
    #[serde(default)]
    pub bottom_layer: Option<String>,
    #[serde(default)]
    pub locked: bool,
}

#[derive(Debug, Deserialize)]
pub struct MetaRulesJson {
    pub min_track_width_nm: i64,
    pub min_clearance_nm: i64,
    pub min_copper_edge_clearance_nm: i64,
    pub min_hole_clearance_nm: i64,
    pub min_hole_to_hole_nm: i64,
    pub min_via_diameter_nm: i64,
    pub min_via_drill_nm: i64,
    #[serde(default)]
    pub min_via_annular_width_nm: i64,
}

#[derive(Debug, Deserialize)]
pub struct MetaPadJson {
    #[serde(rename = "ref")]
    pub reference: String,
    pub pad_num: String,
    pub net_name: String,
    pub x_nm: i64,
    pub y_nm: i64,
    pub layer_names: Vec<String>,
    pub shape: String,
    pub sx_nm: i64,
    pub sy_nm: i64,
    pub angle_deg: f64,
    pub drill_nm: i64,
    pub is_through_hole: bool,
    #[serde(default)]
    pub is_npth: Option<bool>,
    #[serde(default)]
    pub roundrect_radius_nm: i64,
    #[serde(default)]
    pub local_clearance_nm: i64,
    #[serde(default)]
    pub zone_connection: ZoneConnection,
    #[serde(flatten)]
    pub thermal: PadThermal,
}

#[derive(Debug, Deserialize)]
pub struct MetaZoneJson {
    pub net_name: String,
    pub layer: String,
    pub is_keepout: bool,
    #[serde(default)]
    pub do_not_allow_tracks: bool,
    #[serde(default)]
    pub do_not_allow_vias: bool,
    #[serde(default)]
    pub clearance_nm: i64,
    #[serde(default)]
    pub outline_nm: Vec<[i64; 2]>,
    #[serde(default)]
    pub holes_nm: Vec<Vec<[i64; 2]>>,
    #[serde(default)]
    pub thermal_gap_nm: i64,
    #[serde(default)]
    pub thermal_bridge_width_nm: i64,
    #[serde(default)]
    pub min_thickness_nm: i64,
    #[serde(default)]
    pub priority: i32,
    #[serde(default)]
    pub thermal_min_spokes: u8,
    #[serde(default)]
    pub pad_connection: ZoneConnection,
}

/// Extract corner radius (nm) from KiCad DSN padstack names like
/// `RoundRect[T]Pad_600x400_100_um` or `RoundRectPad_1000x1000_250_um`.
fn parse_roundrect_radius_nm(name: &str) -> Option<i64> {
    let lower = name.to_ascii_lowercase();
    if !lower.contains("roundrect") || !lower.contains("_um") {
        return None;
    }
    let trimmed = lower.split("_um").next()?;
    let r_str = trimmed.rsplit('_').next()?;
    let r_um: f64 = r_str.parse().ok()?;
    if r_um > 0.0 && r_um.is_finite() {
        Some((r_um * 1000.0).round() as i64)
    } else {
        None
    }
}

fn shoelace_area(poly: &[(i64, i64)]) -> f64 {
    let n = poly.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0f64;
    for i in 0..n {
        let (x0, y0) = (poly[i].0 as f64, poly[i].1 as f64);
        let (x1, y1) = (poly[(i + 1) % n].0 as f64, poly[(i + 1) % n].1 as f64);
        sum += x0 * y1 - x1 * y0;
    }
    (sum * 0.5).abs()
}

pub fn glob_matches_net(name: &str, pattern: &str) -> bool {
    let n: Vec<char> = name.chars().collect();
    let p: Vec<char> = pattern.chars().collect();
    let mut dp = vec![vec![false; n.len() + 1]; p.len() + 1];
    dp[0][0] = true;
    for i in 1..=p.len() {
        if p[i - 1] == '*' {
            dp[i][0] = dp[i - 1][0];
        }
    }
    for i in 1..=p.len() {
        for j in 1..=n.len() {
            dp[i][j] = match p[i - 1] {
                '*' => dp[i - 1][j] || dp[i][j - 1],
                '?' => dp[i - 1][j - 1],
                c => {
                    dp[i - 1][j - 1]
                        && c.eq_ignore_ascii_case(&n[j - 1])
                        && (c.is_ascii() == n[j - 1].is_ascii() || c == n[j - 1])
                }
            };
        }
    }
    dp[p.len()][n.len()]
}

pub fn dsn_class_matches_dru(dsn_name: &str, dru_cls: &str) -> bool {
    fn canon(s: &str) -> String {
        let t = s.trim().to_ascii_lowercase();
        if t == "kicad_default" {
            "default".to_string()
        } else {
            t
        }
    }
    let want = canon(dru_cls.trim());
    dsn_name.split(',').any(|tok| canon(tok) == want)
}

fn fmt_um(nm: i64) -> String {
    if nm % 1000 == 0 {
        format!("{}", nm / 1000)
    } else {
        let s = format!("{:.3}", nm as f64 / 1000.0);
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    }
}

impl BoardIR {
    pub fn from_dsn(dsn: &DsnDesign, meta: Option<&BoardMetaJson>, dru: Option<&DruRules>) -> Self {
        Self::from_dsn_with_wiring(dsn, meta, dru, false)
    }

    pub fn from_dsn_with_wiring(
        dsn: &DsnDesign,
        meta: Option<&BoardMetaJson>,
        dru: Option<&DruRules>,
        keep_wiring: bool,
    ) -> Self {
        let layer_names: Vec<String> = if let Some(m) = meta {
            if !m.cu_layers.is_empty() {
                m.cu_layers.clone()
            } else {
                dsn.layers.iter().map(|l| l.name.clone()).collect()
            }
        } else {
            dsn.layers.iter().map(|l| l.name.clone()).collect()
        };
        let layer_idx_map: HashMap<&str, usize> = layer_names
            .iter()
            .enumerate()
            .map(|(i, s)| (s.as_str(), i))
            .collect();
        let num_layers = layer_names.len().max(2);
        let all_layers_mask = if num_layers >= 64 {
            u64::MAX
        } else {
            (1u64 << num_layers) - 1
        };

        // Design rules (merge DSN + KiCad meta + DRU)
        let mut rules = DesignRules {
            default_track_width_nm: dsn.rules.width_nm.max(100_000),
            min_track_width_nm: dsn.rules.width_nm.max(100_000),
            min_clearance_nm: dsn.rules.clearance_nm.max(100_000),
            ..Default::default()
        };
        if let Some(m) = meta {
            let r = &m.rules;
            if r.min_track_width_nm > 0 {
                rules.min_track_width_nm = r.min_track_width_nm;
            }
            if r.min_clearance_nm > 0 {
                rules.min_clearance_nm = r.min_clearance_nm;
            }
            if r.min_copper_edge_clearance_nm > 0 {
                rules.min_copper_edge_clearance_nm = r.min_copper_edge_clearance_nm;
            }
            if r.min_hole_clearance_nm > 0 {
                rules.min_hole_clearance_nm = r.min_hole_clearance_nm;
                rules.inner_pth_hole_clearance_nm = r.min_hole_clearance_nm;
            }
            if r.min_hole_to_hole_nm > 0 {
                rules.min_hole_to_hole_nm = r.min_hole_to_hole_nm;
            }
            if r.min_via_diameter_nm > 0 {
                rules.min_via_diameter_nm = r.min_via_diameter_nm;
            }
            if r.min_via_drill_nm > 0 {
                rules.min_via_drill_nm = r.min_via_drill_nm;
            }
            if r.min_via_annular_width_nm > 0 {
                rules.min_via_annular_width_nm = r.min_via_annular_width_nm;
            }
        }
        let mut ref_pad_pair_clearance_nm = HashMap::new();
        if let Some(d) = dru {
            let dt = &d.type_rules;
            if let Some(h) = d.inner_pth_hole_clearance_nm {
                if dt.pth_track_inner_nm.is_none() && dt.pth_via_inner_nm.is_none() {
                    rules.inner_pth_hole_clearance_nm = rules.inner_pth_hole_clearance_nm.max(h);
                }
            }
            if let Some(c) = d.global_min_clearance_nm {
                let any_lower_leaf = [
                    dt.pad_to_track_clearance_nm,
                    dt.track_to_track_clearance_nm,
                    dt.via_to_track_clearance_nm,
                    dt.pad_to_via_clearance_nm,
                    dt.via_to_via_clearance_nm,
                    dt.zone_clearance_nm,
                ]
                .into_iter()
                .flatten()
                .any(|v| v < c);
                if !any_lower_leaf {
                    rules.min_clearance_nm = rules.min_clearance_nm.max(c);
                }
            }
            if let Some(a) = d.min_annular_width_nm {
                rules.min_via_annular_width_nm = rules.min_via_annular_width_nm.max(a);
            }
            if let Some(w) = dt.min_track_width_nm {
                rules.min_track_width_nm = rules.min_track_width_nm.max(w);
                rules.default_track_width_nm = rules.default_track_width_nm.max(w);
            }
            if let Some(vd) = dt.min_via_diameter_nm {
                rules.min_via_diameter_nm = rules.min_via_diameter_nm.max(vd);
            }
            if let Some(vdr) = dt.min_via_drill_nm {
                rules.min_via_drill_nm = rules.min_via_drill_nm.max(vdr);
            }
            rules.type_rules.merge_from_dru(dt);
            for ov in &d.pad_pair_overrides {
                ref_pad_pair_clearance_nm.insert(ov.reference.clone(), ov.min_clearance_nm);
            }
        }

        // Via definitions
        let mut via_defs = dsn.via_defs.clone();
        if via_defs.is_empty() {
            via_defs.push(DsnViaDef {
                name: format!(
                    "Via[0-{}]_{}:{}_um",
                    num_layers - 1,
                    rules.min_via_diameter_nm / 1000,
                    rules.min_via_drill_nm / 1000
                ),
                diameter_nm: rules.min_via_diameter_nm.max(500_000),
                drill_nm: rules.min_via_drill_nm.max(300_000),
                layers: layer_names.clone(),
            });
        }
        let orig_via_names: Vec<String> = via_defs.iter().map(|v| v.name.clone()).collect();
        {
            let min_drill = rules.min_via_drill_nm;
            for vd in via_defs.iter_mut() {
                let clamped_drill = if min_drill > 0 {
                    vd.drill_nm.max(min_drill)
                } else {
                    vd.drill_nm
                };
                let req_dia = rules.min_via_diameter_nm.max(
                    if rules.min_via_annular_width_nm > 0 && clamped_drill > 0 {
                        clamped_drill + 2 * rules.min_via_annular_width_nm
                    } else {
                        0
                    },
                );
                let clamped_dia = if req_dia > 0 {
                    vd.diameter_nm.max(req_dia)
                } else {
                    vd.diameter_nm
                };
                if clamped_drill != vd.drill_nm || clamped_dia != vd.diameter_nm {
                    vd.drill_nm = clamped_drill;
                    vd.diameter_nm = clamped_dia;
                    let span = vd
                        .name
                        .split('[')
                        .nth(1)
                        .and_then(|s| s.split(']').next())
                        .map(|s| s.to_string())
                        .unwrap_or_else(|| format!("0-{}", num_layers.saturating_sub(1)));
                    vd.name = format!(
                        "Via[{span}]_{}:{}_um",
                        fmt_um(vd.diameter_nm),
                        fmt_um(vd.drill_nm)
                    );
                }
            }
        }
        let mut via_name_to_idx: HashMap<String, usize> = HashMap::new();
        for (i, v) in via_defs.iter().enumerate() {
            via_name_to_idx.insert(v.name.clone(), i);
            via_name_to_idx.insert(orig_via_names[i].clone(), i);
        }
        let via_name_to_idx_owned = via_name_to_idx;
        let via_name_to_idx = &via_name_to_idx_owned;

        // Netclasses
        let mut netclasses = Vec::new();
        let mut net_to_class: HashMap<String, usize> = HashMap::new();
        for (cid, nc) in dsn.netclasses.iter().enumerate() {
            let vidx = nc
                .use_vias
                .first()
                .and_then(|vn| via_name_to_idx.get(vn.as_str()).copied())
                .unwrap_or(0);
            let width_nm = nc.width_nm.max(rules.min_track_width_nm);
            let clearance_nm = nc.clearance_nm.max(rules.min_clearance_nm);
            for nn in &nc.nets {
                net_to_class.insert(nn.clone(), cid);
            }
            netclasses.push(NetClassIR {
                id: cid,
                name: nc.name.clone(),
                width_nm,
                clearance_nm,
                via_def_idx: vidx,
            });
        }
        if netclasses.is_empty() {
            netclasses.push(NetClassIR {
                id: 0,
                name: "Default".to_string(),
                width_nm: rules.default_track_width_nm,
                clearance_nm: rules.min_clearance_nm,
                via_def_idx: 0,
            });
        }

        // Nets
        let mut net_name_to_id: HashMap<String, NetId> = HashMap::new();
        let mut nets = Vec::new();
        for (i, dn) in dsn.nets.iter().enumerate() {
            let nid = (i + 1) as NetId;
            let cid = net_to_class.get(&dn.name).copied().unwrap_or(0);
            let nc = &netclasses[cid];
            net_name_to_id.insert(dn.name.clone(), nid);
            nets.push(NetIR {
                id: nid,
                name: dn.name.clone(),
                class_id: cid,
                width_nm: nc.width_nm,
                clearance_nm: nc.clearance_nm,
                via_def_idx: nc.via_def_idx,
                pad_ids: Vec::new(),
            });
        }
        let get_or_create_net = |name: &str,
                                 map: &mut HashMap<String, NetId>,
                                 nets: &mut Vec<NetIR>,
                                 netclasses: &[NetClassIR]|
         -> NetId {
            if name.is_empty() {
                return 0;
            }
            if let Some(&id) = map.get(name) {
                return id;
            }
            let id = (nets.len() + 1) as NetId;
            let nc = &netclasses[0];
            map.insert(name.to_string(), id);
            nets.push(NetIR {
                id,
                name: name.to_string(),
                class_id: 0,
                width_nm: nc.width_nm,
                clearance_nm: nc.clearance_nm,
                via_def_idx: nc.via_def_idx,
                pad_ids: Vec::new(),
            });
            id
        };

        // Pads: prefer KiCad board_meta.json when present (exact OBB, roundrect radius, PTH drills, NPTH holes).
        let mut pads = Vec::new();
        let mut pad_zone_connections: Vec<ZoneConnection> = Vec::new();
        let mut pad_thermals = BTreeMap::new();
        if let Some(m) = meta {
            for mp in &m.pads {
                let nid =
                    get_or_create_net(&mp.net_name, &mut net_name_to_id, &mut nets, &netclasses);
                let mut lmask = 0u64;
                for ln in &mp.layer_names {
                    if let Some(&li) = layer_idx_map.get(ln.as_str()) {
                        lmask |= 1u64 << li;
                    }
                }
                if mp.is_through_hole && lmask == 0 {
                    lmask = all_layers_mask;
                }
                let shape = if mp.shape == "circle" && (mp.sx_nm - mp.sy_nm).abs() < 1000 {
                    PadShape::Circle
                } else {
                    PadShape::Obb
                };
                let hx = mp.sx_nm / 2;
                let hy = mp.sy_nm / 2;
                let corner_r = if mp.shape == "oval" {
                    hx.min(hy)
                } else if mp.shape == "roundrect" || mp.shape == "chamfered_rect" {
                    mp.roundrect_radius_nm.min(hx).min(hy)
                } else if shape == PadShape::Circle {
                    hx
                } else {
                    0
                };
                let bound_r = (((hx as f64).hypot(hy as f64)).ceil() as i64).max(mp.drill_nm / 2);
                let pid = pads.len();
                if nid > 0 {
                    nets[(nid - 1) as usize].pad_ids.push(pid);
                }
                pad_zone_connections.push(mp.zone_connection);
                if mp.thermal != PadThermal::default() {
                    pad_thermals.insert(pid, mp.thermal);
                }
                let is_npth = mp
                    .is_npth
                    .unwrap_or(mp.is_through_hole && mp.drill_nm > 0 && mp.layer_names.is_empty());
                pads.push(PadIR {
                    id: pid,
                    reference: mp.reference.clone(),
                    pad_num: mp.pad_num.clone(),
                    net_id: nid,
                    x_nm: mp.x_nm,
                    y_nm: mp.y_nm,
                    layer_mask: lmask,
                    shape,
                    hx_nm: hx,
                    hy_nm: hy,
                    corner_r_nm: corner_r,
                    angle_deg: mp.angle_deg,
                    is_through_hole: mp.is_through_hole,
                    is_npth,
                    drill_nm: mp.drill_nm,
                    local_clearance_nm: mp.local_clearance_nm.max(0),
                    bound_r_nm: bound_r,
                });
            }
        } else {
            // Standalone DSN-only pad construction (fallback when no board_meta.json)
            let mut pin_to_net: HashMap<(&str, &str), NetId> = HashMap::new();
            for dn in &dsn.nets {
                let nid = net_name_to_id[&dn.name];
                for (r, p) in &dn.pins {
                    pin_to_net.insert((r.as_str(), p.as_str()), nid);
                }
            }
            for pl in &dsn.placements {
                let Some(img) = dsn.images.get(&pl.component) else {
                    continue;
                };
                for pin in &img.pins {
                    let (bx, by) = transform_image_point(pin.x_nm, pin.y_nm, pl);
                    let nid = pin_to_net
                        .get(&(pl.reference.as_str(), pin.pin_num.as_str()))
                        .copied()
                        .unwrap_or(0);
                    let mut lmask = 0u64;
                    let mut hx = 250_000i64;
                    let mut hy = 250_000i64;
                    let mut shape = PadShape::Circle;
                    let mut corner_r = 0i64;
                    let mut drill = 0i64;
                    if let Some(ps) = dsn.padstacks.get(&pin.padstack) {
                        drill = ps.drill_nm.unwrap_or(0);
                        let is_oval_name = ps.name.to_ascii_lowercase().starts_with("oval");
                        let parsed_rr = parse_roundrect_radius_nm(&ps.name);
                        for sh in &ps.shapes {
                            let target_layer = if !pl.front {
                                if sh.layer == "F.Cu" {
                                    "B.Cu"
                                } else if sh.layer == "B.Cu" {
                                    "F.Cu"
                                } else {
                                    sh.layer.as_str()
                                }
                            } else {
                                sh.layer.as_str()
                            };
                            if let Some(&li) = layer_idx_map.get(target_layer) {
                                lmask |= 1u64 << li;
                            }
                            match &sh.geom {
                                DsnShapeGeom::Circle { diameter_nm, .. } => {
                                    hx = diameter_nm / 2;
                                    hy = diameter_nm / 2;
                                    shape = PadShape::Circle;
                                    corner_r = hx;
                                }
                                DsnShapeGeom::Rect {
                                    x0_nm,
                                    y0_nm,
                                    x1_nm,
                                    y1_nm,
                                } => {
                                    hx = (x1_nm - x0_nm) / 2;
                                    hy = (y1_nm - y0_nm) / 2;
                                    shape = PadShape::Obb;
                                    corner_r = if is_oval_name {
                                        hx.min(hy)
                                    } else {
                                        parsed_rr.unwrap_or(0).min(hx).min(hy)
                                    };
                                }
                                DsnShapeGeom::Polygon { points_nm } => {
                                    let (x0, y0, x1, y1) = polygon_bbox(points_nm);
                                    hx = (x1 - x0) / 2;
                                    hy = (y1 - y0) / 2;
                                    shape = PadShape::Obb;
                                    corner_r = if is_oval_name {
                                        hx.min(hy)
                                    } else {
                                        parsed_rr.unwrap_or(0).min(hx).min(hy)
                                    };
                                }
                                DsnShapeGeom::Path {
                                    width_nm,
                                    points_nm,
                                } => {
                                    let (x0, y0, x1, y1) = polygon_bbox(points_nm);
                                    hx = (x1 - x0 + width_nm) / 2;
                                    hy = (y1 - y0 + width_nm) / 2;
                                    shape = PadShape::Obb;
                                    corner_r = hx.min(hy);
                                }
                            }
                        }
                    }
                    let is_th = lmask.count_ones() > 1 || drill > 0;
                    if is_th && drill == 0 {
                        // Conservative drill inference in standalone DSN-only mode so inner-layer
                        // hole clearance rules still protect PTH barrels.
                        drill = ((hx.min(hy) * 2) * 55 / 100).clamp(300_000, 1_200_000);
                    }
                    let bound_r = (hx as f64).hypot(hy as f64).ceil() as i64;
                    let pid = pads.len();
                    if nid > 0 {
                        nets[(nid - 1) as usize].pad_ids.push(pid);
                    }
                    pad_zone_connections.push(ZoneConnection::Inherited);
                    let angle_deg = if pl.front {
                        pl.rotation_deg + pin.rotate_deg
                    } else {
                        pl.rotation_deg - pin.rotate_deg
                    };
                    let is_npth = is_th && drill > 0 && lmask == 0;
                    pads.push(PadIR {
                        id: pid,
                        reference: pl.reference.clone(),
                        pad_num: pin.pin_num.clone(),
                        net_id: nid,
                        x_nm: bx,
                        y_nm: by,
                        layer_mask: if lmask == 0 { 1 } else { lmask },
                        shape,
                        hx_nm: hx,
                        hy_nm: hy,
                        corner_r_nm: if shape == PadShape::Circle {
                            hx
                        } else {
                            corner_r
                        },
                        angle_deg,
                        is_through_hole: is_th,
                        is_npth,
                        drill_nm: drill,
                        local_clearance_nm: 0,
                        bound_r_nm: bound_r,
                    });
                }
            }
        }

        // Outline
        let outline_nm = if !dsn.boundary_nm.is_empty() {
            dsn.boundary_nm.clone()
        } else {
            let (mut x0, mut y0, mut x1, mut y1) = (i64::MAX, i64::MAX, i64::MIN, i64::MIN);
            for p in &pads {
                x0 = x0.min(p.x_nm - p.bound_r_nm - 2_000_000);
                y0 = y0.min(p.y_nm - p.bound_r_nm - 2_000_000);
                x1 = x1.max(p.x_nm + p.bound_r_nm + 2_000_000);
                y1 = y1.max(p.y_nm + p.bound_r_nm + 2_000_000);
            }
            vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        };
        let bbox_nm = polygon_bbox(&outline_nm);
        let board_area = ((bbox_nm.2 - bbox_nm.0) as f64) * ((bbox_nm.3 - bbox_nm.1) as f64);

        // Keepouts and Planes: prefer KiCad zones when board_meta.json provides them
        // (because KiCad DSN export loses `do_not_allow_tracks` vs `do_not_allow_vias` flags).
        let mut keepouts = Vec::new();
        let mut planes = Vec::new();
        if let Some(m) = meta {
            for z in &m.zones {
                if z.outline_nm.len() < 3 {
                    continue;
                }
                let poly: Vec<(i64, i64)> = z.outline_nm.iter().map(|p| (p[0], p[1])).collect();
                let Some(&li) = layer_idx_map.get(z.layer.as_str()) else {
                    continue;
                };
                let bb = polygon_bbox(&poly);
                if z.is_keepout {
                    if z.do_not_allow_tracks || z.do_not_allow_vias {
                        let holes_nm = z
                            .holes_nm
                            .iter()
                            .filter(|h| h.len() >= 3)
                            .map(|h| h.iter().map(|p| (p[0], p[1])).collect())
                            .collect();
                        keepouts.push(KeepoutIR {
                            layer_mask: 1u64 << li,
                            block_tracks: z.do_not_allow_tracks,
                            block_vias: z.do_not_allow_vias,
                            polygon_nm: poly,
                            holes_nm,
                            circle: None,
                            bbox_nm: bb,
                            is_board_cutout: false,
                            clearance_nm: z.clearance_nm.max(0),
                        });
                    }
                } else if !z.net_name.is_empty() {
                    let nid =
                        get_or_create_net(&z.net_name, &mut net_name_to_id, &mut nets, &netclasses);
                    let area = shoelace_area(&poly);
                    let is_inner = li > 0 && li + 1 < num_layers;
                    planes.push(PlaneIR {
                        id: planes.len(),
                        net_id: nid,
                        layer_idx: li,
                        polygon_nm: poly,
                        bbox_nm: bb,
                        area_nm2: area,
                        clearance_nm: z.clearance_nm.max(rules.min_clearance_nm),
                        is_inner,
                        thermal_gap_nm: z.thermal_gap_nm,
                        thermal_bridge_width_nm: z.thermal_bridge_width_nm,
                        min_thickness_nm: z.min_thickness_nm,
                        priority: z.priority,
                        thermal_min_spokes: if z.thermal_min_spokes == 0 {
                            2
                        } else {
                            z.thermal_min_spokes
                        },
                        pad_connection: match z.pad_connection {
                            ZoneConnection::Inherited => ZoneConnection::Thermal,
                            other => other,
                        },
                    });
                }
            }
            // Interior board cutouts (Edge.Cuts holes) become all-layer keepouts.
            let all_mask = if num_layers >= 64 {
                u64::MAX
            } else {
                (1u64 << num_layers) - 1
            };
            for hole in &m.holes_nm {
                if hole.len() < 3 {
                    continue;
                }
                let poly: Vec<(i64, i64)> = hole.iter().map(|p| (p[0], p[1])).collect();
                let bb = polygon_bbox(&poly);
                keepouts.push(KeepoutIR {
                    layer_mask: all_mask,
                    block_tracks: true,
                    block_vias: true,
                    polygon_nm: poly,
                    holes_nm: Vec::new(),
                    circle: None,
                    bbox_nm: bb,
                    is_board_cutout: true,
                    clearance_nm: 0,
                });
            }
        } else {
            for dk in &dsn.keepouts {
                let Some(&li) = layer_idx_map.get(dk.layer.as_str()) else {
                    continue;
                };
                let block_tracks = dk.kind == "keepout" || dk.kind == "wire_keepout";
                let block_vias = dk.kind == "keepout" || dk.kind == "via_keepout";
                let circle = dk.circle.map(|(cx, cy, d)| (cx, cy, d / 2));
                let bb = polygon_bbox(&dk.polygon_nm);
                // KiCad's Specctra DSN exporter emits copper-pour-only rule areas (e.g. under U1 on
                // crabby_face) as generic `(keepout ...)` polygons without preserving the rule flags.
                // Any active-net pad strictly inside such a polygon proves it cannot block tracks/vias.
                let has_active_pad_inside = dk.polygon_nm.len() >= 3
                    && pads.iter().any(|p| {
                        p.net_id > 0
                            && (p.layer_mask & (1u64 << li)) != 0
                            && p.x_nm >= bb.0
                            && p.x_nm <= bb.2
                            && p.y_nm >= bb.1
                            && p.y_nm <= bb.3
                            && point_in_polygon_with_holes(
                                p.x_nm,
                                p.y_nm,
                                &dk.polygon_nm,
                                &dk.holes_nm,
                            )
                    });
                if has_active_pad_inside {
                    continue;
                }
                keepouts.push(KeepoutIR {
                    layer_mask: 1u64 << li,
                    block_tracks,
                    block_vias,
                    polygon_nm: dk.polygon_nm.clone(),
                    holes_nm: dk.holes_nm.clone(),
                    circle,
                    bbox_nm: bb,
                    is_board_cutout: false,
                    clearance_nm: 0,
                });
            }
            for dp in &dsn.planes {
                let Some(&li) = layer_idx_map.get(dp.layer.as_str()) else {
                    continue;
                };
                let nid =
                    get_or_create_net(&dp.net_name, &mut net_name_to_id, &mut nets, &netclasses);
                let area = shoelace_area(&dp.polygon_nm);
                let bb = polygon_bbox(&dp.polygon_nm);
                planes.push(PlaneIR {
                    id: planes.len(),
                    net_id: nid,
                    layer_idx: li,
                    polygon_nm: dp.polygon_nm.clone(),
                    bbox_nm: bb,
                    area_nm2: area,
                    clearance_nm: rules.min_clearance_nm,
                    is_inner: li > 0 && li + 1 < num_layers,
                    thermal_gap_nm: 0,
                    thermal_bridge_width_nm: 0,
                    min_thickness_nm: 0,
                    priority: 0,
                    thermal_min_spokes: 2,
                    pad_connection: ZoneConnection::Thermal,
                });
            }
        }

        // Also transform footprint image-local keepouts (e.g. antenna / mounting-hole keepouts!)
        for pl in &dsn.placements {
            let Some(img) = dsn.images.get(&pl.component) else {
                continue;
            };
            for iko in &img.keepouts {
                let target_layer = if !pl.front {
                    if iko.layer == "F.Cu" {
                        "B.Cu"
                    } else if iko.layer == "B.Cu" {
                        "F.Cu"
                    } else {
                        iko.layer.as_str()
                    }
                } else {
                    iko.layer.as_str()
                };
                let Some(&li) = layer_idx_map.get(target_layer) else {
                    continue;
                };
                let (poly, circle) = match &iko.geom {
                    DsnShapeGeom::Circle {
                        cx_nm,
                        cy_nm,
                        diameter_nm,
                    } => {
                        let (wx, wy) = transform_image_point(*cx_nm, *cy_nm, pl);
                        let r = *diameter_nm / 2;
                        let mut pts = Vec::with_capacity(16);
                        for k in 0..16 {
                            let a = 2.0 * std::f64::consts::PI * (k as f64) / 16.0;
                            pts.push((
                                wx + (r as f64 * a.cos()).round() as i64,
                                wy + (r as f64 * a.sin()).round() as i64,
                            ));
                        }
                        (pts, Some((wx, wy, r)))
                    }
                    DsnShapeGeom::Polygon { points_nm } => {
                        let pts = points_nm
                            .iter()
                            .map(|&(x, y)| transform_image_point(x, y, pl))
                            .collect();
                        (pts, None)
                    }
                    DsnShapeGeom::Rect {
                        x0_nm,
                        y0_nm,
                        x1_nm,
                        y1_nm,
                    } => {
                        let pts = [
                            (*x0_nm, *y0_nm),
                            (*x1_nm, *y0_nm),
                            (*x1_nm, *y1_nm),
                            (*x0_nm, *y1_nm),
                        ]
                        .iter()
                        .map(|&(x, y)| transform_image_point(x, y, pl))
                        .collect();
                        (pts, None)
                    }
                    DsnShapeGeom::Path { points_nm, .. } => {
                        let pts = points_nm
                            .iter()
                            .map(|&(x, y)| transform_image_point(x, y, pl))
                            .collect();
                        (pts, None)
                    }
                };
                // Skip tiny image keepouts? No — keep all track/via keepouts faithfully,
                // EXCEPT check if any pad of a net intentionally sits inside a circular mounting keepout!
                // (In KiCad, NPTH mounting hole keepouts prevent *unrelated* copper/vias.)
                if poly.len() < 3 {
                    continue;
                }
                let bb = polygon_bbox(&poly);
                keepouts.push(KeepoutIR {
                    layer_mask: 1u64 << li,
                    block_tracks: iko.kind == "keepout" || iko.kind == "wire_keepout",
                    block_vias: iko.kind == "keepout" || iko.kind == "via_keepout",
                    polygon_nm: poly,
                    holes_nm: Vec::new(),
                    circle,
                    bbox_nm: bb,
                    is_board_cutout: false,
                    clearance_nm: 0,
                });
            }
        }

        // Determine dominant inner plane net per layer (sorted smallest-area first for lookups).
        planes.sort_by(|a, b| {
            a.area_nm2
                .partial_cmp(&b.area_nm2)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        for (i, p) in planes.iter_mut().enumerate() {
            p.id = i;
        }
        let mut dominant_inner_plane_net = vec![None; num_layers];
        let mut layers = Vec::with_capacity(num_layers);
        for (li, name) in layer_names.iter().enumerate() {
            let is_inner = li > 0 && li + 1 < num_layers;
            let mut is_power_plane = false;
            if is_inner {
                // Protect ANY inner layer containing a copper plane (including split planes like /3V3_LOGIC!).
                if planes.iter().any(|p| p.layer_idx == li && p.area_nm2 > 0.0) {
                    is_power_plane = true;
                }
                if let Some(p) = planes
                    .iter()
                    .rev()
                    .find(|p| p.layer_idx == li && p.area_nm2 >= board_area * 0.45)
                {
                    dominant_inner_plane_net[li] = Some(p.net_id);
                }
            }
            layers.push(LayerIR {
                index: li,
                name: name.clone(),
                is_power_plane,
            });
        }

        let stackup = if let Some(m) = meta {
            if !m.stackup.is_empty() {
                StackupIR {
                    source: "kicad_pcb".to_string(),
                    layers: m.stackup.clone(),
                }
            } else {
                StackupIR::default_fr4(&layer_names)
            }
        } else {
            StackupIR::default_fr4(&layer_names)
        };

        let mut fixed_segments = Vec::new();
        let mut fixed_vias = Vec::new();
        if keep_wiring {
            let meta_has_fixed =
                meta.is_some_and(|m| !m.fixed_tracks.is_empty() || !m.fixed_vias.is_empty());
            if meta_has_fixed {
                let m = meta.unwrap();
                for tr in &m.fixed_tracks {
                    let Some(&li) = layer_idx_map.get(tr.layer.as_str()) else {
                        continue;
                    };
                    if tr.ax_nm == tr.bx_nm && tr.ay_nm == tr.by_nm {
                        continue;
                    }
                    let nid = get_or_create_net(
                        &tr.net_name,
                        &mut net_name_to_id,
                        &mut nets,
                        &netclasses,
                    );
                    fixed_segments.push(SegmentIR {
                        net_id: nid,
                        layer_idx: li,
                        width_nm: tr.width_nm.max(1),
                        ax_nm: tr.ax_nm,
                        ay_nm: tr.ay_nm,
                        bx_nm: tr.bx_nm,
                        by_nm: tr.by_nm,
                    });
                }
                for mv in &m.fixed_vias {
                    let nid = get_or_create_net(
                        &mv.net_name,
                        &mut net_name_to_id,
                        &mut nets,
                        &netclasses,
                    );
                    let vidx = via_defs
                        .iter()
                        .position(|vd| (vd.diameter_nm - mv.diameter_nm).abs() <= 20_000)
                        .unwrap_or(0);
                    let tl = mv
                        .top_layer
                        .as_deref()
                        .and_then(|ln| layer_idx_map.get(ln).copied())
                        .unwrap_or(0);
                    let bl = mv
                        .bottom_layer
                        .as_deref()
                        .and_then(|ln| layer_idx_map.get(ln).copied())
                        .unwrap_or(num_layers.saturating_sub(1));
                    let (top_layer, bottom_layer) = if tl <= bl { (tl, bl) } else { (bl, tl) };
                    fixed_vias.push(ViaIR {
                        net_id: nid,
                        x_nm: mv.x_nm,
                        y_nm: mv.y_nm,
                        diameter_nm: mv.diameter_nm.max(1),
                        drill_nm: mv.drill_nm.max(0),
                        via_def_idx: vidx,
                        top_layer,
                        bottom_layer,
                    });
                }
            } else {
                for w in &dsn.wires {
                    let Some(&li) = layer_idx_map.get(w.layer.as_str()) else {
                        continue;
                    };
                    let nid =
                        get_or_create_net(&w.net_name, &mut net_name_to_id, &mut nets, &netclasses);
                    for seg in w.points_nm.windows(2) {
                        if seg[0] == seg[1] {
                            continue;
                        }
                        fixed_segments.push(SegmentIR {
                            net_id: nid,
                            layer_idx: li,
                            width_nm: w.width_nm.max(1),
                            ax_nm: seg[0].0,
                            ay_nm: seg[0].1,
                            bx_nm: seg[1].0,
                            by_nm: seg[1].1,
                        });
                    }
                }
                for pv in &dsn.placed_vias {
                    let nid = get_or_create_net(
                        &pv.net_name,
                        &mut net_name_to_id,
                        &mut nets,
                        &netclasses,
                    );
                    let vidx = via_name_to_idx
                        .get(pv.padstack.as_str())
                        .copied()
                        .unwrap_or(0);
                    let vd = &via_defs[vidx.min(via_defs.len() - 1)];
                    fixed_vias.push(ViaIR {
                        net_id: nid,
                        x_nm: pv.x_nm,
                        y_nm: pv.y_nm,
                        diameter_nm: vd.diameter_nm,
                        drill_nm: vd.drill_nm,
                        via_def_idx: vidx,
                        top_layer: 0,
                        bottom_layer: num_layers.saturating_sub(1),
                    });
                }
            }
        }

        if let Some(d) = dru {
            for cp in &d.class_pair_clearances {
                let a_ids: Vec<usize> = netclasses
                    .iter()
                    .filter(|nc| dsn_class_matches_dru(&nc.name, &cp.class_a))
                    .map(|nc| nc.id)
                    .collect();
                let b_ids: Vec<usize> = netclasses
                    .iter()
                    .filter(|nc| dsn_class_matches_dru(&nc.name, &cp.class_b))
                    .map(|nc| nc.id)
                    .collect();
                for &ca in &a_ids {
                    for &cb in &b_ids {
                        let key = (ca.min(cb), ca.max(cb));
                        let e = rules.class_pair_clearances.entry(key).or_insert(0);
                        *e = (*e).max(cp.min_clearance_nm);
                    }
                }
            }
            for nh in &d.net_hole_clearances {
                for net in &nets {
                    if glob_matches_net(&net.name, &nh.net_name_glob) {
                        let e = rules.net_hole_clearances.entry(net.id).or_insert(0);
                        *e = (*e).max(nh.min_hole_clearance_nm);
                    }
                }
            }
            let mut disallowed: Vec<(NetId, usize)> = Vec::new();
            let mut disallowed_via_nets: Vec<NetId> = Vec::new();
            for dr in &d.disallowed_layer_rules {
                if !dr.disallow_tracks && !dr.disallow_vias {
                    continue;
                }
                let scoped = !dr.layer_scope.trim().is_empty();
                let has_globs = !dr.net_name_globs.is_empty();
                let has_classes = !dr.net_classes.is_empty();
                if dr.cond_expr.is_none() && !(dr.unconditional || has_globs || has_classes) {
                    continue;
                }
                let layers_for_rule: Vec<usize> = match dr.layer_scope.trim() {
                    "inner" => (1..num_layers.saturating_sub(1)).collect(),
                    "outer" => vec![0, num_layers.saturating_sub(1)],
                    "" => Vec::new(),
                    scope => layer_names
                        .iter()
                        .position(|n| n == scope)
                        .map(|li| vec![li])
                        .unwrap_or_default(),
                };
                if scoped && layers_for_rule.is_empty() {
                    continue;
                }
                let apply_tracks = dr.disallow_tracks && !layers_for_rule.is_empty();
                let apply_vias = dr.disallow_vias;
                if !apply_tracks && !apply_vias {
                    continue;
                }
                for net in &nets {
                    let matched = if let Some(ref expr) = dr.cond_expr {
                        let cls = netclasses
                            .get(net.class_id)
                            .map_or("", |nc| nc.name.as_str());
                        dsn_ses_io::dru_expr::eval_dru_expr(expr, &net.name, cls)
                    } else {
                        let name_hit = has_globs
                            && dr
                                .net_name_globs
                                .iter()
                                .any(|g| glob_matches_net(&net.name, g));
                        let class_hit = has_classes
                            && dr.net_classes.iter().any(|c| {
                                netclasses
                                    .get(net.class_id)
                                    .is_some_and(|nc| dsn_class_matches_dru(&nc.name, c))
                            });
                        dr.unconditional
                            || (has_globs && has_classes && (name_hit || class_hit))
                            || (has_globs && !has_classes && name_hit)
                            || (!has_globs && has_classes && class_hit)
                    };
                    if matched {
                        if apply_tracks {
                            for &li in &layers_for_rule {
                                disallowed.push((net.id, li));
                            }
                        }
                        if apply_vias && !disallowed_via_nets.contains(&net.id) {
                            disallowed_via_nets.push(net.id);
                        }
                    }
                }
            }
            disallowed.sort_unstable();
            disallowed.dedup();
            rules.dru_disallowed_layers = disallowed;
            disallowed_via_nets.sort_unstable();
            rules.dru_disallowed_via_nets = disallowed_via_nets;
        }

        Self {
            name: dsn.name.clone(),
            layers,
            outline_nm,
            bbox_nm,
            rules,
            netclasses,
            nets,
            pads,
            keepouts,
            planes,
            via_defs,
            dominant_inner_plane_net,
            ref_pad_pair_clearance_nm,
            stackup,
            fixed_segments,
            fixed_vias,
            tuning_profiles: meta.map_or_else(TuningProfiles::default, |m| TuningProfiles {
                profiles: m.tuning_profiles.clone(),
                netclass_profiles: m.netclass_tuning_profiles.clone(),
            }),
            pad_zone_connections,
            pad_thermals,
        }
    }

    /// Compile and apply `RoutingConstraints` (updating per-net widths/clearances and layer roles).
    pub fn apply_constraints(
        &mut self,
        c: &RoutingConstraints,
    ) -> Result<CompiledConstraints, String> {
        if let Some(ref ov) = c.stackup_override {
            if !ov.is_empty() {
                self.stackup = StackupIR::from_override(ov.clone());
            }
        }
        let comp = compile_constraints(self, &self.stackup, c)?;
        for (idx, nc) in comp.net_constraints.iter().enumerate() {
            if let Some(w) = nc.width_nm_override {
                self.nets[idx].width_nm = w.max(self.rules.min_track_width_nm);
            }
            if let Some(clr) = nc.clearance_nm_override {
                let cid = self.nets[idx].class_id.min(self.netclasses.len() - 1);
                let nc_min = self.netclasses[cid].clearance_nm;
                self.nets[idx].clearance_nm = clr.max(self.rules.min_clearance_nm).max(nc_min);
            }
        }
        for (li, &mult) in comp.layer_foreign_mult.iter().enumerate() {
            if mult >= 4 || comp.strict_no_foreign[li] {
                self.layers[li].is_power_plane = true;
            }
        }
        Ok(comp)
    }

    #[inline]
    pub fn num_layers(&self) -> usize {
        self.layers.len()
    }

    #[inline]
    pub fn net(&self, net_id: NetId) -> &NetIR {
        &self.nets[(net_id - 1) as usize]
    }

    /// Required clearance between two nets `(n1, n2)` (symmetric max of rules & netclass clearances).
    #[inline]
    pub fn pair_clearance_nm(&self, n1: NetId, n2: NetId) -> i64 {
        let mut clr = self.rules.min_clearance_nm;
        let mut c1: Option<usize> = None;
        let mut c2: Option<usize> = None;
        if n1 > 0 {
            if let Some(net) = self.nets.get((n1 - 1) as usize) {
                clr = clr.max(net.clearance_nm);
                c1 = Some(net.class_id);
            }
        }
        if n2 > 0 {
            if let Some(net) = self.nets.get((n2 - 1) as usize) {
                clr = clr.max(net.clearance_nm);
                c2 = Some(net.class_id);
            }
        }
        if let (Some(ca), Some(cb)) = (c1, c2) {
            let key = (ca.min(cb), ca.max(cb));
            if let Some(&v) = self.rules.class_pair_clearances.get(&key) {
                clr = clr.max(v);
            }
        }
        clr
    }

    pub fn hole_clearance_for_net(&self, net_id: NetId) -> i64 {
        if net_id == 0 {
            return self.rules.min_hole_clearance_nm;
        }
        self.rules.min_hole_clearance_nm.max(
            self.rules
                .net_hole_clearances
                .get(&net_id)
                .copied()
                .unwrap_or(0),
        )
    }

    pub fn max_pair_clearance_for_net(&self, net_id: NetId) -> i64 {
        let mut clr = self.pair_clearance_nm(net_id, net_id);
        if net_id > 0 {
            if let Some(net) = self.nets.get((net_id - 1) as usize) {
                let cid = net.class_id;
                for (&(ca, cb), &v) in &self.rules.class_pair_clearances {
                    if ca == cid || cb == cid {
                        clr = clr.max(v);
                    }
                }
            }
        }
        clr
    }

    /// Required pad-to-pad clearance, honoring `.kicad_dru` same-ref overrides (e.g., Crabby U3 LGA 0.15 mm).
    #[inline]
    pub fn pad_pair_clearance_nm(&self, p1: &PadIR, p2: &PadIR) -> i64 {
        if p1.reference == p2.reference {
            if let Some(&ov) = self.ref_pad_pair_clearance_nm.get(&p1.reference) {
                return ov;
            }
        }
        self.pair_clearance_nm(p1.net_id, p2.net_id)
    }

    pub fn effective_zone_connection(&self, pad: &PadIR, plane: &PlaneIR) -> ZoneConnection {
        let raw = self
            .pad_zone_connections
            .get(pad.id)
            .copied()
            .unwrap_or(ZoneConnection::Inherited);
        let eff = match raw {
            ZoneConnection::Inherited => match plane.pad_connection {
                ZoneConnection::Inherited => ZoneConnection::Thermal,
                other => other,
            },
            other => other,
        };
        match eff {
            ZoneConnection::ThtThermal => {
                if pad.is_through_hole {
                    ZoneConnection::Thermal
                } else {
                    ZoneConnection::Solid
                }
            }
            other => other,
        }
    }

    /// Effective plane owner net at `(x_nm, y_nm)` on `layer_idx` (smallest-area polygon wins).
    #[inline]
    pub fn plane_owner_at(&self, x_nm: i64, y_nm: i64, layer_idx: usize) -> NetId {
        for p in &self.planes {
            if p.layer_idx != layer_idx {
                continue;
            }
            if x_nm < p.bbox_nm.0 || x_nm > p.bbox_nm.2 || y_nm < p.bbox_nm.1 || y_nm > p.bbox_nm.3
            {
                continue;
            }
            if point_in_polygon(x_nm, y_nm, &p.polygon_nm) {
                return p.net_id;
            }
        }
        0
    }

    /// Returns true if any outer-layer copper pour (`F.Cu` or `B.Cu`) of `pad.net_id` covers `pad`.
    #[inline]
    pub fn outer_pour_covers_pad(&self, pad: &PadIR) -> bool {
        if pad.net_id == 0 {
            return false;
        }
        for p in &self.planes {
            if p.is_inner || p.net_id != pad.net_id {
                continue;
            }
            if (pad.layer_mask & (1u64 << p.layer_idx)) == 0 {
                continue;
            }
            if pad.x_nm < p.bbox_nm.0
                || pad.x_nm > p.bbox_nm.2
                || pad.y_nm < p.bbox_nm.1
                || pad.y_nm > p.bbox_nm.3
            {
                continue;
            }
            if point_in_polygon(pad.x_nm, pad.y_nm, &p.polygon_nm) {
                return true;
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use dsn_ses_io::parse_dsn;
    use std::path::Path;

    #[test]
    fn roundrect_radius_parses_kicad_names() {
        assert_eq!(
            parse_roundrect_radius_nm("RoundRect[T]Pad_600x400_100_um"),
            Some(100_000)
        );
        assert_eq!(
            parse_roundrect_radius_nm("RoundRectPad_1000x1000_250.5_um"),
            Some(250_500)
        );
        assert_eq!(
            parse_roundrect_radius_nm(
                "RoundRect[T]Pad_500.000000x515.000000_75.285000_um_0.000000_0"
            ),
            Some(75_285)
        );
        assert_eq!(parse_roundrect_radius_nm("Rect[T]Pad_600x400_um"), None);
    }

    #[test]
    fn dsn_only_filters_copper_pour_keepout_covering_active_pads() {
        let p = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../benchmarks/local_boards/crabby_face/unrouted.dsn");
        if !p.exists() {
            return;
        }
        let s = std::fs::read_to_string(p).unwrap();
        let dsn = parse_dsn(&s).unwrap();
        let board = BoardIR::from_dsn(&dsn, None, None);
        let u1_a1 = board
            .pads
            .iter()
            .find(|pad| pad.reference == "U1" && pad.pad_num == "A1")
            .expect("U1:A1 pad must exist");
        let f_cu_bit = 1u64 << 0;
        let blocked = board.keepouts.iter().any(|ko| {
            ko.block_tracks
                && (ko.layer_mask & f_cu_bit) != 0
                && point_in_polygon_with_holes(u1_a1.x_nm, u1_a1.y_nm, &ko.polygon_nm, &ko.holes_nm)
        });
        assert!(
            !blocked,
            "U1:A1 must not be inside any block_tracks keepout in DSN-only mode"
        );
    }

    fn dru_test_dsn() -> String {
        r#"
        (pcb dru_test
          (resolution um 1)
          (structure
            (layer F.Cu (type signal))
            (layer In1.Cu (type signal))
            (layer In2.Cu (type signal))
            (layer In3.Cu (type signal))
            (layer In4.Cu (type signal))
            (layer In5.Cu (type signal))
            (layer In6.Cu (type signal))
            (layer B.Cu (type signal))
            (boundary (path pcb 0 0 0 30000 0 30000 -20000 0 -20000 0 0))
            (via "Via[0-13]_450:100_um")
            (rule (width 200) (clearance 200))
          )
          (library
            (image R (pin P1 1 0 0) (pin P1 2 1000 0))
            (padstack P1 (shape (circle F.Cu 500)))
            (padstack "Via[0-13]_450:100_um" (shape (circle F.Cu 450)))
          )
          (placement
            (component R (place R1 5000 -5000 front 0))
          )
          (network
            (net SIG1 (pins R1-1))
            (net GND (pins R1-2))
            (net POE_NET (pins R1-1))
            (net "/DRAM/DQ0" (pins R1-2))
            (class kicad_default SIG1 GND "/DRAM/DQ0"
              (circuit (use_via "Via[0-13]_450:100_um"))
              (rule (width 200) (clearance 200)))
            (class PoE POE_NET
              (circuit (use_via "Via[0-13]_450:100_um"))
              (rule (width 200) (clearance 200)))
          )
        )
        "#
        .to_string()
    }

    fn dru_test_dru() -> dsn_ses_io::dru::DruRules {
        dsn_ses_io::dru::parse_dru(
            r#"
(version 1)
(rule "DDR3_DISALLOW_IN6_REF"
    (layer "In6.Cu")
    (condition "A.NetName == '/DRAM/*'")
    (constraint disallow track))
(rule "clearance_PoE"
    (condition "A.NetClass == 'Default' && B.NetClass == 'PoE'")
    (constraint clearance (min 0.5mm)))
(rule "clearance3"
    (condition "A.NetName == 'GND' && !(A.Type == 'Zone' && B.Type == 'Zone')")
    (constraint hole_clearance (min 0.25mm)))
"#,
        )
        .unwrap()
    }

    #[test]
    fn dsn_class_matches_dru_aliases_and_lists() {
        assert!(dsn_class_matches_dru("kicad_default", "Default"));
        assert!(dsn_class_matches_dru("kicad_default", "kicad_default"));
        assert!(dsn_class_matches_dru("EMMC,Default", "EMMC"));
        assert!(dsn_class_matches_dru("EMMC,Default", "Default"));
        assert!(dsn_class_matches_dru("EMMC, Default", "default"));
        assert!(!dsn_class_matches_dru("EMMC,Default", "PoE"));
    }

    #[test]
    fn polarfire_via_drill_clamped_to_min_drill_and_annular() {
        let dsn = parse_dsn(&dru_test_dsn()).unwrap();
        let meta = BoardMetaJson {
            cu_layers: vec![
                "F.Cu".into(),
                "In1.Cu".into(),
                "In2.Cu".into(),
                "In3.Cu".into(),
                "In4.Cu".into(),
                "In5.Cu".into(),
                "In6.Cu".into(),
                "B.Cu".into(),
            ],
            rules: MetaRulesJson {
                min_track_width_nm: 90_000,
                min_clearance_nm: 90_000,
                min_copper_edge_clearance_nm: 100_000,
                min_hole_clearance_nm: 200_000,
                min_hole_to_hole_nm: 300_000,
                min_via_diameter_nm: 350_000,
                min_via_drill_nm: 150_000,
                min_via_annular_width_nm: 100_000,
            },
            pads: Vec::new(),
            zones: Vec::new(),
            stackup: Vec::new(),
            fixed_tracks: Vec::new(),
            fixed_vias: Vec::new(),
            holes_nm: Vec::new(),
            tuning_profiles: Vec::new(),
            netclass_tuning_profiles: Default::default(),
        };
        let board = BoardIR::from_dsn(&dsn, Some(&meta), None);
        let vd = &board.via_defs[0];
        assert_eq!(vd.diameter_nm, 450_000);
        assert_eq!(vd.drill_nm, 150_000);
        assert_eq!(vd.name, "Via[0-13]_450:150_um");
    }

    #[test]
    fn via_annular_width_widens_diameter_for_large_drill() {
        // drill 200_000 > min_drill 150_000, dia 350_000, annular 100_000
        // => required dia = 200_000 + 2*100_000 = 400_000 (per-via, not global min drill).
        let dsn_text = dru_test_dsn()
            .replace("Via[0-13]_450:100_um", "Via[0-13]_350:200_um")
            .replace("(circle F.Cu 450)", "(circle F.Cu 350)");
        let dsn = parse_dsn(&dsn_text).unwrap();
        assert_eq!(dsn.via_defs[0].diameter_nm, 350_000);
        assert_eq!(dsn.via_defs[0].drill_nm, 200_000);
        let meta = BoardMetaJson {
            cu_layers: vec![
                "F.Cu".into(),
                "In1.Cu".into(),
                "In2.Cu".into(),
                "In3.Cu".into(),
                "In4.Cu".into(),
                "In5.Cu".into(),
                "In6.Cu".into(),
                "B.Cu".into(),
            ],
            rules: MetaRulesJson {
                min_track_width_nm: 90_000,
                min_clearance_nm: 90_000,
                min_copper_edge_clearance_nm: 100_000,
                min_hole_clearance_nm: 200_000,
                min_hole_to_hole_nm: 300_000,
                min_via_diameter_nm: 350_000,
                min_via_drill_nm: 150_000,
                min_via_annular_width_nm: 100_000,
            },
            pads: Vec::new(),
            zones: Vec::new(),
            stackup: Vec::new(),
            fixed_tracks: Vec::new(),
            fixed_vias: Vec::new(),
            holes_nm: Vec::new(),
            tuning_profiles: Vec::new(),
            netclass_tuning_profiles: Default::default(),
        };
        let board = BoardIR::from_dsn(&dsn, Some(&meta), None);
        let vd = &board.via_defs[0];
        assert_eq!(vd.drill_nm, 200_000);
        assert_eq!(vd.diameter_nm, 400_000);
        assert_eq!(vd.name, "Via[0-13]_400:200_um");
    }

    #[test]
    fn dru_compiles_class_pair_net_hole_and_disallowed_layers() {
        let dsn = parse_dsn(&dru_test_dsn()).unwrap();
        let dru = dru_test_dru();
        let board = BoardIR::from_dsn(&dsn, None, Some(&dru));
        let id_of = |name: &str| board.nets.iter().find(|n| n.name == name).unwrap().id;
        let sig = id_of("SIG1");
        let gnd = id_of("GND");
        let poe = id_of("POE_NET");
        let dram = id_of("/DRAM/DQ0");
        assert_eq!(board.pair_clearance_nm(sig, poe), 500_000);
        assert_eq!(board.pair_clearance_nm(sig, gnd), 200_000);
        assert_eq!(board.hole_clearance_for_net(gnd), 250_000);
        assert_eq!(
            board.rules.net_hole_clearances.get(&gnd).copied(),
            Some(250_000)
        );
        let in6 = board
            .layers
            .iter()
            .position(|l| l.name == "In6.Cu")
            .unwrap();
        assert_eq!(in6, 6);
        assert!(board.rules.dru_disallowed_layers.contains(&(dram, in6)));
    }

    #[test]
    fn unscoped_disallow_via_and_and_condition() {
        let dsn_text = r#"
        (pcb dru_via_test
          (resolution um 1)
          (structure
            (layer F.Cu (type signal))
            (layer In1.Cu (type signal))
            (layer B.Cu (type signal))
            (boundary (path pcb 0 0 0 30000 0 30000 -20000 0 -20000 0 0))
            (via "Via[0-2]_450:100_um")
            (rule (width 200) (clearance 200))
          )
          (library
            (image R (pin P1 1 0 0) (pin P1 2 1000 0))
            (padstack P1 (shape (circle F.Cu 500)))
            (padstack "Via[0-2]_450:100_um" (shape (circle F.Cu 450)))
          )
          (placement
            (component R (place R1 5000 -5000 front 0))
          )
          (network
            (net CLK (pins R1-1))
            (net "/DRAM/SCK0" (pins R1-1))
            (net "/DRAM/SCK1" (pins R1-2))
            (net OTHER (pins R1-2))
            (class kicad_default CLK "/DRAM/SCK1"
              (circuit (use_via "Via[0-2]_450:100_um"))
              (rule (width 200) (clearance 200)))
            (class HS "/DRAM/SCK0" OTHER
              (circuit (use_via "Via[0-2]_450:100_um"))
              (rule (width 200) (clearance 200)))
          )
        )
        "#;
        let dsn = parse_dsn(dsn_text).unwrap();
        let dru = dsn_ses_io::dru::parse_dru(
            r#"(version 1)
(rule "NO_TV" (condition "A.NetName == 'CLK'") (constraint disallow track via))
(rule "AND_VIA" (condition "A.hasNetclass('HS') && A.NetName == '/DRAM/SCK*'") (constraint disallow via))
"#,
        )
        .unwrap();
        let board = BoardIR::from_dsn(&dsn, None, Some(&dru));
        let id_of = |name: &str| board.nets.iter().find(|n| n.name == name).unwrap().id;
        let via_nets = &board.rules.dru_disallowed_via_nets;
        assert!(via_nets.contains(&id_of("CLK")), "{via_nets:?}");
        assert!(via_nets.contains(&id_of("/DRAM/SCK0")), "{via_nets:?}");
        assert!(!via_nets.contains(&id_of("/DRAM/SCK1")), "{via_nets:?}");
        assert!(!via_nets.contains(&id_of("OTHER")), "{via_nets:?}");
    }
}
