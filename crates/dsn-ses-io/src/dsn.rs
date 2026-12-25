use crate::sexpr::{parse_sexpr, Sexpr};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use thiserror::Error;

#[derive(Debug, Error)]
pub enum DsnError {
    #[error("S-expression error: {0}")]
    Sexpr(#[from] crate::sexpr::SexprError),
    #[error("missing required section `{0}`")]
    MissingSection(&'static str),
    #[error("invalid numeric value `{0}`")]
    InvalidNumber(String),
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DsnResolution {
    pub unit: String,
    pub multiplier: i64,
    /// Exact nanometers per single DSN coordinate unit.
    pub nm_per_unit: f64,
}

impl DsnResolution {
    pub fn to_nm(&self, v: f64) -> i64 {
        (v * self.nm_per_unit).round() as i64
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DsnLayer {
    pub name: String,
    pub layer_type: String,
    pub index: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DsnRules {
    pub width_nm: i64,
    pub clearance_nm: i64,
    pub smd_smd_clearance_nm: Option<i64>,
    pub class_pair_clearances_nm: HashMap<(String, String), i64>,
}

impl Default for DsnRules {
    fn default() -> Self {
        Self {
            width_nm: 200_000,
            clearance_nm: 200_000,
            smd_smd_clearance_nm: None,
            class_pair_clearances_nm: HashMap::new(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum DsnShapeGeom {
    /// Center offset (dx, dy) relative to pad origin, diameter in nm.
    Circle {
        cx_nm: i64,
        cy_nm: i64,
        diameter_nm: i64,
    },
    /// Rectangle in pad-local nm coordinates (KiCad y-down).
    Rect {
        x0_nm: i64,
        y0_nm: i64,
        x1_nm: i64,
        y1_nm: i64,
    },
    /// Path (capsule) with width and endpoints in pad-local nm coords (KiCad y-down).
    Path {
        width_nm: i64,
        points_nm: Vec<(i64, i64)>,
    },
    /// Polygon vertices in pad-local nm coordinates (KiCad y-down).
    Polygon { points_nm: Vec<(i64, i64)> },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DsnPadShape {
    pub layer: String,
    pub geom: DsnShapeGeom,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DsnPadstack {
    pub name: String,
    pub shapes: Vec<DsnPadShape>,
    /// Extracted drill diameter (nm) if encoded in KiCad padstack name (e.g. `Via[0-3]_600:300_um`).
    pub drill_nm: Option<i64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DsnViaDef {
    pub name: String,
    pub diameter_nm: i64,
    pub drill_nm: i64,
    pub layers: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DsnPin {
    pub padstack: String,
    pub pin_num: String,
    /// Pin offset in KiCad nanometer coords (y-down) relative to image origin.
    pub x_nm: i64,
    pub y_nm: i64,
    /// Pin rotation in degrees (KiCad CCW/Specctra CCW in y-up).
    pub rotate_deg: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DsnImageKeepout {
    pub kind: String,
    pub layer: String,
    pub geom: DsnShapeGeom,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DsnImage {
    pub name: String,
    pub pins: Vec<DsnPin>,
    pub keepouts: Vec<DsnImageKeepout>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DsnPlacement {
    pub component: String,
    pub reference: String,
    /// Placement origin in KiCad nm coordinates (y-down).
    pub x_nm: i64,
    pub y_nm: i64,
    pub front: bool,
    pub rotation_deg: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DsnPlane {
    pub net_name: String,
    pub layer: String,
    /// Polygon vertices in KiCad nm coordinates (y-down).
    pub polygon_nm: Vec<(i64, i64)>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DsnKeepout {
    pub kind: String,
    pub layer: String,
    /// Polygon vertices in KiCad nm coordinates (y-down) or expanded circle approximation.
    pub polygon_nm: Vec<(i64, i64)>,
    #[serde(default)]
    pub holes_nm: Vec<Vec<(i64, i64)>>,
    pub circle: Option<(i64, i64, i64)>, // (cx_nm, cy_nm, diameter_nm)
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DsnNet {
    pub name: String,
    /// List of `(reference, pin_num)`.
    pub pins: Vec<(String, String)>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DsnNetClass {
    pub name: String,
    pub nets: Vec<String>,
    pub width_nm: i64,
    pub clearance_nm: i64,
    pub use_vias: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DsnWire {
    pub net_name: String,
    pub layer: String,
    pub width_nm: i64,
    pub points_nm: Vec<(i64, i64)>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DsnPlacedVia {
    pub net_name: String,
    pub padstack: String,
    pub x_nm: i64,
    pub y_nm: i64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DsnDesign {
    pub name: String,
    pub resolution: DsnResolution,
    pub layers: Vec<DsnLayer>,
    /// Board outline polygon in KiCad nm coordinates (y-down).
    pub boundary_nm: Vec<(i64, i64)>,
    pub via_names: Vec<String>,
    pub via_defs: Vec<DsnViaDef>,
    pub rules: DsnRules,
    pub planes: Vec<DsnPlane>,
    pub keepouts: Vec<DsnKeepout>,
    pub placements: Vec<DsnPlacement>,
    pub images: HashMap<String, DsnImage>,
    pub padstacks: HashMap<String, DsnPadstack>,
    pub nets: Vec<DsnNet>,
    pub netclasses: Vec<DsnNetClass>,
    #[serde(default)]
    pub wires: Vec<DsnWire>,
    #[serde(default)]
    pub placed_vias: Vec<DsnPlacedVia>,
}

fn parse_f64(s: &Sexpr) -> Result<f64, DsnError> {
    let tok = s
        .as_atom()
        .ok_or_else(|| DsnError::InvalidNumber("<list>".into()))?;
    tok.parse::<f64>()
        .map_err(|_| DsnError::InvalidNumber(tok.to_string()))
}

fn unit_to_nm(unit: &str) -> f64 {
    match unit.to_ascii_lowercase().as_str() {
        "nm" => 1.0,
        "um" => 1_000.0,
        "mm" => 1_000_000.0,
        "mil" => 25_400.0,
        "inch" | "in" => 25_400_000.0,
        _ => 1_000.0,
    }
}

/// Parses `(polygon|path|rect|circle <layer> ...)` into `(layer, DsnShapeGeom)` in KiCad y-down nm.
fn parse_shape_expr(
    expr: &[Sexpr],
    res: &DsnResolution,
) -> Result<Option<(String, DsnShapeGeom)>, DsnError> {
    let Some(kind) = expr.first().and_then(|s| s.as_atom()) else {
        return Ok(None);
    };
    let Some(layer) = expr.get(1).and_then(|s| s.as_atom()) else {
        return Ok(None);
    };
    let geom = match kind {
        "circle" => {
            if expr.len() < 3 {
                return Ok(None);
            }
            let dia = res.to_nm(parse_f64(&expr[2])?).abs();
            let (cx, cy) = if expr.len() >= 5 {
                (
                    res.to_nm(parse_f64(&expr[3])?),
                    -res.to_nm(parse_f64(&expr[4])?),
                )
            } else {
                (0, 0)
            };
            DsnShapeGeom::Circle {
                cx_nm: cx,
                cy_nm: cy,
                diameter_nm: dia,
            }
        }
        "rect" => {
            if expr.len() < 6 {
                return Ok(None);
            }
            let x0 = res.to_nm(parse_f64(&expr[2])?);
            let y0 = -res.to_nm(parse_f64(&expr[3])?);
            let x1 = res.to_nm(parse_f64(&expr[4])?);
            let y1 = -res.to_nm(parse_f64(&expr[5])?);
            DsnShapeGeom::Rect {
                x0_nm: x0.min(x1),
                y0_nm: y0.min(y1),
                x1_nm: x0.max(x1),
                y1_nm: y0.max(y1),
            }
        }
        "path" => {
            if expr.len() < 5 {
                return Ok(None);
            }
            let w = res.to_nm(parse_f64(&expr[2])?).abs();
            let mut pts = Vec::new();
            let mut idx = 3;
            while idx + 1 < expr.len() {
                let x = res.to_nm(parse_f64(&expr[idx])?);
                let y = -res.to_nm(parse_f64(&expr[idx + 1])?);
                pts.push((x, y));
                idx += 2;
            }
            DsnShapeGeom::Path {
                width_nm: w,
                points_nm: pts,
            }
        }
        "polygon" => {
            if expr.len() < 5 {
                return Ok(None);
            }
            // Format: (polygon <layer> <aperture_width> x1 y1 x2 y2 ...)
            let mut pts = Vec::new();
            let mut idx = 3;
            while idx + 1 < expr.len() {
                let x = res.to_nm(parse_f64(&expr[idx])?);
                let y = -res.to_nm(parse_f64(&expr[idx + 1])?);
                pts.push((x, y));
                idx += 2;
            }
            DsnShapeGeom::Polygon { points_nm: pts }
        }
        _ => return Ok(None),
    };
    Ok(Some((layer.to_string(), geom)))
}

/// Extract drill diameter (in nm) from KiCad via padstack names like `Via[0-3]_600:300_um`.
fn parse_via_drill_from_name(name: &str) -> Option<(i64, i64)> {
    let idx = name.find("]_")?;
    let rest = &name[idx + 2..];
    let (nums, unit) = if let Some(r) = rest.strip_suffix("_um") {
        (r, 1_000.0)
    } else if let Some(r) = rest.strip_suffix("_mm") {
        (r, 1_000_000.0)
    } else if let Some(r) = rest.strip_suffix("_mil") {
        (r, 25_400.0)
    } else {
        (rest, 1_000.0)
    };
    let mut parts = nums.split(':');
    let dia = parts.next()?.parse::<f64>().ok()?;
    let drill = parts.next()?.parse::<f64>().ok()?;
    Some(((dia * unit).round() as i64, (drill * unit).round() as i64))
}

fn parse_points_pairs(
    expr: &[Sexpr],
    start_idx: usize,
    res: &DsnResolution,
) -> Result<Vec<(i64, i64)>, DsnError> {
    let mut pts = Vec::new();
    let mut idx = start_idx;
    while idx + 1 < expr.len() {
        let x = res.to_nm(parse_f64(&expr[idx])?);
        let y = -res.to_nm(parse_f64(&expr[idx + 1])?);
        pts.push((x, y));
        idx += 2;
    }
    Ok(pts)
}

type ParsedKeepout = (String, String, DsnShapeGeom, Vec<Vec<(i64, i64)>>);

fn parse_keepout_entry(
    k_list: &[Sexpr],
    res: &DsnResolution,
) -> Result<Option<ParsedKeepout>, DsnError> {
    let kind = k_list
        .first()
        .and_then(|s| s.as_atom())
        .unwrap_or("keepout");
    let mut main: Option<(String, DsnShapeGeom)> = None;
    let mut holes: Vec<Vec<(i64, i64)>> = Vec::new();
    for item in k_list.iter().skip(1) {
        let Some(sub) = item.as_list() else { continue };
        if sub.first().and_then(|s| s.as_atom()) == Some("window") {
            for w_item in sub.iter().skip(1) {
                if let Some(w_sub) = w_item.as_list() {
                    if let Some((_, w_geom)) = parse_shape_expr(w_sub, res)? {
                        let (w_poly, _) = geom_to_polygon_and_circle(&w_geom);
                        if w_poly.len() >= 3 {
                            holes.push(w_poly);
                        }
                    }
                }
            }
            continue;
        }
        if main.is_none() {
            if let Some((layer, geom)) = parse_shape_expr(sub, res)? {
                main = Some((layer, geom));
            }
        }
    }
    Ok(main.map(|(layer, geom)| (kind.to_string(), layer, geom, holes)))
}

type PolygonAndCircle = (Vec<(i64, i64)>, Option<(i64, i64, i64)>);

fn geom_to_polygon_and_circle(geom: &DsnShapeGeom) -> PolygonAndCircle {
    match geom {
        DsnShapeGeom::Polygon { points_nm } => (points_nm.clone(), None),
        DsnShapeGeom::Path { points_nm, .. } => (points_nm.clone(), None),
        DsnShapeGeom::Rect {
            x0_nm,
            y0_nm,
            x1_nm,
            y1_nm,
        } => (
            vec![
                (*x0_nm, *y0_nm),
                (*x1_nm, *y0_nm),
                (*x1_nm, *y1_nm),
                (*x0_nm, *y1_nm),
            ],
            None,
        ),
        DsnShapeGeom::Circle {
            cx_nm,
            cy_nm,
            diameter_nm,
        } => {
            let r = (*diameter_nm / 2) as f64;
            let n = 16;
            let mut pts = Vec::with_capacity(n);
            for k in 0..n {
                let ang = 2.0 * std::f64::consts::PI * (k as f64) / (n as f64);
                pts.push((
                    *cx_nm + (r * ang.cos()).round() as i64,
                    *cy_nm + (r * ang.sin()).round() as i64,
                ));
            }
            (pts, Some((*cx_nm, *cy_nm, *diameter_nm)))
        }
    }
}

pub fn parse_dsn(input: &str) -> Result<DsnDesign, DsnError> {
    let root = parse_sexpr(input)?;
    let root_list = root.as_list().ok_or(DsnError::MissingSection("pcb"))?;
    let name = root_list
        .get(1)
        .and_then(|s| s.as_atom())
        .unwrap_or("design")
        .to_string();

    // Resolution
    let res = if let Some(res_expr) = root.child("resolution") {
        let unit = res_expr
            .get(1)
            .and_then(|s| s.as_atom())
            .unwrap_or("um")
            .to_string();
        let mult = res_expr
            .get(2)
            .and_then(|s| s.as_atom())
            .and_then(|s| s.parse::<i64>().ok())
            .unwrap_or(10);
        // In KiCad Specctra DSN `(resolution um 10)`, coordinates are in `unit` (um)
        // with fractional precision down to `1/multiplier` (0.1 um).
        let nm_per_unit = unit_to_nm(&unit);
        DsnResolution {
            unit,
            multiplier: mult,
            nm_per_unit,
        }
    } else {
        DsnResolution {
            unit: "um".to_string(),
            multiplier: 10,
            nm_per_unit: 100.0,
        }
    };

    // Structure
    let mut layers = Vec::new();
    let mut boundary_nm = Vec::new();
    let mut via_names = Vec::new();
    let mut rules = DsnRules::default();
    let mut planes = Vec::new();
    let mut keepouts = Vec::new();

    if let Some(st) = root.child("structure") {
        for item in st.iter().skip(1) {
            let Some(lst) = item.as_list() else { continue };
            match lst.first().and_then(|s| s.as_atom()) {
                Some("layer") => {
                    let lname = lst
                        .get(1)
                        .and_then(|s| s.as_atom())
                        .unwrap_or("")
                        .to_string();
                    let ltype = item
                        .child("type")
                        .and_then(|c| c.get(1))
                        .and_then(|s| s.as_atom())
                        .unwrap_or("signal")
                        .to_string();
                    let idx = item
                        .child("property")
                        .and_then(|p| {
                            p.iter().find_map(|c| {
                                c.as_list().filter(|l| {
                                    l.first().and_then(|a| a.as_atom()) == Some("index")
                                })
                            })
                        })
                        .and_then(|c| c.get(1))
                        .and_then(|s| s.as_atom())
                        .and_then(|s| s.parse::<usize>().ok())
                        .unwrap_or(layers.len());
                    layers.push(DsnLayer {
                        name: lname,
                        layer_type: ltype,
                        index: idx,
                    });
                }
                Some("boundary") => {
                    for sub in lst.iter().skip(1) {
                        if let Some(sl) = sub.as_list() {
                            match sl.first().and_then(|s| s.as_atom()) {
                                Some("path") if sl.len() >= 5 => {
                                    boundary_nm = parse_points_pairs(sl, 3, &res)?;
                                }
                                Some("rect") if sl.len() >= 6 => {
                                    let x0 = res.to_nm(parse_f64(&sl[2])?);
                                    let y0 = -res.to_nm(parse_f64(&sl[3])?);
                                    let x1 = res.to_nm(parse_f64(&sl[4])?);
                                    let y1 = -res.to_nm(parse_f64(&sl[5])?);
                                    boundary_nm = vec![
                                        (x0.min(x1), y0.min(y1)),
                                        (x0.max(x1), y0.min(y1)),
                                        (x0.max(x1), y0.max(y1)),
                                        (x0.min(x1), y0.max(y1)),
                                    ];
                                }
                                _ => {}
                            }
                        }
                    }
                }
                Some("via") => {
                    for v in lst.iter().skip(1) {
                        if let Some(vn) = v.as_atom() {
                            via_names.push(vn.to_string());
                        }
                    }
                }
                Some("rule") => {
                    parse_rule_block(lst, &res, &mut rules)?;
                }
                Some("plane") => {
                    let net_name = lst
                        .get(1)
                        .and_then(|s| s.as_atom())
                        .unwrap_or("")
                        .to_string();
                    for sub in lst.iter().skip(2) {
                        if let Some(sl) = sub.as_list() {
                            if let Some((layer, geom)) = parse_shape_expr(sl, &res)? {
                                let (poly, _) = geom_to_polygon_and_circle(&geom);
                                planes.push(DsnPlane {
                                    net_name: net_name.clone(),
                                    layer,
                                    polygon_nm: poly,
                                });
                            }
                        }
                    }
                }
                Some("keepout") | Some("wire_keepout") | Some("via_keepout") => {
                    if let Some((kind, layer, geom, holes_nm)) = parse_keepout_entry(lst, &res)? {
                        let (poly, circle) = geom_to_polygon_and_circle(&geom);
                        keepouts.push(DsnKeepout {
                            kind,
                            layer,
                            polygon_nm: poly,
                            holes_nm,
                            circle,
                        });
                    }
                }
                _ => {}
            }
        }
    }
    layers.sort_by_key(|l| l.index);

    // Placement
    let mut placements = Vec::new();
    if let Some(pl) = root.child("placement") {
        for item in pl.iter().skip(1) {
            let Some(comp_lst) = item.as_list() else {
                continue;
            };
            if comp_lst.first().and_then(|s| s.as_atom()) != Some("component") {
                continue;
            }
            let comp_name = comp_lst
                .get(1)
                .and_then(|s| s.as_atom())
                .unwrap_or("")
                .to_string();
            for p_item in comp_lst.iter().skip(2) {
                let Some(p_lst) = p_item.as_list() else {
                    continue;
                };
                if p_lst.first().and_then(|s| s.as_atom()) != Some("place") || p_lst.len() < 6 {
                    continue;
                }
                let reference = p_lst[1].as_atom().unwrap_or("").to_string();
                let x_nm = res.to_nm(parse_f64(&p_lst[2])?);
                let y_nm = -res.to_nm(parse_f64(&p_lst[3])?);
                let front = p_lst[4].as_atom().unwrap_or("front") == "front";
                let rotation_deg = parse_f64(&p_lst[5])?;
                placements.push(DsnPlacement {
                    component: comp_name.clone(),
                    reference,
                    x_nm,
                    y_nm,
                    front,
                    rotation_deg,
                });
            }
        }
    }

    // Library (images + padstacks)
    let mut images = HashMap::new();
    let mut padstacks = HashMap::new();
    if let Some(lib) = root.child("library") {
        for item in lib.iter().skip(1) {
            let Some(lst) = item.as_list() else { continue };
            match lst.first().and_then(|s| s.as_atom()) {
                Some("image") => {
                    let iname = lst
                        .get(1)
                        .and_then(|s| s.as_atom())
                        .unwrap_or("")
                        .to_string();
                    let mut pins = Vec::new();
                    let mut iko = Vec::new();
                    for sub in lst.iter().skip(2) {
                        let Some(sl) = sub.as_list() else { continue };
                        match sl.first().and_then(|s| s.as_atom()) {
                            Some("pin") => {
                                let padstack = sl
                                    .get(1)
                                    .and_then(|s| s.as_atom())
                                    .unwrap_or("")
                                    .to_string();
                                let mut idx = 2;
                                let mut rotate_deg = 0.0;
                                if let Some(rot_lst) = sl.get(idx).and_then(|s| s.as_list()) {
                                    if rot_lst.first().and_then(|s| s.as_atom()) == Some("rotate") {
                                        if let Some(val) = rot_lst.get(1) {
                                            rotate_deg = parse_f64(val)?;
                                        }
                                        idx += 1;
                                    }
                                }
                                if idx + 2 < sl.len() {
                                    let pin_num = sl[idx].as_atom().unwrap_or("").to_string();
                                    let x_nm = res.to_nm(parse_f64(&sl[idx + 1])?);
                                    let y_nm = -res.to_nm(parse_f64(&sl[idx + 2])?);
                                    pins.push(DsnPin {
                                        padstack,
                                        pin_num,
                                        x_nm,
                                        y_nm,
                                        rotate_deg,
                                    });
                                }
                            }
                            Some("keepout") | Some("wire_keepout") | Some("via_keepout") => {
                                if let Some((kind, layer, geom, _holes)) =
                                    parse_keepout_entry(sl, &res)?
                                {
                                    iko.push(DsnImageKeepout { kind, layer, geom });
                                }
                            }
                            _ => {}
                        }
                    }
                    images.insert(
                        iname.clone(),
                        DsnImage {
                            name: iname,
                            pins,
                            keepouts: iko,
                        },
                    );
                }
                Some("padstack") => {
                    let pname = lst
                        .get(1)
                        .and_then(|s| s.as_atom())
                        .unwrap_or("")
                        .to_string();
                    let mut shapes = Vec::new();
                    for sub in lst.iter().skip(2) {
                        let Some(sl) = sub.as_list() else { continue };
                        if sl.first().and_then(|s| s.as_atom()) == Some("shape") {
                            if let Some(geom_lst) = sl.get(1).and_then(|s| s.as_list()) {
                                if let Some((layer, geom)) = parse_shape_expr(geom_lst, &res)? {
                                    shapes.push(DsnPadShape { layer, geom });
                                }
                            }
                        }
                    }
                    let drill_nm = parse_via_drill_from_name(&pname).map(|(_, d)| d);
                    padstacks.insert(
                        pname.clone(),
                        DsnPadstack {
                            name: pname,
                            shapes,
                            drill_nm,
                        },
                    );
                }
                _ => {}
            }
        }
    }

    // Build typed via definitions
    let mut via_defs = Vec::new();
    for vn in &via_names {
        let Some(ps) = padstacks.get(vn) else {
            continue;
        };
        let parsed = parse_via_drill_from_name(vn);
        let mut dia = parsed.map(|(d, _)| d).unwrap_or(600_000);
        let drill = parsed.map(|(_, dr)| dr).unwrap_or(dia / 2);
        let mut vlayers = Vec::new();
        for sh in &ps.shapes {
            vlayers.push(sh.layer.clone());
            if let DsnShapeGeom::Circle { diameter_nm, .. } = sh.geom {
                dia = dia.max(diameter_nm);
            }
        }
        if vlayers.is_empty() {
            vlayers = layers.iter().map(|l| l.name.clone()).collect();
        }
        via_defs.push(DsnViaDef {
            name: vn.clone(),
            diameter_nm: dia,
            drill_nm: drill,
            layers: vlayers,
        });
    }

    // Network
    let mut nets = Vec::new();
    let mut netclasses = Vec::new();
    if let Some(nw) = root.child("network") {
        for item in nw.iter().skip(1) {
            let Some(lst) = item.as_list() else { continue };
            match lst.first().and_then(|s| s.as_atom()) {
                Some("net") => {
                    let nname = lst
                        .get(1)
                        .and_then(|s| s.as_atom())
                        .unwrap_or("")
                        .to_string();
                    let mut npins = Vec::new();
                    if let Some(pins_lst) = item.child("pins") {
                        for p in pins_lst.iter().skip(1) {
                            if let Some(tok) = p.as_atom() {
                                if let Some((r, pin)) = split_ref_pin(tok) {
                                    npins.push((r.to_string(), pin.to_string()));
                                }
                            }
                        }
                    }
                    nets.push(DsnNet {
                        name: nname,
                        pins: npins,
                    });
                }
                Some("class") => {
                    let cname = lst
                        .get(1)
                        .and_then(|s| s.as_atom())
                        .unwrap_or("default")
                        .to_string();
                    let mut cnets = Vec::new();
                    let mut width_nm = rules.width_nm;
                    let mut clearance_nm = rules.clearance_nm;
                    let mut use_vias = Vec::new();
                    for sub in lst.iter().skip(2) {
                        match sub {
                            Sexpr::Atom(a) => cnets.push(a.clone()),
                            Sexpr::List(sl) => match sl.first().and_then(|s| s.as_atom()) {
                                Some("rule") => {
                                    let mut cr = DsnRules {
                                        width_nm,
                                        clearance_nm,
                                        ..Default::default()
                                    };
                                    parse_rule_block(sl, &res, &mut cr)?;
                                    width_nm = cr.width_nm;
                                    clearance_nm = cr.clearance_nm;
                                }
                                Some("circuit") => {
                                    for c_sub in sl.iter().skip(1) {
                                        if let Some(cl) = c_sub.as_list() {
                                            if cl.first().and_then(|s| s.as_atom())
                                                == Some("use_via")
                                            {
                                                for v in cl.iter().skip(1) {
                                                    if let Some(vn) = v.as_atom() {
                                                        use_vias.push(vn.to_string());
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                                _ => {}
                            },
                        }
                    }
                    netclasses.push(DsnNetClass {
                        name: cname,
                        nets: cnets,
                        width_nm,
                        clearance_nm,
                        use_vias,
                    });
                }
                _ => {}
            }
        }
    }

    // Optional pre-existing `(wiring ...)` section (for incremental routing).
    let mut wires = Vec::new();
    let mut placed_vias = Vec::new();
    if let Some(wr) = root.child("wiring") {
        for item in wr.iter().skip(1) {
            let Some(lst) = item.as_list() else { continue };
            match lst.first().and_then(|s| s.as_atom()) {
                Some("wire") => {
                    let net_name = item
                        .child("net")
                        .and_then(|n| n.get(1))
                        .and_then(|s| s.as_atom())
                        .unwrap_or("")
                        .to_string();
                    if let Some(path_lst) = item.child("path") {
                        if let Some((
                            layer,
                            DsnShapeGeom::Path {
                                width_nm,
                                points_nm,
                            },
                        )) = parse_shape_expr(path_lst, &res)?
                        {
                            if points_nm.len() >= 2 {
                                wires.push(DsnWire {
                                    net_name,
                                    layer,
                                    width_nm,
                                    points_nm,
                                });
                            }
                        }
                    }
                }
                Some("via") if lst.len() >= 4 => {
                    let padstack = lst[1].as_atom().unwrap_or("").to_string();
                    let x_nm = res.to_nm(parse_f64(&lst[2])?);
                    let y_nm = -res.to_nm(parse_f64(&lst[3])?);
                    let net_name = item
                        .child("net")
                        .and_then(|n| n.get(1))
                        .and_then(|s| s.as_atom())
                        .unwrap_or("")
                        .to_string();
                    placed_vias.push(DsnPlacedVia {
                        net_name,
                        padstack,
                        x_nm,
                        y_nm,
                    });
                }
                _ => {}
            }
        }
    }

    Ok(DsnDesign {
        name,
        resolution: res,
        layers,
        boundary_nm,
        via_names,
        via_defs,
        rules,
        planes,
        keepouts,
        placements,
        images,
        padstacks,
        nets,
        netclasses,
        wires,
        placed_vias,
    })
}

fn split_ref_pin(tok: &str) -> Option<(&str, &str)> {
    // KiCad exports `U1-A1` or `REF-1`; split on last `-`.
    let idx = tok.rfind('-')?;
    Some((&tok[..idx], &tok[idx + 1..]))
}

fn parse_rule_block(
    lst: &[Sexpr],
    res: &DsnResolution,
    rules: &mut DsnRules,
) -> Result<(), DsnError> {
    for sub in lst.iter().skip(1) {
        let Some(sl) = sub.as_list() else { continue };
        match sl.first().and_then(|s| s.as_atom()) {
            Some("width") if sl.len() >= 2 => {
                rules.width_nm = res.to_nm(parse_f64(&sl[1])?).abs();
            }
            Some("clearance") if sl.len() >= 2 => {
                let clr = res.to_nm(parse_f64(&sl[1])?).abs();
                if let Some(t) = sl.get(2).and_then(|x| x.as_list()) {
                    if t.first().and_then(|x| x.as_atom()) == Some("type") {
                        let tname = t.get(1).and_then(|x| x.as_atom()).unwrap_or("");
                        if tname == "smd_smd" {
                            rules.smd_smd_clearance_nm = Some(clr);
                            continue;
                        }
                    }
                }
                rules.clearance_nm = clr;
            }
            _ => {}
        }
    }
    Ok(())
}

/// Transform a point `(px_nm, py_nm)` in image-local KiCad y-down coords into board KiCad y-down coords.
/// In Specctra DSN (y-up space): `back` flips across the Y axis (`x -> -x`), then CCW rotate by `rotation_deg`,
/// then translate to placement origin, then flip Y back to KiCad y-down.
pub fn transform_image_point(px_nm: i64, py_nm: i64, pl: &DsnPlacement) -> (i64, i64) {
    let mut x = px_nm as f64;
    let y = -(py_nm as f64);
    if !pl.front {
        x = -x;
    }
    let rad = pl.rotation_deg.to_radians();
    let (s, c) = rad.sin_cos();
    let rx = x * c - y * s;
    let ry = x * s + y * c;
    let dsn_px = pl.x_nm as f64;
    let dsn_py = -(pl.y_nm as f64);
    let bx = dsn_px + rx;
    let by = -(dsn_py + ry);
    (bx.round() as i64, by.round() as i64)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_via_drill_from_kicad_name() {
        assert_eq!(
            parse_via_drill_from_name("Via[0-3]_600:300_um"),
            Some((600_000, 300_000))
        );
        assert_eq!(
            parse_via_drill_from_name("Via[0-5]_500:300_um"),
            Some((500_000, 300_000))
        );
    }

    #[test]
    fn parses_dsn_wiring_section() {
        let s = r#"
        (pcb inc
          (resolution um 10)
          (structure
            (layer F.Cu (type signal))
            (layer B.Cu (type signal))
            (boundary (path pcb 0 0 0 10000 0 10000 -10000 0 -10000 0 0))
            (rule (width 200) (clearance 150))
          )
          (placement)
          (library)
          (network (net SIG (pins R1-1 R2-1)))
          (wiring
            (wire (path F.Cu 250 1000 -2000 3000 -2000 3000 -4000) (net SIG))
            (via Via[0-1]_600:300_um 3000 -4000 (net SIG))
          )
        )
        "#;
        let d = parse_dsn(s).unwrap();
        assert_eq!(d.wires.len(), 1);
        assert_eq!(d.wires[0].net_name, "SIG");
        assert_eq!(d.wires[0].width_nm, 250_000);
        assert_eq!(
            d.wires[0].points_nm,
            vec![
                (1_000_000, 2_000_000),
                (3_000_000, 2_000_000),
                (3_000_000, 4_000_000)
            ]
        );
        assert_eq!(d.placed_vias.len(), 1);
        assert_eq!(d.placed_vias[0].x_nm, 3_000_000);
        assert_eq!(d.placed_vias[0].y_nm, 4_000_000);
    }

    #[test]
    fn parses_keepout_window_holes() {
        let s = r#"
        (pcb ko_hole
          (resolution um 10)
          (structure
            (layer F.Cu (type signal))
            (boundary (path pcb 0 0 0 10000 0 10000 -10000 0 -10000 0 0))
            (keepout "" (polygon F.Cu 0 0 0 10000 0 10000 -10000 0 -10000 0 0)
              (window (polygon F.Cu 0 1000 -1000 9000 -1000 9000 -9000 1000 -9000 1000 -1000))
            )
            (rule (width 200) (clearance 150))
          )
          (placement)
          (library)
          (network)
        )
        "#;
        let d = parse_dsn(s).unwrap();
        assert_eq!(d.keepouts.len(), 1);
        assert_eq!(d.keepouts[0].holes_nm.len(), 1);
        assert_eq!(d.keepouts[0].holes_nm[0].len(), 5);
    }
}
