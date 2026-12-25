//! Clean-room analytical stackup model & impedance solver (Hammerstad-Jensen microstrip,
//! Wadell/Cohn stripline, and edge-coupled differential pairs).

use crate::ir::NetId;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StackupLayerKind {
    Copper,
    Dielectric,
    SolderMask,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StackupLayer {
    pub name: String,
    pub kind: StackupLayerKind,
    pub thickness_nm: i64,
    #[serde(default = "default_er")]
    pub epsilon_r: f64,
}

fn default_er() -> f64 {
    4.4
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StackupIR {
    pub source: String,
    pub layers: Vec<StackupLayer>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum TransmissionLineGeom {
    Microstrip {
        h_nm: i64,
        t_nm: i64,
        er: f64,
    },
    EmbeddedMicrostrip {
        h_nm: i64,
        h_above_nm: i64,
        t_nm: i64,
        er: f64,
    },
    Stripline {
        h1_nm: i64,
        h2_nm: i64,
        t_nm: i64,
        er: f64,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ImpedanceSolution {
    pub name: String,
    pub kind: String,
    pub layer: String,
    pub geometry: String,
    pub h_um: f64,
    pub er: f64,
    pub width_nm: i64,
    pub gap_nm: Option<i64>,
    pub target_ohm: f64,
    pub achieved_ohm: f64,
    pub error_ohm: f64,
    pub clamped: bool,
    #[serde(default = "default_verified")]
    pub verified: bool,
    #[serde(default = "default_imp_status")]
    pub status: String,
    #[serde(default)]
    pub net_ids: Vec<NetId>,
}

fn default_verified() -> bool {
    false
}

fn default_imp_status() -> String {
    "planned".to_string()
}

impl StackupIR {
    /// Synthesize a standard FR4/7628 stackup when a `.kicad_pcb` omits `(stackup ...)`.
    pub fn default_fr4(cu_layers: &[String]) -> Self {
        let mut layers = Vec::new();
        let n = cu_layers.len();
        if n <= 2 {
            let f = cu_layers.first().cloned().unwrap_or_else(|| "F.Cu".into());
            let b = cu_layers.get(1).cloned().unwrap_or_else(|| "B.Cu".into());
            layers.push(StackupLayer {
                name: f,
                kind: StackupLayerKind::Copper,
                thickness_nm: 35_000,
                epsilon_r: 1.0,
            });
            layers.push(StackupLayer {
                name: "dielectric 1".into(),
                kind: StackupLayerKind::Dielectric,
                thickness_nm: 1_530_000,
                epsilon_r: 4.5,
            });
            layers.push(StackupLayer {
                name: b,
                kind: StackupLayerKind::Copper,
                thickness_nm: 35_000,
                epsilon_r: 1.0,
            });
        } else if n == 4 {
            // Standard JLCPCB 4L 7628 stackup (1.6 mm total).
            let specs = [
                (cu_layers[0].as_str(), StackupLayerKind::Copper, 35_000, 1.0),
                ("dielectric 1", StackupLayerKind::Dielectric, 210_400, 4.4),
                (cu_layers[1].as_str(), StackupLayerKind::Copper, 15_200, 1.0),
                ("dielectric 2", StackupLayerKind::Dielectric, 1_065_000, 4.6),
                (cu_layers[2].as_str(), StackupLayerKind::Copper, 15_200, 1.0),
                ("dielectric 3", StackupLayerKind::Dielectric, 210_400, 4.4),
                (cu_layers[3].as_str(), StackupLayerKind::Copper, 35_000, 1.0),
            ];
            for (name, kind, thickness_nm, epsilon_r) in specs {
                layers.push(StackupLayer {
                    name: name.to_string(),
                    kind,
                    thickness_nm,
                    epsilon_r,
                });
            }
        } else {
            // Standard symmetric 6L+ FR4 stackup (~1.6 mm total).
            let inner_gaps = n.saturating_sub(3);
            let outer_h = 100_000i64; // 0.10 mm prepreg
            let inner_h = if inner_gaps > 0 {
                (1_250_000i64 / inner_gaps as i64).max(150_000)
            } else {
                200_000
            };
            for (i, cname) in cu_layers.iter().enumerate() {
                let is_outer = i == 0 || i + 1 == n;
                layers.push(StackupLayer {
                    name: cname.clone(),
                    kind: StackupLayerKind::Copper,
                    thickness_nm: if is_outer { 35_000 } else { 15_200 },
                    epsilon_r: 1.0,
                });
                if i + 1 < n {
                    let is_outer_gap = i == 0 || i + 2 == n;
                    layers.push(StackupLayer {
                        name: format!("dielectric {}", i + 1),
                        kind: StackupLayerKind::Dielectric,
                        thickness_nm: if is_outer_gap { outer_h } else { inner_h },
                        epsilon_r: if is_outer_gap { 4.3 } else { 4.5 },
                    });
                }
            }
        }
        Self {
            source: "default_fr4".to_string(),
            layers,
        }
    }

    pub fn from_override(layers: Vec<StackupLayer>) -> Self {
        Self {
            source: "override".to_string(),
            layers,
        }
    }

    /// Distance and effective dielectric constant between stackup indices `(a, b)` (exclusive of copper `a`,`b`).
    fn dielectric_between(&self, a: usize, b: usize) -> Option<(i64, f64)> {
        let (lo, hi) = if a < b { (a, b) } else { (b, a) };
        let mut h_sum = 0i64;
        let mut er_weighted = 0.0f64;
        for l in &self.layers[(lo + 1)..hi] {
            if l.kind == StackupLayerKind::Dielectric && l.thickness_nm > 0 {
                h_sum += l.thickness_nm;
                let er = if l.epsilon_r.is_finite() && l.epsilon_r > 1.0 {
                    l.epsilon_r
                } else {
                    4.4
                };
                er_weighted += (l.thickness_nm as f64) * er;
            }
        }
        if h_sum <= 0 {
            None
        } else {
            Some((h_sum, er_weighted / (h_sum as f64)))
        }
    }

    /// Determine microstrip or stripline geometry for `layer_name` against `ref_layers`.
    /// If `ref_layers` is empty, uses the nearest copper plane layer above/below.
    pub fn copper_geometry(
        &self,
        layer_name: &str,
        ref_layers: &[String],
    ) -> Option<TransmissionLineGeom> {
        let cu_idx = self
            .layers
            .iter()
            .position(|l| l.kind == StackupLayerKind::Copper && l.name == layer_name)?;
        let t_nm = self.layers[cu_idx].thickness_nm.max(15_000);

        let is_ref = |idx: usize| -> bool {
            if self.layers[idx].kind != StackupLayerKind::Copper || idx == cu_idx {
                return false;
            }
            if ref_layers.is_empty() {
                true
            } else {
                ref_layers.iter().any(|r| r == &self.layers[idx].name)
            }
        };

        let above = (0..cu_idx).rev().find(|&i| is_ref(i));
        let below = ((cu_idx + 1)..self.layers.len()).find(|&i| is_ref(i));

        let is_outer = !self.layers[..cu_idx]
            .iter()
            .any(|l| l.kind == StackupLayerKind::Copper)
            || !self.layers[(cu_idx + 1)..]
                .iter()
                .any(|l| l.kind == StackupLayerKind::Copper);

        match (above, below) {
            (Some(a), Some(b)) => {
                let (h1, er1) = self.dielectric_between(a, cu_idx)?;
                let (h2, er2) = self.dielectric_between(cu_idx, b)?;
                let er = (h1 as f64 * er1 + h2 as f64 * er2) / ((h1 + h2) as f64);
                Some(TransmissionLineGeom::Stripline {
                    h1_nm: h1,
                    h2_nm: h2,
                    t_nm,
                    er,
                })
            }
            (Some(a), None) => {
                let (h, er) = self.dielectric_between(a, cu_idx)?;
                if is_outer {
                    Some(TransmissionLineGeom::Microstrip { h_nm: h, t_nm, er })
                } else {
                    let h_above = self.layers[(cu_idx + 1)..]
                        .iter()
                        .filter(|l| l.kind == StackupLayerKind::Dielectric && l.thickness_nm > 0)
                        .map(|l| l.thickness_nm)
                        .sum::<i64>()
                        .max(t_nm);
                    Some(TransmissionLineGeom::EmbeddedMicrostrip {
                        h_nm: h,
                        h_above_nm: h_above,
                        t_nm,
                        er,
                    })
                }
            }
            (None, Some(b)) => {
                let (h, er) = self.dielectric_between(cu_idx, b)?;
                if is_outer {
                    Some(TransmissionLineGeom::Microstrip { h_nm: h, t_nm, er })
                } else {
                    let h_above = self.layers[..cu_idx]
                        .iter()
                        .filter(|l| l.kind == StackupLayerKind::Dielectric && l.thickness_nm > 0)
                        .map(|l| l.thickness_nm)
                        .sum::<i64>()
                        .max(t_nm);
                    Some(TransmissionLineGeom::EmbeddedMicrostrip {
                        h_nm: h,
                        h_above_nm: h_above,
                        t_nm,
                        er,
                    })
                }
            }
            (None, None) => None,
        }
    }
}

/// Hammerstad-Jensen microstrip characteristic impedance (Ohms).
pub fn microstrip_z0(w_mm: f64, h_mm: f64, t_mm: f64, er: f64) -> f64 {
    let w = w_mm.max(1e-4);
    let h = h_mm.max(1e-4);
    let t = t_mm.max(0.0);
    // Copper thickness effective-width correction (IPC-2141 / Hammerstad-Jensen).
    let w_eff = if t > 0.0 {
        let ratio = (t / h).max(1e-6);
        let delta = (t / std::f64::consts::PI)
            * (1.0 + (2.0 * h / t).max(1.0).ln())
            * (0.5 * (1.0 + (1.0 / (ratio.sqrt() * 2.0 + 1.0)))).min(1.0);
        w + delta * ((er + 1.0) / (2.0 * er))
    } else {
        w
    };
    let u = (w_eff / h).max(0.01);
    let a = 1.0
        + (1.0 / 49.0) * ((u.powi(4) + (u / 52.0).powi(2)) / (u.powi(4) + 0.432)).ln()
        + (1.0 / 18.7) * (1.0 + (u / 18.1).powi(3)).ln();
    let b = 0.564 * ((er - 0.9) / (er + 3.0)).powf(0.053);
    let ee = (er + 1.0) * 0.5 + (er - 1.0) * 0.5 * (1.0 + 10.0 / u).powf(-a * b);
    let f_u = 6.0 + (2.0 * std::f64::consts::PI - 6.0) * (-(30.666 / u).powf(0.7528)).exp();
    let z0_air = (376.7303 / (2.0 * std::f64::consts::PI))
        * (f_u / u + (1.0 + (2.0 / u).powi(2)).sqrt()).ln();
    z0_air / ee.sqrt()
}

/// IPC-2141A / Wadell embedded microstrip impedance (inner layer with one reference plane).
pub fn embedded_microstrip_z0(w_mm: f64, h_mm: f64, h_above_mm: f64, t_mm: f64, er: f64) -> f64 {
    let h = h_mm.max(1e-4);
    let b_tot = h + h_above_mm.max(0.0);
    let er_emb = (er * (1.0 - (-1.55 * b_tot / h).exp())).max(1.0);
    let z0_surf = microstrip_z0(w_mm, h, t_mm, er);
    let ee_surf = {
        let w = w_mm.max(1e-4);
        let u = (w / h).max(0.01);
        let a = 1.0
            + (1.0 / 49.0) * ((u.powi(4) + (u / 52.0).powi(2)) / (u.powi(4) + 0.432)).ln()
            + (1.0 / 18.7) * (1.0 + (u / 18.1).powi(3)).ln();
        let b = 0.564 * ((er - 0.9) / (er + 3.0)).powf(0.053);
        (er + 1.0) * 0.5 + (er - 1.0) * 0.5 * (1.0 + 10.0 / u).powf(-a * b)
    };
    let ee_emb = ee_surf + (er_emb - ee_surf) * (1.0 - (-1.55 * h_above_mm.max(0.0) / h).exp());
    z0_surf * (ee_surf / ee_emb.max(1.0)).sqrt()
}

/// Finite-thickness symmetric stripline impedance (Wheeler 1978 / Wadell Eq. 3.5.1.1-3.5.1.6).
/// `b_mm` is the full ground-to-ground spacing (`h1 + h2 + t`).
pub fn stripline_sym_z0(w_mm: f64, b_mm: f64, t_mm: f64, er: f64) -> f64 {
    let w = w_mm.max(1e-4);
    let t = t_mm.max(1e-5);
    let h = (b_mm - t).max(1e-4); // total dielectric thickness = h1 + h2
    let m = 6.0 * h / (3.0 * h + t);
    let t1 = (t / (2.0 * h + t)).powi(2);
    let t2 = (t / (4.0 * std::f64::consts::PI * (w + 1.1 * t))).powf(m);
    let delta_w = (t / std::f64::consts::PI) * (1.0 - 0.5 * (t1 + t2).max(1e-30).ln());
    let w_eff = (w + delta_w).max(1e-4);
    let x = 4.0 * h / (std::f64::consts::PI * w_eff);
    (30.0 / er.sqrt()) * (1.0 + x * (2.0 * x + (4.0 * x * x + 6.27).sqrt())).ln()
}

/// Continuous symmetric/asymmetric stripline characteristic impedance (Ohms).
/// Uses the smooth harmonic average of the two equivalent symmetric striplines (`b1=2*h1+t`, `b2=2*h2+t`).
pub fn stripline_z0(w_mm: f64, h1_mm: f64, h2_mm: f64, t_mm: f64, er: f64) -> f64 {
    let w = w_mm.max(1e-4);
    let t = t_mm.max(1e-5);
    let h1 = h1_mm.max(1e-4);
    let h2 = h2_mm.max(1e-4);
    let z1 = stripline_sym_z0(w, 2.0 * h1 + t, t, er);
    let z2 = stripline_sym_z0(w, 2.0 * h2 + t, t, er);
    2.0 * z1 * z2 / (z1 + z2).max(1e-6)
}

/// Edge-coupled differential microstrip impedance (Ohms).
pub fn diff_microstrip_zdiff(w_mm: f64, s_mm: f64, h_mm: f64, t_mm: f64, er: f64) -> f64 {
    let z0 = microstrip_z0(w_mm, h_mm, t_mm, er);
    2.0 * z0 * (1.0 - 0.48 * (-0.96 * s_mm / h_mm.max(1e-4)).exp())
}

/// Edge-coupled differential stripline impedance (Ohms).
pub fn diff_stripline_zdiff(
    w_mm: f64,
    s_mm: f64,
    h1_mm: f64,
    h2_mm: f64,
    t_mm: f64,
    er: f64,
) -> f64 {
    let z0 = stripline_z0(w_mm, h1_mm, h2_mm, t_mm, er);
    let b = (h1_mm + h2_mm + t_mm).max(1e-4);
    2.0 * z0 * (1.0 - 0.347 * (-2.9 * s_mm / b).exp())
}

fn eval_single(geom: &TransmissionLineGeom, w_nm: i64) -> f64 {
    let w_mm = w_nm as f64 / 1e6;
    match *geom {
        TransmissionLineGeom::Microstrip { h_nm, t_nm, er } => {
            microstrip_z0(w_mm, h_nm as f64 / 1e6, t_nm as f64 / 1e6, er)
        }
        TransmissionLineGeom::EmbeddedMicrostrip {
            h_nm,
            h_above_nm,
            t_nm,
            er,
        } => embedded_microstrip_z0(
            w_mm,
            h_nm as f64 / 1e6,
            h_above_nm as f64 / 1e6,
            t_nm as f64 / 1e6,
            er,
        ),
        TransmissionLineGeom::Stripline {
            h1_nm,
            h2_nm,
            t_nm,
            er,
        } => stripline_z0(
            w_mm,
            h1_nm as f64 / 1e6,
            h2_nm as f64 / 1e6,
            t_nm as f64 / 1e6,
            er,
        ),
    }
}

fn eval_diff(geom: &TransmissionLineGeom, w_nm: i64, gap_nm: i64) -> f64 {
    let w_mm = w_nm as f64 / 1e6;
    let s_mm = gap_nm as f64 / 1e6;
    match *geom {
        TransmissionLineGeom::Microstrip { h_nm, t_nm, er } => {
            diff_microstrip_zdiff(w_mm, s_mm, h_nm as f64 / 1e6, t_nm as f64 / 1e6, er)
        }
        TransmissionLineGeom::EmbeddedMicrostrip {
            h_nm,
            h_above_nm,
            t_nm,
            er,
        } => {
            let z0 = embedded_microstrip_z0(
                w_mm,
                h_nm as f64 / 1e6,
                h_above_nm as f64 / 1e6,
                t_nm as f64 / 1e6,
                er,
            );
            2.0 * z0 * (1.0 - 0.48 * (-0.96 * s_mm / (h_nm as f64 / 1e6).max(1e-4)).exp())
        }
        TransmissionLineGeom::Stripline {
            h1_nm,
            h2_nm,
            t_nm,
            er,
        } => diff_stripline_zdiff(
            w_mm,
            s_mm,
            h1_nm as f64 / 1e6,
            h2_nm as f64 / 1e6,
            t_nm as f64 / 1e6,
            er,
        ),
    }
}

fn round_5um(nm: i64) -> i64 {
    ((nm + 2_500) / 5_000) * 5_000
}

fn geom_meta(geom: &TransmissionLineGeom) -> (&'static str, f64, f64) {
    match *geom {
        TransmissionLineGeom::Microstrip { h_nm, er, .. } => {
            ("microstrip", h_nm as f64 / 1000.0, er)
        }
        TransmissionLineGeom::EmbeddedMicrostrip { h_nm, er, .. } => {
            ("embedded_microstrip", h_nm as f64 / 1000.0, er)
        }
        TransmissionLineGeom::Stripline {
            h1_nm, h2_nm, er, ..
        } => ("stripline", (h1_nm + h2_nm) as f64 / 1000.0, er),
    }
}

/// Solve single-ended trace width (rounded to 5 µm, clamped to `[min_w_nm, max_w_nm]`).
pub fn solve_single_ended_width_nm(
    name: &str,
    layer: &str,
    geom: &TransmissionLineGeom,
    target_ohm: f64,
    min_w_nm: i64,
    max_w_nm: i64,
) -> ImpedanceSolution {
    let lo_lim = min_w_nm.max(50_000);
    let hi_lim = max_w_nm.max(lo_lim);
    let mut lo = lo_lim as f64;
    let mut hi = hi_lim as f64;
    // Monotonically decreasing: larger width -> lower impedance.
    for _ in 0..32 {
        let mid = 0.5 * (lo + hi);
        let z = eval_single(geom, mid.round() as i64);
        if z > target_ohm {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let raw_w = 0.5 * (lo + hi);
    let w_nm = round_5um(raw_w.round() as i64).clamp(lo_lim, hi_lim);
    let achieved = eval_single(geom, w_nm);
    let (gname, h_um, er) = geom_meta(geom);
    let clamped = (w_nm == lo_lim || w_nm == hi_lim) && (achieved - target_ohm).abs() > 2.0;
    ImpedanceSolution {
        name: name.to_string(),
        kind: "single_ended".to_string(),
        layer: layer.to_string(),
        geometry: gname.to_string(),
        h_um: (h_um * 10.0).round() / 10.0,
        er: (er * 100.0).round() / 100.0,
        width_nm: w_nm,
        gap_nm: None,
        target_ohm,
        achieved_ohm: (achieved * 100.0).round() / 100.0,
        error_ohm: ((achieved - target_ohm) * 100.0).round() / 100.0,
        clamped,
        verified: false,
        status: "planned".to_string(),
        net_ids: Vec::new(),
    }
}

/// Solve edge-coupled differential-pair `(width_nm, gap_nm)` (5 µm grid, clamped).
#[allow(clippy::too_many_arguments)]
pub fn solve_diff_pair_nm(
    name: &str,
    layer: &str,
    geom: &TransmissionLineGeom,
    target_zdiff_ohm: f64,
    preferred_gap_nm: Option<i64>,
    min_w_nm: i64,
    min_gap_nm: i64,
    max_w_nm: i64,
) -> ImpedanceSolution {
    let lo_lim = min_w_nm.max(50_000);
    let hi_lim = max_w_nm.max(lo_lim);
    let gap_nm =
        round_5um(preferred_gap_nm.unwrap_or(min_gap_nm.max(150_000))).max(min_gap_nm.max(100_000));
    let mut lo = lo_lim as f64;
    let mut hi = hi_lim as f64;
    for _ in 0..32 {
        let mid = 0.5 * (lo + hi);
        let z = eval_diff(geom, mid.round() as i64, gap_nm);
        if z > target_zdiff_ohm {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let w_nm = round_5um((0.5 * (lo + hi)).round() as i64).clamp(lo_lim, hi_lim);
    let achieved = eval_diff(geom, w_nm, gap_nm);
    let (gname, h_um, er) = geom_meta(geom);
    let clamped = (w_nm == lo_lim || w_nm == hi_lim) && (achieved - target_zdiff_ohm).abs() > 2.0;
    ImpedanceSolution {
        name: name.to_string(),
        kind: "differential".to_string(),
        layer: layer.to_string(),
        geometry: gname.to_string(),
        h_um: (h_um * 10.0).round() / 10.0,
        er: (er * 100.0).round() / 100.0,
        width_nm: w_nm,
        gap_nm: Some(gap_nm),
        target_ohm: target_zdiff_ohm,
        achieved_ohm: (achieved * 100.0).round() / 100.0,
        error_ohm: ((achieved - target_zdiff_ohm) * 100.0).round() / 100.0,
        clamped,
        verified: false,
        status: "planned".to_string(),
        net_ids: Vec::new(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stripline_golden_reference_and_continuity() {
        // Golden vector (Wheeler 1978 / Wadell finite-thickness symmetric stripline):
        // w = 300 um, h1 = h2 = 200 um, t = 15.2 um, er = 4.4 => ~35.85 ohm
        let z_sym = stripline_z0(0.300, 0.200, 0.200, 0.0152, 4.4);
        assert!(
            (35.0..=36.8).contains(&z_sym),
            "symmetric stripline golden vector out of range: {z_sym:.3} ohm"
        );
        // Continuity across 2% asymmetry threshold (Astra vector):
        let z1 = stripline_z0(0.200, 0.0977, 0.1023, 0.035, 4.4);
        let z2 = stripline_z0(0.200, 0.0976, 0.1024, 0.035, 4.4);
        assert!(
            (z1 - z2).abs() < 0.05,
            "stripline discontinuity detected: {z1:.4} vs {z2:.4} ohm"
        );
        // Symmetry: swapping h1 and h2 must match identically.
        let za = stripline_z0(0.180, 0.120, 0.450, 0.0152, 4.4);
        let zb = stripline_z0(0.180, 0.450, 0.120, 0.0152, 4.4);
        assert!((za - zb).abs() < 1e-9, "stripline asymmetry not symmetric");
        // Monotonicity: wider trace => lower Z0.
        assert!(
            stripline_z0(0.150, 0.200, 0.200, 0.035, 4.4)
                > stripline_z0(0.250, 0.200, 0.200, 0.035, 4.4)
        );
    }

    #[test]
    fn jlcpcb_4l_7628_microstrip_impedance_solutions() {
        let cu = vec![
            "F.Cu".to_string(),
            "In1.Cu".to_string(),
            "In2.Cu".to_string(),
            "B.Cu".to_string(),
        ];
        let stack = StackupIR::default_fr4(&cu);
        let geom = stack
            .copper_geometry("F.Cu", &["In1.Cu".to_string()])
            .expect("F.Cu geometry");

        let s50 = solve_single_ended_width_nm("50ohm", "F.Cu", &geom, 50.0, 100_000, 1_500_000);
        assert!(
            (320_000..=440_000).contains(&s50.width_nm),
            "50 ohm width out of expected range: {s50:?}"
        );
        assert!(s50.error_ohm.abs() < 1.5, "error too high: {s50:?}");

        let d90 = solve_diff_pair_nm(
            "usb90",
            "F.Cu",
            &geom,
            90.0,
            Some(150_000),
            100_000,
            100_000,
            1_000_000,
        );
        assert!(d90.error_ohm.abs() < 2.0, "usb90 error too high: {d90:?}");

        let d100 = solve_diff_pair_nm(
            "diff100",
            "F.Cu",
            &geom,
            100.0,
            Some(150_000),
            100_000,
            100_000,
            1_000_000,
        );
        assert!(
            d100.error_ohm.abs() < 2.0,
            "diff100 error too high: {d100:?}"
        );
        assert!(
            d90.width_nm > d100.width_nm,
            "90 ohm pair must be wider than 100 ohm pair"
        );
    }

    #[test]
    fn six_layer_stripline_solves_monotonically() {
        let cu: Vec<String> = ["F.Cu", "In1.Cu", "In2.Cu", "In3.Cu", "In4.Cu", "B.Cu"]
            .into_iter()
            .map(String::from)
            .collect();
        let stack = StackupIR::default_fr4(&cu);
        let geom = stack
            .copper_geometry("In2.Cu", &["In1.Cu".to_string(), "In4.Cu".to_string()])
            .expect("In2.Cu stripline geometry");
        let s50 = solve_single_ended_width_nm("sl50", "In2.Cu", &geom, 50.0, 75_000, 1_500_000);
        let d100 = solve_diff_pair_nm(
            "sl100",
            "In2.Cu",
            &geom,
            100.0,
            Some(150_000),
            75_000,
            100_000,
            1_500_000,
        );
        assert_eq!(s50.geometry, "stripline");
        assert!(s50.error_ohm.abs() < 1.5, "stripline 50 ohm: {s50:?}");
        assert!(d100.error_ohm.abs() < 1.5, "stripline 100 ohm: {d100:?}");
    }
}
