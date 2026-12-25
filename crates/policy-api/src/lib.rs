//! External ML/LLM Policy Interface (`policy.v1`) for `kicad-alternative-router`.
//!
//! Strictly outside the inner routing loop: queried once per run (or upon stagnation),
//! validated deterministically against hard bounds, and atomically falls back to
//! `HeuristicPolicy` on any transport, timeout, JSON, or schema error.

use grid_core::BoardIR;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeSet, HashMap};
use std::io::{Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::time::Duration;
use thiserror::Error;

pub const POLICY_SCHEMA_VERSION: &str = "1.0";

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum NetClassTag {
    Power,
    Ground,
    Clock,
    DiffPair,
    Analog,
    Signal,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum NetOrderMode {
    ShortFirst,
    LongFirst,
    CriticalFirst,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BoardSummary {
    pub name: String,
    pub layers: usize,
    pub width_mm: f64,
    pub height_mm: f64,
    pub pad_count: usize,
    pub net_count: usize,
    pub inner_plane_layers: usize,
    pub split_inner_plane_layers: usize,
    pub has_outer_pours: bool,
    pub min_clearance_um: i64,
    pub min_track_width_um: i64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NetFeature {
    pub net_id: u32,
    pub name: String,
    pub pad_count: usize,
    pub bbox_diag_mm: f64,
    pub has_inner_plane: bool,
    pub outer_pour_pads: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StagnationState {
    pub iteration: usize,
    pub overused_nets: usize,
    pub unrouted_tasks: usize,
    pub internal_drc_violations: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PolicyRequest {
    pub schema_version: String,
    pub board_summary: BoardSummary,
    pub nets: Vec<NetFeature>,
    pub stagnation_state: Option<StagnationState>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NetClassification {
    pub net_id: u32,
    pub tag: NetClassTag,
    pub priority: u8,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CongestionSchedule {
    pub present_start: f32,
    pub present_mult: f32,
    pub history_step: u32,
    pub plane_layer_mult: u32,
    pub via_cost: u32,
    pub dogbone_penalty: u32,
    pub max_ripup_blockers: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PortfolioArmPolicy {
    pub name: String,
    pub plane_layer_mult: u32,
    pub via_cost: u32,
    pub dogbone_penalty: u32,
    pub present_start: f32,
    pub present_mult: f32,
    pub max_repair_rounds: usize,
    pub net_order_mode: NetOrderMode,
    #[serde(default)]
    pub prefer_metal_field: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StagnationPatch {
    pub present_mult_delta: Option<f32>,
    pub plane_layer_mult: Option<u32>,
    pub max_ripup_blockers: Option<usize>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PolicyResponse {
    pub schema_version: String,
    pub provider: String,
    pub net_classifications: Vec<NetClassification>,
    pub routing_phases: Vec<String>,
    pub congestion_schedule: CongestionSchedule,
    pub portfolio_arms: Vec<PortfolioArmPolicy>,
    #[serde(default)]
    pub stagnation_patch: Option<StagnationPatch>,
    #[serde(default)]
    pub postmortem: Option<String>,
}

#[derive(Debug, Clone)]
pub struct PolicyOutcome {
    pub response: PolicyResponse,
    pub fallback_reason: Option<String>,
}

/// JSONL trace record exported via `--export-trace` for MLX-LoRA fine-tuning.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PolicyTraceRecord {
    pub request: PolicyRequest,
    pub policy: PolicyResponse,
    pub selected_arm: String,
    pub metrics_json: serde_json::Value,
}

/// One local-repair window candidate for ranking (`kind`: `"open" | "starved_thermal" |
/// "plane_cut" | "crosstalk_3w" | "acute_angle" | "smd_vip"`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WindowFeature {
    pub window_id: usize,
    pub kind: String,
    pub open_count: usize,
    pub thermal_risk: usize,
    pub plane_cut_mm: f64,
    pub crosstalk_3w_mm: f64,
    pub cell_count: usize,
    pub priority_hint: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WindowRankRequest {
    pub schema_version: String,
    pub board_name: String,
    pub windows: Vec<WindowFeature>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WindowRankResponse {
    pub provider: String,
    pub ordered_window_ids: Vec<usize>,
    pub scores: Vec<f64>,
}

/// JSONL trace record for a ranked/repaired window attempt (ML fine-tuning).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WindowTraceRecord {
    pub board_name: String,
    pub feature: WindowFeature,
    pub accepted: bool,
    pub delta_drc: i32,
    pub delta_unconn: i32,
    pub delta_score: f64,
    pub elapsed_ms: f64,
}

pub trait WindowRanker: Send + Sync {
    fn rank(&self, req: &WindowRankRequest) -> WindowRankResponse;
}

fn window_kind_rank(kind: &str) -> u32 {
    match kind {
        "open" => 0,
        "starved_thermal" => 1,
        "plane_cut" => 2,
        "crosstalk_3w" => 3,
        "smd_vip" => 4,
        "acute_angle" => 5,
        _ => 6,
    }
}

fn window_kind_base(kind: &str) -> f64 {
    match kind {
        "open" => 1000.0,
        "starved_thermal" => 800.0,
        "plane_cut" => 600.0,
        "crosstalk_3w" => 400.0,
        "smd_vip" => 200.0,
        "acute_angle" => 0.0,
        _ => -100.0,
    }
}

/// Deterministic window score: kind base dominates (feature contribution clamped well
/// below the 200-point kind gap); mirrored by `scripts/mlx_policy_sidecar.py`.
pub fn window_score(w: &WindowFeature) -> f64 {
    window_kind_base(&w.kind)
        + w.priority_hint
        + (w.open_count.min(50) as f64) * 0.1
        + (w.thermal_risk.min(50) as f64) * 0.1
        + w.plane_cut_mm.min(50.0) * 0.01
        + w.crosstalk_3w_mm.min(50.0) * 0.01
        + (w.cell_count.min(1000) as f64) * 0.001
}

/// Deterministic baseline ranker: kind priority
/// `open > starved_thermal > plane_cut > crosstalk_3w > smd_vip > acute_angle`,
/// then score descending, then `window_id` ascending.
#[derive(Debug, Default, Clone)]
pub struct HeuristicWindowRanker;

impl WindowRanker for HeuristicWindowRanker {
    fn rank(&self, req: &WindowRankRequest) -> WindowRankResponse {
        let mut scored: Vec<(usize, f64)> = req
            .windows
            .iter()
            .map(|w| (w.window_id, window_score(w)))
            .collect();
        let kind_of: HashMap<usize, &str> = req
            .windows
            .iter()
            .map(|w| (w.window_id, w.kind.as_str()))
            .collect();
        scored.sort_by(|a, b| {
            window_kind_rank(kind_of[&a.0])
                .cmp(&window_kind_rank(kind_of[&b.0]))
                .then_with(|| b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal))
                .then_with(|| a.0.cmp(&b.0))
        });
        WindowRankResponse {
            provider: "heuristic".to_string(),
            ordered_window_ids: scored.iter().map(|s| s.0).collect(),
            scores: scored.iter().map(|s| s.1).collect(),
        }
    }
}

/// HTTP sidecar ranker calling `POST <base_url>/rank-windows`; atomically falls back to
/// [`HeuristicWindowRanker`] on any HTTP/timeout/schema error or invalid permutation.
#[derive(Debug, Clone)]
pub struct SidecarWindowRanker {
    pub base_url: String,
    pub timeout_ms: u64,
    pub fallback: HeuristicWindowRanker,
}

impl SidecarWindowRanker {
    pub fn new(base_url: String, timeout_ms: u64) -> Self {
        Self {
            base_url,
            timeout_ms: timeout_ms.max(100),
            fallback: HeuristicWindowRanker,
        }
    }

    fn endpoint(&self) -> String {
        let base = self.base_url.trim_end_matches('/');
        if base.ends_with("/rank-windows") {
            base.to_string()
        } else {
            format!("{base}/rank-windows")
        }
    }

    fn query_once(&self, req: &WindowRankRequest) -> Result<WindowRankResponse, String> {
        let body = serde_json::to_string(req).map_err(|e| e.to_string())?;
        let raw = http_post_json(&self.endpoint(), self.timeout_ms, &body)?;
        let resp: WindowRankResponse =
            serde_json::from_str(&raw).map_err(|e| format!("parse WindowRankResponse: {e}"))?;
        if resp.scores.len() != req.windows.len() || resp.scores.iter().any(|s| !s.is_finite()) {
            return Err("rank response scores length/finiteness mismatch".to_string());
        }
        let mut got = resp.ordered_window_ids.clone();
        let mut want: Vec<usize> = req.windows.iter().map(|w| w.window_id).collect();
        got.sort_unstable();
        want.sort_unstable();
        if got != want {
            return Err(format!(
                "rank response ordered_window_ids {got:?} is not a permutation of input {want:?}"
            ));
        }
        Ok(resp)
    }
}

impl WindowRanker for SidecarWindowRanker {
    fn rank(&self, req: &WindowRankRequest) -> WindowRankResponse {
        if req.windows.is_empty() {
            return self.fallback.rank(req);
        }
        match self.query_once(req) {
            Ok(resp) => resp,
            Err(_) => self.fallback.rank(req),
        }
    }
}

#[derive(Debug, Error)]
pub enum PolicyValidationError {
    #[error("unsupported schema_version `{0}` (expected `{POLICY_SCHEMA_VERSION}`)")]
    SchemaVersion(String),
    #[error("field `{field}` value {value} out of allowed bounds [{min}, {max}]")]
    OutOfBounds {
        field: &'static str,
        value: f64,
        min: f64,
        max: f64,
    },
    #[error("unknown net_id {0} in net_classifications")]
    UnknownNetId(u32),
    #[error("portfolio_arms must not be empty")]
    EmptyPortfolio,
    #[error("portfolio arm `{name}` field `{field}` out of bounds")]
    InvalidArm { name: String, field: &'static str },
}

pub trait PolicyProvider {
    fn decide(&self, req: &PolicyRequest, board: &BoardIR) -> PolicyOutcome;
}

/// Extract deterministic board & net features for `policy.v1`.
pub fn build_policy_request(
    board: &BoardIR,
    stagnation_state: Option<StagnationState>,
) -> PolicyRequest {
    let w_mm = ((board.bbox_nm.2 - board.bbox_nm.0).max(0) as f64) / 1e6;
    let h_mm = ((board.bbox_nm.3 - board.bbox_nm.1).max(0) as f64) / 1e6;

    let mut inner_plane_nets: HashMap<usize, BTreeSet<u32>> = HashMap::new();
    let mut inner_plane_net_ids: BTreeSet<u32> = BTreeSet::new();
    let mut has_outer_pours = false;

    for p in &board.planes {
        if p.area_nm2 <= 0.0 {
            continue;
        }
        if p.is_inner {
            inner_plane_nets
                .entry(p.layer_idx)
                .or_default()
                .insert(p.net_id);
            inner_plane_net_ids.insert(p.net_id);
        } else {
            has_outer_pours = true;
        }
    }

    let inner_plane_layers = inner_plane_nets.len();
    let split_inner_plane_layers = inner_plane_nets.values().filter(|s| s.len() >= 2).count();

    let mut nets = Vec::with_capacity(board.nets.len());
    for net in &board.nets {
        let (mut x0, mut y0, mut x1, mut y1) = (i64::MAX, i64::MAX, i64::MIN, i64::MIN);
        let mut outer_pour_pads = 0usize;
        for &pid in &net.pad_ids {
            let pad = &board.pads[pid];
            x0 = x0.min(pad.x_nm);
            y0 = y0.min(pad.y_nm);
            x1 = x1.max(pad.x_nm);
            y1 = y1.max(pad.y_nm);
            if board.outer_pour_covers_pad(pad) {
                outer_pour_pads += 1;
            }
        }
        let diag_mm = if net.pad_ids.len() >= 2 {
            ((x1 - x0) as f64).hypot((y1 - y0) as f64) / 1e6
        } else {
            0.0
        };
        nets.push(NetFeature {
            net_id: net.id,
            name: net.name.clone(),
            pad_count: net.pad_ids.len(),
            bbox_diag_mm: (diag_mm * 100.0).round() / 100.0,
            has_inner_plane: inner_plane_net_ids.contains(&net.id),
            outer_pour_pads,
        });
    }

    PolicyRequest {
        schema_version: POLICY_SCHEMA_VERSION.to_string(),
        board_summary: BoardSummary {
            name: board.name.clone(),
            layers: board.num_layers(),
            width_mm: (w_mm * 100.0).round() / 100.0,
            height_mm: (h_mm * 100.0).round() / 100.0,
            pad_count: board.pads.len(),
            net_count: board.nets.len(),
            inner_plane_layers,
            split_inner_plane_layers,
            has_outer_pours,
            min_clearance_um: board.rules.min_clearance_nm / 1000,
            min_track_width_um: board.rules.min_track_width_nm / 1000,
        },
        nets,
        stagnation_state,
    }
}

fn check_range(
    field: &'static str,
    val: f64,
    min: f64,
    max: f64,
) -> Result<(), PolicyValidationError> {
    if !val.is_finite() || val < min || val > max {
        return Err(PolicyValidationError::OutOfBounds {
            field,
            value: val,
            min,
            max,
        });
    }
    Ok(())
}

/// Validate a `PolicyResponse` strictly before the deterministic core consumes it.
pub fn validate_policy(
    resp: &PolicyResponse,
    board: &BoardIR,
) -> Result<(), PolicyValidationError> {
    if resp.schema_version != POLICY_SCHEMA_VERSION {
        return Err(PolicyValidationError::SchemaVersion(
            resp.schema_version.clone(),
        ));
    }

    let max_net_id = board.nets.len() as u32;
    for nc in &resp.net_classifications {
        if nc.net_id == 0 || nc.net_id > max_net_id {
            return Err(PolicyValidationError::UnknownNetId(nc.net_id));
        }
    }

    let s = &resp.congestion_schedule;
    check_range("present_start", s.present_start as f64, 0.1, 4.0)?;
    check_range("present_mult", s.present_mult as f64, 1.05, 3.0)?;
    check_range("history_step", s.history_step as f64, 10.0, 500.0)?;
    check_range("plane_layer_mult", s.plane_layer_mult as f64, 1.0, 20.0)?;
    check_range("via_cost", s.via_cost as f64, 20.0, 400.0)?;
    check_range("dogbone_penalty", s.dogbone_penalty as f64, 0.0, 1000.0)?;
    check_range("max_ripup_blockers", s.max_ripup_blockers as f64, 2.0, 24.0)?;

    if resp.portfolio_arms.is_empty() {
        return Err(PolicyValidationError::EmptyPortfolio);
    }
    for arm in &resp.portfolio_arms {
        if !(1..=20).contains(&arm.plane_layer_mult) {
            return Err(PolicyValidationError::InvalidArm {
                name: arm.name.clone(),
                field: "plane_layer_mult",
            });
        }
        if !(20..=400).contains(&arm.via_cost) {
            return Err(PolicyValidationError::InvalidArm {
                name: arm.name.clone(),
                field: "via_cost",
            });
        }
        if arm.dogbone_penalty > 1000 {
            return Err(PolicyValidationError::InvalidArm {
                name: arm.name.clone(),
                field: "dogbone_penalty",
            });
        }
        if !arm.present_start.is_finite() || !(0.1..=4.0).contains(&arm.present_start) {
            return Err(PolicyValidationError::InvalidArm {
                name: arm.name.clone(),
                field: "present_start",
            });
        }
        if !arm.present_mult.is_finite() || !(1.05..=3.0).contains(&arm.present_mult) {
            return Err(PolicyValidationError::InvalidArm {
                name: arm.name.clone(),
                field: "present_mult",
            });
        }
        if !(1..=64).contains(&arm.max_repair_rounds) {
            return Err(PolicyValidationError::InvalidArm {
                name: arm.name.clone(),
                field: "max_repair_rounds",
            });
        }
    }

    Ok(())
}

/// Classify a net name deterministically into a coarse routing class tag and priority.
pub fn classify_net_name(name: &str) -> (NetClassTag, u8) {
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
        return (NetClassTag::Ground, 1);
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
        return (NetClassTag::Power, 2);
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
        return (NetClassTag::DiffPair, 0);
    }
    if u.contains("CLK")
        || u.contains("SCK")
        || u.contains("SCLK")
        || u.contains("MCLK")
        || u.contains("SCL")
        || u.contains("XTAL")
        || u.contains("SWCLK")
    {
        return (NetClassTag::Clock, 0);
    }
    if u.contains("ADC")
        || u.contains("AIN")
        || u.contains("SENS")
        || u.contains("VREF")
        || u.contains("ANALOG")
        || u.contains("ISNS")
    {
        return (NetClassTag::Analog, 1);
    }
    (NetClassTag::Signal, 2)
}

/// Deterministic board-adaptive baseline policy (M3 default and sidecar fallback).
#[derive(Debug, Default, Clone)]
pub struct HeuristicPolicy;

impl HeuristicPolicy {
    pub fn evaluate(&self, req: &PolicyRequest, _board: &BoardIR) -> PolicyResponse {
        let mut net_classifications = Vec::with_capacity(req.nets.len());
        for nf in &req.nets {
            let (tag, priority) = classify_net_name(&nf.name);
            net_classifications.push(NetClassification {
                net_id: nf.net_id,
                tag,
                priority,
            });
        }

        let summary = &req.board_summary;
        let (schedule, portfolio_arms, routing_phases) = if summary.layers <= 2 {
            let schedule = CongestionSchedule {
                present_start: 0.6,
                present_mult: 1.55,
                history_step: 40,
                plane_layer_mult: 1,
                via_cost: 220,
                dogbone_penalty: 0,
                max_ripup_blockers: 10,
            };
            let arms = vec![
                PortfolioArmPolicy {
                    name: "2l_balanced".to_string(),
                    plane_layer_mult: 1,
                    via_cost: 220,
                    dogbone_penalty: 0,
                    present_start: 0.6,
                    present_mult: 1.55,
                    max_repair_rounds: 18,
                    net_order_mode: NetOrderMode::ShortFirst,
                    prefer_metal_field: false,
                },
                PortfolioArmPolicy {
                    name: "2l_low_via".to_string(),
                    plane_layer_mult: 1,
                    via_cost: 280,
                    dogbone_penalty: 0,
                    present_start: 0.6,
                    present_mult: 1.55,
                    max_repair_rounds: 20,
                    net_order_mode: NetOrderMode::LongFirst,
                    prefer_metal_field: false,
                },
                PortfolioArmPolicy {
                    name: "2l_critical_first".to_string(),
                    plane_layer_mult: 1,
                    via_cost: 200,
                    dogbone_penalty: 0,
                    present_start: 0.55,
                    present_mult: 1.5,
                    max_repair_rounds: 20,
                    net_order_mode: NetOrderMode::CriticalFirst,
                    prefer_metal_field: false,
                },
                PortfolioArmPolicy {
                    name: "2l_high_repair".to_string(),
                    plane_layer_mult: 1,
                    via_cost: 240,
                    dogbone_penalty: 0,
                    present_start: 0.7,
                    present_mult: 1.65,
                    max_repair_rounds: 24,
                    net_order_mode: NetOrderMode::ShortFirst,
                    prefer_metal_field: false,
                },
            ];
            (
                schedule,
                arms,
                vec![
                    "mst_signals".to_string(),
                    "repair_ripup".to_string(),
                    "via_elim_2l".to_string(),
                ],
            )
        } else if summary.split_inner_plane_layers >= 1 {
            let schedule = CongestionSchedule {
                present_start: 0.6,
                present_mult: 1.55,
                history_step: 40,
                plane_layer_mult: 6,
                via_cost: 65,
                dogbone_penalty: 450,
                max_ripup_blockers: 10,
            };
            let arms = vec![
                PortfolioArmPolicy {
                    name: "split_m1_fast".to_string(),
                    plane_layer_mult: 3,
                    via_cost: 65,
                    dogbone_penalty: 450,
                    present_start: 0.6,
                    present_mult: 1.55,
                    max_repair_rounds: 18,
                    net_order_mode: NetOrderMode::ShortFirst,
                    prefer_metal_field: false,
                },
                PortfolioArmPolicy {
                    name: "split_plane_6".to_string(),
                    plane_layer_mult: 6,
                    via_cost: 65,
                    dogbone_penalty: 450,
                    present_start: 0.6,
                    present_mult: 1.55,
                    max_repair_rounds: 18,
                    net_order_mode: NetOrderMode::ShortFirst,
                    prefer_metal_field: false,
                },
                PortfolioArmPolicy {
                    name: "split_plane_8".to_string(),
                    plane_layer_mult: 8,
                    via_cost: 65,
                    dogbone_penalty: 450,
                    present_start: 0.6,
                    present_mult: 1.55,
                    max_repair_rounds: 18,
                    net_order_mode: NetOrderMode::ShortFirst,
                    prefer_metal_field: false,
                },
                PortfolioArmPolicy {
                    name: "metal_assisted_dogbone".to_string(),
                    plane_layer_mult: 8,
                    via_cost: 65,
                    dogbone_penalty: 450,
                    present_start: 0.6,
                    present_mult: 1.55,
                    max_repair_rounds: 18,
                    net_order_mode: NetOrderMode::ShortFirst,
                    prefer_metal_field: true,
                },
            ];
            (
                schedule,
                arms,
                vec![
                    "mst_signals_protect_split_planes".to_string(),
                    "soft_dogbone_plane_drops".to_string(),
                    "repair_ripup".to_string(),
                    "stitch_outer_pours".to_string(),
                ],
            )
        } else {
            // Uniform inner plane boards (e.g. Bunny Mainboard 4L with continuous GND planes).
            let schedule = CongestionSchedule {
                present_start: 0.6,
                present_mult: 1.55,
                history_step: 40,
                plane_layer_mult: 3,
                via_cost: 65,
                dogbone_penalty: 0,
                max_ripup_blockers: 10,
            };
            let arms = vec![
                PortfolioArmPolicy {
                    name: "m1_fast_balanced".to_string(),
                    plane_layer_mult: 3,
                    via_cost: 65,
                    dogbone_penalty: 0,
                    present_start: 0.6,
                    present_mult: 1.55,
                    max_repair_rounds: 18,
                    net_order_mode: NetOrderMode::ShortFirst,
                    prefer_metal_field: false,
                },
                PortfolioArmPolicy {
                    name: "m1_critical_first".to_string(),
                    plane_layer_mult: 3,
                    via_cost: 60,
                    dogbone_penalty: 0,
                    present_start: 0.6,
                    present_mult: 1.55,
                    max_repair_rounds: 18,
                    net_order_mode: NetOrderMode::CriticalFirst,
                    prefer_metal_field: false,
                },
                PortfolioArmPolicy {
                    name: "m1_low_via".to_string(),
                    plane_layer_mult: 4,
                    via_cost: 75,
                    dogbone_penalty: 0,
                    present_start: 0.6,
                    present_mult: 1.55,
                    max_repair_rounds: 18,
                    net_order_mode: NetOrderMode::ShortFirst,
                    prefer_metal_field: false,
                },
            ];
            (
                schedule,
                arms,
                vec![
                    "mst_signals".to_string(),
                    "plane_drops".to_string(),
                    "repair_ripup".to_string(),
                    "stitch_outer_pours".to_string(),
                ],
            )
        };

        PolicyResponse {
            schema_version: POLICY_SCHEMA_VERSION.to_string(),
            provider: "heuristic".to_string(),
            net_classifications,
            routing_phases,
            congestion_schedule: schedule,
            portfolio_arms,
            stagnation_patch: None,
            postmortem: None,
        }
    }
}

impl PolicyProvider for HeuristicPolicy {
    fn decide(&self, req: &PolicyRequest, board: &BoardIR) -> PolicyOutcome {
        PolicyOutcome {
            response: self.evaluate(req, board),
            fallback_reason: None,
        }
    }
}

/// HTTP/1.1 client for a local policy sidecar (`/policy` direct JSON or OpenAI `/v1/chat/completions`).
#[derive(Debug, Clone)]
pub struct SidecarPolicy {
    pub url: String,
    pub model: Option<String>,
    pub timeout_ms: u64,
    pub fallback: HeuristicPolicy,
}

/// Minimal HTTP/1.1 POST of a JSON body to an `http://` URL; returns the response body.
pub(crate) fn http_post_json(url: &str, timeout_ms: u64, body: &str) -> Result<String, String> {
    let trimmed = url
        .strip_prefix("http://")
        .ok_or_else(|| format!("only http:// sidecar URLs supported, got {url}"))?;
    let (host_port, path) = match trimmed.find('/') {
        Some(pos) => (&trimmed[..pos], &trimmed[pos..]),
        None => (trimmed, "/policy"),
    };
    let addrs: Vec<_> = host_port
        .to_socket_addrs()
        .map_err(|e| format!("resolve {host_port}: {e}"))?
        .collect();
    let addr = addrs
        .first()
        .copied()
        .ok_or_else(|| format!("no address for {host_port}"))?;
    let dur = Duration::from_millis(timeout_ms.max(100));
    let mut stream =
        TcpStream::connect_timeout(&addr, dur).map_err(|e| format!("connect {addr}: {e}"))?;
    stream.set_read_timeout(Some(dur)).ok();
    stream.set_write_timeout(Some(dur)).ok();

    let http_req = format!(
        "POST {path} HTTP/1.1\r\nHost: {host_port}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
        body.len()
    );
    stream
        .write_all(http_req.as_bytes())
        .map_err(|e| format!("write request: {e}"))?;

    let mut raw = Vec::new();
    stream
        .read_to_end(&mut raw)
        .map_err(|e| format!("read response: {e}"))?;
    let text = String::from_utf8(raw).map_err(|e| format!("utf8 response: {e}"))?;
    let (header, resp_body) = text
        .split_once("\r\n\r\n")
        .or_else(|| text.split_once("\n\n"))
        .ok_or_else(|| "malformed HTTP response (no header separator)".to_string())?;
    let status_line = header.lines().next().unwrap_or("");
    if !status_line.contains(" 200") && !status_line.contains(" 201") {
        return Err(format!("non-200 HTTP status: {status_line}"));
    }
    Ok(resp_body.to_string())
}

impl SidecarPolicy {
    pub fn new(url: String, model: Option<String>, timeout_ms: u64) -> Self {
        Self {
            url,
            model,
            timeout_ms: timeout_ms.max(100),
            fallback: HeuristicPolicy,
        }
    }

    fn post_json(&self, body: &str) -> Result<String, String> {
        http_post_json(&self.url, self.timeout_ms, body)
    }

    fn query_once(&self, req: &PolicyRequest, board: &BoardIR) -> Result<PolicyResponse, String> {
        let req_json = serde_json::to_string(req).map_err(|e| e.to_string())?;
        let use_openai = self.model.is_some() || self.url.contains("/v1/chat/completions");
        let resp_body = if use_openai {
            let model_name = self.model.as_deref().unwrap_or("local-mlx");
            let payload = serde_json::json!({
                "model": model_name,
                "temperature": 0.0,
                "messages": [
                    {
                        "role": "system",
                        "content": "Return ONLY a valid policy.v1 JSON object matching the schema."
                    },
                    {
                        "role": "user",
                        "content": req_json
                    }
                ]
            });
            let raw = self.post_json(&payload.to_string())?;
            let parsed: serde_json::Value =
                serde_json::from_str(&raw).map_err(|e| format!("openai json: {e}"))?;
            let content = parsed
                .pointer("/choices/0/message/content")
                .and_then(|v| v.as_str())
                .ok_or_else(|| "missing choices[0].message.content".to_string())?;
            extract_json_object(content)
                .ok_or_else(|| "no JSON object in assistant content".to_string())?
        } else {
            self.post_json(&req_json)?
        };

        let policy: PolicyResponse =
            serde_json::from_str(&resp_body).map_err(|e| format!("parse PolicyResponse: {e}"))?;
        validate_policy(&policy, board).map_err(|e| format!("validate: {e}"))?;
        Ok(policy)
    }
}

fn extract_json_object(s: &str) -> Option<String> {
    let start = s.find('{')?;
    let end = s.rfind('}')?;
    if end < start {
        return None;
    }
    Some(s[start..=end].to_string())
}

impl PolicyProvider for SidecarPolicy {
    fn decide(&self, req: &PolicyRequest, board: &BoardIR) -> PolicyOutcome {
        match self.query_once(req, board) {
            Ok(response) => PolicyOutcome {
                response,
                fallback_reason: None,
            },
            Err(err) => PolicyOutcome {
                response: self.fallback.evaluate(req, board),
                fallback_reason: Some(err),
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use dsn_ses_io::parse_dsn;
    use std::net::TcpListener;
    use std::thread;

    fn sample_board() -> BoardIR {
        let dsn = r#"
        (pcb test
          (resolution um 10)
          (structure
            (layer F.Cu (type signal))
            (layer In1.Cu (type signal))
            (layer In2.Cu (type signal))
            (layer B.Cu (type signal))
            (boundary (path pcb 0 0 0 20000 0 20000 -20000 0 -20000 0 0))
            (plane /GND (polygon In1.Cu 0 0 0 20000 0 20000 -20000 0 -20000))
            (plane /3V3 (polygon In2.Cu 0 0 0 10000 0 10000 -20000 0 -20000))
            (plane /1V8 (polygon In2.Cu 0 10000 0 20000 0 20000 -20000 10000 -20000))
            (rule (width 200) (clearance 200))
          )
          (library
            (image R (pin P1 1 0 0) (pin P1 2 1000 0))
            (padstack P1 (shape (circle F.Cu 600)))
          )
          (placement (component R (place R1 5000 -5000 front 0)))
          (network
            (net /GND (pins R1-1))
            (net /3V3 (pins R1-2))
          )
        )
        "#;
        let parsed = parse_dsn(dsn).expect("parse sample dsn");
        BoardIR::from_dsn(&parsed, None, None)
    }

    #[test]
    fn heuristic_policy_validates_and_detects_split_planes() {
        let board = sample_board();
        let req = build_policy_request(&board, None);
        assert_eq!(req.board_summary.inner_plane_layers, 2);
        assert_eq!(req.board_summary.split_inner_plane_layers, 1);

        let resp = HeuristicPolicy.evaluate(&req, &board);
        validate_policy(&resp, &board).expect("heuristic response must validate");
        assert_eq!(resp.portfolio_arms.len(), 4);
        assert_eq!(resp.portfolio_arms[0].name, "split_m1_fast");
    }

    #[test]
    fn validator_rejects_bad_schema_bounds_and_net_id() {
        let board = sample_board();
        let req = build_policy_request(&board, None);
        let base = HeuristicPolicy.evaluate(&req, &board);

        let mut bad_ver = base.clone();
        bad_ver.schema_version = "9.9".to_string();
        assert!(matches!(
            validate_policy(&bad_ver, &board),
            Err(PolicyValidationError::SchemaVersion(_))
        ));

        let mut bad_bounds = base.clone();
        bad_bounds.congestion_schedule.via_cost = 999;
        assert!(matches!(
            validate_policy(&bad_bounds, &board),
            Err(PolicyValidationError::OutOfBounds { .. })
        ));

        let mut bad_net = base;
        bad_net.net_classifications[0].net_id = 99;
        assert!(matches!(
            validate_policy(&bad_net, &board),
            Err(PolicyValidationError::UnknownNetId(99))
        ));
    }

    #[test]
    fn sidecar_policy_accepts_valid_json_and_falls_back_on_error() {
        let board = sample_board();
        let req = build_policy_request(&board, None);
        let mut valid_resp = HeuristicPolicy.evaluate(&req, &board);
        valid_resp.provider = "sidecar_test".to_string();
        let valid_json = serde_json::to_string(&valid_resp).unwrap();

        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let body_ok = valid_json.clone();
        let server = thread::spawn(move || {
            for i in 0..2 {
                if let Ok((mut sock, _)) = listener.accept() {
                    let mut buf = [0u8; 4096];
                    let _ = sock.read(&mut buf);
                    let body = if i == 0 {
                        body_ok.as_str()
                    } else {
                        "{\"schema_version\":\"1.0\",\"broken\":true}"
                    };
                    let resp = format!(
                        "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
                        body.len()
                    );
                    let _ = sock.write_all(resp.as_bytes());
                }
            }
        });

        let client = SidecarPolicy::new(format!("http://{addr}/policy"), None, 1000);
        let ok = client.decide(&req, &board);
        assert!(ok.fallback_reason.is_none());
        assert_eq!(ok.response.provider, "sidecar_test");

        let fb = client.decide(&req, &board);
        assert!(fb.fallback_reason.is_some());
        assert_eq!(fb.response.provider, "heuristic");
        server.join().unwrap();

        // Unreachable port also falls back atomically.
        let dead = SidecarPolicy::new(format!("http://{addr}/policy"), None, 300);
        let fb2 = dead.decide(&req, &board);
        assert!(fb2.fallback_reason.is_some());
        assert_eq!(fb2.response.provider, "heuristic");
    }

    fn window_feature(window_id: usize, kind: &str) -> WindowFeature {
        WindowFeature {
            window_id,
            kind: kind.to_string(),
            open_count: 0,
            thermal_risk: 0,
            plane_cut_mm: 0.0,
            crosstalk_3w_mm: 0.0,
            cell_count: 100,
            priority_hint: 0.0,
        }
    }

    #[test]
    fn heuristic_window_ranker_orders_by_kind_then_id() {
        let req = WindowRankRequest {
            schema_version: POLICY_SCHEMA_VERSION.to_string(),
            board_name: "test".to_string(),
            windows: vec![
                window_feature(5, "acute_angle"),
                window_feature(3, "open"),
                window_feature(1, "plane_cut"),
                window_feature(4, "smd_vip"),
                window_feature(2, "starved_thermal"),
                window_feature(0, "crosstalk_3w"),
                window_feature(7, "open"),
            ],
        };
        let resp = HeuristicWindowRanker.rank(&req);
        assert_eq!(resp.provider, "heuristic");
        // open (3,7 tie by id) > starved_thermal (2) > plane_cut (1) > crosstalk_3w (0)
        // > smd_vip (4) > acute_angle (5).
        assert_eq!(resp.ordered_window_ids, vec![3, 7, 2, 1, 0, 4, 5]);
        assert_eq!(resp.scores.len(), req.windows.len());
        assert!(resp.scores.iter().all(|s| s.is_finite()));
    }

    #[test]
    fn sidecar_window_ranker_falls_back_on_unreachable_and_bad_permutation() {
        let req = WindowRankRequest {
            schema_version: POLICY_SCHEMA_VERSION.to_string(),
            board_name: "test".to_string(),
            windows: vec![window_feature(1, "plane_cut"), window_feature(2, "open")],
        };
        let heuristic_ids = HeuristicWindowRanker.rank(&req).ordered_window_ids;
        assert_eq!(heuristic_ids, vec![2, 1]);

        // Unreachable endpoint falls back atomically.
        let dead = SidecarWindowRanker::new("http://127.0.0.1:1".to_string(), 300);
        let fb = dead.rank(&req);
        assert_eq!(fb.provider, "heuristic");
        assert_eq!(fb.ordered_window_ids, heuristic_ids);

        // Server: first an invalid permutation (duplicate id), then a valid reversed order.
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let bad = r#"{"provider":"sidecar_test","ordered_window_ids":[2,2],"scores":[1.0,0.0]}"#;
        let good = r#"{"provider":"sidecar_test","ordered_window_ids":[1,2],"scores":[5.0,4.0]}"#;
        let server = thread::spawn(move || {
            for body in [bad, good] {
                if let Ok((mut sock, _)) = listener.accept() {
                    let mut buf = [0u8; 8192];
                    let _ = sock.read(&mut buf);
                    let resp = format!(
                        "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
                        body.len()
                    );
                    let _ = sock.write_all(resp.as_bytes());
                }
            }
        });
        let client = SidecarWindowRanker::new(format!("http://{addr}"), 1000);
        let fb2 = client.rank(&req);
        assert_eq!(
            fb2.provider, "heuristic",
            "invalid permutation must fall back"
        );
        assert_eq!(fb2.ordered_window_ids, heuristic_ids);
        let ok = client.rank(&req);
        assert_eq!(ok.provider, "sidecar_test");
        assert_eq!(ok.ordered_window_ids, vec![1, 2]);
        server.join().unwrap();
    }
}
