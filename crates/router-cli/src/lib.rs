use anyhow::{bail, Context, Result};
use clap::{Parser, ValueEnum};
use dsn_ses_io::{parse_dru, parse_dsn, write_ses, SesNetRoute, SesVia, SesViaDef, SesWire};
use grid_core::{
    BoardIR, BoardMetaJson, DiffPairSpec, ImpedanceKind, ImpedanceRule, IncrementalMode, LayerRole,
    LayerRule, LengthMatchGroup, PreferredDir, RoutingConstraints, SignalLayerRule,
};
use policy_api::{
    build_policy_request, HeuristicPolicy, PolicyProvider, PolicyTraceRecord, SidecarPolicy,
};
use router_cpu::{route_board_with_constraints, BackendMode, ConstraintReport, RouterConfig};
use router_metal::run_crossover_benchmark;
use serde::Serialize;
use std::collections::BTreeMap;
use std::fs::{self, OpenOptions};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::Instant;

mod phase6_args;

#[derive(Copy, Clone, Debug, ValueEnum)]
enum CliBackend {
    Auto,
    Cpu,
    Metal,
}

#[derive(Copy, Clone, Debug, ValueEnum)]
enum CliPolicy {
    Heuristic,
    Sidecar,
}

#[derive(Parser, Debug)]
#[command(
    name = "kicad-router",
    about = "Clean-room Rust + Metal PCB autorouter — drop-in Freerouting replacement (Post-MVP)"
)]
struct Args {
    /// Input Specctra .dsn file
    #[arg(short = 'd', long = "de", alias = "dsn")]
    dsn_path: Option<PathBuf>,

    /// Output Specctra .ses file
    #[arg(short = 'o', long = "do", alias = "ses")]
    ses_path: Option<PathBuf>,

    /// Optional KiCad .kicad_dru custom rules file
    #[arg(long)]
    dru: Option<PathBuf>,

    /// Optional KiCad board_meta.json extracted via pcbnew (exact pad shapes, drills, keepouts, stackup, fixed copper)
    #[arg(long)]
    meta: Option<PathBuf>,

    /// Optional declarative constraints.v1 JSON file (layers, diff-pairs, length/impedance matching, incremental)
    #[arg(long)]
    constraints: Option<PathBuf>,

    /// Validate a constraints.v1 JSON file against the strict schema and exit without routing
    #[arg(long)]
    validate_constraints: Option<PathBuf>,

    /// Incremental routing: keep all existing wiring (from DSN/meta) as fixed copper and skip connected nets
    #[arg(long, default_value_t = false)]
    incremental: bool,

    /// Keep locked tracks/vias from board_meta.json as fixed obstacles
    #[arg(long, default_value_t = false)]
    keep_locked: bool,

    /// Auto-detect differential pairs (`_P`/`_N`, `_DP`/`_DM`, `D+`/`D-`, etc.)
    #[arg(long, default_value_t = false)]
    auto_diff_pairs: bool,

    /// Repeatable strict GND plane layer (e.g. `--gnd-layer In1.Cu`)
    #[arg(long)]
    gnd_layer: Vec<String>,

    /// Repeatable layer role override: `LAYER=signal|ground_plane|power_plane|mixed[:strict][:h|:v]`
    #[arg(long)]
    layer_role: Vec<String>,

    /// Repeatable signal layer preference: `PATTERN=L1,L2` (supports `*` and `tag:clock|diff_pair|analog`)
    #[arg(long)]
    prefer_layer: Vec<String>,

    /// Repeatable diff-pair spec: `POS,NEG[:w=200um][:g=150um][:skew=0.25mm][:zdiff=90][:layer=F.Cu]`
    #[arg(long)]
    diff_pair: Vec<String>,

    /// Repeatable length-match group: `N1,N2,...[:tol=0.5mm][:target=25mm]`
    #[arg(long)]
    length_match: Vec<String>,

    /// Repeatable single-ended/diff impedance rule: `NET_OR_PATTERN:50ohm[:layer=F.Cu][:gap=150um]`
    #[arg(long)]
    impedance: Vec<String>,

    /// Optional grid pitch override in micrometers
    #[arg(long)]
    grid_um: Option<u32>,

    /// Optional copper-edge clearance override in micrometers (useful in DSN-only mode)
    #[arg(long)]
    edge_clearance_um: Option<u32>,

    /// Maximum PathFinder negotiation iterations
    #[arg(long, default_value_t = 16)]
    max_iter: usize,

    /// Worker thread count (0 = auto all cores, 1 = single-thread)
    #[arg(long, default_value_t = 0)]
    threads: usize,

    /// Multi-start parallel portfolio arm count (0 = auto up to 4 on multi-core, 1 when --threads=1)
    #[arg(long, default_value_t = 0)]
    portfolio: usize,

    /// Compute backend mode: auto, cpu, or metal
    #[arg(long, value_enum, default_value_t = CliBackend::Auto)]
    backend: CliBackend,

    /// Policy provider: heuristic (default) or sidecar (MLX/OpenAI HTTP with atomic fallback)
    #[arg(long, value_enum, default_value_t = CliPolicy::Heuristic)]
    policy: CliPolicy,

    /// Sidecar HTTP endpoint URL (`/policy` direct JSON or `/v1/chat/completions`)
    #[arg(long, default_value = "http://127.0.0.1:8787/policy")]
    sidecar_url: String,

    /// Optional model name (switches sidecar client to OpenAI `/v1/chat/completions` payload)
    #[arg(long)]
    sidecar_model: Option<String>,

    /// Sidecar request timeout in milliseconds
    #[arg(long, default_value_t = 3000)]
    sidecar_timeout_ms: u64,

    /// Optional JSONL trace export path for synthetic MLX-LoRA fine-tuning
    #[arg(long)]
    export_trace: Option<PathBuf>,

    /// Override minimum independent batch size for Metal offload in auto mode
    #[arg(long)]
    metal_min_batch: Option<usize>,

    /// Override minimum padded batch cell count for Metal offload in auto mode
    #[arg(long)]
    metal_min_cells: Option<usize>,

    /// Enable delayed intra-pass Rayon batching instead of sequential immediate-commit inside each arm
    #[arg(long, default_value_t = false)]
    intra_pass_batching: bool,

    /// Optional JSON metrics report path
    #[arg(long)]
    report: Option<PathBuf>,

    /// Run empirical Apple Silicon M4 CPU-vs-Metal crossover microbenchmark and write JSON report
    #[arg(long)]
    bench_metal: Option<PathBuf>,

    /// Allow vias inside small SMD pads (default: avoid via-in-SMD-pad by construction)
    #[arg(long, default_value_t = false)]
    allow_via_in_pad: bool,

    /// Disable automatic GND return-path vias near signal vias (>=4L boards)
    #[arg(long, default_value_t = false)]
    no_return_vias: bool,

    /// Disable the 3W/5W crosstalk halo cost on outer layers
    #[arg(long, default_value_t = false)]
    no_crosstalk_halo: bool,

    /// Disable exact-oracle Metal window optimization post-pass
    #[arg(long, default_value_t = false)]
    no_window_opt: bool,

    /// JSON array of focus windows: {"kind","net_name","x_mm","y_mm","radius_mm"}
    #[arg(long)]
    focus_windows: Option<PathBuf>,

    /// Export compiled constraints.v1 rules as a KiCad 10 .kicad_dru file
    #[arg(long)]
    export_dru: Option<PathBuf>,

    #[command(flatten)]
    phase6: phase6_args::Phase6Args,
}

#[derive(Debug, Serialize)]
struct FullReport {
    board_name: String,
    layers: usize,
    pads: usize,
    nets: usize,
    dsn_only: bool,
    parse_ms: f64,
    write_ms: f64,
    total_wall_ms: f64,
    metrics: router_cpu::RouteMetrics,
    constraint_report: ConstraintReport,
}

/// Resolve a path for identity comparison: canonicalize when possible (the
/// input `--dru` file normally exists), otherwise canonicalize the parent
/// directory and reattach the file name, falling back to the absolute path.
fn normalized_path(p: &Path) -> PathBuf {
    if let Ok(c) = fs::canonicalize(p) {
        return c;
    }
    let abs = if p.is_absolute() {
        p.to_path_buf()
    } else {
        std::env::current_dir()
            .map(|cwd| cwd.join(p))
            .unwrap_or_else(|_| p.to_path_buf())
    };
    if let (Some(parent), Some(name)) = (abs.parent(), abs.file_name()) {
        if let Ok(cp) = fs::canonicalize(parent) {
            return cp.join(name);
        }
    }
    abs
}

fn same_file_path(a: &Path, b: &Path) -> bool {
    normalized_path(a) == normalized_path(b)
}

#[derive(serde::Deserialize)]
struct RawFocusWindow {
    kind: String,
    net_name: String,
    x_mm: f64,
    y_mm: f64,
    radius_mm: f64,
}

fn sidecar_base_url(url: &str) -> String {
    let u = url.trim_end_matches('/');
    let u = u.strip_suffix("/v1/chat/completions").unwrap_or(u);
    let u = u.strip_suffix("/policy").unwrap_or(u);
    u.trim_end_matches('/').to_string()
}

fn load_focus_windows(path: &Path, board: &BoardIR) -> Result<Vec<router_cpu::FocusWindow>> {
    let text = fs::read_to_string(path)
        .with_context(|| format!("failed to read focus windows {}", path.display()))?;
    let raw: Vec<RawFocusWindow> = serde_json::from_str(&text)
        .with_context(|| format!("invalid focus windows JSON {}", path.display()))?;
    let mut out = Vec::new();
    for fw in raw {
        let net_id = board
            .nets
            .iter()
            .find(|n| {
                n.name == fw.net_name
                    || n.name.trim_start_matches('/') == fw.net_name.trim_start_matches('/')
            })
            .map(|n| n.id);
        let Some(net_id) = net_id else {
            eprintln!(
                "[kicad-router] warning: skipping focus window for unknown net `{}`",
                fw.net_name
            );
            continue;
        };
        let cx = (fw.x_mm * 1_000_000.0).round() as i64;
        let cy = (fw.y_mm * 1_000_000.0).round() as i64;
        let r = ((fw.radius_mm * 1_000_000.0).round() as i64).max(0);
        out.push(router_cpu::FocusWindow {
            kind: fw.kind,
            net_id,
            bbox_nm: (cx - r, cy - r, cx + r, cy + r),
        });
    }
    Ok(out)
}

fn parse_len_um(s: &str) -> Result<f64> {
    let l = s.to_ascii_lowercase();
    if let Some(v) = l.strip_suffix("um") {
        Ok(v.parse()?)
    } else if let Some(v) = l.strip_suffix("mm") {
        Ok(v.parse::<f64>()? * 1000.0)
    } else {
        Ok(l.parse()?)
    }
}

fn parse_len_mm(s: &str) -> Result<f64> {
    let l = s.to_ascii_lowercase();
    if let Some(v) = l.strip_suffix("mm") {
        Ok(v.parse()?)
    } else if let Some(v) = l.strip_suffix("um") {
        Ok(v.parse::<f64>()? / 1000.0)
    } else {
        Ok(l.parse()?)
    }
}

fn merge_cli_constraints(args: &Args, c: &mut RoutingConstraints) -> Result<()> {
    if args.incremental {
        c.incremental_mode = IncrementalMode::KeepExisting;
    } else if args.keep_locked && c.incremental_mode == IncrementalMode::FullReroute {
        c.incremental_mode = IncrementalMode::KeepLocked;
    }
    if args.auto_diff_pairs {
        c.auto_diff_pairs = true;
    }
    for layer in &args.gnd_layer {
        c.layer_rules.push(LayerRule {
            layer: layer.clone(),
            role: LayerRole::GroundPlane,
            strict: true,
            ref_net: None,
            foreign_cost_mult: Some(20),
            preferred_dir: PreferredDir::Any,
        });
    }
    for spec in &args.layer_role {
        let Some((layer, rest)) = spec.split_once('=') else {
            bail!("invalid --layer-role `{spec}`, expected LAYER=role[:strict][:h|:v]");
        };
        let parts: Vec<&str> = rest.split(':').collect();
        let role = match parts[0].to_ascii_lowercase().as_str() {
            "signal" => LayerRole::Signal,
            "ground_plane" | "gnd" => LayerRole::GroundPlane,
            "power_plane" | "pwr" => LayerRole::PowerPlane,
            "mixed" => LayerRole::Mixed,
            other => bail!("unknown layer role `{other}` in `{spec}`"),
        };
        let mut strict = false;
        let mut preferred_dir = PreferredDir::Any;
        for p in &parts[1..] {
            match p.to_ascii_lowercase().as_str() {
                "strict" => strict = true,
                "h" | "horizontal" => preferred_dir = PreferredDir::Horizontal,
                "v" | "vertical" => preferred_dir = PreferredDir::Vertical,
                other => bail!("unknown layer-role flag `{other}` in `{spec}`"),
            }
        }
        c.layer_rules.push(LayerRule {
            layer: layer.to_string(),
            role,
            strict,
            ref_net: None,
            foreign_cost_mult: None,
            preferred_dir,
        });
    }
    for spec in &args.prefer_layer {
        let Some((pat, layers_str)) = spec.split_once('=') else {
            bail!("invalid --prefer-layer `{spec}`, expected PATTERN=L1,L2");
        };
        let preferred_layers: Vec<String> = layers_str
            .split(',')
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty())
            .collect();
        c.signal_rules.push(SignalLayerRule {
            net_match: pat.to_string(),
            allowed_layers: None,
            preferred_layers,
            non_preferred_penalty: Some(28),
            require_adjacent_ref_plane: None,
            max_vias: None,
            width_um: None,
            clearance_um: None,
        });
    }
    for spec in &args.diff_pair {
        let parts: Vec<&str> = spec.split(':').collect();
        let Some((pos, neg)) = parts[0].split_once(',') else {
            bail!(
                "invalid --diff-pair `{spec}`, expected POS,NEG[:w=..][:g=..][:skew=..][:zdiff=..]"
            );
        };
        let mut dp = DiffPairSpec {
            name: format!(
                "{}_{}",
                pos.trim_start_matches('/'),
                neg.trim_start_matches('/')
            ),
            pos: pos.to_string(),
            neg: neg.to_string(),
            width_um: None,
            gap_um: None,
            max_skew_mm: Some(0.25),
            allowed_layers: None,
            preferred_layers: Vec::new(),
            target_zdiff_ohm: None,
        };
        for p in &parts[1..] {
            if let Some(v) = p.strip_prefix("w=") {
                dp.width_um = Some(parse_len_um(v)?);
            } else if let Some(v) = p.strip_prefix("g=") {
                dp.gap_um = Some(parse_len_um(v)?);
            } else if let Some(v) = p.strip_prefix("skew=") {
                dp.max_skew_mm = Some(parse_len_mm(v)?);
            } else if let Some(v) = p.strip_prefix("zdiff=") {
                dp.target_zdiff_ohm = Some(v.to_ascii_lowercase().trim_end_matches("ohm").parse()?);
            } else if let Some(v) = p.strip_prefix("layer=") {
                dp.preferred_layers = v.split(',').map(|s| s.to_string()).collect();
            } else {
                bail!("unknown --diff-pair option `{p}` in `{spec}`");
            }
        }
        c.diff_pairs.push(dp);
    }
    for spec in &args.length_match {
        let parts: Vec<&str> = spec.split(':').collect();
        let nets: Vec<String> = parts[0]
            .split(',')
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty())
            .collect();
        let mut max_skew_mm = 0.5;
        let mut target_mm = None;
        for p in &parts[1..] {
            if let Some(v) = p.strip_prefix("tol=") {
                max_skew_mm = parse_len_mm(v)?;
            } else if let Some(v) = p.strip_prefix("target=") {
                target_mm = Some(parse_len_mm(v)?);
            } else {
                bail!("unknown --length-match option `{p}` in `{spec}`");
            }
        }
        c.length_match_groups.push(LengthMatchGroup {
            name: format!("cli_lm_{}", c.length_match_groups.len() + 1),
            nets,
            target_mm,
            max_skew_mm,
        });
    }
    for spec in &args.impedance {
        // Support `tag:clock:50ohm[:layer=F.Cu,B.Cu][:gap=150um]` without splitting inside `tag:<kind>`.
        let (match_part, rest_str) = if let Some(after_prefix) = spec.strip_prefix("tag:") {
            let Some((tag_name, rem)) = after_prefix.split_once(':') else {
                bail!("invalid --impedance `{spec}`, expected tag:KIND:50ohm[:layer=F.Cu][:gap=150um]");
            };
            (format!("tag:{tag_name}"), rem)
        } else {
            let Some((m, rem)) = spec.split_once(':') else {
                bail!("invalid --impedance `{spec}`, expected NET_OR_MATCH:50ohm[:layer=F.Cu][:gap=150um]");
            };
            (m.to_string(), rem)
        };
        let parts: Vec<&str> = rest_str.split(':').collect();
        let target_ohm: f64 = parts[0]
            .to_ascii_lowercase()
            .trim_end_matches("ohm")
            .parse()?;
        let mut pref_layers = Vec::new();
        let mut gap_um = None;
        let mut kind = ImpedanceKind::SingleEnded;
        for p in &parts[1..] {
            if let Some(v) = p.strip_prefix("layer=") {
                for lv in v.split(',').map(|s| s.trim()).filter(|s| !s.is_empty()) {
                    pref_layers.push(lv.to_string());
                }
            } else if let Some(v) = p.strip_prefix("gap=") {
                gap_um = Some(parse_len_um(v)?);
                kind = ImpedanceKind::Differential;
            } else if p.eq_ignore_ascii_case("diff") {
                kind = ImpedanceKind::Differential;
            } else {
                bail!("unknown --impedance option `{p}` in `{spec}`");
            }
        }
        let nets = if match_part.contains(',') {
            kind = ImpedanceKind::Differential;
            match_part
                .split(',')
                .map(|s| s.trim().to_string())
                .collect()
        } else if match_part.contains('*') || match_part.starts_with("tag:") {
            Vec::new()
        } else {
            vec![match_part.clone()]
        };
        let net_match = if nets.is_empty() {
            Some(match_part)
        } else {
            None
        };
        c.impedance_rules.push(ImpedanceRule {
            name: format!("cli_z_{}", c.impedance_rules.len() + 1),
            kind,
            target_ohm,
            nets,
            net_match,
            preferred_layers: pref_layers,
            ref_layer: None,
            preferred_gap_um: gap_um,
        });
    }
    Ok(())
}

/// Normalize Freerouting CLI compatibility flags and gracefully ignore GUI/no-op flags.
fn normalize_freerouting_args(raw: Vec<String>) -> Vec<String> {
    let mut out = Vec::with_capacity(raw.len());
    let mut i = 0usize;
    while i < raw.len() {
        let a = &raw[i];
        if a == "-de" {
            out.push("--de".to_string());
        } else if a == "-do" {
            out.push("--do".to_string());
        } else if a == "-mp" {
            out.push("--max-iter".to_string());
        } else if a == "-mt" {
            out.push("--threads".to_string());
        } else if a == "-dr" {
            if let Some(next) = raw.get(i + 1) {
                if next.ends_with(".kicad_dru") || next.ends_with(".dru") {
                    out.push("--dru".to_string());
                    out.push(next.clone());
                } else {
                    eprintln!("[kicad-router] ignoring Freerouting .rules file: {next}");
                }
                i += 1;
            }
        } else if let Some(val) = a.strip_prefix("--router.autorouter.max_passes=") {
            out.push("--max-iter".to_string());
            out.push(val.to_string());
        } else if let Some(val) = a.strip_prefix("--router.max_threads=") {
            out.push("--threads".to_string());
            out.push(val.to_string());
        } else if a.starts_with("--gui.")
            || a.starts_with("--api_server.")
            || a.starts_with("--user_data_path=")
            || a == "--help_gui"
            || a == "-dl"
        {
            // Ignored Freerouting GUI/server flags for seamless drop-in CLI compatibility.
        } else if a == "-inc" || a == "-l" || a == "-is" {
            if i + 1 < raw.len() {
                i += 1;
            }
        } else {
            out.push(a.clone());
        }
        i += 1;
    }
    out
}

pub fn run() -> Result<()> {
    let t_all = Instant::now();
    let norm_args = normalize_freerouting_args(std::env::args().collect());
    let args = Args::parse_from(norm_args);

    // Never let --export-dru clobber the input --dru rules file.
    if let (Some(ref dru_in), Some(ref dru_out)) = (&args.dru, &args.export_dru) {
        if same_file_path(dru_in, dru_out) {
            bail!(
                "--export-dru `{}` would overwrite the input `--dru` file `{}`; refusing to overwrite an input file",
                dru_out.display(),
                dru_in.display()
            );
        }
    }

    if let Some(ref val_path) = args.validate_constraints {
        let s = fs::read_to_string(val_path)
            .with_context(|| format!("failed to read constraints {}", val_path.display()))?;
        let parsed = serde_json::from_str::<RoutingConstraints>(&s)
            .with_context(|| format!("invalid constraints JSON {}", val_path.display()))?;
        if parsed.schema_version != "1.0" {
            bail!(
                "unsupported schema_version `{}` in {} (expected `1.0`)",
                parsed.schema_version,
                val_path.display()
            );
        }
        println!("constraints valid: {}", val_path.display());
        return Ok(());
    }

    if let Some(ref bench_path) = args.bench_metal {
        let rep = run_crossover_benchmark(Some(bench_path))?;
        println!("Device: {}", rep.device_name);
        println!(
            "{:>10} {:>5} {:>10} {:>10} {:>10} {:>10} {:>8} {:>8} {:>15}",
            "grid",
            "B",
            "astar_st",
            "astar_par",
            "cpu_fld",
            "metal_ms",
            "vs_fld",
            "vs_par",
            "winner"
        );
        for p in &rep.points {
            let g = format!("{}x{}x{}", p.w, p.h, p.layers);
            println!(
                "{:>10} {:>5} {:>9.2}m {:>9.2}m {:>9.2}m {:>9.2}m {:>7.2}x {:>7.2}x {:>15}",
                g,
                p.batch,
                p.cpu_astar_st_ms,
                p.cpu_astar_rayon_ms,
                p.cpu_full_field_ms,
                p.metal_batched_ms,
                p.metal_vs_cpu_field_x,
                p.metal_vs_astar_rayon_x,
                p.winner
            );
        }
        println!(
            "Recommended Auto Gate: B_min={}, C_min={} ({})",
            rep.recommended_min_batch, rep.recommended_min_batch_cells, rep.note
        );
        return Ok(());
    }

    let dsn_path = args
        .dsn_path
        .clone()
        .context("--de <design.dsn> is required")?;
    let ses_path = args
        .ses_path
        .clone()
        .context("--do <output.ses> is required")?;

    let t_parse = Instant::now();
    let dsn_text = fs::read_to_string(&dsn_path)
        .with_context(|| format!("failed to read DSN {}", dsn_path.display()))?;
    let dsn = parse_dsn(&dsn_text).context("failed to parse DSN")?;

    let meta: Option<BoardMetaJson> = if let Some(ref p) = args.meta {
        let s = fs::read_to_string(p)
            .with_context(|| format!("failed to read meta {}", p.display()))?;
        Some(serde_json::from_str(&s).context("failed to parse board_meta.json")?)
    } else {
        None
    };

    let dru = if let Some(ref p) = args.dru {
        let s =
            fs::read_to_string(p).with_context(|| format!("failed to read DRU {}", p.display()))?;
        Some(parse_dru(&s).context("failed to parse .kicad_dru")?)
    } else {
        None
    };

    let mut constraints = if let Some(ref cp) = args.constraints {
        let s = fs::read_to_string(cp)
            .with_context(|| format!("failed to read constraints {}", cp.display()))?;
        serde_json::from_str::<RoutingConstraints>(&s)
            .context("failed to parse constraints JSON")?
    } else {
        RoutingConstraints::default()
    };
    merge_cli_constraints(&args, &mut constraints)?;
    if constraints.incremental_mode == IncrementalMode::KeepLocked && meta.is_none() {
        bail!("--keep-locked requires --meta <board_meta.json> (Specctra DSN omits lock flags)");
    }
    let keep_wiring = constraints.incremental_mode != IncrementalMode::FullReroute;

    let dsn_only = meta.is_none();
    let mut board = BoardIR::from_dsn_with_wiring(&dsn, meta.as_ref(), dru.as_ref(), keep_wiring);
    if let Some(ec_um) = args.edge_clearance_um {
        board.rules.min_copper_edge_clearance_nm = ec_um as i64 * 1000;
    }
    let mut compiled_constraints = board
        .apply_constraints(&constraints)
        .map_err(|e| anyhow::anyhow!("constraints error: {e}"))?;
    if args.phase6.dru_hs {
        if let Some(dru_rules) = &dru {
            for w in &dru_rules.hs_warnings {
                eprintln!("[kicad-router] dru warning: {w}");
            }
            let n_warn = compiled_constraints.warnings.len();
            grid_core::dru_compile::compile_dru_hs(&board, dru_rules, &mut compiled_constraints);
            for w in &compiled_constraints.warnings[n_warn..] {
                eprintln!("[kicad-router] dru warning: {w}");
            }
        }
    }
    let focus_windows = match &args.focus_windows {
        Some(p) => load_focus_windows(p, &board)?,
        None => Vec::new(),
    };
    let parse_ms = (t_parse.elapsed().as_secs_f64() * 1000.0 * 100.0).round() / 100.0;

    let policy_req = build_policy_request(&board, None);
    let policy_outcome = match args.policy {
        CliPolicy::Heuristic => HeuristicPolicy.decide(&policy_req, &board),
        CliPolicy::Sidecar => {
            let client = SidecarPolicy::new(
                args.sidecar_url.clone(),
                args.sidecar_model.clone(),
                args.sidecar_timeout_ms,
            );
            client.decide(&policy_req, &board)
        }
    };
    if let Some(ref fb) = policy_outcome.fallback_reason {
        eprintln!("[kicad-router] policy sidecar fallback to heuristic: {fb}");
    }

    let mut cfg = RouterConfig {
        grid_pitch_um: args.grid_um,
        max_iterations: args.max_iter,
        threads: args.threads,
        portfolio_size: args.portfolio,
        policy_arms: args.phase6.select_arm(&policy_outcome.response)?,
        intra_pass_batching: args.intra_pass_batching,
        plane_layer_mult: policy_outcome.response.congestion_schedule.plane_layer_mult,
        via_cost: policy_outcome.response.congestion_schedule.via_cost,
        dogbone_penalty: policy_outcome.response.congestion_schedule.dogbone_penalty,
        present_start: policy_outcome.response.congestion_schedule.present_start,
        present_mult: policy_outcome.response.congestion_schedule.present_mult,
        backend: match args.backend {
            CliBackend::Auto => BackendMode::Auto,
            CliBackend::Cpu => BackendMode::Cpu,
            CliBackend::Metal => BackendMode::Metal,
        },
        allow_via_in_pad: args.allow_via_in_pad,
        enable_return_vias: !args.no_return_vias,
        enable_crosstalk_halo: !args.no_crosstalk_halo,
        enable_window_opt: !args.no_window_opt,
        focus_windows,
        window_ranker_url: match args.policy {
            CliPolicy::Sidecar => Some(sidecar_base_url(&args.sidecar_url)),
            CliPolicy::Heuristic => None,
        },
        phase6: (&args.phase6).into(),
        ..Default::default()
    };
    if let Some(b) = args.metal_min_batch {
        cfg.metal_min_batch = b;
    }
    if let Some(c) = args.metal_min_cells {
        cfg.metal_min_cells = c;
    }

    let result = route_board_with_constraints(
        &board,
        &cfg,
        &policy_outcome.response,
        policy_outcome.fallback_reason.clone(),
        &compiled_constraints,
    );

    if let Some(ref dru_out) = args.export_dru {
        let compiled = grid_core::compile_constraints(&board, &board.stackup, &constraints)
            .map_err(|e| anyhow::anyhow!("failed to compile constraints for DRU export: {e}"))?;
        let dru_text = grid_core::export_constraints_to_dru(&board, &compiled);
        if let Some(parent) = dru_out.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent).with_context(|| {
                    format!("failed to create DRU export directory {}", parent.display())
                })?;
            }
        }
        fs::write(dru_out, dru_text)
            .with_context(|| format!("failed to write DRU {}", dru_out.display()))?;
    }

    let t_write = Instant::now();
    let mut by_net: BTreeMap<u32, SesNetRoute> = BTreeMap::new();
    for seg in &result.segments {
        let net_name = board.net(seg.net_id).name.clone();
        let entry = by_net.entry(seg.net_id).or_insert_with(|| SesNetRoute {
            net_name,
            wires: Vec::new(),
            vias: Vec::new(),
        });
        if let Some(last) = entry.wires.last_mut() {
            if last.layer == board.layers[seg.layer_idx].name
                && last.width_nm == seg.width_nm
                && last.points_nm.last() == Some(&(seg.ax_nm, seg.ay_nm))
            {
                last.points_nm.push((seg.bx_nm, seg.by_nm));
                continue;
            }
        }
        entry.wires.push(SesWire {
            layer: board.layers[seg.layer_idx].name.clone(),
            width_nm: seg.width_nm,
            points_nm: vec![(seg.ax_nm, seg.ay_nm), (seg.bx_nm, seg.by_nm)],
        });
    }
    for v in &result.vias {
        let net_name = board.net(v.net_id).name.clone();
        let vd = &board.via_defs[v.via_def_idx.min(board.via_defs.len() - 1)];
        let entry = by_net.entry(v.net_id).or_insert_with(|| SesNetRoute {
            net_name,
            wires: Vec::new(),
            vias: Vec::new(),
        });
        entry.vias.push(SesVia {
            padstack: vd.name.clone(),
            x_nm: v.x_nm,
            y_nm: v.y_nm,
        });
    }

    let via_defs: Vec<SesViaDef> = board
        .via_defs
        .iter()
        .map(|vd| SesViaDef {
            name: vd.name.clone(),
            diameter_nm: vd.diameter_nm,
            layers: vd.layers.clone(),
        })
        .collect();
    let routes: Vec<SesNetRoute> = by_net.into_values().collect();
    let design_name = dsn_path
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or(&board.name);
    let ses_text = write_ses(&dsn, design_name, &via_defs, &routes);
    if let Some(parent) = ses_path.parent() {
        fs::create_dir_all(parent).ok();
    }
    fs::write(&ses_path, ses_text)
        .with_context(|| format!("failed to write SES {}", ses_path.display()))?;
    let write_ms = (t_write.elapsed().as_secs_f64() * 1000.0 * 100.0).round() / 100.0;
    let total_wall_ms = (t_all.elapsed().as_secs_f64() * 1000.0 * 100.0).round() / 100.0;

    let report = FullReport {
        board_name: board.name.clone(),
        layers: board.num_layers(),
        pads: board.pads.len(),
        nets: board.nets.len(),
        dsn_only,
        parse_ms,
        write_ms,
        total_wall_ms,
        metrics: result.metrics.clone(),
        constraint_report: result.constraint_report.clone(),
    };

    if let Some(ref rp) = args.report {
        if let Some(parent) = rp.parent() {
            fs::create_dir_all(parent).ok();
        }
        fs::write(rp, serde_json::to_string_pretty(&report)?)?;
    }

    if let Some(ref tp) = args.export_trace {
        if let Some(parent) = tp.parent() {
            fs::create_dir_all(parent).ok();
        }
        let rec = PolicyTraceRecord {
            request: policy_req,
            policy: policy_outcome.response,
            selected_arm: result.metrics.winning_arm.clone(),
            metrics_json: serde_json::to_value(&result.metrics)?,
        };
        let mut f = OpenOptions::new().create(true).append(true).open(tp)?;
        writeln!(f, "{}", serde_json::to_string(&rec)?)?;
    }

    eprintln!(
        "[kicad-router] {} | mode={} | policy={} ({}) | arm={} ({}/{}) | backend={} (t={} mb={}) | grid={}x{}x{} ({}um) | tasks={}/{} (skip={}) | pf_it={} rep={} stitch={} elim2l={} | segs={} vias={} wl={}mm | risk={} drc={} | total={}ms",
        board.name,
        if dsn_only { "dsn_only" } else { "meta" },
        result.metrics.policy_provider,
        result.metrics.policy_fallback.as_deref().unwrap_or("ok"),
        result.metrics.winning_arm,
        result.metrics.portfolio_arms_run,
        result.metrics.threads_used,
        result.metrics.backend_used,
        result.metrics.threads_used,
        result.metrics.metal_batches,
        result.metrics.grid_width,
        result.metrics.grid_height,
        result.metrics.grid_layers,
        result.metrics.grid_pitch_nm / 1000,
        result.metrics.routed_tasks,
        result.metrics.total_tasks,
        result.metrics.tasks_skipped_already_connected,
        result.metrics.pathfinder_iterations,
        result.metrics.repair_rounds,
        result.metrics.stitch_vias_added,
        result.metrics.vias_eliminated_2l,
        result.metrics.total_segs,
        result.metrics.total_vias,
        result.metrics.total_wirelength_mm,
        result.metrics.estimated_thermal_risk,
        result.metrics.internal_drc_violations,
        total_wall_ms
    );
    if result.constraint_report.active {
        let cr = &result.constraint_report;
        let dp_ok = cr.diff_pairs.iter().filter(|d| d.coupled).count();
        let lm_ok = cr.length_match_groups.iter().filter(|g| g.met).count();
        eprintln!(
            "[kicad-router] constraints | stackup={} | fixed={}/{} | strict_plane_foreign={} | Z={} | diff={}/{} | lm={}/{} | warnings={}",
            cr.stackup_source,
            cr.fixed_segments_preserved,
            cr.fixed_vias_preserved,
            cr.strict_plane_foreign_segs,
            cr.impedance_solutions.len(),
            dp_ok,
            cr.diff_pairs.len(),
            lm_ok,
            cr.length_match_groups.len(),
            cr.warnings.len()
        );
    }
    Ok(())
}
