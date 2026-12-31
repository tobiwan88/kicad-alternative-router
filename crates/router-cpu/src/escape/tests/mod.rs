mod arrays;
mod assign;
mod perimeter;
pub(crate) use perimeter::qfn;
mod row_jogs;
mod splice;
mod thermal_cost;

use super::{augment_tap_ports, AccessGeom, AugmentCtx};
use crate::phase6::{AccessMode, Phase6Config, Phase6Stats};
use crate::types::{RouteTask, TapPort, TaskGoal};
use drc_check::DrcEngine;
use grid_core::package::{ArrayKind, PadArray};
use grid_core::{
    BoardIR, CompiledConstraints, DesignRules, LayerIR, NetClassIR, NetIR, NetId, PadIR, PadShape,
    RoutingGrid, SegmentIR, StackupIR,
};

const WIDTH_NM: i64 = 100_000;
const ORIGIN_NM: i64 = 5_000_000;

fn pad(net_id: NetId, x_nm: i64, y_nm: i64, half: (i64, i64), angle_deg: f64) -> PadIR {
    let round = half.0 == half.1;
    PadIR {
        id: 0,
        reference: "U1".into(),
        pad_num: String::new(),
        net_id,
        x_nm,
        y_nm,
        layer_mask: 1,
        shape: if round {
            PadShape::Circle
        } else {
            PadShape::Obb
        },
        hx_nm: half.0,
        hy_nm: half.1,
        corner_r_nm: if round { half.0 } else { 0 },
        angle_deg,
        is_through_hole: false,
        is_npth: false,
        drill_nm: 0,
        local_clearance_nm: 0,
        bound_r_nm: (half.0 as f64).hypot(half.1 as f64).ceil() as i64,
    }
}

/// Board with one via size, 100 um tracks and clearance, and nets derived from
/// the pads. The outline leaves room for escapes on every side.
pub(crate) fn board(layers: usize, via: (i64, i64), mut pads: Vec<PadIR>) -> BoardIR {
    for (i, p) in pads.iter_mut().enumerate() {
        p.id = i;
        p.pad_num = i.to_string();
    }
    let n_nets = pads.iter().map(|p| p.net_id).max().unwrap_or(0);
    let nets = (1..=n_nets)
        .map(|id| NetIR {
            id,
            name: format!("N{id}"),
            class_id: 0,
            width_nm: WIDTH_NM,
            clearance_nm: 100_000,
            via_def_idx: 0,
            pad_ids: pads
                .iter()
                .filter(|p| p.net_id == id)
                .map(|p| p.id)
                .collect(),
        })
        .collect();
    let w = pads.iter().map(|p| p.x_nm).max().unwrap_or(0) + ORIGIN_NM;
    let h = pads.iter().map(|p| p.y_nm).max().unwrap_or(0) + ORIGIN_NM;
    let names: Vec<String> = (0..layers).map(|i| format!("L{i}.Cu")).collect();
    BoardIR {
        name: "escape_test".into(),
        layers: names
            .iter()
            .enumerate()
            .map(|(index, name)| LayerIR {
                index,
                name: name.clone(),
                is_power_plane: false,
            })
            .collect(),
        outline_nm: vec![(0, 0), (w, 0), (w, h), (0, h)],
        bbox_nm: (0, 0, w, h),
        rules: DesignRules {
            default_track_width_nm: WIDTH_NM,
            min_track_width_nm: WIDTH_NM,
            min_clearance_nm: 100_000,
            min_hole_clearance_nm: 150_000,
            inner_pth_hole_clearance_nm: 150_000,
            min_hole_to_hole_nm: 250_000,
            ..Default::default()
        },
        netclasses: vec![NetClassIR {
            id: 0,
            name: "Default".into(),
            width_nm: WIDTH_NM,
            clearance_nm: 100_000,
            via_def_idx: 0,
        }],
        nets,
        pads,
        keepouts: vec![],
        planes: vec![],
        via_defs: vec![dsn_ses_io::dsn::DsnViaDef {
            name: "V".into(),
            diameter_nm: via.0,
            drill_nm: via.1,
            layers: names.clone(),
        }],
        dominant_inner_plane_net: vec![None; layers],
        ref_pad_pair_clearance_nm: Default::default(),
        stackup: StackupIR::default_fr4(&names),
        fixed_segments: vec![],
        fixed_vias: vec![],
        tuning_profiles: Default::default(),
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
    }
}

/// `n` x `n` balls, each on its own net, with ids in row-major order.
pub(crate) fn ball_grid(n: usize, pitch_nm: i64, ball_r_nm: i64) -> Vec<PadIR> {
    (0..n * n)
        .map(|i| {
            let (x, y) = ((i % n) as i64, (i / n) as i64);
            pad(
                i as NetId + 1,
                ORIGIN_NM + x * pitch_nm,
                ORIGIN_NM + y * pitch_nm,
                (ball_r_nm, ball_r_nm),
                0.0,
            )
        })
        .collect()
}

pub(crate) fn segment(net_id: NetId, layer_idx: usize, a: (i64, i64), b: (i64, i64)) -> SegmentIR {
    SegmentIR {
        net_id,
        layer_idx,
        width_nm: WIDTH_NM,
        ax_nm: a.0,
        ay_nm: a.1,
        bx_nm: b.0,
        by_nm: b.1,
    }
}

pub(crate) fn only_array(board: &BoardIR, kind: ArrayKind) -> PadArray {
    let mut arrays = grid_core::package::detect_arrays(board);
    assert_eq!(arrays.len(), 1);
    assert_eq!(arrays[0].kind, kind);
    arrays.remove(0)
}

fn task(board: &BoardIR, src_pad_id: usize, goal: TaskGoal) -> RouteTask {
    RouteTask {
        id: 0,
        net_id: board.pads[src_pad_id].net_id,
        class_id: 0,
        width_nm: WIDTH_NM,
        via_dia_nm: board.via_defs[0].diameter_nm,
        via_drill_nm: board.via_defs[0].drill_nm,
        via_def_idx: 0,
        src_pad_id,
        goal,
        est_dist_nm: 0,
        bbox_nm: board.bbox_nm,
    }
}

fn augment(
    b: &BoardIR,
    grid: &RoutingGrid,
    constraints: &CompiledConstraints,
    cfg: &Phase6Config,
    ports: &mut [Vec<TapPort>],
) -> Phase6Stats {
    let ctx = AugmentCtx {
        board: b,
        grid,
        constraints,
        cfg,
        via_cost: 80,
        allow_via_in_pad: false,
    };
    augment_tap_ports(&ctx, &mut DrcEngine::new(b), ports)
}

/// 8x8 balls at 1.0 mm with 0.45 mm vias, each net also owning a far pad.
fn lane_board() -> BoardIR {
    let mut pads = ball_grid(8, 1_000_000, 250_000);
    for i in 0..64 {
        let at = (20_000_000, 3_000_000 + i64::from(i) * 400_000);
        let mut far = pad(i + 1, at.0, at.1, (150_000, 150_000), 0.0);
        far.reference = String::new();
        pads.push(far);
    }
    board(6, (450_000, 200_000), pads)
}

fn lane_ports(b: &BoardIR, depart_layers: usize, lanes: bool) -> (Vec<Vec<TapPort>>, Phase6Stats) {
    let cfg = Phase6Config {
        access: AccessMode::Assigned,
        depart_layers,
        lanes,
        ..Phase6Config::off()
    };
    let grid = RoutingGrid::build(b, 133_300);
    let mut ports = vec![vec![]; b.pads.len()];
    let none = CompiledConstraints::empty(b);
    let stats = augment(b, &grid, &none, &cfg, &mut ports);
    (ports, stats)
}

/// Commits all sites into one engine and demands zero violations.
fn assert_jointly_legal<'g>(board: &BoardIR, geoms: impl IntoIterator<Item = &'g AccessGeom>) {
    let mut drc = DrcEngine::new(board);
    for g in geoms {
        drc.add_via(g.via.clone());
        for s in &g.segs {
            drc.add_segment(s.clone());
        }
    }
    let violations = drc.check_all();
    assert!(violations.is_empty(), "{:?}", violations.first());
}
