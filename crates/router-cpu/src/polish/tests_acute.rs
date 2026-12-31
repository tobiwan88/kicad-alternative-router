use super::eliminate_acute_angles;
use super::geom::pt_len;
use super::geom::{angle_between_deg, other_end_within};
use drc_check::DrcEngine;
use dsn_ses_io::dsn::DsnViaDef;
use grid_core::BoardIR;
use grid_core::LayerIR;
use grid_core::NetClassIR;
use grid_core::NetIR;
use grid_core::NetId;
use grid_core::PadIR;
use grid_core::PadShape;
use grid_core::SegmentIR;
use std::collections::HashMap;
use std::collections::HashSet;
const W: i64 = 200_000;

fn seg(net: NetId, layer: usize, a: (i64, i64), b: (i64, i64)) -> SegmentIR {
    SegmentIR {
        net_id: net,
        layer_idx: layer,
        width_nm: W,
        ax_nm: a.0,
        ay_nm: a.1,
        bx_nm: b.0,
        by_nm: b.1,
    }
}

#[allow(clippy::too_many_arguments)]
fn pad(
    id: usize,
    net: NetId,
    x: i64,
    y: i64,
    layer_mask: u64,
    radius: i64,
    through: bool,
    drill: i64,
) -> PadIR {
    PadIR {
        id,
        reference: format!("P{id}"),
        pad_num: "1".into(),
        net_id: net,
        x_nm: x,
        y_nm: y,
        layer_mask,
        shape: PadShape::Circle,
        hx_nm: radius,
        hy_nm: radius,
        corner_r_nm: radius,
        angle_deg: 0.0,
        is_through_hole: through,
        is_npth: false,
        drill_nm: drill,
        bound_r_nm: radius.max(drill / 2),
        local_clearance_nm: 0,
    }
}

fn test_board(num_layers: usize, size_nm: i64) -> BoardIR {
    let names = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"];
    let layer_names: Vec<String> = names[..num_layers].iter().map(|s| s.to_string()).collect();
    let layers: Vec<LayerIR> = (0..num_layers)
        .map(|i| LayerIR {
            index: i,
            name: names[i].into(),
            is_power_plane: false,
        })
        .collect();
    BoardIR {
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
        name: "polish_test".into(),
        layers,
        outline_nm: vec![(0, 0), (size_nm, 0), (size_nm, size_nm), (0, size_nm)],
        bbox_nm: (0, 0, size_nm, size_nm),
        rules: grid_core::DesignRules::default(),
        netclasses: vec![NetClassIR {
            id: 0,
            name: "Default".into(),
            width_nm: W,
            clearance_nm: 200_000,
            via_def_idx: 0,
        }],
        nets: vec![
            NetIR {
                id: 1,
                name: "SIG".into(),
                class_id: 0,
                width_nm: W,
                clearance_nm: 200_000,
                via_def_idx: 0,
                pad_ids: vec![],
            },
            NetIR {
                id: 2,
                name: "/GND".into(),
                class_id: 0,
                width_nm: W,
                clearance_nm: 200_000,
                via_def_idx: 0,
                pad_ids: vec![],
            },
        ],
        pads: vec![],
        keepouts: vec![],
        planes: vec![],
        via_defs: vec![DsnViaDef {
            name: "V".into(),
            diameter_nm: 600_000,
            drill_nm: 300_000,
            layers: names[..num_layers].iter().map(|s| s.to_string()).collect(),
        }],
        dominant_inner_plane_net: vec![None; num_layers],
        ref_pad_pair_clearance_nm: Default::default(),
        stackup: grid_core::StackupIR::default_fr4(&layer_names),
        fixed_segments: vec![],
        fixed_vias: vec![],
        tuning_profiles: Default::default(),
    }
}

fn active_segs(drc: &DrcEngine) -> Vec<(NetId, usize, i64, i64, i64, i64)> {
    let mut v: Vec<_> = drc
        .segs
        .iter()
        .filter_map(|s| {
            s.as_ref()
                .map(|s| (s.net_id, s.layer_idx, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm))
        })
        .collect();
    v.sort_unstable();
    v
}

// ---- eliminate_acute_angles ----

fn acute_pair() -> (SegmentIR, SegmentIR, (i64, i64)) {
    let v = (5_000_000, 5_000_000);
    let a = seg(1, 0, (1_000_000, 5_000_000), v);
    let b = seg(1, 0, v, (4_133_975, 5_500_000)); // ~30 deg hairpin
    (a, b, v)
}

fn endpoint_graph_reaches(drc: &DrcEngine, from: (i64, i64), targets: &[(i64, i64)]) -> bool {
    let mut adj: HashMap<(i64, i64), Vec<(i64, i64)>> = HashMap::new();
    for s in drc.segs.iter().filter_map(|o| o.as_ref()) {
        adj.entry((s.ax_nm, s.ay_nm))
            .or_default()
            .push((s.bx_nm, s.by_nm));
        adj.entry((s.bx_nm, s.by_nm))
            .or_default()
            .push((s.ax_nm, s.ay_nm));
    }
    let mut seen: HashSet<(i64, i64)> = HashSet::from([from]);
    let mut stack = vec![from];
    while let Some(p) = stack.pop() {
        if let Some(ns) = adj.get(&p) {
            for &n in ns {
                if seen.insert(n) {
                    stack.push(n);
                }
            }
        }
    }
    targets.iter().all(|t| seen.contains(t))
}

fn acute_pairs_at(drc: &DrcEngine, net: NetId, layer: usize, p: (i64, i64)) -> usize {
    let mut dirs: Vec<(f64, f64)> = Vec::new();
    for s in drc.segs.iter().filter_map(|o| o.as_ref()) {
        if s.net_id != net || s.layer_idx != layer {
            continue;
        }
        if let Some(o) = other_end_within(s, p, 2_000.0) {
            dirs.push(((o.0 - p.0) as f64, (o.1 - p.1) as f64));
        }
    }
    let mut n = 0;
    for i in 0..dirs.len() {
        for j in (i + 1)..dirs.len() {
            if angle_between_deg(dirs[i].0, dirs[i].1, dirs[j].0, dirs[j].1) < 85.0 {
                n += 1;
            }
        }
    }
    n
}

#[test]
fn chamfers_acute_corner_to_obtuse() {
    let board = test_board(2, 20_000_000);
    let (a, b, v) = acute_pair();
    let mut drc = DrcEngine::new(&board);
    drc.add_segment(a);
    drc.add_segment(b);
    assert_eq!(eliminate_acute_angles(&board, &mut drc, &HashSet::new()), 1);
    let segs: Vec<SegmentIR> = drc.segs.iter().filter_map(|s| s.clone()).collect();
    assert_eq!(segs.len(), 3);
    // No segment still touches the original acute vertex.
    for s in &segs {
        assert_ne!((s.ax_nm, s.ay_nm), v);
        assert_ne!((s.bx_nm, s.by_nm), v);
    }
    // Chamfer segment exists and both corner angles are >= 88 deg.
    let chamfer = segs
        .iter()
        .find(|s| {
            (s.ax_nm, s.ay_nm) != (1_000_000, 5_000_000)
                && (s.bx_nm, s.by_nm) != (4_133_975, 5_500_000)
                && (s.ax_nm, s.ay_nm) != (4_133_975, 5_500_000)
                && (s.bx_nm, s.by_nm) != (1_000_000, 5_000_000)
        })
        .expect("chamfer segment");
    assert!(pt_len(chamfer.ax_nm, chamfer.ay_nm, chamfer.bx_nm, chamfer.by_nm) > 1_000.0);
    assert!(drc.check_all().is_empty());
}

#[test]
fn t_junction_is_untouched() {
    let board = test_board(2, 20_000_000);
    let (a, b, v) = acute_pair();
    let mut drc = DrcEngine::new(&board);
    drc.add_segment(a);
    drc.add_segment(b);
    drc.add_segment(seg(1, 0, v, (5_000_000, 9_000_000))); // third branch -> degree 3
    let before = active_segs(&drc);
    assert_eq!(eliminate_acute_angles(&board, &mut drc, &HashSet::new()), 0);
    assert_eq!(active_segs(&drc), before);
}

#[test]
fn acute_corner_with_branch_on_retracted_stub_is_skipped() {
    let board = test_board(2, 20_000_000);
    let (a, b, _v) = acute_pair();
    let mut drc = DrcEngine::new(&board);
    drc.add_segment(a);
    drc.add_segment(b);
    // Same-net branch whose endpoint lands on the interior of the
    // retracted stub `v -> p_a` (0.1 mm west of the corner, well inside
    // the ~0.35 mm pull-back). Chamfering would sever this branch, even
    // though the vertex at `v` itself still has degree exactly 2.
    drc.add_segment(seg(1, 0, (4_900_000, 5_000_000), (4_900_000, 7_000_000)));
    let before = active_segs(&drc);
    assert_eq!(eliminate_acute_angles(&board, &mut drc, &HashSet::new()), 0);
    assert_eq!(active_segs(&drc), before);
}

#[test]
fn obstacle_blocked_chamfer_rolls_back() {
    let mut board = test_board(2, 20_000_000);
    // Foreign pad sitting on the would-be chamfer midpoint.
    board.pads.push(pad(
        0, 2, 4_673_000, 5_087_000, 0b11, 300_000, true, 400_000,
    ));
    let (a, b, _v) = acute_pair();
    let mut drc = DrcEngine::new(&board);
    drc.add_segment(a);
    drc.add_segment(b);
    let before = active_segs(&drc);
    assert_eq!(eliminate_acute_angles(&board, &mut drc, &HashSet::new()), 0);
    assert_eq!(active_segs(&drc), before);
}

#[test]
fn fixed_copper_is_never_chamfered() {
    let mut board = test_board(2, 20_000_000);
    let (a, b, _v) = acute_pair();
    board.fixed_segments = vec![a.clone(), b.clone()];
    let mut drc = DrcEngine::new(&board);
    assert_eq!(drc.fixed_seg_count, 2);
    assert_eq!(eliminate_acute_angles(&board, &mut drc, &HashSet::new()), 0);
    let tup = |s: &SegmentIR| {
        (
            s.net_id,
            s.layer_idx,
            s.width_nm,
            s.ax_nm,
            s.ay_nm,
            s.bx_nm,
            s.by_nm,
        )
    };
    assert_eq!(drc.segs[0].as_ref().map(tup), Some(tup(&a)));
    assert_eq!(drc.segs[1].as_ref().map(tup), Some(tup(&b)));
}

#[test]
fn short_segment_45deg_corner_with_wide_track_is_chamfered() {
    // min_len = 175 um, w = 300 um: old `d.max(0.8*w)` = 240 um exceeded
    // 0.49*min_len and skipped the corner; new `d` = 78.75 um must chamfer.
    let board = test_board(2, 20_000_000);
    let v = (10_000_000, 10_000_000);
    let a = (9_825_000, 10_000_000); // 175 um west leg
    let b = (8_585_786, 11_414_214); // 2 mm at 135 deg -> 45 deg corner
    let wide = |s: SegmentIR| SegmentIR {
        width_nm: 300_000,
        ..s
    };
    let mut drc = DrcEngine::new(&board);
    drc.add_segment(wide(seg(1, 0, a, v)));
    drc.add_segment(wide(seg(1, 0, v, b)));
    assert_eq!(eliminate_acute_angles(&board, &mut drc, &HashSet::new()), 1);
    let segs: Vec<SegmentIR> = drc.segs.iter().filter_map(|s| s.clone()).collect();
    assert_eq!(segs.len(), 3);
    for s in &segs {
        assert_ne!((s.ax_nm, s.ay_nm), v);
        assert_ne!((s.bx_nm, s.by_nm), v);
    }
    assert!(endpoint_graph_reaches(&drc, a, &[a, b]));
    assert!(drc.check_all().is_empty());
}

#[test]
fn pad_fanout_20deg_deg2_eliminates_acute_and_keeps_connectivity() {
    let mut board = test_board(2, 20_000_000);
    let v = (10_000_000, 10_000_000);
    board
        .pads
        .push(pad(0, 1, v.0, v.1, 0b11, 400_000, false, 0));
    let a = (12_000_000, 10_000_000); // short leg, 2 mm east
    let b = (13_758_770, 11_368_081); // long leg, 4 mm at 20 deg
    let mut drc = DrcEngine::new(&board);
    drc.add_segment(seg(1, 0, v, a));
    drc.add_segment(seg(1, 0, v, b));
    assert_eq!(acute_pairs_at(&drc, 1, 0, v), 1);
    assert_eq!(eliminate_acute_angles(&board, &mut drc, &HashSet::new()), 1);
    assert_eq!(acute_pairs_at(&drc, 1, 0, v), 0);
    assert!(endpoint_graph_reaches(&drc, v, &[a, b]));
    assert!(drc.check_all().is_empty());
}

#[test]
fn pad_fanout_65deg_deg3_eliminates_acute_and_keeps_connectivity() {
    let mut board = test_board(2, 20_000_000);
    let v = (10_000_000, 10_000_000);
    board
        .pads
        .push(pad(0, 1, v.0, v.1, 0b11, 400_000, false, 0));
    let a = (12_000_000, 10_000_000); // short leg, 2 mm east
    let b = (11_690_473, 13_625_231); // long leg, 4 mm at 65 deg
    let c = (7_000_000, 10_000_000); // third branch, 3 mm west (deg 3)
    let mut drc = DrcEngine::new(&board);
    drc.add_segment(seg(1, 0, v, a));
    drc.add_segment(seg(1, 0, v, b));
    drc.add_segment(seg(1, 0, v, c));
    assert_eq!(acute_pairs_at(&drc, 1, 0, v), 1);
    assert_eq!(eliminate_acute_angles(&board, &mut drc, &HashSet::new()), 1);
    assert_eq!(acute_pairs_at(&drc, 1, 0, v), 0);
    assert!(endpoint_graph_reaches(&drc, v, &[a, b, c]));
    assert!(drc.check_all().is_empty());
}

// ---- prune_short_hop_vias_ml ----

#[test]
fn phase2_candidate1_rollback_then_candidate2_uses_refreshed_ids() {
    let mut board = test_board(2, 20_000_000);
    let v = (10_000_000, 10_000_000);
    board
        .pads
        .push(pad(0, 1, v.0, v.1, 0b11, 400_000, false, 0));
    let a = (14_000_000, 10_000_000); // short leg, 4 mm east
    let b = (13_500_000, 18_000_000); // long leg at ~66 deg, B almost due north of A
                                      // Foreign pad on the Candidate-1 T-split bridge M->B (x = 13.5 mm):
                                      // M = (13_500_000, 10_000_000), so (13_500_000, 11_000_000) blocks it,
                                      // forcing Candidate 1 to fail DRC and roll back, then Candidate 2
                                      // (direct A->B, ~86 deg at A, clear of the small pad) must remove the
                                      // REFRESHED long-leg id.
    board
        .pads
        .push(pad(1, 2, 13_500_000, 11_000_000, 0b11, 100_000, false, 0));
    let mut drc = DrcEngine::new(&board);
    drc.add_segment(seg(1, 0, v, a));
    drc.add_segment(seg(1, 0, v, b));
    assert_eq!(acute_pairs_at(&drc, 1, 0, v), 1);
    assert_eq!(eliminate_acute_angles(&board, &mut drc, &HashSet::new()), 1);
    assert_eq!(acute_pairs_at(&drc, 1, 0, v), 0);
    assert!(endpoint_graph_reaches(&drc, v, &[a, b]));
    let segs: Vec<SegmentIR> = drc.segs.iter().filter_map(|s| s.clone()).collect();
    // Exactly short leg + direct bridge; the rolled-back long leg must
    // have been removed via its refreshed id (no duplicate V->B).
    assert_eq!(segs.len(), 2, "segs: {segs:?}");
    assert!(!segs.iter().any(|s| {
        (s.ax_nm, s.ay_nm) == v && (s.bx_nm, s.by_nm) == b
            || (s.bx_nm, s.by_nm) == v && (s.ax_nm, s.ay_nm) == b
    }));
}
