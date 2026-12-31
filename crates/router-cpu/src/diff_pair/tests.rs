use super::*;
use dsn_ses_io::dsn::DsnViaDef;
use grid_core::{DesignRules, LayerIR, NetClassIR, NetIR, PadShape, StackupIR};
use std::collections::HashMap;

fn fixture() -> (BoardIR, CompiledConstraints) {
    let layer_names = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"];
    let mk_pad = |id: usize, net_id: NetId, x_nm: i64, y_nm: i64| PadIR {
        id,
        reference: "U1".into(),
        pad_num: format!("{}", id),
        net_id,
        x_nm,
        y_nm,
        layer_mask: 1, // F.Cu SMD only
        shape: PadShape::Circle,
        hx_nm: 300_000,
        hy_nm: 300_000,
        corner_r_nm: 300_000,
        angle_deg: 0.0,
        is_through_hole: false,
        is_npth: false,
        drill_nm: 0,
        bound_r_nm: 300_000,
        local_clearance_nm: 0,
    };
    let board = BoardIR {
        name: "stripline_test".into(),
        layers: layer_names
            .iter()
            .enumerate()
            .map(|(index, &name)| LayerIR {
                index,
                name: name.into(),
                is_power_plane: false,
            })
            .collect(),
        outline_nm: vec![
            (0, 0),
            (30_000_000, 0),
            (30_000_000, 20_000_000),
            (0, 20_000_000),
        ],
        bbox_nm: (0, 0, 30_000_000, 20_000_000),
        rules: DesignRules {
            default_track_width_nm: 150_000,
            min_track_width_nm: 150_000,
            min_clearance_nm: 150_000,
            min_copper_edge_clearance_nm: 300_000,
            ..Default::default()
        },
        netclasses: vec![NetClassIR {
            id: 0,
            name: "Default".into(),
            width_nm: 150_000,
            clearance_nm: 150_000,
            via_def_idx: 0,
        }],
        nets: vec![
            NetIR {
                id: 1,
                name: "USB_DP".into(),
                class_id: 0,
                width_nm: 150_000,
                clearance_nm: 150_000,
                via_def_idx: 0,
                pad_ids: vec![0, 2],
            },
            NetIR {
                id: 2,
                name: "USB_DN".into(),
                class_id: 0,
                width_nm: 150_000,
                clearance_nm: 150_000,
                via_def_idx: 0,
                pad_ids: vec![1, 3],
            },
        ],
        pads: vec![
            mk_pad(0, 1, 2_000_000, 10_750_000),
            mk_pad(1, 2, 2_000_000, 9_250_000),
            mk_pad(2, 1, 18_000_000, 10_750_000),
            mk_pad(3, 2, 18_000_000, 9_250_000),
        ],
        keepouts: vec![],
        planes: vec![],
        via_defs: vec![DsnViaDef {
            name: "V".into(),
            diameter_nm: 500_000,
            drill_nm: 300_000,
            layers: layer_names.iter().map(|s| s.to_string()).collect(),
        }],
        dominant_inner_plane_net: vec![None; 4],
        ref_pad_pair_clearance_nm: HashMap::new(),
        stackup: StackupIR::default_fr4(
            &layer_names
                .iter()
                .map(|s| s.to_string())
                .collect::<Vec<_>>(),
        ),
        fixed_segments: vec![],
        fixed_vias: vec![],
        tuning_profiles: Default::default(),
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
    };

    let mut constraints = CompiledConstraints::empty(&board);
    constraints.active = true;
    constraints.diff_pairs = vec![CompiledDiffPair {
        name: "USB".into(),
        pos_net: 1,
        neg_net: 2,
        width_nm: 150_000,
        gap_nm: 150_000,
        layer_gaps_nm: Vec::new(),
        max_skew_nm: 250_000,
        allowed_layer_mask: 1u64 << 2, // In2.Cu stripline only
        preferred_layer_mask: 1u64 << 2,
    }];
    (board, constraints)
}
#[test]
fn stripline_pair_from_outer_smd_pads_routes_coupled_on_inner_layer() {
    let (board, constraints) = fixture();
    let grid = RoutingGrid::build(&board, 125000);
    let mut drc = DrcEngine::new(&board);
    let (results, joined) =
        route_diff_pairs(&board, &grid, &mut drc, &constraints, |_, _, _| false, 100);
    assert_eq!(results.len(), 1, "results: {:?}", results);
    let r = &results[0];
    assert!(r.coupled, "stripline pair must route coupled: {:?}", r);
    assert!(
        r.pos_len_mm > 10.0 && r.neg_len_mm > 10.0,
        "valid lengths expected: {:?}",
        r
    );
    assert!(r.skew_mm <= 0.25, "skew must be within limit: {:?}", r);
    assert!(
        r.vias_per_leg >= 2,
        "boundary via pair at each end expected: {:?}",
        r
    );
    assert_eq!(joined.len(), 2, "both pad edges joined: {:?}", joined);
    // The bulk of each leg must sit on In2.Cu (layer 2), with only short
    // F.Cu stubs from the SMD pads to the boundary vias.
    for net in [1u32, 2u32] {
        let in2_len: f64 = drc
            .segs
            .iter()
            .flatten()
            .filter(|s| s.net_id == net && s.layer_idx == 2)
            .map(report::seg_len_nm)
            .sum();
        assert!(
            in2_len > 10_000_000.0,
            "net {} In2.Cu length {} nm too short",
            net,
            in2_len
        );
    }
    let viols = drc.check_all();
    assert!(
        viols.is_empty(),
        "stripline routing must be DRC clean: {:?}",
        viols
    );
}

#[test]
fn asymmetric_fixed_pair_is_not_coupled() {
    let mk_pad = |id: usize, net_id: NetId, x_nm: i64, y_nm: i64| PadIR {
        id,
        reference: "U1".into(),
        pad_num: format!("{id}"),
        net_id,
        x_nm,
        y_nm,
        layer_mask: 0b11,
        shape: PadShape::Circle,
        hx_nm: 300_000,
        hy_nm: 300_000,
        corner_r_nm: 300_000,
        angle_deg: 0.0,
        is_through_hole: true,
        is_npth: false,
        drill_nm: 300_000,
        bound_r_nm: 300_000,
        local_clearance_nm: 0,
    };
    let mk_seg = |net_id: NetId, a: (i64, i64), b: (i64, i64)| SegmentIR {
        net_id,
        layer_idx: 0,
        width_nm: 150_000,
        ax_nm: a.0,
        ay_nm: a.1,
        bx_nm: b.0,
        by_nm: b.1,
    };
    let board = BoardIR {
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
        name: "asym_dp".into(),
        layers: (0..2)
            .map(|i| LayerIR {
                index: i,
                name: if i == 0 { "F.Cu".into() } else { "B.Cu".into() },
                is_power_plane: false,
            })
            .collect(),
        outline_nm: vec![
            (0, 0),
            (30_000_000, 0),
            (30_000_000, 20_000_000),
            (0, 20_000_000),
        ],
        bbox_nm: (0, 0, 30_000_000, 20_000_000),
        rules: DesignRules::default(),
        netclasses: vec![NetClassIR {
            id: 0,
            name: "Default".into(),
            width_nm: 150_000,
            clearance_nm: 150_000,
            via_def_idx: 0,
        }],
        nets: vec![
            NetIR {
                id: 1,
                name: "DP".into(),
                class_id: 0,
                width_nm: 150_000,
                clearance_nm: 150_000,
                via_def_idx: 0,
                pad_ids: vec![0, 2],
            },
            NetIR {
                id: 2,
                name: "DN".into(),
                class_id: 0,
                width_nm: 150_000,
                clearance_nm: 150_000,
                via_def_idx: 0,
                pad_ids: vec![1, 3],
            },
        ],
        pads: vec![
            mk_pad(0, 1, 2_000_000, 10_000_000),
            mk_pad(1, 2, 2_000_000, 9_700_000),
            mk_pad(2, 1, 18_000_000, 10_000_000),
            mk_pad(3, 2, 18_000_000, 9_700_000),
        ],
        keepouts: vec![],
        planes: vec![],
        via_defs: vec![DsnViaDef {
            name: "V".into(),
            diameter_nm: 500_000,
            drill_nm: 300_000,
            layers: vec!["F.Cu".into(), "B.Cu".into()],
        }],
        dominant_inner_plane_net: vec![None, None],
        ref_pad_pair_clearance_nm: HashMap::new(),
        stackup: StackupIR::default_fr4(&["F.Cu".into(), "B.Cu".into()]),
        fixed_segments: vec![
            mk_seg(1, (2_000_000, 10_000_000), (4_000_000, 10_000_000)),
            mk_seg(2, (2_000_000, 9_700_000), (4_000_000, 9_700_000)),
            mk_seg(2, (4_000_000, 5_000_000), (14_000_000, 5_000_000)),
        ],
        fixed_vias: vec![],
        tuning_profiles: Default::default(),
    };
    let grid = RoutingGrid::build(&board, 125_000);
    let mut constraints = CompiledConstraints::empty(&board);
    constraints.diff_pairs = vec![CompiledDiffPair {
        name: "DP".into(),
        pos_net: 1,
        neg_net: 2,
        width_nm: 150_000,
        gap_nm: 150_000,
        layer_gaps_nm: Vec::new(),
        max_skew_nm: 250_000,
        allowed_layer_mask: 0b11,
        preferred_layer_mask: 0b11,
    }];
    let mut drc = DrcEngine::new(&board);
    let (results, _) = route_diff_pairs(&board, &grid, &mut drc, &constraints, |_, _, _| true, 100);
    assert_eq!(results.len(), 1, "{results:?}");
    assert!(!results[0].coupled, "asymmetric pair: {:?}", results[0]);
}

fn channel() -> (BoardIR, CompiledConstraints) {
    let (mut b, mut c) = fixture();
    for p in &mut b.pads[2..] {
        p.reference = "U2".into()
    }
    c.diff_pairs[0].allowed_layer_mask = 9;
    c.diff_pairs[0].preferred_layer_mask = 1;
    (b, c)
}

fn add_end(b: &mut BoardIR, x: i64, refs: [&str; 2]) {
    for (i, r) in refs.into_iter().enumerate() {
        let mut pad = b.pads[i].clone();
        pad.id = b.pads.len();
        pad.x_nm = x;
        pad.reference = r.into();
        b.nets[i].pad_ids.push(pad.id);
        b.pads.push(pad)
    }
}

fn run(b: &BoardIR, c: &CompiledConstraints) -> (DiffPairResult, Vec<(NetId, usize, usize)>) {
    let grid = RoutingGrid::build(b, 125000);
    let mut drc = DrcEngine::new(b);
    let (mut results, joined) = with_hs_pairs(true, || {
        route_diff_pairs(b, &grid, &mut drc, c, |_, _, _| false, 100)
    });
    assert!(!HS_PAIRS.get());
    (results.remove(0), joined)
}

#[test]
fn wider_inner_gap_marks_pair_coupled() {
    let (board, _) = fixture();
    let dp = CompiledDiffPair {
        name: "USB".into(),
        pos_net: 1,
        neg_net: 2,
        width_nm: 150_000,
        gap_nm: 150_000,
        layer_gaps_nm: vec![(1, 600_000)],
        max_skew_nm: 250_000,
        allowed_layer_mask: 0b11,
        preferred_layer_mask: 0b11,
    };
    let seg = |net_id, y| SegmentIR {
        net_id,
        layer_idx: 1,
        width_nm: 150_000,
        ax_nm: 0,
        bx_nm: 10_000_000,
        ay_nm: y,
        by_nm: y,
    };
    let segs = [seg(1, 0), seg(2, 800_000)];
    let (result, fraction) =
        report::measure(&board, &dp, segs.iter(), std::iter::empty::<&ViaIR>());
    assert!(result.coupled, "{result:?} fraction={fraction}");
}

#[test]
fn t41_ic_endpoints_and_connector_polarity() {
    let (mut b, c) = channel();
    add_end(&mut b, 1000000, ["C7", "C7"]);
    add_end(&mut b, 24000000, ["R4", "R4"]);
    assert_eq!(
        endpoints::hops(&b, &c.diff_pairs[0], true),
        [vec![(0, 1, 2, 3)]]
    );
    let (mut b, c) = channel();
    for p in &mut b.pads[2..] {
        p.reference = "J3".into();
        p.y_nm = 20000000 - p.y_nm;
    }
    add_end(&mut b, 16500000, ["J3", "J3"]);
    let (r, edges) = run(&b, &c);
    assert_eq!(edges, [(1, 0, 4), (2, 1, 5)], "{r:?}");
    assert!(r.coupled && r.vias_per_leg == 0);
}

#[test]
fn true_flip_uses_two_vias_and_respects_layer_mask() {
    let (mut b, mut c) = channel();
    for p in &mut b.pads[2..] {
        p.y_nm = 20000000 - p.y_nm;
    }
    let (r, edges) = run(&b, &c);
    assert_eq!(edges.len(), 2, "{r:?}");
    assert_eq!(r.vias_per_leg, 2);
    assert!(r.coupled);
    c.diff_pairs[0].allowed_layer_mask = 1;
    let (r, edges) = run(&b, &c);
    assert!(edges.is_empty() && r.vias_per_leg == 0 && r.pos_len_mm == 0.);
}

#[test]
fn t42_hdmi_hops_and_partial_fallback() {
    let (mut b, c) = channel();
    for p in &mut b.pads[2..] {
        p.reference = "J2".into();
    }
    add_end(&mut b, 10000000, ["U8", "U9"]);
    let (r, edges) = run(&b, &c);
    assert_eq!(edges, [(1, 0, 4), (2, 1, 5), (1, 4, 2), (2, 5, 3)], "{r:?}");
    assert!(r.coupled && r.pos_len_mm > 16. && r.neg_len_mm > 16.);
    b.pads[2].layer_mask = 8;
    let (r, edges) = run(&b, &c);
    assert_eq!(edges.len(), 2, "{r:?}");
    assert!(!r.coupled && r.pos_len_mm > 8. && r.neg_len_mm > 8.);
}

#[test]
fn t42_portfolio_measures_single_ended_copper_after_hops() {
    let (mut b, c) = channel();
    for p in &mut b.pads[2..] {
        p.reference = "J2".into();
    }
    add_end(&mut b, 10000000, ["U8", "U9"]);
    b.pads[2].layer_mask = 8;
    let policy =
        policy_api::HeuristicPolicy.evaluate(&policy_api::build_policy_request(&b, None), &b);
    let cfg = crate::RouterConfig {
        threads: 2,
        portfolio_size: 2,
        backend: crate::BackendMode::Cpu,
        grid_pitch_um: Some(125),
        phase6: crate::Phase6Config {
            hs_pairs: true,
            ..crate::Phase6Config::off()
        },
        ..Default::default()
    };
    let result = crate::route_board_with_constraints(&b, &cfg, &policy, None, &c);
    let r = &result.constraint_report.diff_pairs[0];
    assert!(
        !r.coupled && r.note.as_deref().is_some_and(|s| s.contains('%')),
        "{r:?}"
    );
    for (net, mm) in [(1, r.pos_len_mm), (2, r.neg_len_mm)] {
        let length = result
            .segments
            .iter()
            .filter(|s| s.net_id == net)
            .map(report::seg_len_nm)
            .sum::<f64>()
            / 1e6;
        assert!(
            length > 15.9 && (length - mm).abs() < 0.001,
            "{length} {r:?}"
        );
    }
}
