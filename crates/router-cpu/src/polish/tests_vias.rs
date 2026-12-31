use super::prune_short_hop_vias_ml;
use drc_check::DrcEngine;
use dsn_ses_io::dsn::DsnViaDef;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::LayerIR;
use grid_core::NetClassIR;
use grid_core::NetIR;
use grid_core::NetId;
use grid_core::PadIR;
use grid_core::PadShape;
use grid_core::PlaneIR;
use grid_core::SegmentIR;
use grid_core::ViaIR;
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

fn via(net: NetId, x: i64, y: i64, nl: usize) -> ViaIR {
    ViaIR {
        net_id: net,
        x_nm: x,
        y_nm: y,
        diameter_nm: 600_000,
        drill_nm: 300_000,
        via_def_idx: 0,
        top_layer: 0,
        bottom_layer: nl - 1,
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

fn build_hop_board() -> BoardIR {
    test_board(4, 20_000_000)
}

fn add_hop(drc: &mut DrcEngine) -> (usize, usize, usize) {
    // Host segs on layer 0, hop chain on layer 1, vias at (4mm,5mm)/(6mm,5mm).
    drc.add_segment(seg(1, 0, (2_000_000, 5_000_000), (4_000_000, 5_000_000)));
    drc.add_segment(seg(1, 0, (6_000_000, 5_000_000), (8_000_000, 5_000_000)));
    let chain = drc.add_segment(seg(1, 1, (4_000_000, 5_000_000), (6_000_000, 5_000_000)));
    let v1 = drc.add_via(via(1, 4_000_000, 5_000_000, 4));
    let v2 = drc.add_via(via(1, 6_000_000, 5_000_000, 4));
    (chain, v1, v2)
}

#[test]
fn prunes_short_hop_and_bridges_on_host_layer() {
    let board = build_hop_board();
    let mut drc = DrcEngine::new(&board);
    let constraints = CompiledConstraints::empty(&board);
    let (chain, v1, v2) = add_hop(&mut drc);
    assert_eq!(
        prune_short_hop_vias_ml(&board, &mut drc, &constraints, &HashSet::new()),
        2
    );
    assert!(drc.vias[v1].is_none());
    assert!(drc.vias[v2].is_none());
    assert!(drc.segs[chain].is_none());
    // Direct bridge on host layer 0 between the via positions.
    let bridged = drc.segs.iter().filter_map(|s| s.as_ref()).any(|s| {
        s.net_id == 1
            && s.layer_idx == 0
            && ((s.ax_nm, s.ay_nm) == (4_000_000, 5_000_000)
                && (s.bx_nm, s.by_nm) == (6_000_000, 5_000_000)
                || (s.bx_nm, s.by_nm) == (4_000_000, 5_000_000)
                    && (s.ax_nm, s.ay_nm) == (6_000_000, 5_000_000))
    });
    assert!(bridged);
    assert!(drc.check_all().is_empty());
}

#[test]
fn third_layer_branch_preserves_hop() {
    let board = build_hop_board();
    let mut drc = DrcEngine::new(&board);
    let constraints = CompiledConstraints::empty(&board);
    let (chain, v1, v2) = add_hop(&mut drc);
    drc.add_segment(seg(1, 2, (4_000_000, 5_000_000), (4_000_000, 7_000_000)));
    let before = active_segs(&drc);
    assert_eq!(
        prune_short_hop_vias_ml(&board, &mut drc, &constraints, &HashSet::new()),
        0
    );
    assert!(drc.vias[v1].is_some() && drc.vias[v2].is_some());
    assert!(drc.segs[chain].is_some());
    assert_eq!(active_segs(&drc), before);
}

#[test]
fn pad_on_hop_layer_keeps_via_but_prunes_chain() {
    let mut board = build_hop_board();
    // Same-net pad on layer 1 only, exactly at v1.
    board
        .pads
        .push(pad(0, 1, 4_000_000, 5_000_000, 1 << 1, 400_000, false, 0));
    let mut drc = DrcEngine::new(&board);
    let constraints = CompiledConstraints::empty(&board);
    let (chain, v1, v2) = add_hop(&mut drc);
    let n = prune_short_hop_vias_ml(&board, &mut drc, &constraints, &HashSet::new());
    assert_eq!(n, 1); // only v2 removed
    assert!(drc.vias[v1].is_some()); // preserved for the l_hop pad
    assert!(drc.vias[v2].is_none());
    assert!(drc.segs[chain].is_none());
}

#[test]
fn plane_connected_hop_via_is_preserved() {
    let mut board = build_hop_board();
    // Same-net (SIG) inner plane on In1.Cu (layer 1 = l_hop) covering both
    // hop vias. Removing either via would disconnect the plane.
    board.planes.push(PlaneIR {
        pad_connection: Default::default(),
        id: 0,
        net_id: 1,
        layer_idx: 1,
        polygon_nm: vec![
            (1_000_000, 1_000_000),
            (19_000_000, 1_000_000),
            (19_000_000, 19_000_000),
            (1_000_000, 19_000_000),
        ],
        bbox_nm: (1_000_000, 1_000_000, 19_000_000, 19_000_000),
        area_nm2: 1e12,
        clearance_nm: 200_000,
        is_inner: true,
        thermal_gap_nm: 0,
        thermal_bridge_width_nm: 0,
        min_thickness_nm: 0,
        priority: 0,
        thermal_min_spokes: 2,
    });
    let mut drc = DrcEngine::new(&board);
    let constraints = CompiledConstraints::empty(&board);
    let (chain, v1, v2) = add_hop(&mut drc);
    assert_eq!(
        prune_short_hop_vias_ml(&board, &mut drc, &constraints, &HashSet::new()),
        0
    );
    assert!(
        drc.vias[v1].is_some(),
        "plane-connected v1 must be preserved"
    );
    assert!(
        drc.vias[v2].is_some(),
        "plane-connected v2 must be preserved"
    );
    assert!(drc.segs[chain].is_some());
}

#[test]
fn fixed_intermediate_via_on_hop_chain_skips_pruning() {
    let mut board = build_hop_board();
    // Fixed same-net via in the middle of the hop chain (4mm..6mm).
    board.fixed_vias = vec![via(1, 5_000_000, 5_000_000, 4)];
    let mut drc = DrcEngine::new(&board);
    assert_eq!(drc.fixed_via_count, 1);
    let constraints = CompiledConstraints::empty(&board);
    let (chain, v1, v2) = add_hop(&mut drc);
    assert_eq!(
        prune_short_hop_vias_ml(&board, &mut drc, &constraints, &HashSet::new()),
        0
    );
    assert!(drc.vias[v1].is_some() && drc.vias[v2].is_some());
    assert!(drc.segs[chain].is_some());
}

#[test]
fn branch_tapping_hop_chain_interior_skips_pruning() {
    let board = build_hop_board();
    let mut drc = DrcEngine::new(&board);
    let constraints = CompiledConstraints::empty(&board);
    let (chain, v1, v2) = add_hop(&mut drc);
    // Same-net branch on l_hop tapping the chain interior at (5mm, 5mm).
    drc.add_segment(seg(1, 1, (5_000_000, 5_000_000), (5_000_000, 7_000_000)));
    let before = active_segs(&drc);
    assert_eq!(
        prune_short_hop_vias_ml(&board, &mut drc, &constraints, &HashSet::new()),
        0
    );
    assert!(drc.vias[v1].is_some() && drc.vias[v2].is_some());
    assert!(drc.segs[chain].is_some());
    assert_eq!(active_segs(&drc), before);
}

#[test]
fn strict_layer_disallowed_rolls_back() {
    let board = build_hop_board();
    let mut drc = DrcEngine::new(&board);
    let mut constraints = CompiledConstraints::empty(&board);
    constraints.strict_no_foreign[0] = true;
    constraints.layer_ref_net[0] = Some(2); // layer 0 belongs to GND only
    let (chain, v1, v2) = add_hop(&mut drc);
    let before = active_segs(&drc);
    assert_eq!(
        prune_short_hop_vias_ml(&board, &mut drc, &constraints, &HashSet::new()),
        0
    );
    assert!(drc.vias[v1].is_some() && drc.vias[v2].is_some());
    assert!(drc.segs[chain].is_some());
    assert_eq!(active_segs(&drc), before);
}

// ---- insert_return_path_vias ----

#[test]
fn prunes_short_hop_on_two_layer_board_when_multi_via_net_cannot_drop_to_zero() {
    let mut board = test_board(2, 20_000_000);
    board.layers[1].name = "B.Cu".into();
    board.via_defs[0].layers = vec!["F.Cu".into(), "B.Cu".into()];
    let mut drc = DrcEngine::new(&board);
    let constraints = CompiledConstraints::empty(&board);
    // Foreign blocker on B.Cu between x = 2..4 mm forces `required_via`, while the 4..6 mm hop is redundant.
    drc.add_segment(seg(2, 1, (3_000_000, 3_500_000), (3_000_000, 6_500_000)));
    // Net 1 has a required layer transition at x = 2 mm AND a redundant 2 mm hop at x = 4..6 mm.
    let required_via = drc.add_via(via(1, 2_000_000, 5_000_000, 2));
    drc.add_segment(seg(1, 1, (1_000_000, 5_000_000), (2_000_000, 5_000_000)));
    drc.add_segment(seg(1, 0, (2_000_000, 5_000_000), (4_000_000, 5_000_000)));
    let hop_seg = drc.add_segment(seg(1, 1, (4_000_000, 5_000_000), (6_000_000, 5_000_000)));
    let v1 = drc.add_via(via(1, 4_000_000, 5_000_000, 2));
    let v2 = drc.add_via(via(1, 6_000_000, 5_000_000, 2));
    drc.add_segment(seg(1, 0, (6_000_000, 5_000_000), (8_000_000, 5_000_000)));

    assert_eq!(
        prune_short_hop_vias_ml(&board, &mut drc, &constraints, &HashSet::new()),
        2
    );
    assert!(drc.vias[required_via].is_some());
    assert!(drc.vias[v1].is_none());
    assert!(drc.vias[v2].is_none());
    assert!(drc.segs[hop_seg].is_none());
    assert!(drc.check_all().is_empty());
}

#[test]

fn exempt_diff_net_is_not_pruned() {
    let board = build_hop_board();
    let mut drc = DrcEngine::new(&board);
    let constraints = CompiledConstraints::empty(&board);
    let (chain, v1, v2) = add_hop(&mut drc);
    let exempt: HashSet<NetId> = HashSet::from([1]);
    assert_eq!(
        prune_short_hop_vias_ml(&board, &mut drc, &constraints, &exempt),
        0
    );
    assert!(drc.vias[v1].is_some() && drc.vias[v2].is_some());
    assert!(drc.segs[chain].is_some());
}
