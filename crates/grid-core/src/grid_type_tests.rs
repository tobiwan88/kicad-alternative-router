use super::*;
use crate::{DesignRules, LayerIR, NetClassIR, NetIR, PadIR, PadShape, TypeRules};
use dsn_ses_io::dsn::{parse_dsn, DsnViaDef};

fn four_layer_board(pads: Vec<PadIR>, min_track_width_nm: i64, type_rules: TypeRules) -> BoardIR {
    let names = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"];
    BoardIR {
        name: "grid_type".into(),
        layers: names
            .iter()
            .enumerate()
            .map(|(i, n)| LayerIR {
                index: i,
                name: (*n).into(),
                is_power_plane: i == 1 || i == 2,
            })
            .collect(),
        outline_nm: vec![
            (0, 0),
            (10_000_000, 0),
            (10_000_000, 10_000_000),
            (0, 10_000_000),
        ],
        bbox_nm: (0, 0, 10_000_000, 10_000_000),
        rules: DesignRules {
            default_track_width_nm: min_track_width_nm,
            min_track_width_nm,
            min_clearance_nm: 150_000,
            min_copper_edge_clearance_nm: 200_000,
            min_hole_clearance_nm: 200_000,
            inner_pth_hole_clearance_nm: 300_000,
            min_hole_to_hole_nm: 250_000,
            min_via_diameter_nm: 500_000,
            min_via_drill_nm: 300_000,
            type_rules,
            ..Default::default()
        },
        netclasses: vec![NetClassIR {
            id: 0,
            name: "Default".into(),
            width_nm: min_track_width_nm,
            clearance_nm: 150_000,
            via_def_idx: 0,
        }],
        nets: vec![NetIR {
            id: 1,
            name: "SIG".into(),
            class_id: 0,
            width_nm: min_track_width_nm,
            clearance_nm: 150_000,
            via_def_idx: 0,
            pad_ids: vec![],
        }],
        pads,
        keepouts: vec![],
        planes: vec![],
        via_defs: vec![DsnViaDef {
            name: "V".into(),
            diameter_nm: 500_000,
            drill_nm: 300_000,
            layers: names.into_iter().map(Into::into).collect(),
        }],
        dominant_inner_plane_net: vec![None; 4],
        ref_pad_pair_clearance_nm: Default::default(),
        stackup: crate::StackupIR::default_fr4(
            &names.into_iter().map(Into::into).collect::<Vec<_>>(),
        ),
        fixed_segments: vec![],
        fixed_vias: vec![],
        tuning_profiles: Default::default(),
        pad_zone_connections: vec![],
        pad_thermals: Default::default(),
    }
}

fn hole_pad(id: usize, x: i64, y: i64, net_id: u32, hx: i64, drill: i64, is_npth: bool) -> PadIR {
    PadIR {
        id,
        reference: "H1".into(),
        pad_num: id.to_string(),
        net_id,
        x_nm: x,
        y_nm: y,
        layer_mask: if is_npth { 0 } else { 0b1111 },
        shape: PadShape::Circle,
        hx_nm: hx,
        hy_nm: hx,
        corner_r_nm: hx,
        angle_deg: 0.0,
        is_through_hole: true,
        is_npth,
        drill_nm: drill,
        local_clearance_nm: 0,
        bound_r_nm: hx,
    }
}

#[test]
fn outer_only_pth_rule_does_not_leak_onto_inner_layers_for_unconnected_pad() {
    let p = hole_pad(0, 5_000_000, 5_000_000, 0, 300_000, 500_000, false);
    let tr = TypeRules {
        pth_track_outer_nm: 800_000,
        ..Default::default()
    };
    let board = four_layer_board(vec![p], 200_000, tr);
    let grid = RoutingGrid::build(&board, 250_000);
    // Drill radius 250 um + track half 100 um + gap 650 um = 1_000 um offset (4 cells).
    // Outer rule (800 um) must block F.Cu/B.Cu; inner rule (300 um) must leave In1.Cu/In2.Cu open.
    let (x, y) = grid.nm_to_cell_clamped(6_000_000, 5_000_000);
    assert!(
        grid.is_blocked(x, y, 0),
        "F.Cu must be blocked by outer rule"
    );
    assert!(
        grid.is_blocked(x, y, 3),
        "B.Cu must be blocked by outer rule"
    );
    assert!(!grid.is_blocked(x, y, 1), "In1.Cu must stay open");
    assert!(!grid.is_blocked(x, y, 2), "In2.Cu must stay open");
    assert!(grid.is_pad_blocked_for(0, 1, grid.cell_idx(x, y, 0)));
    assert!(!grid.is_pad_blocked_for(0, 1, grid.cell_idx(x, y, 1)));
}

#[test]
fn explicit_npth_oversized_pad_skips_inner_pth_hole_clearance() {
    let npth = hole_pad(0, 5_000_000, 5_000_000, 0, 800_000, 500_000, true);
    assert!(crate::is_npth_pad(&npth));
    let board = four_layer_board(vec![npth], 200_000, TypeRules::default());
    let mut b_high = board.clone();
    b_high.rules.inner_pth_hole_clearance_nm = 1_500_000;
    let g_base = RoutingGrid::build(&board, 250_000);
    let g_high = RoutingGrid::build(&b_high, 250_000);
    assert_eq!(g_base.profile_pad_owner, g_high.profile_pad_owner);
    assert_eq!(g_base.profile_via_owner, g_high.profile_via_owner);
}

#[test]
fn non_matching_dru_is_bitwise_identical_to_none_for_wide_tracks_and_pads() {
    let dsn = parse_dsn(
        r#"
        (pcb parity_wide
          (resolution um 1)
          (structure
            (layer F.Cu (type signal))
            (layer In1.Cu (type power))
            (layer In2.Cu (type power))
            (layer B.Cu (type signal))
            (boundary (path pcb 0 0 0 20000 0 20000 -20000 0 -20000 0 0))
            (via "Via[0-3]_500:300_um")
            (rule (width 800) (clearance 150))
          )
          (library
            (image P (pin S1 1 0 0) (pin TH1 2 4000 0) (pin NP1 3 8000 0))
            (padstack S1 (shape (circle F.Cu 500)))
            (padstack TH1 (shape (circle F.Cu 900)) (shape (circle B.Cu 900)) (hole 500))
            (padstack NP1 (hole 1000))
            (padstack "Via[0-3]_500:300_um" (shape (circle F.Cu 500)) (hole 300))
          )
          (placement
            (component P (place U1 5000 -10000 front 0))
          )
          (network
            (net A (pins U1-1 U1-2))
          )
        )
        "#,
    )
    .unwrap();
    let non_matching_dru = dsn_ses_io::parse_dru(
        r#"(version 1) (rule "silk" (constraint silk_clearance (min 0.07mm)) (condition "A.Type == '*Text' && B.Type == 'Via'"))"#,
    )
    .unwrap();
    let b_none = BoardIR::from_dsn(&dsn, None, None);
    let b_dru = BoardIR::from_dsn(&dsn, None, Some(&non_matching_dru));
    assert_eq!(b_none.rules.type_rules, TypeRules::default());
    assert_eq!(b_dru.rules.type_rules, TypeRules::default());
    let g1 = RoutingGrid::build(&b_none, 250_000);
    let g2 = RoutingGrid::build(&b_dru, 250_000);
    assert_eq!(g1.static_obs_bits, g2.static_obs_bits);
    assert_eq!(g1.via_block_bits, g2.via_block_bits);
    assert_eq!(g1.profile_pad_owner, g2.profile_pad_owner);
    assert_eq!(g1.profile_via_owner, g2.profile_via_owner);
}

#[test]
fn typed_via_pad_hole_to_hole_respects_same_net_and_npth_scopes() {
    let pth = hole_pad(0, 3_000_000, 5_000_000, 1, 300_000, 400_000, false);
    let npth = hole_pad(1, 7_000_000, 5_000_000, 0, 300_000, 400_000, true);
    // Drill radii: via 150 um + pad 200 um = 350 um.
    // Base min_hole_to_hole = 250 um => req 600 um.
    // Typed 1_200 um => req 1_550 um. Probe at +1_250 um (5 cells * 250 um).
    let tr_diff = TypeRules {
        via_pth_diff_net_hole_to_hole_nm: 1_200_000,
        ..Default::default()
    };
    let g_diff = RoutingGrid::build(
        &four_layer_board(vec![pth.clone(), npth.clone()], 200_000, tr_diff),
        250_000,
    );
    let (px, py) = g_diff.nm_to_cell_clamped(4_250_000, 5_000_000);
    assert!(
        !g_diff.is_via_blocked(px, py),
        "diff-net-only rule must not block same-net vias via via_block_bits"
    );
    assert_eq!(
        g_diff.profile_via_owner[0][py * g_diff.width + px],
        1,
        "via_owner must reserve typed diff-net hole-to-hole radius for net 1"
    );

    let tr_both = TypeRules {
        via_pth_same_net_hole_to_hole_nm: 1_200_000,
        via_pth_diff_net_hole_to_hole_nm: 1_200_000,
        ..Default::default()
    };
    let g_both = RoutingGrid::build(
        &four_layer_board(vec![pth.clone(), npth.clone()], 200_000, tr_both),
        250_000,
    );
    assert!(
        g_both.is_via_blocked(px, py),
        "same+diff rule must block vias in via_block_bits"
    );

    let tr_npth = TypeRules {
        via_npth_hole_to_hole_nm: 1_200_000,
        ..Default::default()
    };
    let g_npth = RoutingGrid::build(
        &four_layer_board(vec![pth, npth], 200_000, tr_npth),
        250_000,
    );
    let (nx, ny) = g_npth.nm_to_cell_clamped(8_250_000, 5_000_000);
    assert!(g_npth.is_via_blocked(nx, ny));
    assert!(!g_npth.is_via_blocked(px, py));
}

#[test]
fn foreign_only_via_rules_do_not_widen_via_block_bits_for_net_pads() {
    let pth_net = hole_pad(0, 3_000_000, 5_000_000, 1, 300_000, 400_000, false);
    let pth_nc = hole_pad(1, 7_000_000, 5_000_000, 0, 300_000, 400_000, false);
    // Drill radii: via 150 um + pad 200 um = 350 um; copper via_r 250 um + pad 300 um = 550 um.
    // Default inner_pth_hole_clearance = 300 um => baseline req 750 um (via_r 250 + pad_drill 200 + 300).
    // Typed 1_200 um => req 1_650 um (hole) / 1_750 um (cu). Probe at +1_250 um (5 cells).
    let tr = TypeRules {
        pth_via_inner_nm: 1_200_000,
        pad_to_via_clearance_nm: 1_200_000,
        ..Default::default()
    };
    let g = RoutingGrid::build(
        &four_layer_board(vec![pth_net, pth_nc], 200_000, tr),
        250_000,
    );
    let (px, py) = g.nm_to_cell_clamped(4_250_000, 5_000_000);
    assert!(
        !g.is_via_blocked(px, py),
        "net-carrying PTH pad must not block same-net vias via foreign-only rules"
    );
    assert_eq!(
        g.profile_via_owner[0][py * g.width + px],
        1,
        "via_owner must reserve typed foreign-only via clearance for net 1"
    );
    let (nx, ny) = g.nm_to_cell_clamped(8_250_000, 5_000_000);
    assert!(
        g.is_via_blocked(nx, ny),
        "unconnected PTH pad (net_id == 0) must still block all vias"
    );
}
