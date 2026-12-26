use super::*;
use crate::constraints::RoutingConstraints;
use crate::impedance::StackupIR;
use crate::ir::{DesignRules, LayerIR, NetClassIR, NetIR};
use dsn_ses_io::parse_dru;
use std::collections::HashMap;

fn net(id: NetId, name: &str, class_id: usize) -> NetIR {
    NetIR {
        id,
        name: name.into(),
        class_id,
        width_nm: 120_000,
        clearance_nm: 100_000,
        via_def_idx: 0,
        pad_ids: vec![0],
    }
}

fn nc(id: usize, name: &str) -> NetClassIR {
    NetClassIR {
        id,
        name: name.into(),
        width_nm: 120_000,
        clearance_nm: 100_000,
        via_def_idx: 0,
    }
}

fn hs_board() -> BoardIR {
    let names = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"];
    BoardIR {
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
        name: "hs".into(),
        layers: names
            .iter()
            .enumerate()
            .map(|(i, n)| LayerIR {
                index: i,
                name: n.to_string(),
                is_power_plane: false,
            })
            .collect(),
        outline_nm: vec![
            (0, 0),
            (10_000_000, 0),
            (10_000_000, 10_000_000),
            (0, 10_000_000),
        ],
        bbox_nm: (0, 0, 10_000_000, 10_000_000),
        rules: DesignRules::default(),
        netclasses: vec![nc(0, "Default"), nc(1, "DDR3_DATA_LB"), nc(2, "USB")],
        nets: vec![
            net(1, "/DRAM/SCK_P", 0),
            net(2, "/DRAM/SCK_N", 0),
            net(3, "/DRAM/DQ0", 1),
            net(4, "/DRAM/DQ1", 1),
            net(5, "/USB/D+", 2),
            net(6, "/USB/D-", 2),
        ],
        pads: Vec::new(),
        keepouts: Vec::new(),
        planes: Vec::new(),
        via_defs: Vec::new(),
        dominant_inner_plane_net: vec![None; 4],
        ref_pad_pair_clearance_nm: HashMap::new(),
        stackup: StackupIR::default_fr4(&names.iter().map(|s| s.to_string()).collect::<Vec<_>>()),
        fixed_segments: Vec::new(),
        fixed_vias: Vec::new(),
        tuning_profiles: Default::default(),
    }
}

const HS_DR: &str = r#"
(version 1)
(rule "byte_lb" (condition "(A.hasNetclass('DDR3_DATA_LB') && A.NetName != '/DRAM/SDQM0') || A.NetName == '/DRAM/SDQS1*'") (constraint skew (max 12ps)))
(rule "diff_outer" (layer outer) (condition "A.hasNetclass('USB') || A.NetName == '/DRAM/SCK*'") (constraint diff_pair_gap (min 0.0900mm) (opt 0.2032mm) (max 0.8500mm)))
"#;

#[test]
fn compiles_skew_group_and_diff_pairs() {
    let board = hs_board();
    let dru = parse_dru(HS_DR).unwrap();
    let mut out = CompiledConstraints::empty(&board);
    compile_dru_hs(&board, &dru, &mut out);
    assert!(out.active);
    let g = out
        .length_groups
        .iter()
        .find(|g| g.name == "byte_lb")
        .expect("skew group");
    assert_eq!(g.net_ids, vec![3, 4]);
    assert_eq!(
        g.max_skew_nm,
        DelayTable::from_board(&board).ps_to_nm(0, 12.0)
    );
    assert_eq!(out.diff_pairs.len(), 2, "{:?}", out.diff_pairs);
    let sck = out
        .diff_pairs
        .iter()
        .find(|p| p.pos_net == 1)
        .expect("sck pair");
    assert_eq!(sck.neg_net, 2);
    assert_eq!(sck.gap_nm, 203_200);
    assert_eq!(sck.allowed_layer_mask, (1u64 << 0) | (1u64 << 3));
}
#[test]
fn layer_specific_gaps_merge_into_one_pair() {
    let names = [
        "F.Cu", "In1.Cu", "In2.Cu", "In3.Cu", "In4.Cu", "In5.Cu", "In6.Cu", "B.Cu",
    ];
    let board = BoardIR {
        pad_zone_connections: Vec::new(),
        pad_thermals: Default::default(),
        name: "hs8".into(),
        layers: names
            .iter()
            .enumerate()
            .map(|(i, n)| LayerIR {
                index: i,
                name: n.to_string(),
                is_power_plane: false,
            })
            .collect(),
        outline_nm: vec![
            (0, 0),
            (10_000_000, 0),
            (10_000_000, 10_000_000),
            (0, 10_000_000),
        ],
        bbox_nm: (0, 0, 10_000_000, 10_000_000),
        rules: DesignRules::default(),
        netclasses: vec![nc(0, "Default")],
        nets: vec![net(1, "/IO2/CK_P", 0), net(2, "/IO2/CK_N", 0)],
        pads: Vec::new(),
        keepouts: Vec::new(),
        planes: Vec::new(),
        via_defs: Vec::new(),
        dominant_inner_plane_net: vec![None; 8],
        ref_pad_pair_clearance_nm: HashMap::new(),
        stackup: StackupIR::default_fr4(&names.iter().map(|s| s.to_string()).collect::<Vec<_>>()),
        fixed_segments: Vec::new(),
        fixed_vias: Vec::new(),
        tuning_profiles: Default::default(),
    };
    let dr = r#"
(version 1)
(rule "DIFF_100_OHM_OUTER" (layer outer) (condition "A.NetName == '/IO2/CK*'") (constraint diff_pair_gap (min 0.0900mm) (opt 0.2032mm)))
(rule "DIFF_100_OHM_IN2" (layer "In2.Cu") (condition "A.NetName == '/IO2/CK*'") (constraint diff_pair_gap (min 0.0900mm) (opt 0.3500mm)))
(rule "DIFF_100_OHM_IN5" (layer "In5.Cu") (condition "A.NetName == '/IO2/CK*'") (constraint diff_pair_gap (min 0.0900mm) (opt 0.3500mm)))
"#;
    let dru = parse_dru(dr).unwrap();
    let mut out = CompiledConstraints::empty(&board);
    compile_dru_hs(&board, &dru, &mut out);
    let pairs: Vec<_> = out
        .diff_pairs
        .iter()
        .filter(|p| p.pos_net == 1 && p.neg_net == 2)
        .collect();
    assert_eq!(pairs.len(), 1, "{:?}", out.diff_pairs);
    let p = pairs[0];
    assert_eq!(
        p.allowed_layer_mask,
        (1u64 << 0) | (1u64 << 2) | (1u64 << 5) | (1u64 << 7)
    );
    assert_eq!(p.gap_for_layer(0), 203_200);
    assert_eq!(p.gap_for_layer(2), 350_000);
    assert_eq!(p.gap_for_layer(5), 350_000);
    assert_eq!(p.gap_for_layer(7), 203_200);
}

#[test]
fn no_hs_rules_is_noop() {
    let board = hs_board();
    let mut out = CompiledConstraints::empty(&board);
    compile_dru_hs(&board, &DruRules::default(), &mut out);
    assert!(out.length_groups.is_empty() && out.diff_pairs.is_empty() && !out.active);
}

#[test]
fn t31_disallow_via_compiles_to_via_forbidden() {
    let mut board = hs_board();
    board.rules.dru_disallowed_via_nets = vec![3];
    let comp = board
        .apply_constraints(&RoutingConstraints::default())
        .unwrap();
    assert_eq!(comp.via_forbidden.len(), board.nets.len());
    assert!(comp.via_forbidden[2] && !comp.via_forbidden[0]);
    assert!(!comp.is_via_allowed(3) && comp.is_via_allowed(1) && comp.is_via_allowed(0));
    let mut plain = hs_board();
    let comp2 = plain
        .apply_constraints(&RoutingConstraints::default())
        .unwrap();
    assert!(comp2.is_via_allowed(3));
}

#[test]
fn t40_bare_signals_and_unmatched_names() {
    let mut board = hs_board();
    board.nets = [
        "/DRAM/SCKP",
        "/DRAM/SCKN",
        "/DRAM/SDQS0P",
        "/DRAM/SDQS0N",
        "CK+",
        "CK-",
        "EN",
        "EP",
        "PIN",
        "PIP",
        "RUN",
        "RUP",
        "STOP",
        "STON",
        "TXP",
        "/DRAM/SDQS1P",
        "/DRAM/SDQS1N",
    ]
    .iter()
    .enumerate()
    .map(|(i, name)| net(i as NetId + 1, name, 2))
    .collect();
    let mut out = CompiledConstraints::empty(&board);
    compile_dru_hs(&board, &parse_dru(HS_DR).unwrap(), &mut out);
    assert_eq!(
        out.diff_pairs
            .iter()
            .map(|p| (p.pos_net, p.neg_net))
            .collect::<Vec<_>>(),
        [(1, 2), (3, 4), (5, 6), (16, 17)]
    );
    assert!(out
        .warnings
        .iter()
        .any(|w| w.contains("TXP") && w.contains("diff_outer")));
}

#[test]
fn indexed_diff_pair_suffixes_compile_without_unmatched() {
    let mut board = hs_board();
    board.nets = [
        "D+_1",
        "D-_1",
        "D+_2",
        "D-_2",
        "D+_3",
        "D-_3",
        "/USB/CLK_P_1",
        "/USB/CLK_N_1",
    ]
    .iter()
    .enumerate()
    .map(|(i, name)| net(i as NetId + 1, name, 2))
    .collect();
    let mut out = CompiledConstraints::empty(&board);
    compile_dru_hs(&board, &parse_dru(HS_DR).unwrap(), &mut out);
    assert_eq!(
        out.diff_pairs
            .iter()
            .map(|p| (p.pos_net, p.neg_net))
            .collect::<Vec<_>>(),
        [(1, 2), (3, 4), (5, 6), (7, 8)]
    );
    assert!(
        !out.warnings.iter().any(|w| w.contains("unmatched")),
        "{:?}",
        out.warnings
    );
}
