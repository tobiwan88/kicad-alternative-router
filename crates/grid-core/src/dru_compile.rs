use crate::constraints::{CompiledConstraints, CompiledDiffPair, CompiledLengthGroup};
use crate::delay::DelayTable;
use crate::ir::{BoardIR, NetId};
use dsn_ses_io::dru::DruRules;
use dsn_ses_io::dru_expr::eval_dru_expr;
use std::collections::HashSet;

fn net_matches(net: &crate::ir::NetIR, board: &BoardIR, cond: &dsn_ses_io::DruExpr) -> bool {
    let cls = board
        .netclasses
        .get(net.class_id)
        .map_or("", |c| c.name.as_str());
    eval_dru_expr(cond, &net.name, cls)
}

fn sync_via_forbidden(board: &BoardIR, out: &mut CompiledConstraints) {
    if out.via_forbidden.len() < board.nets.len() {
        out.via_forbidden.resize(board.nets.len(), false);
    }
    for &nid in &board.rules.dru_disallowed_via_nets {
        if nid == 0 {
            continue;
        }
        let idx = (nid - 1) as usize;
        if idx >= out.via_forbidden.len() {
            out.via_forbidden.resize(idx + 1, false);
        }
        out.via_forbidden[idx] = true;
    }
}

fn layer_mask(board: &BoardIR, scope: &str) -> Option<u64> {
    let n = board.layers.len();
    if n == 0 {
        return None;
    }
    let all = if n >= 64 { u64::MAX } else { (1u64 << n) - 1 };
    match scope.trim() {
        "" => Some(all),
        "outer" => Some((1u64 << 0) | (1u64 << (n - 1))),
        "inner" => Some(all & !1u64 & !(1u64 << (n - 1))),
        name => board
            .layers
            .iter()
            .position(|l| l.name == name)
            .map(|i| 1u64 << i),
    }
}

fn layers_in_mask(board: &BoardIR, mask: u64) -> Vec<usize> {
    (0..board.layers.len())
        .filter(|&l| (mask & (1u64 << l)) != 0)
        .collect()
}

fn conservative_skew_nm(
    board: &BoardIR,
    dru: &DruRules,
    delay: &DelayTable,
    pos: NetId,
    neg: NetId,
    mask: u64,
) -> i64 {
    dru.skew_rules
        .iter()
        .filter(|s| {
            net_matches(board.net(pos), board, &s.cond)
                && net_matches(board.net(neg), board, &s.cond)
        })
        .flat_map(|s| {
            layers_in_mask(board, mask)
                .into_iter()
                .map(move |l| delay.ps_to_nm(l, s.max_ps))
        })
        .min()
        .unwrap_or(250_000)
}

const SUFFIXES: [(&str, &str); 5] = [
    ("_P", "_N"),
    ("_DP", "_DN"),
    ("_DP", "_DM"),
    ("D+", "D-"),
    ("+", "-"),
];

fn pair_mate(name: &str) -> Option<(String, String)> {
    for (sp, sn) in SUFFIXES {
        if let Some(stem) = name.strip_suffix(sp) {
            if stem.is_empty() || stem == "/" {
                continue;
            }
            return Some((stem.to_string(), format!("{stem}{sn}")));
        }
    }
    None
}

pub fn compile_dru_hs(board: &BoardIR, dru: &DruRules, out: &mut CompiledConstraints) {
    sync_via_forbidden(board, out);
    if dru.skew_rules.is_empty() && dru.pair_gap_rules.is_empty() {
        return;
    }
    let delay = DelayTable::from_board(board);
    let ref_layer = board
        .layers
        .iter()
        .position(|l| !l.is_power_plane)
        .unwrap_or(0);

    for rule in &dru.skew_rules {
        if out.length_groups.iter().any(|g| g.name == rule.name) {
            continue;
        }
        let net_ids: Vec<NetId> = board
            .nets
            .iter()
            .filter(|n| net_matches(n, board, &rule.cond))
            .map(|n| n.id)
            .collect();
        if net_ids.len() < 2 {
            out.warnings.push(format!(
                "dru skew `{}` matched {} net(s); skipped",
                rule.name,
                net_ids.len()
            ));
            continue;
        }
        out.length_groups.push(CompiledLengthGroup {
            name: rule.name.clone(),
            net_ids,
            target_nm: None,
            max_skew_nm: delay.ps_to_nm(ref_layer, rule.max_ps),
        });
        out.active = true;
    }

    for rule in &dru.pair_gap_rules {
        let mask = match layer_mask(board, &rule.layer) {
            Some(m) if m != 0 => m,
            _ => {
                out.warnings.push(format!(
                    "dru diff_pair_gap `{}`: unknown/empty layer `{}`; skipped",
                    rule.name, rule.layer
                ));
                continue;
            }
        };
        let gap_nm = rule.opt_nm.or(rule.min_nm).unwrap_or(0);
        let matching: Vec<NetId> = board
            .nets
            .iter()
            .filter(|n| net_matches(n, board, &rule.cond))
            .map(|n| n.id)
            .collect();
        let mut used: HashSet<NetId> = HashSet::new();
        for &pos in &matching {
            if used.contains(&pos) {
                continue;
            }
            let Some(pos_name) = board.nets.get((pos - 1) as usize).map(|n| n.name.clone()) else {
                continue;
            };
            let Some((stem, mate_name)) = pair_mate(&pos_name) else {
                continue;
            };
            let Some(&neg) = matching.iter().find(|&&id| {
                board
                    .nets
                    .get((id - 1) as usize)
                    .is_some_and(|n| n.name == mate_name)
            }) else {
                continue;
            };
            if neg == pos || used.contains(&neg) {
                continue;
            }
            used.insert(pos);
            used.insert(neg);
            let stem = stem.trim_start_matches('/').to_string();
            let name = format!("{}:{stem}", rule.name);
            if let Some(existing) = out
                .diff_pairs
                .iter_mut()
                .find(|p| p.pos_net == pos && p.neg_net == neg)
            {
                existing.allowed_layer_mask |= mask;
                existing.preferred_layer_mask |= mask;
                for l in layers_in_mask(board, mask) {
                    if let Some(entry) = existing.layer_gaps_nm.iter_mut().find(|(el, _)| *el == l)
                    {
                        entry.1 = gap_nm;
                    } else {
                        existing.layer_gaps_nm.push((l, gap_nm));
                    }
                }
                let merged = existing.allowed_layer_mask;
                existing.max_skew_nm = conservative_skew_nm(board, dru, &delay, pos, neg, merged);
                out.active = true;
                continue;
            }
            let skew_nm = conservative_skew_nm(board, dru, &delay, pos, neg, mask);
            let layer_gaps_nm = layers_in_mask(board, mask)
                .into_iter()
                .map(|l| (l, gap_nm))
                .collect();
            out.diff_pairs.push(CompiledDiffPair {
                name,
                pos_net: pos,
                neg_net: neg,
                width_nm: board.net(pos).width_nm,
                gap_nm,
                layer_gaps_nm,
                max_skew_nm: skew_nm,
                allowed_layer_mask: mask,
                preferred_layer_mask: mask,
            });
            out.active = true;
        }
    }
}

#[cfg(test)]
mod tests {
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
            stackup: StackupIR::default_fr4(
                &names.iter().map(|s| s.to_string()).collect::<Vec<_>>(),
            ),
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
            stackup: StackupIR::default_fr4(
                &names.iter().map(|s| s.to_string()).collect::<Vec<_>>(),
            ),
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
}
