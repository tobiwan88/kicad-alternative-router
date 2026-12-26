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

mod pairing;
use pairing::pair_mate;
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
            let Some((stem, neg)) = pair_mate(&pos_name, |name| {
                matching
                    .iter()
                    .copied()
                    .find(|id| !used.contains(id) && board.net(*id).name == name)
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
        for id in matching.into_iter().filter(|id| !used.contains(id)) {
            out.warnings.push(format!(
                "dru diff_pair_gap `{}`: unmatched net `{}`",
                rule.name,
                board.net(id).name
            ));
        }
    }
}
#[cfg(test)]
mod tests;
