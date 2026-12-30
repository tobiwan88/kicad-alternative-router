use grid_core::{BoardIR, CompiledConstraints, NetId};
use std::collections::HashSet;

// Names are evidence for protecting existing copper, not a source of skew or gap rules.
pub(crate) fn inferred_sensitive(board: &BoardIR) -> HashSet<NetId> {
    let names: HashSet<_> = grid_core::detect_auto_diff_pairs(board)
        .into_iter()
        .flat_map(|pair| [pair.pos, pair.neg])
        .collect();
    board
        .nets
        .iter()
        .filter(|net| names.contains(&net.name) || grid_core::net_tag(&net.name) == "clock")
        .map(|net| net.id)
        .collect()
}

pub(crate) fn protected_nets(constraints: &CompiledConstraints) -> HashSet<NetId> {
    let mut out: HashSet<NetId> = HashSet::new();
    for dp in &constraints.diff_pairs {
        out.insert(dp.pos_net);
        out.insert(dp.neg_net);
    }
    for group in &constraints.length_groups {
        out.extend(group.net_ids.iter().copied());
    }
    out
}

impl super::WindowOptStats {
    pub(super) fn protected_neighbors(&self, constraints: &CompiledConstraints) -> HashSet<NetId> {
        let mut protected = protected_nets(constraints);
        protected.extend(self.sensitive.iter().copied());
        protected
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::window_opt::fixtures::{mk_board, net, pad};
    #[test]
    fn protects_both_members_and_clocks_but_not_unpaired_active_low_signals() {
        let names = [
            "CLK_P", "CLK_N", "TDQS_P", "TDQS_N", "CS_N", "RESET_N", "MCLK", "DQ5",
        ];
        let nets = names
            .iter()
            .enumerate()
            .map(|(i, name)| net(i as u32 + 1, name, vec![2 * i, 2 * i + 1]))
            .collect();
        let pads = (0..2 * names.len())
            .map(|i| {
                pad(
                    i,
                    (i / 2 + 1) as u32,
                    1_000_000 + i as i64 * 400_000,
                    1_000_000,
                    1,
                    false,
                )
            })
            .collect();
        let b = mk_board(2, nets, pads, vec![]);
        assert_eq!(inferred_sensitive(&b), HashSet::from([1, 2, 3, 4, 7]));
    }
}
