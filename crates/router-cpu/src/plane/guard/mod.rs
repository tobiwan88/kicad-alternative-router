mod contacts;

use self::contacts::{clusters_preserved, contact_snapshot, ContactCluster};
use crate::{geometry::connectivity::NetPartition, plane::Islands};
use drc_check::DrcEngine;
use grid_core::{BoardIR, NetId};
use std::collections::BTreeSet;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum GuardMode {
    #[default]
    AllFragments,
    ContactedCopper,
}

struct PourState {
    net: NetId,
    islands: usize,
    contacted_groups: usize,
    clusters: Vec<ContactCluster>,
    starved: BTreeSet<(usize, usize)>,
    partition: NetPartition,
}

pub(crate) struct PlaneGuard {
    mode: GuardMode,
    pours: Vec<PourState>,
}

impl PlaneGuard {
    pub(crate) fn capture(board: &BoardIR, drc: &DrcEngine) -> Self {
        Self::capture_with(board, drc, GuardMode::AllFragments)
    }

    pub(crate) fn capture_with(board: &BoardIR, drc: &DrcEngine, mode: GuardMode) -> Self {
        // A moved signal can cut an unrelated pour on either side of the board.
        let nets: BTreeSet<_> = board
            .planes
            .iter()
            .map(|p| p.net_id)
            .filter(|&n| n != 0 && n as usize <= board.nets.len())
            .collect();
        let pours = nets
            .into_iter()
            .map(|net| {
                let map = Islands::build(board, drc, net);
                let (contacted_groups, clusters) = if mode == GuardMode::ContactedCopper {
                    let snap = contact_snapshot(board, &map, drc, net);
                    (snap.contacted_groups, snap.clusters)
                } else {
                    (0, Vec::new())
                };
                PourState {
                    net,
                    islands: map.len(),
                    contacted_groups,
                    clusters,
                    partition: NetPartition::of_with_islands(board, drc, net, &map),
                    starved: map.starved_sites,
                }
            })
            .collect();
        Self { mode, pours }
    }

    pub(crate) fn preserved(&self, board: &BoardIR, drc: &DrcEngine) -> bool {
        self.regression(board, drc).is_none()
    }

    pub(crate) fn regression(&self, board: &BoardIR, drc: &DrcEngine) -> Option<String> {
        for before in &self.pours {
            let map = Islands::build(board, drc, before.net);
            let name = &board.net(before.net).name;
            if let Some(&(pi, pid)) = map.starved_sites.difference(&before.starved).next() {
                let p = &board.pads[pid];
                return Some(format!(
                    "thermal {name} {}.{} zone={pi}",
                    p.reference, p.pad_num
                ));
            }
            if !NetPartition::of_with_islands(board, drc, before.net, &map)
                .preserves(&before.partition)
            {
                return Some(format!("partition {name}"));
            }
            match self.mode {
                GuardMode::AllFragments if map.len() > before.islands => {
                    return Some(format!("islands {name} {}->{}", before.islands, map.len()));
                }
                GuardMode::ContactedCopper => {
                    let after = contact_snapshot(board, &map, drc, before.net);
                    if after.contacted_groups > before.contacted_groups {
                        return Some(format!(
                            "contacted {name} {}->{}",
                            before.contacted_groups, after.contacted_groups
                        ));
                    }
                    if let Some(reason) =
                        clusters_preserved(drc, before.net, name, &before.clusters, &after)
                    {
                        return Some(reason);
                    }
                }
                GuardMode::AllFragments => {}
            }
        }
        None
    }
}
