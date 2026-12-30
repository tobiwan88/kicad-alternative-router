mod contacts;

use self::contacts::{clusters_preserved, contact_snapshot, ContactCluster};
use crate::{
    geometry::connectivity::NetPartition,
    plane::{islands::RasterCache, Islands},
};
use drc_check::DrcEngine;
use grid_core::{BoardIR, NetId};
use std::{cell::RefCell, collections::BTreeSet};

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

pub(crate) struct PourUpdates(Vec<(usize, PourState)>);

pub(crate) struct PlaneGuard {
    mode: GuardMode,
    pours: Vec<PourState>,
    cache: RefCell<RasterCache>,
}

fn capture_pour(
    board: &BoardIR,
    drc: &DrcEngine,
    mode: GuardMode,
    net: NetId,
    cache: &mut RasterCache,
) -> (PourState, Option<contacts::ContactSnapshot>) {
    let map = Islands::build_cached(board, drc, net, cache);
    let snap =
        (mode == GuardMode::ContactedCopper).then(|| contact_snapshot(board, &map, drc, net));
    let (contacted_groups, clusters) = snap.as_ref().map_or((0, Vec::new()), |s| {
        (s.contacted_groups, s.clusters.clone())
    });
    let state = PourState {
        net,
        islands: map.len(),
        contacted_groups,
        clusters,
        partition: NetPartition::of_with_islands(board, drc, net, &map),
        starved: map.starved_sites,
    };
    (state, snap)
}

fn check_pour(
    board: &BoardIR,
    drc: &DrcEngine,
    mode: GuardMode,
    before: &PourState,
    after: &PourState,
    snap: Option<&contacts::ContactSnapshot>,
) -> Option<String> {
    let name = &board.net(before.net).name;
    if let Some(&(pi, pid)) = after.starved.difference(&before.starved).next() {
        let p = &board.pads[pid];
        return Some(format!(
            "thermal {name} {}.{} zone={pi}",
            p.reference, p.pad_num
        ));
    }
    if !after.partition.preserves(&before.partition) {
        return Some(format!("partition {name}"));
    }
    match mode {
        GuardMode::AllFragments if after.islands > before.islands => Some(format!(
            "islands {name} {}->{}",
            before.islands, after.islands
        )),
        GuardMode::ContactedCopper => {
            let snap = snap?;
            if after.contacted_groups > before.contacted_groups {
                return Some(format!(
                    "contacted {name} {}->{}",
                    before.contacted_groups, after.contacted_groups
                ));
            }
            clusters_preserved(drc, before.net, name, &before.clusters, snap)
        }
        GuardMode::AllFragments => None,
    }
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
        let mut cache = RasterCache::default();
        let pours = nets
            .into_iter()
            .map(|net| capture_pour(board, drc, mode, net, &mut cache).0)
            .collect();
        Self {
            mode,
            pours,
            cache: RefCell::new(cache),
        }
    }

    pub(crate) fn preserved(&self, board: &BoardIR, drc: &DrcEngine) -> bool {
        self.regression(board, drc).is_none()
    }

    pub(crate) fn regression(&self, board: &BoardIR, drc: &DrcEngine) -> Option<String> {
        let mut cache = self.cache.borrow_mut();
        for before in &self.pours {
            let (after, snap) = capture_pour(board, drc, self.mode, before.net, &mut cache);
            if let Some(reason) = check_pour(board, drc, self.mode, before, &after, snap.as_ref()) {
                return Some(reason);
            }
        }
        None
    }

    pub(crate) fn check_and_prepare(
        &self,
        board: &BoardIR,
        drc: &DrcEngine,
        affected: &BTreeSet<NetId>,
    ) -> Result<PourUpdates, String> {
        let mut cache = self.cache.borrow_mut();
        let mut updates = Vec::new();
        for (idx, before) in self.pours.iter().enumerate() {
            if !affected.contains(&before.net) {
                continue;
            }
            let (after, snap) = capture_pour(board, drc, self.mode, before.net, &mut cache);
            if let Some(reason) = check_pour(board, drc, self.mode, before, &after, snap.as_ref()) {
                return Err(reason);
            }
            updates.push((idx, after));
        }
        Ok(PourUpdates(updates))
    }

    pub(crate) fn apply_updates(&mut self, updates: PourUpdates) {
        for (idx, state) in updates.0 {
            self.pours[idx] = state;
        }
    }
}
