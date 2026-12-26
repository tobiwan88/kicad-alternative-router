use crate::transaction::CopperState;
use drc_check::DrcEngine;
use std::collections::HashSet;

/// `(x0, y0, x1, y1)` in nm.
pub(crate) type Bbox = (i64, i64, i64, i64);

const LOCAL_MARGIN_NM: i64 = 1_000_000;
const MAX_TOUCHED: usize = 4096;

type Plan = (usize, Vec<usize>, u64);

/// Eviction and rip-up plans that failed, valid until copper near their tasks changes.
#[derive(Debug, Default)]
pub(crate) struct EvictMemo {
    failed: HashSet<Plan>,
    ripups: HashSet<Plan>,
    fair: bool,
    touched: Vec<(Bbox, u64)>,
    epoch: u64,
    floor_epoch: u64,
}

impl EvictMemo {
    pub(super) fn new(fair: bool) -> Self {
        Self {
            fair,
            ..Self::default()
        }
    }

    /// Starts a new epoch for the areas in which copper was added or removed.
    pub(crate) fn touch(&mut self, areas: impl IntoIterator<Item = Bbox>) {
        self.epoch += 1;
        let epoch = self.epoch;
        self.touched.extend(areas.into_iter().map(|b| (b, epoch)));
        if self.touched.len() > MAX_TOUCHED {
            let len = self.touched.len();
            let drop_n = if self.fair {
                (len / 2).max(len - MAX_TOUCHED)
            } else {
                len / 2
            };
            let dropped: Vec<(Bbox, u64)> = self.touched.drain(0..drop_n).collect();
            if let Some(m) = dropped.iter().map(|&(_, e)| e).max() {
                self.floor_epoch = self.floor_epoch.max(m);
            }
        }
    }

    fn local_epoch(&self, regions: &[Bbox]) -> u64 {
        let m = LOCAL_MARGIN_NM;
        let near = |a: &Bbox, b: &Bbox| {
            a.0 <= b.2.saturating_add(m)
                && b.0 <= a.2.saturating_add(m)
                && a.1 <= b.3.saturating_add(m)
                && b.1 <= a.3.saturating_add(m)
        };
        // Epochs only grow, so the newest nearby change is the last match.
        self.touched
            .iter()
            .rev()
            .find(|(b, _)| regions.iter().any(|r| near(r, b)))
            .map_or(self.floor_epoch, |&(_, epoch)| epoch.max(self.floor_epoch))
    }

    fn key(&self, tid: usize, blockers: &[usize], regions: &[Bbox]) -> Plan {
        let mut sorted = blockers.to_vec();
        sorted.sort_unstable();
        (tid, sorted, self.local_epoch(regions))
    }

    pub(crate) fn has_failed(&self, tid: usize, blockers: &[usize], regions: &[Bbox]) -> bool {
        self.failed.contains(&self.key(tid, blockers, regions))
    }

    pub(crate) fn record_failure(&mut self, tid: usize, blockers: &[usize], regions: &[Bbox]) {
        let key = self.key(tid, blockers, regions);
        if self.fair && self.failed.len() >= MAX_TOUCHED {
            self.failed.clear();
        }
        self.failed.insert(key);
    }

    pub(super) fn failed_ripup(&self, tid: usize, blockers: &[usize], regions: &[Bbox]) -> bool {
        self.ripups.contains(&self.key(tid, blockers, regions))
    }

    pub(super) fn record_ripup_failure(
        &mut self,
        tid: usize,
        blockers: &[usize],
        regions: &[Bbox],
    ) {
        let key = self.key(tid, blockers, regions);
        if self.ripups.len() >= MAX_TOUCHED {
            self.ripups.clear();
        }
        self.ripups.insert(key);
    }

    /// Drops all plans, e.g. after task goals were rewritten.
    pub(crate) fn forget_plans(&mut self) {
        self.failed.clear();
        self.ripups.clear();
    }
}

/// Extents of every segment and via a task has committed.
pub(crate) fn copper_areas(drc: &DrcEngine, state: &CopperState, tid: usize) -> Vec<Bbox> {
    let Some(Some(ct)) = state.committed.get(tid) else {
        return Vec::new();
    };
    let segs = ct
        .seg_ids
        .iter()
        .filter_map(|&id| drc.segs.get(id)?.as_ref());
    let vias = ct
        .via_ids
        .iter()
        .filter_map(|&id| drc.vias.get(id)?.as_ref());
    segs.map(|s| {
        (
            s.ax_nm.min(s.bx_nm),
            s.ay_nm.min(s.by_nm),
            s.ax_nm.max(s.bx_nm),
            s.ay_nm.max(s.by_nm),
        )
    })
    .chain(vias.map(|v| (v.x_nm, v.y_nm, v.x_nm, v.y_nm)))
    .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    const MM: i64 = 1_000_000;

    #[test]
    fn failed_plan_is_retried_only_after_nearby_copper_changes() {
        let mut memo = EvictMemo::default();
        let here = [(0, 0, 5 * MM, 5 * MM)];
        let far = (50 * MM, 50 * MM, 60 * MM, 60 * MM);
        assert!(!memo.has_failed(7, &[3, 1], &here));

        memo.record_failure(7, &[3, 1], &here);
        assert!(memo.has_failed(7, &[1, 3], &here), "blocker order ignored");
        assert!(!memo.has_failed(7, &[1], &here), "other plan");
        assert!(!memo.has_failed(8, &[1, 3], &here), "other task");

        memo.touch([far]);
        assert!(memo.has_failed(7, &[1, 3], &here), "distant copper ignored");

        memo.touch([(5 * MM + MM / 2, 0, 6 * MM, MM)]);
        assert!(!memo.has_failed(7, &[1, 3], &here), "nearby copper changed");

        memo.record_failure(7, &[1, 3], &here);
        assert!(memo.has_failed(7, &[1, 3], &here));
        memo.forget_plans();
        assert!(!memo.has_failed(7, &[1, 3], &here));
    }

    #[test]
    fn t38_failed_ripup_waits_for_local_copper_change() {
        let mut memo = EvictMemo::new(true);
        let regions = [(0, 0, MM, MM), (10 * MM, 0, 11 * MM, MM)];
        memo.record_failure(7, &[1, 3], &regions);
        assert!(!memo.failed_ripup(7, &[1, 3], &regions));
        memo.record_ripup_failure(7, &[1, 3], &regions);
        assert!(memo.failed_ripup(7, &[3, 1], &regions));
        assert!(!memo.failed_ripup(7, &[1], &regions));
        memo.touch([(20 * MM, 0, 21 * MM, MM)]);
        assert!(memo.failed_ripup(7, &[1, 3], &regions));
        memo.touch([(12 * MM, 0, 13 * MM, MM)]);
        assert!(!memo.failed_ripup(7, &[1, 3], &regions));
        memo.touch(std::iter::repeat_n(regions[0], MAX_TOUCHED * 3));
        assert!(memo.touched.len() <= MAX_TOUCHED);
    }

    #[test]
    fn touched_bounding_updates_floor_epoch_soundly() {
        let mut memo = EvictMemo::default();
        let here = [(0, 0, 5 * MM, 5 * MM)];
        memo.record_failure(7, &[1], &here);
        assert!(memo.has_failed(7, &[1], &here));
        for i in 0..(MAX_TOUCHED + 16) {
            memo.touch([(100 * MM + i as i64 * MM, 100 * MM, 101 * MM, 101 * MM)]);
        }
        assert!(memo.touched.len() <= MAX_TOUCHED, "{}", memo.touched.len());
        assert!(memo.floor_epoch > 0);
        assert!(
            !memo.has_failed(7, &[1], &here),
            "floor epoch must invalidate stale failures"
        );
        memo.record_failure(7, &[1], &here);
        assert!(memo.has_failed(7, &[1], &here));
        assert_eq!(memo.local_epoch(&here), memo.floor_epoch);
    }
}
