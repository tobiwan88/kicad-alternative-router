use super::probe::BlockerProbe;
use super::Ctx;
use crate::transaction::CopperState;
use crate::types::{RouteTask, TaskGoal};
use drc_check::DrcEngine;
use std::collections::{HashMap, HashSet};

/// `(x0, y0, x1, y1)` in nm.
pub(crate) type Bbox = (i64, i64, i64, i64);

const LOCAL_MARGIN_NM: i64 = 1_000_000;
const MAX_TOUCHED: usize = 4096;

type Plan = (usize, Vec<usize>, u64);

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub(super) struct ProbeSig {
    pub plane_mult: u32,
    pub smd_pen: u32,
    pub shrink_nm: i64,
    pub slack_nm: i64,
    pub remaining_vias: Option<usize>,
    pub exact_stamps: bool,
    pub strict_boundary: bool,
    pub roi_stamp: bool,
    pub soft_probe: bool,
    pub crossing_probe: bool,
}

/// Eviction and rip-up plans that failed, valid until copper near their tasks changes.
#[derive(Debug, Default)]
pub(crate) struct EvictMemo {
    failed: HashSet<Plan>,
    ripups: HashSet<Plan>,
    probes: HashMap<(usize, ProbeSig, u64), BlockerProbe>,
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

    pub(super) fn cached_probe(
        &self,
        tid: usize,
        sig: &ProbeSig,
        regions: &[Bbox],
    ) -> Option<&BlockerProbe> {
        let key = (tid, sig.clone(), self.local_epoch(regions));
        self.probes.get(&key)
    }

    pub(super) fn record_probe(
        &mut self,
        tid: usize,
        sig: ProbeSig,
        regions: &[Bbox],
        result: BlockerProbe,
    ) {
        let key = (tid, sig, self.local_epoch(regions));
        if self.probes.len() >= MAX_TOUCHED {
            self.probes.clear();
        }
        self.probes.insert(key, result);
    }

    /// Drops all plans, e.g. after task goals were rewritten.
    pub(crate) fn forget_plans(&mut self) {
        self.failed.clear();
        self.ripups.clear();
        self.probes.clear();
    }
}

pub(super) fn probe_region(ctx: &Ctx<'_, '_>, task: &RouteTask, effective_slack: i64) -> Bbox {
    if !ctx.cfg.phase6.soft_probe || !ctx.cfg.phase6.roi_stamp || effective_slack >= i64::MAX / 8 {
        return ctx.board.bbox_nm;
    }
    let (mut x0, mut y0, mut x1, mut y1) = task.bbox_nm;
    let mut include = |x: i64, y: i64| {
        x0 = x0.min(x);
        y0 = y0.min(y);
        x1 = x1.max(x);
        y1 = y1.max(y);
    };
    let goal_pad = match task.goal {
        TaskGoal::Pad(dst) => Some(dst),
        TaskGoal::PlaneDrop { .. } => None,
    };
    for pid in std::iter::once(task.src_pad_id).chain(goal_pad) {
        for p in ctx.tap_ports.get(pid).into_iter().flatten() {
            let (cx, cy) = ctx.grid.cell_to_nm(p.gx, p.gy);
            include(cx, cy);
            if let Some(acc) = p.access.as_deref() {
                include(acc.geom.via.x_nm, acc.geom.via.y_nm);
                for s in &acc.geom.segs {
                    include(s.ax_nm, s.ay_nm);
                    include(s.bx_nm, s.by_nm);
                }
            }
        }
    }
    let task_r = (task.width_nm / 2)
        .max(task.via_dia_nm / 2)
        .max(task.via_drill_nm / 2)
        .max(0);
    let pad_margin = task_r
        .saturating_add(ctx.drc.max_clearance_nm())
        .saturating_add(
            task_r
                .max(ctx.drc.max_via_drill_r_nm())
                .saturating_add(ctx.drc.max_via_drill_excess_nm()),
        )
        .saturating_add(ctx.grid.pitch_nm.saturating_mul(2));
    let m = effective_slack.saturating_add(pad_margin);
    (
        x0.saturating_sub(m),
        y0.saturating_sub(m),
        x1.saturating_add(m),
        y1.saturating_add(m),
    )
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
        let hw = (s.width_nm / 2).max(0);
        (
            s.ax_nm.min(s.bx_nm).saturating_sub(hw),
            s.ay_nm.min(s.by_nm).saturating_sub(hw),
            s.ax_nm.max(s.bx_nm).saturating_add(hw),
            s.ay_nm.max(s.by_nm).saturating_add(hw),
        )
    })
    .chain(vias.map(|v| {
        let r = (v.diameter_nm / 2).max(v.drill_nm / 2).max(0);
        (
            v.x_nm.saturating_sub(r),
            v.y_nm.saturating_sub(r),
            v.x_nm.saturating_add(r),
            v.y_nm.saturating_add(r),
        )
    }))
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

    #[test]
    fn cached_probe_respects_sig_local_touch_forget_and_cap() {
        let mut memo = EvictMemo::new(true);
        let region = [(0, 0, 5 * MM, 5 * MM)];
        let sig = ProbeSig {
            plane_mult: 4,
            smd_pen: 750,
            shrink_nm: 0,
            slack_nm: 10 * MM,
            remaining_vias: Some(3),
            exact_stamps: false,
            strict_boundary: false,
            roi_stamp: true,
            soft_probe: true,
            crossing_probe: true,
        };
        let hit = BlockerProbe::Blockers(vec![2, 5]);
        assert!(memo.cached_probe(4, &sig, &region).is_none());
        memo.record_probe(4, sig.clone(), &region, hit.clone());
        assert_eq!(memo.cached_probe(4, &sig, &region), Some(&hit));

        // Signature changes must miss.
        let mut diff = sig.clone();
        diff.remaining_vias = Some(2);
        assert!(memo.cached_probe(4, &diff, &region).is_none());
        let mut diff2 = sig.clone();
        diff2.smd_pen = 180;
        assert!(memo.cached_probe(4, &diff2, &region).is_none());
        let mut diff3 = sig.clone();
        diff3.plane_mult = 2;
        assert!(memo.cached_probe(4, &diff3, &region).is_none());

        // Distant change keeps entry; nearby wide-trace edge change invalidates it.
        memo.touch([(50 * MM, 50 * MM, 51 * MM, 51 * MM)]);
        assert_eq!(memo.cached_probe(4, &sig, &region), Some(&hit));
        memo.touch([(6 * MM, 2 * MM, 6 * MM, 3 * MM)]);
        assert!(memo.cached_probe(4, &sig, &region).is_none());

        memo.record_probe(4, sig.clone(), &region, BlockerProbe::NoPath);
        memo.forget_plans();
        assert!(memo.cached_probe(4, &sig, &region).is_none());

        for i in 0..=MAX_TOUCHED {
            let mut s = sig.clone();
            s.smd_pen = i as u32;
            memo.record_probe(4, s, &region, BlockerProbe::CapHit);
        }
        assert!(memo.probes.len() <= MAX_TOUCHED);
    }

    #[test]
    fn copper_areas_expands_by_trace_width_and_via_radius() {
        let b = crate::transaction::tests::board(10);
        let mut d = DrcEngine::new(&b);
        let sid = d.add_segment(crate::transaction::tests::seg(2, 0, 5, 5, 8, 5));
        let vid = d.add_via(grid_core::ViaIR {
            net_id: 2,
            x_nm: 10 * MM,
            y_nm: 10 * MM,
            diameter_nm: 600_000,
            drill_nm: 1_200_000,
            via_def_idx: 0,
            top_layer: 0,
            bottom_layer: 1,
        });
        let mut state = CopperState {
            committed: vec![Some(crate::types::CommittedTask {
                seg_ids: vec![sid],
                via_ids: vec![vid],
                grid_path: vec![],
            })],
            seg_to_task: vec![],
            via_owners: vec![],
        };
        let areas = copper_areas(&d, &state, 0);
        assert_eq!(areas[0], (4_900_000, 4_900_000, 8_100_000, 5_100_000));
        assert_eq!(areas[1], (9_400_000, 9_400_000, 10_600_000, 10_600_000));
        state.committed[0] = None;
        assert!(copper_areas(&d, &state, 0).is_empty());
    }
}
