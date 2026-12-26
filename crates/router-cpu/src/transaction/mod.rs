mod evict;
mod owners;

pub(crate) use evict::{min_access_blockers, port_owners, prefer_freed_ports, EvictPlan};
pub(crate) use owners::{owners_of, OwnerSet};

use crate::pipeline::halos::stamp_segs_crosstalk;
use crate::pipeline::halos::MAX_CROSSTALK_RADIUS;
use crate::types::CommittedTask;
use crate::types::GridPath;
use drc_check::edit::DrcTxn;
use drc_check::edit::Savepoint;
use drc_check::DrcEngine;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::RoutingGrid;
use grid_core::SegmentIR;
use grid_core::ViaIR;

#[cfg(test)]
pub(crate) mod tests;

#[derive(Debug, Clone, Default)]
pub(crate) struct CopperState {
    pub(crate) committed: Vec<Option<CommittedTask>>,
    pub(crate) seg_to_task: Vec<usize>,
    pub(crate) via_owners: Vec<Vec<usize>>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct RouteSavepoint {
    undo_len: usize,
    drc: Savepoint,
}

enum Undo {
    Committed(usize, Option<CommittedTask>, usize),
    SegToTask(usize, usize, usize),
    ViaOwners(usize, Vec<usize>, usize),
    CrosstalkCells(Vec<(usize, u16, u16, u32, u32)>),
}

pub(crate) struct RouteTxn<'t, 'b> {
    drc: Option<DrcTxn<'t, 'b>>,
    state: &'t mut CopperState,
    grid: &'t mut RoutingGrid,
    board: &'b BoardIR,
    constraints: &'t CompiledConstraints,
    enable_crosstalk_halo: bool,
    undo: Vec<Undo>,
    done: bool,
    start: RouteSavepoint,
}

impl<'t, 'b> RouteTxn<'t, 'b> {
    pub(crate) fn begin(
        drc: &'t mut DrcEngine<'b>,
        state: &'t mut CopperState,
        grid: &'t mut RoutingGrid,
        board: &'b BoardIR,
        constraints: &'t CompiledConstraints,
        enable_crosstalk_halo: bool,
    ) -> Self {
        let txn = DrcTxn::begin(drc);
        let start = RouteSavepoint {
            undo_len: 0,
            drc: txn.savepoint(),
        };
        Self {
            drc: Some(txn),
            state,
            grid,
            board,
            constraints,
            enable_crosstalk_halo,
            undo: Vec::new(),
            done: false,
            start,
        }
    }

    pub(crate) fn drc_txn(&mut self) -> &mut DrcTxn<'t, 'b> {
        self.drc
            .as_mut()
            .expect("RouteTxn drc present until commit")
    }

    pub(crate) fn parts(&mut self) -> (&RoutingGrid, &mut DrcEngine<'b>) {
        let engine = match self.drc.as_mut() {
            Some(txn) => txn.query(),
            None => panic!("RouteTxn drc present until commit"),
        };
        (self.grid, engine)
    }

    #[cfg(test)]
    pub(crate) fn state(&self) -> &CopperState {
        self.state
    }

    fn record_committed(&mut self, tid: usize) {
        let prev_len = self.state.committed.len();
        let prev = self.state.committed.get(tid).cloned().unwrap_or(None);
        self.undo.push(Undo::Committed(tid, prev, prev_len));
    }

    fn record_seg_owner(&mut self, sid: usize) {
        let prev_len = self.state.seg_to_task.len();
        let prev = self
            .state
            .seg_to_task
            .get(sid)
            .copied()
            .unwrap_or(usize::MAX);
        self.undo.push(Undo::SegToTask(sid, prev, prev_len));
    }

    fn record_via_owners(&mut self, vid: usize) {
        let prev_len = self.state.via_owners.len();
        let prev = self.state.via_owners.get(vid).cloned().unwrap_or_default();
        self.undo.push(Undo::ViaOwners(vid, prev, prev_len));
    }

    fn record_crosstalk(&mut self, segs: &[SegmentIR]) {
        if !self.enable_crosstalk_halo {
            return;
        }
        const RAD: usize = MAX_CROSSTALK_RADIUS as usize;
        let f = &self.grid.crosstalk;
        let (w, h, layers) = (f.width, f.height, f.layers);
        if w == 0 || h == 0 || layers == 0 {
            self.undo.push(Undo::CrosstalkCells(Vec::new()));
            return;
        }
        let mut idxs: Vec<usize> = Vec::new();
        for s in segs {
            if s.layer_idx >= layers {
                continue;
            }
            let (ax, ay) = self.grid.nm_to_cell_clamped(s.ax_nm, s.ay_nm);
            let (bx, by) = self.grid.nm_to_cell_clamped(s.bx_nm, s.by_nm);
            let x0 = ax.min(bx).saturating_sub(RAD).min(w - 1);
            let x1 = ax.max(bx).saturating_add(RAD).min(w - 1);
            let y0 = ay.min(by).saturating_sub(RAD).min(h - 1);
            let y1 = ay.max(by).saturating_add(RAD).min(h - 1);
            for y in y0..=y1 {
                for x in x0..=x1 {
                    idxs.push((s.layer_idx * h + y) * w + x);
                }
            }
        }
        idxs.sort_unstable();
        idxs.dedup();
        let snap: Vec<(usize, u16, u16, u32, u32)> = idxs
            .into_iter()
            .filter(|&i| {
                i < f.h_occ.len() && i < f.v_occ.len() && i < f.h_owner.len() && i < f.v_owner.len()
            })
            .map(|i| (i, f.h_occ[i], f.v_occ[i], f.h_owner[i], f.v_owner[i]))
            .collect();
        self.undo.push(Undo::CrosstalkCells(snap));
    }

    fn stamp_xtalk(&mut self, segs: &[SegmentIR], add: bool) {
        if self.enable_crosstalk_halo {
            stamp_segs_crosstalk(self.grid, self.board, self.constraints, segs, add);
        }
    }

    pub(crate) fn remove_task(&mut self, tid: usize) -> bool {
        let Some(ct) = self.state.committed.get(tid).cloned().unwrap_or_default() else {
            return false;
        };
        let bsegs: Vec<SegmentIR> = ct
            .seg_ids
            .iter()
            .filter_map(|&sid| self.drc_txn().query().segs.get(sid).and_then(|o| o.clone()))
            .collect();
        let (fixed_seg, fixed_via) = {
            let e = self.drc_txn().query();
            (e.fixed_seg_count, e.fixed_via_count)
        };

        self.record_crosstalk(&bsegs);
        for &sid in &ct.seg_ids {
            self.record_seg_owner(sid);
        }
        for &vid in &ct.via_ids {
            self.record_via_owners(vid);
        }
        self.record_committed(tid);

        self.stamp_xtalk(&bsegs, false);
        for &sid in &ct.seg_ids {
            if sid >= fixed_seg {
                self.drc_txn().remove_segment(sid);
                if sid < self.state.seg_to_task.len() {
                    self.state.seg_to_task[sid] = usize::MAX;
                }
            }
        }
        for &vid in &ct.via_ids {
            if vid < self.state.via_owners.len() {
                self.state.via_owners[vid].retain(|&o| o != tid);
            }
            if vid >= fixed_via {
                let empty = self.state.via_owners.get(vid).is_none_or(|o| o.is_empty());
                if empty {
                    self.drc_txn().remove_via(vid);
                }
            }
        }
        if tid < self.state.committed.len() {
            self.state.committed[tid] = None;
        }
        true
    }

    pub(crate) fn commit_task(
        &mut self,
        tid: usize,
        segs: &[SegmentIR],
        vias: &[ViaIR],
        path: GridPath,
    ) {
        if self.state.committed.get(tid).is_some_and(|o| o.is_some()) {
            self.remove_task(tid);
        }
        let mut seg_ids = Vec::with_capacity(segs.len());
        for s in segs {
            let sid = self.drc_txn().add_segment(s.clone());
            self.record_seg_owner(sid);
            if sid >= self.state.seg_to_task.len() {
                self.state.seg_to_task.resize(sid + 1, usize::MAX);
            }
            self.state.seg_to_task[sid] = tid;
            seg_ids.push(sid);
        }
        let mut via_ids = Vec::with_capacity(vias.len());
        for v in vias {
            let existing = self.drc_txn().query().vias.iter().position(|o| {
                o.as_ref().is_some_and(|o| {
                    o.net_id == v.net_id
                        && ((o.x_nm - v.x_nm) as f64).hypot((o.y_nm - v.y_nm) as f64) <= 1_000.0
                })
            });
            let vid = match existing {
                Some(vid) => vid,
                None => self.drc_txn().add_via(v.clone()),
            };
            self.record_via_owners(vid);
            if vid >= self.state.via_owners.len() {
                self.state.via_owners.resize(vid + 1, Vec::new());
            }
            if !self.state.via_owners[vid].contains(&tid) {
                self.state.via_owners[vid].push(tid);
            }
            via_ids.push(vid);
        }
        self.record_crosstalk(segs);
        self.stamp_xtalk(segs, true);
        self.record_committed(tid);
        if tid >= self.state.committed.len() {
            self.state.committed.resize_with(tid + 1, || None);
        }
        self.state.committed[tid] = Some(CommittedTask {
            seg_ids,
            via_ids,
            grid_path: path,
        });
    }

    pub(crate) fn remap_segment(
        &mut self,
        old: usize,
        prior: &SegmentIR,
        new: &[usize],
    ) -> Option<()> {
        let tid = *self.state.seg_to_task.get(old)?;
        let task = self.state.committed.get(tid)?.as_ref()?;
        let pos = task.seg_ids.iter().position(|&i| i == old)?;
        let pieces: Vec<_> = new
            .iter()
            .map(|&i| self.drc_txn().query().segs[i].clone())
            .collect::<Option<_>>()?;
        self.record_committed(tid);
        self.record_seg_owner(old);
        self.state.seg_to_task[old] = usize::MAX;
        for &i in new {
            self.record_seg_owner(i);
            if self.state.seg_to_task.len() <= i {
                self.state.seg_to_task.resize(i + 1, usize::MAX);
            }
            self.state.seg_to_task[i] = tid;
        }
        let task = self.state.committed[tid].as_mut()?;
        task.seg_ids.splice(pos..=pos, new.iter().copied());
        task.grid_path.clear();
        let prior = std::slice::from_ref(prior);
        self.record_crosstalk(prior);
        self.record_crosstalk(&pieces);
        self.stamp_xtalk(prior, false);
        self.stamp_xtalk(&pieces, true);
        Some(())
    }

    pub(crate) fn remap_via(&mut self, old: usize, new: usize) -> Option<()> {
        let owners = self.state.via_owners.get(old)?.clone();
        if owners.is_empty() {
            return None;
        }
        self.record_via_owners(old);
        self.record_via_owners(new);
        for &tid in &owners {
            self.record_committed(tid);
            let task = self.state.committed.get_mut(tid)?.as_mut()?;
            if !task.via_ids.contains(&old) {
                return None;
            }
            for id in &mut task.via_ids {
                if *id == old {
                    *id = new;
                }
            }
            task.grid_path.clear();
        }
        self.state.via_owners[old].clear();
        if new >= self.state.via_owners.len() {
            self.state.via_owners.resize_with(new + 1, Vec::new);
        }
        self.state.via_owners[new] = owners;
        Some(())
    }

    pub(crate) fn savepoint(&self) -> RouteSavepoint {
        RouteSavepoint {
            undo_len: self.undo.len(),
            drc: self
                .drc
                .as_ref()
                .expect("RouteTxn drc present until commit")
                .savepoint(),
        }
    }

    pub(crate) fn rollback_to(&mut self, sp: RouteSavepoint) {
        let target = sp.undo_len.min(self.undo.len());
        while self.undo.len() > target {
            let Some(entry) = self.undo.pop() else { break };
            self.apply_undo(entry);
        }
        if let Some(drc) = self.drc.as_mut() {
            drc.rollback_to(sp.drc);
        }
    }

    fn apply_undo(&mut self, entry: Undo) {
        match entry {
            Undo::CrosstalkCells(snap) => {
                let f = &mut self.grid.crosstalk;
                for &(i, h_occ, v_occ, h_owner, v_owner) in snap.iter().rev() {
                    if i < f.h_occ.len() {
                        f.h_occ[i] = h_occ;
                    }
                    if i < f.v_occ.len() {
                        f.v_occ[i] = v_occ;
                    }
                    if i < f.h_owner.len() {
                        f.h_owner[i] = h_owner;
                    }
                    if i < f.v_owner.len() {
                        f.v_owner[i] = v_owner;
                    }
                }
            }
            Undo::Committed(tid, prev, prev_len) => {
                if tid < prev_len {
                    if tid >= self.state.committed.len() {
                        self.state.committed.resize_with(tid + 1, || None);
                    }
                    self.state.committed[tid] = prev;
                } else {
                    self.state.committed.truncate(prev_len);
                }
            }
            Undo::SegToTask(sid, prev, prev_len) => {
                if sid < prev_len {
                    if sid >= self.state.seg_to_task.len() {
                        self.state.seg_to_task.resize(sid + 1, usize::MAX);
                    }
                    self.state.seg_to_task[sid] = prev;
                } else {
                    self.state.seg_to_task.truncate(prev_len);
                }
            }
            Undo::ViaOwners(vid, prev, prev_len) => {
                if vid < prev_len {
                    if vid >= self.state.via_owners.len() {
                        self.state.via_owners.resize_with(vid + 1, Vec::new);
                    }
                    self.state.via_owners[vid] = prev;
                } else {
                    self.state.via_owners.truncate(prev_len);
                }
            }
        }
    }

    pub(crate) fn commit(mut self) {
        self.done = true;
        if let Some(drc) = self.drc.take() {
            drc.commit();
        }
    }
}

impl Drop for RouteTxn<'_, '_> {
    fn drop(&mut self) {
        if !self.done {
            let start = self.start;
            self.rollback_to(start);
        }
    }
}
