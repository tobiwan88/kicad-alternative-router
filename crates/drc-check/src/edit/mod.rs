//! Reversible edit journal over [`DrcEngine`]: reverse-order undo restores
//! removed copper to its exact slot ID and pops trailing added slots.

use crate::DrcEngine;
use grid_core::{SegmentIR, ViaIR};

enum DrcEdit {
    AddSeg(usize),
    RemoveSeg(usize, SegmentIR),
    AddVia(usize),
    RemoveVia(usize, ViaIR),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Savepoint(usize);

pub struct DrcTxn<'t, 'b> {
    engine: &'t mut DrcEngine<'b>,
    log: Vec<DrcEdit>,
    done: bool,
}

impl<'t, 'b> DrcTxn<'t, 'b> {
    pub fn begin(engine: &'t mut DrcEngine<'b>) -> Self {
        Self {
            engine,
            log: Vec::new(),
            done: false,
        }
    }

    pub fn query(&mut self) -> &mut DrcEngine<'b> {
        self.engine
    }

    pub fn add_segment(&mut self, s: SegmentIR) -> usize {
        let id = self.engine.add_segment(s);
        self.log.push(DrcEdit::AddSeg(id));
        id
    }

    pub fn remove_segment(&mut self, id: usize) -> bool {
        if id < self.engine.fixed_seg_count {
            return false;
        }
        let Some(seg) = self.engine.segs.get(id).and_then(|s| s.clone()) else {
            return false;
        };
        self.engine.remove_segment(id);
        self.log.push(DrcEdit::RemoveSeg(id, seg));
        true
    }

    pub fn add_via(&mut self, v: ViaIR) -> usize {
        let id = self.engine.add_via(v);
        self.log.push(DrcEdit::AddVia(id));
        id
    }

    pub fn remove_via(&mut self, id: usize) -> bool {
        if id < self.engine.fixed_via_count {
            return false;
        }
        let Some(via) = self.engine.vias.get(id).and_then(|v| v.clone()) else {
            return false;
        };
        self.engine.remove_via(id);
        self.log.push(DrcEdit::RemoveVia(id, via));
        true
    }

    pub fn savepoint(&self) -> Savepoint {
        Savepoint(self.log.len())
    }

    pub fn rollback_to(&mut self, sp: Savepoint) {
        let target = sp.0.min(self.log.len());
        while self.log.len() > target {
            let Some(edit) = self.log.pop() else { break };
            self.undo(edit);
        }
    }

    pub fn commit(mut self) {
        self.done = true;
        self.log.clear();
    }

    fn undo(&mut self, edit: DrcEdit) {
        match edit {
            DrcEdit::AddSeg(id) => {
                self.engine.remove_segment(id);
                if id + 1 == self.engine.segs.len() {
                    self.engine.segs.pop();
                }
            }
            DrcEdit::RemoveSeg(id, seg) => restore_seg(self.engine, id, seg),
            DrcEdit::AddVia(id) => {
                self.engine.remove_via(id);
                if id + 1 == self.engine.vias.len() {
                    self.engine.vias.pop();
                }
            }
            DrcEdit::RemoveVia(id, via) => restore_via(self.engine, id, via),
        }
    }
}

impl Drop for DrcTxn<'_, '_> {
    fn drop(&mut self) {
        if !self.done {
            self.rollback_to(Savepoint(0));
        }
    }
}

fn restore_seg(e: &mut DrcEngine<'_>, id: usize, seg: SegmentIR) {
    if id >= e.segs.len() {
        e.segs.resize_with(id + 1, || None);
    }
    if e.segs[id].is_some() {
        e.remove_segment(id);
    }
    let hw = (seg.width_nm / 2).max(0);
    e.seg_grid.insert(
        seg.layer_idx,
        seg.ax_nm.min(seg.bx_nm) - hw,
        seg.ay_nm.min(seg.by_nm) - hw,
        seg.ax_nm.max(seg.bx_nm) + hw,
        seg.ay_nm.max(seg.by_nm) + hw,
        id as u32,
    );
    e.segs[id] = Some(seg);
}

fn restore_via(e: &mut DrcEngine<'_>, id: usize, via: ViaIR) {
    if id >= e.vias.len() {
        e.vias.resize_with(id + 1, || None);
    }
    if e.vias[id].is_some() {
        e.remove_via(id);
    }
    let r = (via.diameter_nm / 2).max(0);
    e.via_grid.insert(
        0,
        via.x_nm - r,
        via.y_nm - r,
        via.x_nm + r,
        via.y_nm + r,
        id as u32,
    );
    e.track_via_dims(via.drill_nm, via.diameter_nm);
    e.vias[id] = Some(via);
}

#[cfg(test)]
mod tests;
