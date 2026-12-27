use super::v2::Window;
use crate::{
    geometry::convert::append_grid_copper,
    types::{GridPath, RouteTask},
};
use drc_check::DrcEngine;
use grid_core::{SegmentIR, ViaIR};
use std::collections::BTreeSet;

fn foreign_hits(drc: &mut DrcEngine, segments: &[SegmentIR], vias: &[ViaIR]) -> BTreeSet<usize> {
    let mut ids = BTreeSet::new();
    for s in segments {
        for (_, id, _) in drc.find_all_segment_conflicts(s, None) {
            if let Some(i) = id {
                ids.insert(i);
            }
        }
    }
    for v in vias {
        for (_, id, _) in drc.find_all_via_conflicts(v, None) {
            if let Some(i) = id {
                if drc.vias[i].as_ref().is_some_and(|o| o.net_id != v.net_id) {
                    ids.insert(i);
                }
            }
        }
    }
    ids
}

impl Window<'_> {
    pub(super) fn audit_path(
        &mut self,
        drc: &mut DrcEngine,
        task: &RouteTask,
        raw: &GridPath,
        converted: (&[SegmentIR], &[ViaIR]),
        from_gpu: bool,
    ) {
        let final_hits = foreign_hits(drc, converted.0, converted.1);
        let mut segments = Vec::new();
        let mut vias = Vec::new();
        append_grid_copper(
            self.ctx.board,
            self.ctx.grid,
            task,
            raw,
            &mut segments,
            &mut vias,
        );
        let raw_hits = foreign_hits(drc, &segments, &vias);
        let stage = match (raw_hits.is_empty(), final_hits.is_subset(&raw_hits)) {
            (true, true) => "none",
            (true, false) => "conversion_only",
            (false, false) => "both",
            (false, true) if final_hits.is_empty() => "resolved",
            (false, true) => "grid",
        };
        let backend = if from_gpu { "metal" } else { "cpu" };
        *self
            .stats
            .shove_diagnostics
            .entry(format!("{backend}_foreign_{stage}"))
            .or_default() += 1;
    }
}

pub(super) fn screen_terminals(
    ctx: super::WindowCtx<'_>,
    drc: &mut DrcEngine,
    task: &RouteTask,
    ids: &[usize],
    terminals: &mut GridPath,
    fixed: &[(usize, usize, usize)],
) {
    // The converter resolves the first matching pad and access at a landing.
    // Reject ambiguous cells if any matching lead touches a foreign via.
    let mut invalid = BTreeSet::new();
    let cells: BTreeSet<_> = terminals.iter().copied().collect();
    for &id in ids {
        let (Some(pad), Some(ports)) = (ctx.board.pads.get(id), ctx.tap_ports.get(id)) else {
            continue;
        };
        for port in ports {
            let cell = (port.gx, port.gy, port.layer);
            if !cells.contains(&cell) {
                continue;
            }
            let blocked = if let Some(access) = &port.access {
                !foreign_hits(
                    drc,
                    &access.geom.segs,
                    std::slice::from_ref(&access.geom.via),
                )
                .is_empty()
                    || !foreign_hits(drc, &access.stub, &[]).is_empty()
            } else {
                let (x, y) = ctx.grid.cell_to_nm(port.gx, port.gy);
                let lead = SegmentIR {
                    net_id: task.net_id,
                    layer_idx: port.layer,
                    width_nm: task.width_nm,
                    ax_nm: pad.x_nm,
                    ay_nm: pad.y_nm,
                    bx_nm: x,
                    by_nm: y,
                };
                !foreign_hits(drc, &[lead], &[]).is_empty()
            };
            if blocked {
                invalid.insert(cell);
            }
        }
    }
    terminals.retain(|p| fixed.binary_search(p).is_err() && !invalid.contains(p));
}
