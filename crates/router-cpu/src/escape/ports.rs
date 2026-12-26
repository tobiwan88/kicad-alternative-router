use super::access::pad_on_layer;
use super::access::seg_len_nm;
use super::assign_sites;
use super::pad_candidates;
use super::AccessPort;
use super::AssignInput;
use super::Candidate;
use crate::phase6::AccessMode;
use crate::phase6::Phase6Config;
use crate::phase6::Phase6Stats;
use crate::types::profile_index;
use crate::types::TapPort;
use drc_check::DrcEngine;
use grid_core::package::detect_arrays;
use grid_core::package::ArrayKind;
use grid_core::package::PadArray;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::NetId;
use grid_core::PadIR;
use grid_core::RoutingGrid;
use grid_core::SegmentIR;
use grid_core::ViaIR;
use std::collections::HashSet;
use std::sync::Arc;

pub(crate) struct AugmentCtx<'a> {
    pub(crate) board: &'a BoardIR,
    pub(crate) grid: &'a RoutingGrid,
    pub(crate) constraints: &'a CompiledConstraints,
    pub(crate) cfg: &'a Phase6Config,
    pub(crate) via_cost: u32,
    pub(crate) allow_via_in_pad: bool,
}

impl AugmentCtx<'_> {
    /// Single-pad nets never get a route task, so a site would be wasted on them.
    fn wants_access(&self, pad: &PadIR) -> bool {
        pad.net_id != 0
            && pad.drill_nm == 0
            && !pad.is_through_hole
            && self.board.net(pad.net_id).pad_ids.len() >= 2
            && self
                .constraints
                .for_net(pad.net_id)
                .and_then(|nc| nc.max_vias)
                != Some(0)
    }

    fn via_dist_nm(&self) -> i64 {
        i64::from(self.via_cost) * self.grid.pitch_nm / 10
    }

    /// The net's own plane stays reachable even where ordinary routing is not allowed.
    fn layer_usable(&self, via: &ViaIR, layer: usize) -> bool {
        !self.constraints.active
            || self.constraints.is_layer_allowed(via.net_id, layer)
            || self.board.plane_owner_at(via.x_nm, via.y_nm, layer) == via.net_id
    }

    /// Nearest routable cell around the via that a legal straight stub reaches.
    fn landing(
        &self,
        drc: &mut DrcEngine,
        via: &ViaIR,
        layer: usize,
        taken: &HashSet<(usize, usize, usize)>,
        plain_cols: &HashSet<(usize, usize)>,
    ) -> Option<(usize, usize, Option<SegmentIR>)> {
        let grid = self.grid;
        let owner = &grid.profile_pad_owner[profile_index(grid, via.net_id)];
        let (cx, cy) = grid.nm_to_cell_clamped(via.x_nm, via.y_nm);
        let mut cells = Vec::with_capacity(9);
        for y in cy.saturating_sub(1)..=(cy + 1).min(grid.height - 1) {
            for x in cx.saturating_sub(1)..=(cx + 1).min(grid.width - 1) {
                let (xn, yn) = grid.cell_to_nm(x, y);
                let (dx, dy) = (xn - via.x_nm, yn - via.y_nm);
                cells.push((dx * dx + dy * dy, y, x));
            }
        }
        cells.sort_unstable();
        cells.into_iter().find_map(|(d2, y, x)| {
            let own = owner[grid.cell_idx(x, y, layer)];
            if taken.contains(&(x, y, layer))
                || plain_cols.contains(&(x, y))
                || grid.is_blocked(x, y, layer)
                || (own != 0 && own != via.net_id)
            {
                return None;
            }
            if d2 == 0 {
                return Some((x, y, None));
            }
            let (bx_nm, by_nm) = grid.cell_to_nm(x, y);
            let stub = SegmentIR {
                net_id: via.net_id,
                layer_idx: layer,
                width_nm: self.board.net(via.net_id).width_nm,
                ax_nm: via.x_nm,
                ay_nm: via.y_nm,
                bx_nm,
                by_nm,
            };
            drc.is_segment_legal(&stub, None)
                .then_some((x, y, Some(stub)))
        })
    }

    /// Access ports of one pad. The winner goes first and so gets first pick of
    /// landing cells; no two ports share one, which keeps cell lookups unambiguous.
    fn access_ports(
        &self,
        drc: &mut DrcEngine,
        pad: &PadIR,
        cands: &[Candidate],
        winner: Option<usize>,
        plain_cols: &HashSet<(usize, usize)>,
    ) -> Vec<TapPort> {
        let surcharge = match self.cfg.access {
            AccessMode::Assigned => self.via_dist_nm(),
            AccessMode::Off | AccessMode::Ports => 0,
        };
        let rest = (0..cands.len()).filter(|&i| Some(i) != winner);
        let mut taken = HashSet::new();
        let mut out = Vec::new();
        for i in winner.into_iter().chain(rest) {
            let geom = Arc::new(cands[i].geom.clone());
            let assigned = Some(i) == winner;
            let dogbone_nm: i64 = geom.segs.iter().map(seg_len_nm).sum();
            let base = dogbone_nm + self.via_dist_nm() + if assigned { 0 } else { surcharge };
            for layer in (0..self.grid.layers).filter(|&l| !pad_on_layer(pad, l)) {
                if !self.layer_usable(&geom.via, layer) {
                    continue;
                }
                let Some((gx, gy, stub)) = self.landing(drc, &geom.via, layer, &taken, plain_cols)
                else {
                    continue;
                };
                taken.insert((gx, gy, layer));
                out.push(TapPort {
                    gx,
                    gy,
                    layer,
                    tap_dist_nm: base + stub.as_ref().map_or(0, seg_len_nm),
                    access: Some(Arc::new(AccessPort {
                        geom: Arc::clone(&geom),
                        stub,
                        assigned,
                    })),
                });
            }
        }
        out
    }

    /// Slot pairs of `arr` on the two nets of a differential pair, nearest first.
    fn pair_groups(&self, arr: &PadArray, base: usize) -> Vec<[usize; 2]> {
        let pads: Vec<&PadIR> = arr.pad_ids.iter().map(|&id| &self.board.pads[id]).collect();
        let on_net = |net: NetId| -> Vec<usize> {
            (0..pads.len()).filter(|&s| pads[s].net_id == net).collect()
        };
        let mut out = Vec::new();
        for dp in &self.constraints.diff_pairs {
            let mut free = on_net(dp.neg_net);
            for p in on_net(dp.pos_net) {
                let dist2 = |n: usize| {
                    let (dx, dy) = (pads[p].x_nm - pads[n].x_nm, pads[p].y_nm - pads[n].y_nm);
                    dx * dx + dy * dy
                };
                if let Some(k) = (0..free.len()).min_by_key(|&k| (dist2(free[k]), free[k])) {
                    out.push([base + p, base + free.remove(k)]);
                }
            }
        }
        out
    }
}

/// Appends off-grid access ports to the array pads' tap ports. `drc` must hold
/// only static copper; routed copper is checked per task by `mark_dead_access`.
pub(crate) fn augment_tap_ports(
    ctx: &AugmentCtx<'_>,
    drc: &mut DrcEngine,
    ports: &mut [Vec<TapPort>],
) -> Phase6Stats {
    let mut stats = Phase6Stats::default();
    if ctx.cfg.access == AccessMode::Off {
        return stats;
    }
    let arrays: Vec<PadArray> = detect_arrays(ctx.board)
        .into_iter()
        .filter(|a| a.kind != ArrayKind::Rows || ctx.cfg.rows)
        .collect();
    stats.arrays = arrays.len();
    let mut slots: Vec<&PadIR> = Vec::new();
    let mut cands: Vec<Vec<Candidate>> = Vec::new();
    let mut groups: Vec<[usize; 2]> = Vec::new();
    for arr in &arrays {
        groups.extend(ctx.pair_groups(arr, slots.len()));
        for (slot, &pad_id) in arr.pad_ids.iter().enumerate() {
            let pad = &ctx.board.pads[pad_id];
            slots.push(pad);
            cands.push(if ctx.wants_access(pad) {
                pad_candidates(ctx.board, drc, arr, slot, ctx.allow_via_in_pad)
            } else {
                Vec::new()
            });
        }
    }
    let assign = ctx.cfg.access == AccessMode::Assigned;
    let winners = if assign {
        assign_sites(&AssignInput {
            cands: &cands,
            groups: &groups,
            board: ctx.board,
        })
    } else {
        vec![None; cands.len()]
    };
    let mut added_by_slot: Vec<Vec<TapPort>> = Vec::with_capacity(slots.len());
    for ((pad, pad_cands), winner) in slots.iter().zip(&cands).zip(&winners) {
        if !ctx.wants_access(pad) {
            added_by_slot.push(Vec::new());
            continue;
        }
        let plain_cols: HashSet<(usize, usize)> = ports[pad.id]
            .iter()
            .filter(|p| p.access.is_none())
            .map(|p| (p.gx, p.gy))
            .collect();
        added_by_slot.push(ctx.access_ports(drc, pad, pad_cands, *winner, &plain_cols));
    }
    let has_winner = |ports: &[TapPort]| {
        ports
            .iter()
            .any(|p| p.access.as_ref().is_some_and(|a| a.assigned))
    };
    for &[a, b] in &groups {
        if !(has_winner(&added_by_slot[a]) && has_winner(&added_by_slot[b])) {
            for slot in [a, b] {
                added_by_slot[slot].retain(|p| !p.access.as_ref().is_some_and(|ac| ac.assigned));
            }
        }
    }
    for (pad, added) in slots.iter().zip(added_by_slot) {
        if !ctx.wants_access(pad) {
            continue;
        }
        let has_winner = added
            .iter()
            .any(|p| p.access.as_ref().is_some_and(|a| a.assigned));
        stats.access_pads += usize::from(!added.is_empty());
        stats.assigned += usize::from(has_winner);
        stats.unassigned += usize::from(assign && !has_winner);
        ports[pad.id].extend(added);
    }
    stats
}

/// Raises congestion history around each pad's assigned site so other nets
/// route elsewhere. The owner starts past its via and never pays the via part.
pub(crate) fn reserve_sites(grid: &mut RoutingGrid, ports: &[Vec<TapPort>], cost: u32) {
    if cost == 0 {
        return;
    }
    for pad_ports in ports {
        let site = pad_ports
            .iter()
            .filter_map(|p| p.access.as_deref())
            .find(|a| a.assigned);
        let Some(via) = site.map(|a| &a.geom.via) else {
            continue;
        };
        let pi = profile_index(grid, via.net_id);
        let (cx, cy) = grid.nm_to_cell_clamped(via.x_nm, via.y_nm);
        for (x, y) in halo_cells(grid, &grid.profile_via_halo_stamps, pi, (cx, cy)) {
            if !grid.is_via_blocked(x, y) {
                let c = grid.col_idx(x, y);
                grid.via_hist_cost[c] = grid.via_hist_cost[c].saturating_add(cost);
            }
        }
        for (x, y) in halo_cells(grid, &grid.profile_wire_halo_stamps, pi, (cx, cy)) {
            for l in 0..grid.layers {
                if !grid.is_blocked(x, y, l) {
                    let c = grid.cell_idx(x, y, l);
                    grid.hist_cost[c] = grid.hist_cost[c].saturating_add(cost / 4);
                }
            }
        }
    }
}

fn halo_cells(
    grid: &RoutingGrid,
    stamps: &[Vec<(i32, i32)>],
    pi: usize,
    (cx, cy): (usize, usize),
) -> Vec<(usize, usize)> {
    let offsets = stamps.get(pi).map_or(&[][..], Vec::as_slice);
    offsets
        .iter()
        .filter_map(|&(dx, dy)| {
            let x = cx.checked_add_signed(dx as isize)?;
            let y = cy.checked_add_signed(dy as isize)?;
            (x < grid.width && y < grid.height).then_some((x, y))
        })
        .collect()
}

/// A* seed cost of a port. Access ports also pay for present congestion at the
/// landing column; otherwise two nets sharing a site never negotiate apart.
pub(crate) fn port_cost(grid: &RoutingGrid, p: &TapPort, pres_fac: f32) -> u32 {
    let base = (p.tap_dist_nm / (grid.pitch_nm / 10).max(1)) as u32;
    if p.access.is_none() {
        return base;
    }
    let occ = f64::from(grid.via_occ_count[grid.col_idx(p.gx, p.gy)]);
    (f64::from(base) * (1.0 + f64::from(pres_fac) * occ)) as u32
}
