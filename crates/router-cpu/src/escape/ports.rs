use super::access::pad_on_layer;
use super::access::seg_len_nm;
use super::assign_sites;
use super::lanes::add_lane_ports;
use super::layer_plan::EscapePlan;
use super::pad_candidates;
use super::AccessGeom;
use super::AccessPort;
use super::AssignInput;
use super::Candidate;
use crate::phase6::Phase6Config;
use crate::phase6::Phase6Stats;
use crate::phase6::{AccessMode, ThermalDogbone};
use crate::tasks::tap_ports::primary_tap_reach_nm;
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
            && self.constraints.is_via_allowed(pad.net_id)
    }

    fn via_dist_nm(&self) -> i64 {
        i64::from(self.via_cost) * self.grid.pitch_nm / 10
    }

    /// The net's own plane stays reachable even where ordinary routing is not allowed.
    pub(super) fn layer_usable(&self, via: &ViaIR, layer: usize) -> bool {
        !self.constraints.active
            || self.constraints.is_layer_allowed(via.net_id, layer)
            || self.board.plane_owner_at(via.x_nm, via.y_nm, layer) == via.net_id
    }

    /// Layer of the inner plane that plane drops of the via's net aim for.
    pub(super) fn goal_plane(&self, via: &ViaIR) -> Option<usize> {
        let (x, y, net_id) = (via.x_nm, via.y_nm, via.net_id);
        self.board
            .planes
            .iter()
            .filter(|p| p.is_inner && p.net_id == net_id)
            .map(|p| p.layer_idx)
            .find(|&l| self.board.plane_owner_at(x, y, l) == net_id)
    }

    /// Nearest routable cell around `at` that a legal straight stub reaches.
    pub(super) fn landing(
        &self,
        drc: &mut DrcEngine,
        net_id: NetId,
        at: (i64, i64),
        layer: usize,
        taken: &HashSet<(usize, usize, usize)>,
        plain_cols: &HashSet<(usize, usize)>,
    ) -> Option<(usize, usize, Option<SegmentIR>)> {
        let grid = self.grid;
        let owner = &grid.profile_pad_owner[profile_index(grid, net_id)];
        let (cx, cy) = grid.nm_to_cell_clamped(at.0, at.1);
        let mut cells = Vec::with_capacity(9);
        for y in cy.saturating_sub(1)..=(cy + 1).min(grid.height - 1) {
            for x in cx.saturating_sub(1)..=(cx + 1).min(grid.width - 1) {
                let (xn, yn) = grid.cell_to_nm(x, y);
                let (dx, dy) = (xn - at.0, yn - at.1);
                cells.push((dx * dx + dy * dy, y, x));
            }
        }
        cells.sort_unstable();
        cells.into_iter().find_map(|(d2, y, x)| {
            let own = owner[grid.cell_idx(x, y, layer)];
            if taken.contains(&(x, y, layer))
                || plain_cols.contains(&(x, y))
                || grid.is_blocked(x, y, layer)
                || (own != 0 && own != net_id)
            {
                return None;
            }
            if d2 == 0 {
                return Some((x, y, None));
            }
            let (bx_nm, by_nm) = grid.cell_to_nm(x, y);
            let stub = SegmentIR {
                net_id,
                layer_idx: layer,
                width_nm: self.board.net(net_id).width_nm,
                ax_nm: at.0,
                ay_nm: at.1,
                bx_nm,
                by_nm,
            };
            drc.is_segment_legal(&stub, None)
                .then_some((x, y, Some(stub)))
        })
    }

    /// Tap port behind `geom`; `base_nm` prices everything but the stub.
    pub(super) fn port(
        &self,
        (gx, gy, layer): (usize, usize, usize),
        geom: &Arc<AccessGeom>,
        stub: Vec<SegmentIR>,
        assigned: bool,
        base_nm: i64,
    ) -> TapPort {
        let access = AccessPort {
            geom: Arc::clone(geom),
            stub,
            assigned,
        };
        TapPort {
            gx,
            gy,
            layer,
            tap_dist_nm: base_nm + access.stub_len_nm(),
            shape: crate::types::TapShape::Direct,
            access: Some(Arc::new(access)),
        }
    }

    /// True when `pad` already has an unblocked plain surface tap port within
    /// `build_pad_tap_ports`'s primary search radius.
    fn has_near_surface_tap(&self, pad: &PadIR, pad_ports: &[TapPort]) -> bool {
        let cid = if pad.net_id > 0 {
            self.board.net(pad.net_id).class_id
        } else {
            0
        };
        let near = primary_tap_reach_nm(pad, self.grid.pitch_nm);
        pad_ports.iter().any(|p| {
            p.access.is_none()
                && p.shape == crate::types::TapShape::Direct
                && p.tap_dist_nm <= near
                && !self.grid.is_blocked(p.gx, p.gy, p.layer)
                && !self.grid.is_pad_blocked_for(
                    cid,
                    pad.net_id,
                    self.grid.cell_idx(p.gx, p.gy, p.layer),
                )
        })
    }

    /// Access ports of one pad. The winner goes first and so gets first pick of
    /// landing cells; no two ports share one, which keeps cell lookups unambiguous.
    /// `layers` lists departure layers, best first.
    fn access_ports(
        &self,
        drc: &mut DrcEngine,
        pad: &PadIR,
        cands: &[Candidate],
        winner: Option<usize>,
        layers: &[usize],
        plain_cols: &HashSet<(usize, usize)>,
    ) -> Vec<TapPort> {
        let surcharge = match self.cfg.access {
            AccessMode::Assigned => self.via_dist_nm(),
            AccessMode::Off | AccessMode::Ports => 0,
        };
        let quota = PortQuota::of(self.cfg);
        let rest = (0..cands.len()).filter(|&i| Some(i) != winner);
        let mut taken = HashSet::new();
        let mut out = Vec::new();
        let mut sites = 0;
        for i in winner.into_iter().chain(rest) {
            if sites == quota.sites {
                break;
            }
            let max_layers = if sites == 0 {
                quota.best_layers
            } else {
                quota.other_layers
            };
            let geom = Arc::new(cands[i].geom.clone());
            let via = &geom.via;
            let assigned = Some(i) == winner;
            let dogbone_nm: i64 = geom.segs.iter().map(seg_len_nm).sum();
            let base = dogbone_nm + self.via_dist_nm() + if assigned { 0 } else { surcharge };
            let before = out.len();
            for &layer in layers {
                if out.len() - before == max_layers {
                    break;
                }
                if pad_on_layer(pad, layer) || !self.layer_usable(via, layer) {
                    continue;
                }
                let at = (via.x_nm, via.y_nm);
                let Some((gx, gy, stub)) =
                    self.landing(drc, via.net_id, at, layer, &taken, plain_cols)
                else {
                    continue;
                };
                taken.insert((gx, gy, layer));
                let stub = stub.into_iter().collect();
                out.push(self.port((gx, gy, layer), &geom, stub, assigned, base));
            }
            sites += usize::from(out.len() > before);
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

/// How many sites of a pad get ports, and on how many layers each.
struct PortQuota {
    sites: usize,
    best_layers: usize,
    other_layers: usize,
}

const RUNNER_UPS: usize = 2;
const RUNNER_UP_LAYERS: usize = 2;

impl PortQuota {
    fn of(cfg: &Phase6Config) -> Self {
        match cfg.depart_layers {
            0 => Self {
                sites: usize::MAX,
                best_layers: usize::MAX,
                other_layers: usize::MAX,
            },
            k => Self {
                sites: 1 + RUNNER_UPS,
                best_layers: k,
                other_layers: RUNNER_UP_LAYERS,
            },
        }
    }

    fn max_ports(cfg: &Phase6Config) -> usize {
        match cfg.depart_layers {
            0 => usize::MAX,
            k => k.saturating_add(RUNNER_UPS * RUNNER_UP_LAYERS),
        }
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
        .filter(|a| {
            if a.kind != ArrayKind::Perimeter || a.populated_sides() < 3 {
                return true;
            }
            a.pad_ids.iter().any(|&pid| {
                let pad = &ctx.board.pads[pid];
                ctx.wants_access(pad) && !ctx.has_near_surface_tap(pad, &ports[pid])
            })
        })
        .collect();
    stats.arrays = arrays.len();
    let budget = (ctx.cfg.thermal_dogbone == ThermalDogbone::Minimum && !arrays.is_empty())
        .then(|| crate::plane::SpokeBudget::build(ctx.board, drc));
    let mut slots: Vec<&PadIR> = Vec::new();
    let mut cands: Vec<Vec<Candidate>> = Vec::new();
    let mut groups: Vec<[usize; 2]> = Vec::new();
    for arr in &arrays {
        groups.extend(ctx.pair_groups(arr, slots.len()));
        for (slot, &pad_id) in arr.pad_ids.iter().enumerate() {
            let pad = &ctx.board.pads[pad_id];
            slots.push(pad);
            cands.push(if ctx.wants_access(pad) {
                let mut sites = pad_candidates(
                    ctx.board,
                    drc,
                    arr,
                    slot,
                    ctx.allow_via_in_pad,
                    ctx.cfg.thermal_dogbone == ThermalDogbone::Expanded,
                );
                if ctx.cfg.row_jogs && arr.kind == ArrayKind::Rows {
                    super::row_jogs::append(ctx.board, drc, pad, &mut sites);
                }
                if let Some(budget) = &budget {
                    for site in &mut sites {
                        let count = budget.starved_by(ctx.board, &site.geom.segs, &site.geom.via);
                        stats.thermal_penalized_candidates += usize::from(count > 0);
                        site.cost = site.cost.saturating_add(
                            count.saturating_mul(super::thermal_cost::SPOKE_BLOCK_PENALTY),
                        );
                    }
                    sites.sort_by_key(|s| s.cost);
                }
                if ctx.cfg.thermal_dogbone == ThermalDogbone::Fixed {
                    super::thermal_cost::rerank(ctx.board, pad, &mut sites);
                }
                sites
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
    if let Some(budget) = budget.filter(|_| assign) {
        let chosen = winners.iter().zip(&cands).filter_map(|(winner, sites)| {
            let geom = &sites[(*winner)?].geom;
            Some((geom.segs.as_slice(), &geom.via))
        });
        stats.thermal_assignment_at_risk = Some(budget.starved_by_group(ctx.board, chosen));
    }
    let plan = EscapePlan::build(ctx, &arrays, &slots, &cands, &winners);
    let plain_cols: Vec<HashSet<(usize, usize)>> = slots
        .iter()
        .map(|pad| {
            let plain = ports[pad.id].iter().filter(|p| p.access.is_none());
            plain.map(|p| (p.gx, p.gy)).collect()
        })
        .collect();
    let mut added_by_slot: Vec<Vec<TapPort>> = Vec::with_capacity(slots.len());
    for (s, pad) in slots.iter().enumerate() {
        added_by_slot.push(if ctx.wants_access(pad) {
            let layers = plan.layers(s);
            ctx.access_ports(drc, pad, &cands[s], winners[s], layers, &plain_cols[s])
        } else {
            Vec::new()
        });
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
    if ctx.cfg.lanes {
        stats.lane_ports = add_lane_ports(ctx, drc, &plan, &slots, &plain_cols, &mut added_by_slot);
        let max_ports = PortQuota::max_ports(ctx.cfg);
        added_by_slot.iter_mut().for_each(|p| p.truncate(max_ports));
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
