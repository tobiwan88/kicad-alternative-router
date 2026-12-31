use super::AccessPort;
use crate::types::profile_index;
use crate::types::CommittedTask;
use crate::types::RouteTask;
use crate::types::TapPort;
use crate::types::TaskGoal;
use grid_core::BoardIR;
use grid_core::NetId;
use grid_core::RoutingGrid;
use grid_core::ViaIR;
use std::collections::BTreeMap;
use std::collections::HashMap;
use std::collections::HashSet;

fn assigned_site(ports: &[TapPort]) -> Option<&AccessPort> {
    ports
        .iter()
        .filter_map(|p| p.access.as_deref())
        .find(|a| a.assigned)
}

fn task_pads(task: &RouteTask) -> impl Iterator<Item = usize> {
    let goal_pad = match task.goal {
        TaskGoal::Pad(dst) => Some(dst),
        TaskGoal::PlaneDrop { .. } => None,
    };
    std::iter::once(task.src_pad_id).chain(goal_pad)
}

struct Site {
    net_id: NetId,
    at_nm: (i64, i64),
    reach_nm: i64,
    keys: Vec<usize>,
}

/// Soft protection of the assigned via sites of balls that have not escaped yet.
/// A key is the column a foreign track must avoid, or that column plus `columns`
/// for the wider ring a foreign via must avoid.
pub(crate) struct SiteShield {
    owner: HashMap<usize, NetId>,
    cost: u32,
    columns: usize,
    sites: BTreeMap<usize, Site>,
}

impl SiteShield {
    /// Shields the pads of uncommitted tasks that no committed task touches.
    pub(crate) fn for_pending(
        board: &BoardIR,
        grid: &RoutingGrid,
        ports: &[Vec<TapPort>],
        tasks: &[RouteTask],
        committed: &[Option<CommittedTask>],
        cost: u32,
    ) -> Self {
        let mut shield = Self {
            owner: HashMap::new(),
            cost,
            columns: grid.width * grid.height,
            sites: BTreeMap::new(),
        };
        if cost == 0 {
            return shield;
        }
        let is_done = |tid: usize| committed.get(tid).is_some_and(Option::is_some);
        let pads_of = |done: bool| {
            (0..tasks.len())
                .filter(move |&tid| is_done(tid) == done)
                .flat_map(|tid| task_pads(&tasks[tid]))
        };
        let escaped: HashSet<usize> = pads_of(true).collect();
        for pad_id in pads_of(false).filter(|p| !escaped.contains(p)) {
            if let Some(access) = ports.get(pad_id).and_then(|p| assigned_site(p)) {
                let site = shield.site(board, grid, &access.geom.via);
                shield.sites.insert(pad_id, site);
            }
        }
        for site in shield.sites.values() {
            claim(&mut shield.owner, site);
        }
        shield
    }

    fn site(&self, board: &BoardIR, grid: &RoutingGrid, via: &ViaIR) -> Site {
        let clr_vv = board.via_via_clearance_nm(via.net_id, via.net_id);
        let clr_sw = board.seg_via_clearance_nm(via.net_id, via.net_id);
        let has_inner = board.num_layers() > 2;
        let hole_clr_sw = board
            .seg_via_hole_clearance_nm(via.net_id, via.net_id, false)
            .max(if has_inner {
                board.seg_via_hole_clearance_nm(via.net_id, via.net_id, true)
            } else {
                0
            });
        let hole_clr_vv = board.via_via_hole_clearance_nm(via.net_id, via.net_id, has_inner);
        let (via_r, drill_r) = (via.diameter_nm / 2, via.drill_nm / 2);
        let wire_r =
            (via_r + clr_sw).max(drill_r + hole_clr_sw) + board.net(via.net_id).width_nm / 2;
        let via_reach = (2 * via_r + clr_vv)
            .max(via_r + drill_r + hole_clr_vv)
            .max(2 * drill_r + board.via_via_hole_to_hole_nm(false));
        let at_nm = (via.x_nm, via.y_nm);
        let mut keys = columns_within(grid, at_nm, wire_r);
        let ring = columns_within(grid, at_nm, via_reach);
        keys.extend(ring.into_iter().map(|c| c + self.columns));
        Site {
            net_id: via.net_id,
            at_nm,
            reach_nm: wire_r.max(via_reach),
            keys,
        }
    }

    /// `None` once there is nothing left to protect, so searches skip the lookups.
    pub(crate) fn active(&self) -> Option<&Self> {
        (!self.owner.is_empty()).then_some(self)
    }

    /// Lifts the protection of a committed task's balls. Keys they shared with
    /// sites that are still pending go to those sites.
    pub(crate) fn release_task(&mut self, task: &RouteTask) {
        for pad_id in task_pads(task) {
            let Some(gone) = self.sites.remove(&pad_id) else {
                continue;
            };
            for key in &gone.keys {
                self.owner.remove(key);
            }
            for site in self.sites.values() {
                let reach = gone.reach_nm + site.reach_nm;
                if (site.at_nm.0 - gone.at_nm.0).abs() <= reach
                    && (site.at_nm.1 - gone.at_nm.1).abs() <= reach
                {
                    claim(&mut self.owner, site);
                }
            }
        }
    }

    fn cost_at(&self, key: usize, net_id: NetId) -> u32 {
        match self.owner.get(&key) {
            Some(&owner) if owner != net_id => self.cost,
            _ => 0,
        }
    }

    #[inline]
    pub(crate) fn wire_cost(&self, col: usize, net_id: NetId) -> u32 {
        self.cost_at(col, net_id)
    }

    #[inline]
    pub(crate) fn via_cost(&self, col: usize, net_id: NetId) -> u32 {
        self.cost_at(self.columns + col, net_id)
    }

    /// Cost of using an access port whose own via would take another ball's site.
    pub(crate) fn port_cost(&self, grid: &RoutingGrid, port: &TapPort) -> u32 {
        port.access.as_ref().map_or(0, |a| {
            let via = &a.geom.via;
            let (x, y) = grid.nm_to_cell_clamped(via.x_nm, via.y_nm);
            self.via_cost(grid.col_idx(x, y), via.net_id)
        })
    }
}

fn claim(owner: &mut HashMap<usize, NetId>, site: &Site) {
    for &key in &site.keys {
        owner.entry(key).or_insert(site.net_id);
    }
}

fn columns_within(grid: &RoutingGrid, at_nm: (i64, i64), radius_nm: i64) -> Vec<usize> {
    let (x0, y0) = grid.nm_to_cell_clamped(at_nm.0 - radius_nm, at_nm.1 - radius_nm);
    let (x1, y1) = grid.nm_to_cell_clamped(at_nm.0 + radius_nm, at_nm.1 + radius_nm);
    let mut out = Vec::new();
    for y in y0..=y1 {
        for x in x0..=x1 {
            let (xn, yn) = grid.cell_to_nm(x, y);
            let d = ((xn - at_nm.0) as f64).hypot((yn - at_nm.1) as f64);
            if d < radius_nm as f64 {
                out.push(grid.col_idx(x, y));
            }
        }
    }
    out
}

/// Raises congestion history around each pad's assigned site so other nets
/// route elsewhere. The owner starts past its via and never pays the via part.
pub(crate) fn reserve_sites(grid: &mut RoutingGrid, ports: &[Vec<TapPort>], cost: u32) {
    if cost == 0 {
        return;
    }
    for pad_ports in ports {
        let Some(via) = assigned_site(pad_ports).map(|a| &a.geom.via) else {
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
