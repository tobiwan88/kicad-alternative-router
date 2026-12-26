use crate::escape::SiteShield;
use crate::search::astar_drc_expand::{Expander, Gens};
use crate::search::seeding::{self, Seeder};
use crate::search::{net_crosstalk_weight, reconstruct_path};
use crate::types::{AStarScratch, RouteTask, TapPort, TaskGoal};
use grid_core::{BoardIR, CompiledConstraints, RoutingGrid};
use std::collections::HashSet;

pub(crate) struct HardBlockedOpts<'a> {
    pub(crate) enable_crosstalk_halo: bool,
    pub(crate) extra_starts: &'a [TapPort],
    pub(crate) remaining_vias: Option<usize>,
}

/// Treatment of cells stamped with the live-copper generation `dgen`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum DynMode {
    #[default]
    Hard,
    Soft {
        wire: u32,
        via: u32,
    },
}

struct SearchMode<'a> {
    seed_tap_ports: bool,
    dyn_mode: DynMode,
    /// Landing cells of access ports whose geometry hits removable copper.
    occupied: Option<&'a HashSet<usize>>,
    /// Reserved via sites of balls that still have to escape.
    shield: Option<&'a SiteShield>,
}

macro_rules! blocked_wrapper {
    ($(#[$attr:meta])* $name:ident, $mode:expr $(, $extra:ident: $ty:ty)*) => {
        $(#[$attr])*
        #[allow(clippy::too_many_arguments)]
        pub(crate) fn $name(
            board: &BoardIR,
            grid: &RoutingGrid,
            task: &RouteTask,
            tap_ports: &[Vec<TapPort>],
            scratch: &mut AStarScratch,
            constraints: &CompiledConstraints,
            dgen: u32,
            bgen: u32,
            via_cost: u32,
            plane_layer_mult: u32,
            bbox_slack_nm: i64,
            dogbone_penalty: u32,
            force_layer: Option<usize>,
            smd_via_pen: u32,
            max_expand_override: Option<usize>,
            opts: HardBlockedOpts<'_>,
            $($extra: $ty,)*
        ) -> Option<Vec<(usize, usize, usize)>> {
            astar_hard_blocked_inner(
                board,
                grid,
                task,
                tap_ports,
                scratch,
                constraints,
                dgen,
                bgen,
                via_cost,
                plane_layer_mult,
                bbox_slack_nm,
                dogbone_penalty,
                force_layer,
                smd_via_pen,
                max_expand_override,
                opts,
                $mode,
            )
        }
    };
}
const fn hard(seed_tap_ports: bool) -> SearchMode<'static> {
    SearchMode {
        seed_tap_ports,
        dyn_mode: DynMode::Hard,
        occupied: None,
        shield: None,
    }
}
blocked_wrapper!(
    #[cfg(test)]
    astar_hard_blocked,
    hard(true)
);
blocked_wrapper!(astar_hard_blocked_exact, hard(false));
blocked_wrapper!(
    astar_shielded,
    SearchMode { shield, ..hard(true) },
    shield: Option<&SiteShield>
);
blocked_wrapper!(
    astar_soft_blocked,
    SearchMode { dyn_mode, occupied: Some(occupied), ..hard(true) },
    dyn_mode: DynMode,
    occupied: &HashSet<usize>
);

#[allow(clippy::too_many_arguments)]
fn astar_hard_blocked_inner(
    board: &BoardIR,
    grid: &RoutingGrid,
    task: &RouteTask,
    tap_ports: &[Vec<TapPort>],
    scratch: &mut AStarScratch,
    constraints: &CompiledConstraints,
    dgen: u32,
    bgen: u32,
    via_cost: u32,
    plane_layer_mult: u32,
    bbox_slack_nm: i64,
    dogbone_penalty: u32,
    force_layer: Option<usize>,
    smd_via_pen: u32,
    max_expand_override: Option<usize>,
    opts: HardBlockedOpts<'_>,
    mode: SearchMode<'_>,
) -> Option<Vec<(usize, usize, usize)>> {
    let (seed_tap_ports, occupied) = (mode.seed_tap_ports, mode.occupied);
    let (soft, wire_pen, via_pen) = match mode.dyn_mode {
        DynMode::Hard => (false, 0, 0),
        DynMode::Soft { wire, via } => (true, wire, via),
    };
    scratch.goal_extra.clear();
    let extra_starts = opts.extra_starts;
    let remaining_vias = opts.remaining_vias;
    let starts = &tap_ports[task.src_pad_id];
    if extra_starts.is_empty() && (!seed_tap_ports || starts.is_empty()) {
        return None;
    }

    let ggen = scratch.next_goal_gen();
    let is_plane_drop = matches!(task.goal, TaskGoal::PlaneDrop { .. });
    let drop_layer = match task.goal {
        TaskGoal::PlaneDrop { layer_idx } => layer_idx,
        _ => usize::MAX,
    };
    let net_c = if constraints.active {
        constraints.for_net(task.net_id)
    } else {
        None
    };
    let max_vias_zero = net_c.and_then(|nc| nc.max_vias) == Some(0);
    let vias_allowed = force_layer.is_none()
        && !max_vias_zero
        && remaining_vias != Some(0)
        && constraints.is_via_allowed(task.net_id);
    let seeder = Seeder {
        board,
        grid,
        task,
        ports: tap_ports,
        constraints,
        pres_fac: 0.0,
        force_layer,
        vias_allowed,
    };
    if seed_tap_ports {
        if matches!(task.goal, TaskGoal::Pad(dst) if tap_ports[dst].is_empty()) {
            return None;
        }
        let site_cost = |p: &TapPort| mode.shield.map_or(0, |s| s.port_cost(grid, p));
        let free = |p: &TapPort| {
            !seeding::column_is_banned(grid, scratch, p, bgen)
                && occupied.is_none_or(|o| !o.contains(&grid.cell_idx(p.gx, p.gy, p.layer)))
                && site_cost(p) == 0
        };
        if let Some(path) = seeder.plane_drop(scratch, free) {
            return Some(seeder.splice(path));
        }
        seeder.stamp_port_goals(scratch, ggen);
        if occupied.is_some() || mode.shield.is_some() {
            seeder.price_ports(scratch, |p, cell| {
                let hit = occupied.is_some_and(|o| o.contains(&cell));
                site_cost(p).saturating_add(if hit { via_pen } else { 0 })
            });
        }
    }
    seeder.stamp_steiner_goals(scratch, ggen, !seed_tap_ports);
    let finish = |path| {
        if seed_tap_ports {
            seeder.splice(path)
        } else {
            path
        }
    };

    let gx0 = (((task.bbox_nm.0.saturating_sub(bbox_slack_nm) - grid.origin_x_nm) / grid.pitch_nm)
        .max(0)) as usize;
    let gy0 = (((task.bbox_nm.1.saturating_sub(bbox_slack_nm) - grid.origin_y_nm) / grid.pitch_nm)
        .max(0)) as usize;
    let gx1 = (((task.bbox_nm.2.saturating_add(bbox_slack_nm) - grid.origin_x_nm) / grid.pitch_nm
        + 1)
    .min(grid.width as i64 - 1)) as usize;
    let gy1 = (((task.bbox_nm.3.saturating_add(bbox_slack_nm) - grid.origin_y_nm) / grid.pitch_nm
        + 1)
    .min(grid.height as i64 - 1)) as usize;

    let gen = scratch.next_gen();
    let pi = grid.net_to_profile[(task.net_id as usize - 1).min(grid.net_to_profile.len() - 1)];

    let eff_via_cost = net_c
        .map(|nc| {
            nc.via_cost_override
                .unwrap_or_else(|| via_cost.saturating_mul(nc.via_cost_mult))
        })
        .unwrap_or(via_cost);
    let mut seeded = 0;
    let seed_block = (!soft).then_some(dgen);
    if seed_tap_ports {
        seeded += seeder.seed_ports(scratch, gen, seed_block);
    }
    seeded += seeder.seed_extra(scratch, gen, (seed_block, bgen), extra_starts);
    if seeded == 0 {
        return None;
    }

    let w = grid.width;
    let h_grid = grid.height;
    let plane_sz = w * h_grid;
    let mut expanded = 0usize;
    let roi_cells = (gx1 - gx0 + 1) * (gy1 - gy0 + 1) * grid.layers;
    let (pad_cap, plane_cap) = if board.pads.len() >= 1_800 {
        (220_000, 60_000)
    } else if board.pads.len() >= 1_000 {
        (300_000, 80_000)
    } else {
        (420_000, 120_000)
    };
    let computed_max_expand = if is_plane_drop {
        (roi_cells / 2).clamp(30_000, plane_cap)
    } else {
        (roi_cells * 2).clamp(180_000, pad_cap)
    };
    let max_expand =
        max_expand_override.map_or(computed_max_expand, |cap| cap.min(computed_max_expand));

    let ex = Expander {
        board,
        grid,
        task,
        constraints,
        net_c,
        shield: mode.shield,
        is_plane_drop,
        drop_layer,
        has_inner_planes: grid.layers >= 4
            && board.dominant_inner_plane_net.iter().any(Option::is_some),
        xtalk_weight: net_crosstalk_weight(board, task, constraints),
        crosstalk_halo: opts.enable_crosstalk_halo,
        window: (gx0 as i32, gy0 as i32, gx1 as i32, gy1 as i32),
        target: seeder.target(),
        pad_owner: &grid.profile_pad_owner[pi],
        via_owner: &grid.profile_via_owner[pi],
        gens: Gens {
            search: gen,
            goal: ggen,
            live: dgen,
            ban: bgen,
        },
        soft,
        wire_pen,
        via_pen,
        vias_allowed,
        via_cost: eff_via_cost,
        plane_layer_mult,
        dogbone_penalty,
        smd_via_pen,
    };
    while let Some(cur) = scratch.heap.pop() {
        if scratch.closed_gen[cur.idx] == gen {
            continue;
        }
        scratch.closed_gen[cur.idx] = gen;
        expanded += 1;
        if expanded > max_expand {
            return None;
        }

        let l = cur.idx / plane_sz;
        let rem = cur.idx % plane_sz;
        let y = rem / w;
        let x = rem % w;

        if is_plane_drop {
            if l == drop_layer
                && grid.plane_net[cur.idx] == task.net_id
                && ex.via_fits(scratch, x, y)
            {
                return Some(finish(reconstruct_path(
                    cur.idx,
                    w,
                    h_grid,
                    &scratch.parent,
                )));
            }
        } else if scratch.goal_stamp[cur.idx] == ggen {
            return Some(finish(reconstruct_path(
                cur.idx,
                w,
                h_grid,
                &scratch.parent,
            )));
        }

        let at = (x, y, l);
        ex.expand_wires(scratch, &cur, at);
        ex.expand_vias(scratch, &cur, at);
    }
    None
}
