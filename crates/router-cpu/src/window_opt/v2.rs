use super::{
    candidates::HotWindow,
    foreign::protected_nets,
    metal_dispatch::{resolve_path_terminals, synth_task_for_pads, variants},
    open_ripup::Candidate,
    oracle::{OracleScore, WindowOracle},
    raster::raster,
    WindowCtx, WindowOptStats,
};
use crate::{
    escape::splice_access,
    geometry::path_to_geometry_ex,
    search::{
        astar_drc::{astar_hard_blocked_exact, astar_soft_blocked_exact, DynMode},
        remaining_via_budget, HardBlockedOpts,
    },
    types::{AStarScratch, GridPath, RouteTask, TapPort},
};
use drc_check::DrcEngine;
use router_metal::MetalBackend;
use std::{collections::HashSet, time::Instant};

const SOFT_CROSS_MODE: DynMode = DynMode::Soft {
    enter: 200,
    stay: 18,
    via: 400,
};
const SOFT_CELL_MODE: DynMode = DynMode::Soft {
    enter: 120,
    stay: 120,
    via: 400,
};
const METAL_SOFT_CELL_PEN: u32 = 120;
const METAL_SOFT_VIA_PEN: u32 = 400;

pub(super) struct Window<'a> {
    pub ctx: WindowCtx<'a>,
    pub hot: &'a HotWindow,
    pub cache: &'a WindowOracle,
    pub stats: &'a mut WindowOptStats,
    pub best: &'a mut OracleScore,
}

impl Window<'_> {
    fn expired(&self) -> bool {
        self.ctx.t0.elapsed().as_millis() >= self.ctx.max_elapsed_ms as u128
    }

    fn terminals(&self, ids: &[usize]) -> GridPath {
        let (a, b, c, d) = self.hot.roi_cells;
        ids.iter()
            .filter_map(|&id| self.ctx.tap_ports.get(id))
            .flatten()
            .filter(|p| {
                (a..=c).contains(&p.gx)
                    && (b..=d).contains(&p.gy)
                    && self
                        .ctx
                        .constraints
                        .is_layer_allowed(self.hot.net_id, p.layer)
            })
            .map(|p| (p.gx, p.gy, p.layer))
            .collect()
    }

    pub fn solve(
        &mut self,
        drc: &mut DrcEngine,
        mut metal: Option<&mut MetalBackend>,
        sc: &mut AStarScratch,
        mut task: RouteTask,
    ) -> bool {
        let ctx = self.ctx;
        let grid = ctx.grid;
        let hot = self.hot;
        let is_diff = ctx
            .constraints
            .diff_pairs
            .iter()
            .any(|dp| dp.pos_net == hot.net_id || dp.neg_net == hot.net_id);
        if is_diff || (hot.kind != "open" && protected_nets(ctx.constraints).contains(&hot.net_id))
        {
            self.stats.rejects.oracle_rejected += 1;
            return false;
        }
        if super::plane_drop::try_plane_drop(self, drc, metal.as_deref_mut(), sc) {
            return true;
        }
        let protected = self.stats.protected_neighbors(ctx.constraints);
        let blocks = raster(ctx, drc, hot.roi_cells, hot.net_id, &protected);
        let mut starts = self.terminals(&hot.src_pad_ids);
        let mut goals = self.terminals(&hot.dst_pad_ids);
        if ctx.window_pin_vias {
            for (ids, cells) in [
                (&hot.src_pad_ids, &mut starts),
                (&hot.dst_pad_ids, &mut goals),
            ] {
                super::path_audit::screen_terminals(
                    ctx,
                    drc,
                    &task,
                    ids,
                    cells,
                    &blocks.fixed.cells,
                );
            }
        }
        if starts.is_empty() || goals.is_empty() {
            self.stats.rejects.no_terminal += 1;
            return false;
        }
        let extra: Vec<_> = starts
            .iter()
            .map(|&(x, y, l)| TapPort::plain(x, y, l, 0))
            .collect();
        let goal_cells: Vec<_> = goals
            .iter()
            .map(|&(x, y, l)| grid.cell_idx(x, y, l))
            .collect();
        let (live, mut ban) = if ctx.window_soft_cross {
            blocks.stamp_soft(grid, sc)
        } else {
            blocks.stamp(grid, sc)
        };
        let (a, b, c, d) = hot.roi_cells;
        let (x, y) = grid.cell_to_nm(a, b);
        let (u, v) = grid.cell_to_nm(c, d);
        task.bbox_nm = (x, y, u.saturating_sub(1).max(x), v.saturating_sub(1).max(y));
        let mut seen = HashSet::new();
        let mut crossings = Vec::new();
        for soft in [false, true] {
            if soft {
                if hot.kind != "open"
                    || blocks.movable.cells.is_empty() && blocks.movable.vias.is_empty()
                {
                    break;
                }
                if !ctx.window_soft_cross {
                    ban = sc.next_ban_gen();
                }
            }
            if self.expired() {
                self.stats.rejects.deadline += 1;
                break;
            }
            let mut paths = Vec::new();
            if let Some(m) = metal.as_deref_mut() {
                let mut cells = blocks.fixed.cells.clone();
                let mut vias = blocks.fixed.vias.clone();
                if !soft {
                    cells.extend_from_slice(&blocks.movable.cells);
                    vias.extend_from_slice(&blocks.movable.vias);
                }
                let mut batch = variants(ctx, hot, starts.clone(), goals.clone(), cells, vias);
                if soft && ctx.window_soft_cross {
                    for t in &mut batch {
                        t.soft_cells = blocks.movable.cells.clone();
                        t.soft_vias = blocks.movable.vias.clone();
                        t.soft_cell_pen = METAL_SOFT_CELL_PEN;
                        t.soft_via_pen = METAL_SOFT_VIA_PEN;
                    }
                }
                self.stats.metal_batches += 1;
                let t = Instant::now();
                if let Ok(results) = m.solve_local_window_batch(ctx.board, grid, &batch, 48) {
                    paths.extend(results.into_iter().filter_map(|r| r.path));
                }
                self.stats.metal_ms += t.elapsed().as_secs_f64() * 1000.;
            }
            let mut inspected = 0;
            let mut gpu_inspected = 0;
            let mut cpu_idx = 0usize;
            let gpu_cap = if soft && ctx.window_soft_cross { 3 } else { 6 };
            let mut mid_ban: Option<(usize, usize, usize)> = None;
            let mut costs = [(55, 3), (85, 1), (55, 1), (85, 3), (120, 5), (30, 2)].into_iter();
            let mut gpu = paths.into_iter();
            while inspected < 6 && !self.expired() {
                let gpu_path = if gpu_inspected < gpu_cap {
                    gpu.next()
                } else {
                    None
                };
                let from_gpu = gpu_path.is_some();
                let path = if let Some(p) = gpu_path {
                    p
                } else {
                    let Some((vc, pl)) = costs.next() else { break };
                    if let Some((mx, my, ml)) = mid_ban.take() {
                        sc.ban_stamp[grid.cell_idx(mx, my, ml)] = 0;
                    }
                    let old = std::mem::replace(&mut sc.steiner_goals, goal_cells.clone());
                    let smd_pen = if ctx.allow_via_in_pad { 0 } else { 750 };
                    let expand_cap = if grid.pitch_nm <= 75_000 {
                        140_000
                    } else {
                        60_000
                    };
                    let opts = HardBlockedOpts {
                        enable_crosstalk_halo: true,
                        extra_starts: &extra,
                        remaining_vias: remaining_via_budget(drc, ctx.constraints, hot.net_id),
                    };
                    let result = if soft && ctx.window_soft_cross {
                        let mode = if cpu_idx % 2 == 0 {
                            SOFT_CELL_MODE
                        } else {
                            SOFT_CROSS_MODE
                        };
                        cpu_idx += 1;
                        astar_soft_blocked_exact(
                            ctx.board,
                            grid,
                            &task,
                            ctx.tap_ports,
                            sc,
                            ctx.constraints,
                            live,
                            ban,
                            vc,
                            pl,
                            0,
                            0,
                            None,
                            smd_pen,
                            Some(expand_cap),
                            opts,
                            mode,
                        )
                    } else {
                        cpu_idx += 1;
                        astar_hard_blocked_exact(
                            ctx.board,
                            grid,
                            &task,
                            ctx.tap_ports,
                            sc,
                            ctx.constraints,
                            live,
                            ban,
                            vc,
                            pl,
                            0,
                            0,
                            None,
                            smd_pen,
                            Some(expand_cap),
                            opts,
                        )
                    };
                    sc.steiner_goals = old;
                    let Some(p) = result else { break };
                    if p.len() > 2 {
                        let (x, y, l) = p[p.len() / 2];
                        let mid = grid.cell_idx(x, y, l);
                        if sc.ban_stamp[mid] != ban {
                            sc.ban_stamp[mid] = ban;
                            mid_ban = Some((x, y, l));
                        }
                    }
                    p
                };
                if !seen.insert(path.clone()) {
                    continue;
                }
                inspected += 1;
                if from_gpu {
                    gpu_inspected += 1;
                }
                let Some(task) = resolve_path_terminals(ctx.board, grid, ctx.tap_ports, hot, &path)
                    .and_then(|(a, b)| synth_task_for_pads(ctx.board, hot.net_id, a, b))
                else {
                    self.stats.rejects.no_terminal += 1;
                    continue;
                };
                let raw = ctx.window_pin_vias.then(|| path.clone());
                let path = splice_access(path, ctx.board, &task, ctx.tap_ports);
                let Some((segs, vias)) = path_to_geometry_ex(
                    ctx.board,
                    grid,
                    &task,
                    &path,
                    ctx.tap_ports,
                    Some(drc),
                    &hot.dst_pad_ids,
                    &goal_cells,
                ) else {
                    self.stats.rejects.conversion_failed += 1;
                    continue;
                };
                match self.try_candidate(drc, &protected, &segs, &vias) {
                    Candidate::Accepted => return true,
                    Candidate::Blocked if hot.kind == "open" => {
                        if let Some(raw) = raw {
                            self.audit_path(drc, &task, &raw, (&segs, &vias), from_gpu);
                        }
                        crossings.push((segs, vias));
                    }
                    Candidate::Blocked => self.stats.rejects.drc_conflict += 1,
                    Candidate::Rejected => {}
                }
            }
            if let Some((mx, my, ml)) = mid_ban.take() {
                sc.ban_stamp[grid.cell_idx(mx, my, ml)] = 0;
            }
        }
        // Rerouting a displaced net needs its own stamp, so exhaust the hot ROI first.
        for (segs, vias) in crossings {
            if self.expired() {
                break;
            }
            let crossing = super::crossing::Crossing {
                ctx,
                hot,
                protected: &protected,
                stats: self.stats,
                scratch: sc,
                best_score: self.best,
            };
            if crossing.reroute(drc, metal.as_deref_mut(), &segs, &vias) {
                return true;
            }
        }
        if seen.is_empty() {
            self.stats.rejects.no_path += 1;
        }
        false
    }
}
