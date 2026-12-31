use super::{
    candidates::HotWindow,
    open_ripup::deadline_passed,
    oracle::{OracleScore, WindowOracle},
    v2::Window,
    WindowCtx, WindowOptStats,
};
use crate::{
    escape::AccessPort,
    tasks::build_pad_tap_ports,
    types::{profile_index, AStarScratch, RouteTask, TapPort},
};
use drc_check::DrcEngine;
use grid_core::{BoardIR, NetId, RoutingGrid, SegmentIR};
use router_metal::MetalBackend;
use std::{collections::HashSet, sync::Arc};

const MAX_FINE_CELLS: usize = 1_200_000;
const PAD_MARGIN_NM: i64 = 1_250_000;
const METAL_MAX_PLANE_CELLS: usize = 65_536;

fn select_fine_grid(board: &BoardIR, coarse: &RoutingGrid, hot: &HotWindow) -> Option<RoutingGrid> {
    if coarse.pitch_nm <= 60_000 || board.num_layers() == 0 {
        return None;
    }
    let (x0, y0) = coarse.cell_to_nm(hot.roi_cells.0, hot.roi_cells.1);
    let (x1, y1) = coarse.cell_to_nm(hot.roi_cells.2, hot.roi_cells.3);
    let (rx0, ry0) = (x0.min(x1), y0.min(y1));
    let (rx1, ry1) = (x0.max(x1), y0.max(y1));
    let span_x = (rx1 - rx0).max(coarse.pitch_nm);
    let span_y = (ry1 - ry0).max(coarse.pitch_nm);
    let half = (coarse.pitch_nm / 2).max(50_000);
    for pitch_nm in [half, 75_000] {
        if pitch_nm >= coarse.pitch_nm - 10_000 {
            continue;
        }
        let width = usize::try_from(span_x / pitch_nm + 2).ok()?;
        let height = usize::try_from(span_y / pitch_nm + 2).ok()?;
        if let Some(g) =
            RoutingGrid::build_roi(board, (rx0, ry0), pitch_nm, width, height, MAX_FINE_CELLS)
        {
            return Some(g);
        }
    }
    None
}

struct Relander<'a> {
    board: &'a BoardIR,
    fine: &'a RoutingGrid,
    static_drc: DrcEngine<'a>,
}

impl<'a> Relander<'a> {
    fn new(board: &'a BoardIR, fine: &'a RoutingGrid) -> Self {
        Self {
            board,
            fine,
            static_drc: DrcEngine::new(board),
        }
    }

    fn reland(
        &mut self,
        net_id: NetId,
        at: (i64, i64),
        layer: usize,
        taken: &HashSet<(usize, usize, usize)>,
        plain_cols: &HashSet<(usize, usize)>,
    ) -> Option<(usize, usize, Vec<SegmentIR>)> {
        let fine = self.fine;
        let owner = &fine.profile_pad_owner[profile_index(fine, net_id)];
        let (cx, cy) = fine.nm_to_cell_clamped(at.0, at.1);
        let mut cells = Vec::with_capacity(9);
        for y in cy.saturating_sub(1)..=(cy + 1).min(fine.height - 1) {
            for x in cx.saturating_sub(1)..=(cx + 1).min(fine.width - 1) {
                let (xn, yn) = fine.cell_to_nm(x, y);
                let (dx, dy) = (xn - at.0, yn - at.1);
                cells.push((dx * dx + dy * dy, y, x));
            }
        }
        cells.sort_unstable();
        cells.into_iter().find_map(|(d2, y, x)| {
            let own = owner[fine.cell_idx(x, y, layer)];
            if taken.contains(&(x, y, layer))
                || plain_cols.contains(&(x, y))
                || fine.is_blocked(x, y, layer)
                || (own != 0 && own != net_id)
            {
                return None;
            }
            if d2 == 0 {
                return Some((x, y, Vec::new()));
            }
            let (bx_nm, by_nm) = fine.cell_to_nm(x, y);
            let stub = SegmentIR {
                net_id,
                layer_idx: layer,
                width_nm: self.board.net(net_id).width_nm,
                ax_nm: at.0,
                ay_nm: at.1,
                bx_nm,
                by_nm,
            };
            self.static_drc
                .is_segment_legal(&stub, None)
                .then(|| (x, y, vec![stub]))
        })
    }
}

fn build_fine_tap_ports(
    board: &BoardIR,
    fine: &RoutingGrid,
    coarse_ports: &[Vec<TapPort>],
) -> Vec<Vec<TapPort>> {
    let rx0 = fine.origin_x_nm;
    let ry0 = fine.origin_y_nm;
    let rx1 = rx0 + (fine.width as i64 - 1) * fine.pitch_nm;
    let ry1 = ry0 + (fine.height as i64 - 1) * fine.pitch_nm;
    let mut relander = Relander::new(board, fine);
    let mut out = Vec::with_capacity(board.pads.len());
    for pad in &board.pads {
        if pad.x_nm < rx0 - PAD_MARGIN_NM
            || pad.x_nm > rx1 + PAD_MARGIN_NM
            || pad.y_nm < ry0 - PAD_MARGIN_NM
            || pad.y_nm > ry1 + PAD_MARGIN_NM
        {
            out.push(Vec::new());
            continue;
        }
        let mut ports = build_pad_tap_ports(board, fine, &mut relander.static_drc, pad, false);
        let plain_cols: HashSet<(usize, usize)> = ports.iter().map(|p| (p.gx, p.gy)).collect();
        let mut taken: HashSet<(usize, usize, usize)> = HashSet::new();
        for cp in coarse_ports.get(pad.id).into_iter().flatten() {
            let Some(acc) = cp.access.as_deref() else {
                continue;
            };
            let at = (acc.geom.via.x_nm, acc.geom.via.y_nm);
            if at.0 < rx0 || at.0 > rx1 || at.1 < ry0 || at.1 > ry1 || cp.layer >= fine.layers {
                continue;
            }
            let Some((gx, gy, stub)) =
                relander.reland(acc.geom.via.net_id, at, cp.layer, &taken, &plain_cols)
            else {
                continue;
            };
            taken.insert((gx, gy, cp.layer));
            let base_nm = cp.tap_dist_nm.saturating_sub(acc.stub_len_nm());
            let new_acc = AccessPort {
                geom: Arc::clone(&acc.geom),
                stub,
                assigned: acc.assigned,
            };
            ports.push(TapPort {
                gx,
                gy,
                layer: cp.layer,
                tap_dist_nm: base_nm + new_acc.stub_len_nm(),
                shape: crate::types::TapShape::Direct,
                access: Some(Arc::new(new_acc)),
            });
        }
        out.push(ports);
    }
    out
}

pub(super) struct FineRoi<'a> {
    pub ctx: WindowCtx<'a>,
    pub cache: &'a WindowOracle,
    pub hot: &'a HotWindow,
    pub stats: &'a mut WindowOptStats,
    pub best: &'a mut OracleScore,
}

impl FineRoi<'_> {
    pub fn solve(
        self,
        drc: &mut DrcEngine,
        metal: Option<&mut MetalBackend>,
        coarse_scratch: &AStarScratch,
        task: RouteTask,
    ) -> bool {
        let Self {
            ctx,
            cache,
            hot,
            stats,
            best,
        } = self;
        if !ctx.window_fine_pitch
            || hot.kind != "open"
            || deadline_passed(ctx.t0, ctx.max_elapsed_ms)
        {
            return false;
        }
        let Some(fine_grid) = select_fine_grid(ctx.board, ctx.grid, hot) else {
            return false;
        };
        let fine_ports = build_fine_tap_ports(ctx.board, &fine_grid, ctx.tap_ports);
        if deadline_passed(ctx.t0, ctx.max_elapsed_ms) {
            return false;
        }
        *stats
            .shove_diagnostics
            .entry("fine_roi_attempted".into())
            .or_default() += 1;
        let mut fine_hot = hot.clone();
        fine_hot.roi_cells = (0, 0, fine_grid.width - 1, fine_grid.height - 1);
        let mut fine_sc =
            AStarScratch::new(fine_grid.total_cells(), fine_grid.width * fine_grid.height);
        fine_sc.exact_stamps = coarse_scratch.exact_stamps;
        fine_sc.strict_boundary = coarse_scratch.strict_boundary;
        fine_sc.release_start = coarse_scratch.release_start;
        let fine_ctx = WindowCtx {
            grid: &fine_grid,
            tap_ports: &fine_ports,
            ..ctx
        };
        let metal_opt = if fine_grid.width * fine_grid.height <= METAL_MAX_PLANE_CELLS {
            metal
        } else {
            None
        };
        let ok = Window {
            ctx: fine_ctx,
            hot: &fine_hot,
            cache,
            stats,
            best,
        }
        .solve(drc, metal_opt, &mut fine_sc, task);
        if ok {
            *stats
                .shove_diagnostics
                .entry("fine_roi_accepted".into())
                .or_default() += 1;
        }
        ok
    }
}
