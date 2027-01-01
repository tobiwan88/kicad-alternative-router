use super::{mask, LocalRouteCtx, RepairPair, RoiQuery, RouteTask, ViaMask};
use grid_core::RoutingGrid;
use std::cell::OnceCell;

const MAX_GRID_CELLS: usize = 1_200_000;

#[derive(Default)]
pub(in crate::pipeline::retry) struct TargetGrids {
    pub(super) normal: OnceCell<RoutingGrid>,
    pub(super) fine: OnceCell<RoutingGrid>,
}

type GridResult = Result<RoutingGrid, (&'static str, usize)>;

fn build_grid(ctx: &LocalRouteCtx<'_>, t: &RouteTask, q: &RoiQuery<'_>) -> GridResult {
    let (dst, pitch, via_mask) = (q.dst, q.pitch, q.via_mask);
    let b = ctx.board;
    let (a, z, margin) = (&b.pads[t.src_pad_id], &b.pads[dst], 4_000_000);
    let dim = |x: i64, y: i64| {
        usize::try_from(x.abs_diff(y).checked_add(2 * margin)? / pitch as u64 + 2).ok()
    };
    let origin = (
        a.x_nm
            .min(z.x_nm)
            .checked_sub(margin as i64)
            .ok_or(("bounds", 0))?,
        a.y_nm
            .min(z.y_nm)
            .checked_sub(margin as i64)
            .ok_or(("bounds", 0))?,
    );
    let mut grid = RoutingGrid::build_roi(
        b,
        origin,
        pitch,
        dim(a.x_nm, z.x_nm).ok_or(("bounds", 0))?,
        dim(a.y_nm, z.y_nm).ok_or(("bounds", 0))?,
        MAX_GRID_CELLS,
    )
    .ok_or(("grid_limit", 0))?;
    if t.via_dia_nm > 0 {
        match via_mask {
            ViaMask::OwnPad => mask::exclude_pad_vias(b, &mut grid, t.net_id, t.via_dia_nm),
            ViaMask::SmdPad => {
                mask::exclude_smd_pad_vias(b, &mut grid, t.via_dia_nm);
                if ctx.cfg.phase6.qfn_repair {
                    mask::exclude_pad_vias(b, &mut grid, t.net_id, t.via_dia_nm);
                }
            }
            ViaMask::None => {}
        }
    }
    Ok(grid)
}

pub(super) fn get<'a>(
    ctx: &LocalRouteCtx<'_>,
    task: &RouteTask,
    q: &RoiQuery<'a>,
    local: &'a OnceCell<RoutingGrid>,
) -> Result<&'a RoutingGrid, (&'static str, usize)> {
    // Only the unchanged target uses the same pad pair and via policy across evictions.
    let slot = match (q.pair, q.pitch) {
        (Some(RepairPair::Target(Some(c))), 75_000) => &c.normal,
        (Some(RepairPair::Target(Some(c))), 50_000) => &c.fine,
        _ => local,
    };
    let mut grid = match slot.get() {
        Some(grid) if q.avoid.is_empty() => return Ok(grid),
        Some(grid) => grid.clone_clean(),
        None => build_grid(ctx, task, q)?,
    };
    // Avoidance belongs to this trial only. Live copper is stamped again by the search.
    if !q.avoid.is_empty() {
        mask::apply_avoid_zones(ctx.board, &mut grid, [task.src_pad_id, q.dst], q.avoid);
        return Ok(local.get_or_init(|| grid));
    }
    // Both pitches together retain at most one full grid's worth of cells.
    let retain = grid.total_cells() <= MAX_GRID_CELLS / 2;
    let slot = if retain { slot } else { local };
    Ok(slot.get_or_init(|| grid))
}
