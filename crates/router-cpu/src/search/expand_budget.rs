use crate::types::GridPath;
use grid_core::RoutingGrid;

/// Why a search returned no path.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum SearchFail {
    /// The expansion cap ended the search with cells still open.
    CapHit,
    /// Every reachable cell was expanded, or an endpoint has no usable cell.
    NoPath,
}

pub(crate) type SearchResult = Result<GridPath, SearchFail>;

/// Cap from board size and search window alone.
pub(super) fn window_cap(n_pads: usize, roi_cells: usize, is_plane_drop: bool) -> usize {
    let (pad_cap, plane_cap) = if n_pads >= 1_800 {
        (220_000, 60_000)
    } else if n_pads >= 1_000 {
        (300_000, 80_000)
    } else {
        (420_000, 120_000)
    };
    if is_plane_drop {
        (roi_cells / 2).clamp(30_000, plane_cap)
    } else {
        (roi_cells * 2).clamp(180_000, pad_cap)
    }
}

/// Raises `base` with route length, up to a share of the grid. Hard searches get
/// less because an unroutable task burns its whole cap on every retry.
pub(super) fn scaled_cap(
    base: usize,
    route_cells: usize,
    total_cells: usize,
    is_soft: bool,
) -> usize {
    let (per_cell, grid_share) = if is_soft { (1_500, 2) } else { (1_000, 4) };
    let scaled = route_cells.saturating_mul(per_cell);
    base.max(scaled.min(total_cells / grid_share))
}

pub(super) fn manhattan_cells(
    grid: &RoutingGrid,
    from_nm: (i64, i64),
    to: (usize, usize),
) -> usize {
    let (x, y) = grid.nm_to_cell_clamped(from_nm.0, from_nm.1);
    x.abs_diff(to.0) + y.abs_diff(to.1)
}

#[cfg(test)]
mod tests {
    use super::*;

    const JETSON_CELLS: usize = 1_890_000;

    #[test]
    fn long_routes_get_more_expansions_than_short_ones() {
        let base = window_cap(2_000, JETSON_CELLS, false);
        assert_eq!(base, 220_000);
        let soft = |cells| scaled_cap(base, cells, JETSON_CELLS, true);
        assert_eq!(soft(40), base);
        assert_eq!(soft(260), 390_000);
        assert_eq!(soft(740), JETSON_CELLS / 2);
        assert_eq!(soft(usize::MAX), JETSON_CELLS / 2);
        assert_eq!(scaled_cap(base, 260, JETSON_CELLS, false), 260_000);
        assert_eq!(scaled_cap(base, 740, JETSON_CELLS, false), JETSON_CELLS / 4);
    }

    #[test]
    fn scaling_never_lowers_the_window_cap() {
        let plane = window_cap(2_000, JETSON_CELLS, true);
        assert_eq!(plane, 60_000);
        assert_eq!(scaled_cap(plane, 0, JETSON_CELLS, true), plane);
        assert_eq!(scaled_cap(420_000, 500, 12_800, true), 420_000);
    }
}
