use crate::geometry::merge_collinear_segments;
use grid_core::{BoardIR, NetId, RoutingGrid, SegmentIR, ViaIR};
fn snap_seg(
    r_segs: &mut Vec<SegmentIR>,
    net_id: NetId,
    layer_idx: usize,
    width_nm: i64,
    a: (i64, i64),
    b: (i64, i64),
) {
    if a != b {
        r_segs.push(SegmentIR {
            net_id,
            layer_idx,
            width_nm,
            ax_nm: a.0,
            ay_nm: a.1,
            bx_nm: b.0,
            by_nm: b.1,
        });
    }
}
pub(crate) fn bridge_geometry(
    board: &BoardIR,
    grid: &RoutingGrid,
    orig: &SegmentIR,
    path: &[(usize, usize, usize)],
) -> Option<(Vec<SegmentIR>, Vec<ViaIR>)> {
    let (first, last) = (*path.first()?, *path.last()?);
    let (gx_a, gy_a) = grid.nm_to_cell_clamped(orig.ax_nm, orig.ay_nm);
    let (gx_b, gy_b) = grid.nm_to_cell_clamped(orig.bx_nm, orig.by_nm);
    if first != (gx_a, gy_a, orig.layer_idx) || last != (gx_b, gy_b, orig.layer_idx) {
        return None;
    }
    let mut r_segs: Vec<SegmentIR> = Vec::new();
    let mut r_vias: Vec<ViaIR> = Vec::new();
    snap_seg(
        &mut r_segs,
        orig.net_id,
        orig.layer_idx,
        orig.width_nm,
        (orig.ax_nm, orig.ay_nm),
        grid.cell_to_nm(first.0, first.1),
    );
    for w in path.windows(2) {
        let (x0, y0, l0) = w[0];
        let (x1, y1, l1) = w[1];
        if l0 != l1 {
            if board.via_defs.is_empty() {
                return None;
            }
            let via_def_idx = board
                .nets
                .iter()
                .find(|n| n.id == orig.net_id)
                .map(|n| n.via_def_idx)
                .unwrap_or(0)
                .min(board.via_defs.len() - 1);
            let vd = &board.via_defs[via_def_idx];
            let (vx, vy) = grid.cell_to_nm(x0, y0);
            r_vias.push(ViaIR {
                net_id: orig.net_id,
                x_nm: vx,
                y_nm: vy,
                diameter_nm: vd.diameter_nm,
                drill_nm: vd.drill_nm,
                via_def_idx,
                top_layer: 0,
                bottom_layer: board.num_layers().saturating_sub(1),
            });
        } else if x0 != x1 || y0 != y1 {
            let (ax, ay) = grid.cell_to_nm(x0, y0);
            let (bx, by) = grid.cell_to_nm(x1, y1);
            r_segs.push(SegmentIR {
                net_id: orig.net_id,
                layer_idx: l0,
                width_nm: orig.width_nm,
                ax_nm: ax,
                ay_nm: ay,
                bx_nm: bx,
                by_nm: by,
            });
        }
    }
    snap_seg(
        &mut r_segs,
        orig.net_id,
        orig.layer_idx,
        orig.width_nm,
        grid.cell_to_nm(last.0, last.1),
        (orig.bx_nm, orig.by_nm),
    );
    Some((merge_collinear_segments(r_segs), r_vias))
}
