use crate::geometry::connectivity::net_pad_components;
use drc_check::DrcEngine;
use grid_core::geom::{dist_pt_seg, dist_seg_seg, point_in_polygon};
use grid_core::{BoardIR, NetId, PadIR, RoutingGrid};
use policy_api::{WindowFeature, WindowRankRequest, WindowRanker};
use std::collections::HashMap;
#[derive(Debug, Clone)]
pub struct FocusWindow {
    pub kind: String,
    pub net_id: NetId,
    pub bbox_nm: (i64, i64, i64, i64),
}
#[derive(Debug, Clone)]
pub(crate) struct HotWindow {
    pub window_id: usize,
    pub kind: String,
    pub net_id: NetId,
    pub src_pad_ids: Vec<usize>,
    pub dst_pad_ids: Vec<usize>,
    pub roi_cells: (usize, usize, usize, usize),
    pub feature: WindowFeature,
}
fn roi_from_bbox(
    g: &RoutingGrid,
    b: (i64, i64, i64, i64),
    ex: i64,
) -> (usize, usize, usize, usize) {
    let cx = |v: i64| (((v - g.origin_x_nm) / g.pitch_nm).clamp(0, g.width as i64 - 1)) as usize;
    let cy = |v: i64| (((v - g.origin_y_nm) / g.pitch_nm).clamp(0, g.height as i64 - 1)) as usize;
    (cx(b.0 - ex), cy(b.1 - ex), cx(b.2 + ex), cy(b.3 + ex))
}
#[allow(clippy::too_many_arguments)]
fn mk(
    id: usize,
    kind: &str,
    net: NetId,
    src: Vec<usize>,
    dst: Vec<usize>,
    roi: (usize, usize, usize, usize),
    open: usize,
    thermal: usize,
    plane_nm: f64,
) -> HotWindow {
    HotWindow {
        feature: WindowFeature {
            window_id: id,
            kind: kind.to_string(),
            open_count: open,
            thermal_risk: thermal,
            plane_cut_mm: plane_nm / 1_000_000.0,
            crosstalk_3w_mm: 0.0,
            cell_count: (roi.2 - roi.0 + 1) * (roi.3 - roi.1 + 1),
            priority_hint: 0.0,
        },
        window_id: id,
        kind: kind.to_string(),
        net_id: net,
        src_pad_ids: src,
        dst_pad_ids: dst,
        roi_cells: roi,
    }
}
fn pad_bbox(board: &BoardIR, ids: &[usize]) -> (i64, i64, i64, i64) {
    let (mut x0, mut y0, mut x1, mut y1) = (i64::MAX, i64::MAX, i64::MIN, i64::MIN);
    for &i in ids {
        if let Some(p) = board.pads.get(i) {
            x0 = x0.min(p.x_nm);
            y0 = y0.min(p.y_nm);
            x1 = x1.max(p.x_nm);
            y1 = y1.max(p.y_nm);
        }
    }
    if x0 == i64::MAX {
        board.bbox_nm
    } else {
        (x0, y0, x1, y1)
    }
}
fn split_pads(board: &BoardIR, nid: NetId) -> (Vec<usize>, Vec<usize>) {
    let pads: Vec<usize> = board
        .nets
        .iter()
        .find(|n| n.id == nid)
        .map(|n| n.pad_ids.clone())
        .unwrap_or_default();
    let n = 1.min(pads.len());
    (pads[..n].to_vec(), pads[n..].to_vec())
}
fn min_clear_spokes(board: &BoardIR, drc: &DrcEngine, pad: &PadIR) -> Option<usize> {
    if pad.net_id == 0 {
        return None;
    }
    let n_layers = board.num_layers();
    let inner_pour_covers = pad.is_through_hole
        && board.planes.iter().any(|p| {
            p.is_inner
                && p.net_id == pad.net_id
                && p.layer_idx > 0
                && p.layer_idx + 1 < n_layers
                && point_in_polygon(pad.x_nm, pad.y_nm, &p.polygon_nm)
        });
    if !board.outer_pour_covers_pad(pad) && !inner_pour_covers {
        return None;
    }
    let clr = board.pair_clearance_nm(pad.net_id, pad.net_id).max(150_000);
    let dirs = [
        (pad.x_nm + pad.hx_nm + 450_000, pad.y_nm),
        (pad.x_nm - pad.hx_nm - 450_000, pad.y_nm),
        (pad.x_nm, pad.y_nm + pad.hy_nm + 450_000),
        (pad.x_nm, pad.y_nm - pad.hy_nm - 450_000),
    ];
    let mut layers: Vec<usize> = vec![0, n_layers.saturating_sub(1)];
    if inner_pour_covers {
        layers.extend(1..n_layers.saturating_sub(1));
    }
    let mut worst: Option<usize> = None;
    'layers: for l in layers {
        if l >= n_layers {
            continue;
        }
        let is_inner_layer = l > 0 && l + 1 < n_layers;
        if !is_inner_layer && (pad.layer_mask & (1u64 << l)) == 0 {
            continue;
        }
        if is_inner_layer && !pad.is_through_hole {
            continue;
        }
        let has_pour = board.planes.iter().any(|p| {
            p.is_inner == is_inner_layer
                && p.layer_idx == l
                && p.net_id == pad.net_id
                && point_in_polygon(pad.x_nm, pad.y_nm, &p.polygon_nm)
        });
        if !has_pour {
            continue 'layers;
        }
        let clear = dirs
            .iter()
            .filter(|&&(ex, ey)| {
                let sb = drc.segs.iter().flatten().any(|s| {
                    s.layer_idx == l
                        && s.net_id != pad.net_id
                        && seg_blocks_spoke(s, pad, ex, ey, clr)
                }) || drc.vias.iter().flatten().any(|v| {
                    v.net_id != pad.net_id
                        && v.top_layer.min(v.bottom_layer) <= l
                        && l <= v.top_layer.max(v.bottom_layer)
                        && dist_pt_seg(v.x_nm, v.y_nm, pad.x_nm, pad.y_nm, ex, ey)
                            < (v.diameter_nm / 2 + clr) as f64
                });
                !sb
            })
            .count();
        worst = Some(worst.map_or(clear, |w: usize| w.min(clear)));
    }
    worst
}

fn seg_blocks_spoke(s: &grid_core::SegmentIR, pad: &PadIR, ex: i64, ey: i64, clr: i64) -> bool {
    dist_seg_seg(
        pad.x_nm, pad.y_nm, ex, ey, s.ax_nm, s.ay_nm, s.bx_nm, s.by_nm,
    ) < (s.width_nm / 2 + clr) as f64
}
pub(crate) fn discover_hot_windows(
    board: &BoardIR,
    grid: &RoutingGrid,
    drc: &DrcEngine,
    focus_windows: &[FocusWindow],
    ranker: &dyn WindowRanker,
) -> Vec<HotWindow> {
    let mut out: Vec<HotWindow> = Vec::new();
    let mut id = 0usize;
    for net in &board.nets {
        let comps = net_pad_components(board, drc, net.id);
        if comps.len() < 2 {
            continue;
        }
        // Closest distinct component pair (tight ROI around just that pair).
        let mut best: Option<(f64, usize, usize, usize, usize)> = None;
        for ci in 0..comps.len() {
            for cj in ci + 1..comps.len() {
                for &pa in &comps[ci] {
                    for &pb in &comps[cj] {
                        let (Some(a), Some(b)) = (board.pads.get(pa), board.pads.get(pb)) else {
                            continue;
                        };
                        let d = ((b.x_nm - a.x_nm) as f64).hypot((b.y_nm - a.y_nm) as f64);
                        if best.is_none_or(|(bd, ..)| d < bd) {
                            best = Some((d, ci, cj, pa, pb));
                        }
                    }
                }
            }
        }
        let Some((_, ci, cj, pa, pb)) = best else {
            continue;
        };
        let (a, b) = (&board.pads[pa], &board.pads[pb]);
        let tight = (
            a.x_nm.min(b.x_nm),
            a.y_nm.min(b.y_nm),
            a.x_nm.max(b.x_nm),
            a.y_nm.max(b.y_nm),
        );
        let roi = roi_from_bbox(grid, tight, 3_500_000);
        let rx = (
            tight.0 - 3_500_000,
            tight.1 - 3_500_000,
            tight.2 + 3_500_000,
            tight.3 + 3_500_000,
        );
        let in_roi = |pid: usize| {
            board.pads.get(pid).is_some_and(|p| {
                p.x_nm >= rx.0 && p.x_nm <= rx.2 && p.y_nm >= rx.1 && p.y_nm <= rx.3
            })
        };
        let mut src = vec![pa];
        src.extend(comps[ci].iter().copied().filter(|&p| p != pa && in_roi(p)));
        src.truncate(16);
        let mut dst = vec![pb];
        dst.extend(comps[cj].iter().copied().filter(|&p| p != pb && in_roi(p)));
        dst.truncate(16);
        out.push(mk(
            id,
            "open",
            net.id,
            src,
            dst,
            roi,
            comps.len() - 1,
            0,
            0.0,
        ));
        id += 1;
    }
    for (pi, pad) in board.pads.iter().enumerate() {
        let Some(clear) = min_clear_spokes(board, drc, pad) else {
            continue;
        };
        if clear >= 2 {
            continue;
        }
        let roi = roi_from_bbox(grid, (pad.x_nm, pad.y_nm, pad.x_nm, pad.y_nm), 2_500_000);
        out.push(mk(
            id,
            "starved_thermal",
            pad.net_id,
            vec![pi],
            Vec::new(),
            roi,
            0,
            (2 - clear) * 3,
            0.0,
        ));
        id += 1;
    }
    // Top foreign cut per inner plane.
    type Cut = (f64, (i64, i64, i64, i64));
    let mut cuts: HashMap<(usize, NetId), Cut> = HashMap::new();
    for (pli, p) in board.planes.iter().enumerate() {
        if !p.is_inner {
            continue;
        }
        for s in drc.segs.iter().flatten() {
            if s.layer_idx != p.layer_idx || s.net_id == p.net_id {
                continue;
            }
            let (mx, my) = ((s.ax_nm + s.bx_nm) / 2, (s.ay_nm + s.by_nm) / 2);
            if !(mx >= p.bbox_nm.0 && mx <= p.bbox_nm.2 && my >= p.bbox_nm.1 && my <= p.bbox_nm.3)
                || !point_in_polygon(mx, my, &p.polygon_nm)
            {
                continue;
            }
            let len = ((s.bx_nm - s.ax_nm) as f64).hypot((s.by_nm - s.ay_nm) as f64);
            let sb = (
                s.ax_nm.min(s.bx_nm),
                s.ay_nm.min(s.by_nm),
                s.ax_nm.max(s.bx_nm),
                s.ay_nm.max(s.by_nm),
            );
            let e = cuts.entry((pli, s.net_id)).or_insert((0.0, sb));
            e.0 += len;
            e.1 = (
                e.1 .0.min(sb.0),
                e.1 .1.min(sb.1),
                e.1 .2.max(sb.2),
                e.1 .3.max(sb.3),
            );
        }
    }
    let mut per_plane: HashMap<usize, (NetId, Cut)> = HashMap::new();
    for ((pli, nid), cut) in cuts {
        let e = per_plane.entry(pli).or_insert((nid, (0.0, cut.1)));
        if cut.0 > e.1 .0 {
            *e = (nid, cut);
        }
    }
    let mut plane_list: Vec<_> = per_plane.into_iter().collect();
    plane_list.sort_by_key(|&(pli, _)| pli);
    for (_, (nid, (len, bb))) in plane_list {
        let roi = roi_from_bbox(grid, bb, 3_500_000);
        let (src, dst) = split_pads(board, nid);
        let dst1 = dst.into_iter().take(1).collect();
        out.push(mk(id, "plane_cut", nid, src, dst1, roi, 0, 0, len));
        id += 1;
    }
    for fw in focus_windows {
        let roi = roi_from_bbox(grid, fw.bbox_nm, 500_000);
        let (src, dst) = split_pads(board, fw.net_id);
        out.push(mk(id, &fw.kind, fw.net_id, src, dst, roi, 0, 0, 0.0));
        id += 1;
    }
    if out.len() > 1 {
        let req = WindowRankRequest {
            schema_version: policy_api::POLICY_SCHEMA_VERSION.to_string(),
            board_name: board.name.clone(),
            windows: out.iter().map(|w| w.feature.clone()).collect(),
        };
        let resp = ranker.rank(&req);
        if resp.ordered_window_ids.len() == out.len() {
            let ids = resp.ordered_window_ids;
            out.sort_by_cached_key(|w| {
                ids.iter()
                    .position(|v| *v == w.window_id)
                    .unwrap_or(usize::MAX)
            });
        }
    }
    out
}
