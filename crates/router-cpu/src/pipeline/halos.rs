use crate::types::HaloStampScratch;
use grid_core::BoardIR;
use grid_core::CompiledConstraints;
use grid_core::NetId;
use grid_core::RoutingGrid;
use grid_core::SegmentIR;
use grid_core::ViaIR;

#[inline]
fn crosstalk_radius(grid: &RoutingGrid, width_nm: i64) -> i32 {
    (((3 * width_nm + grid.pitch_nm - 1) / grid.pitch_nm).clamp(2, 5)) as i32
}

#[inline]
fn stamp_path_directional(
    grid: &mut RoutingGrid,
    path: &[(usize, usize, usize)],
    net_id: NetId,
    width_nm: i64,
    w: u16,
    add: bool,
) {
    if w == 0 || net_id == 0 {
        return;
    }
    let radius = crosstalk_radius(grid, width_nm);
    for win in path.windows(2) {
        let (a, b) = (win[0], win[1]);
        if a.2 != b.2 {
            continue;
        }
        let dx = b.0 as i32 - a.0 as i32;
        let dy = b.1 as i32 - a.1 as i32;
        if dx == 0 && dy == 0 {
            continue;
        }
        if dx != 0 && dy != 0 {
            grid.crosstalk
                .stamp_step(a.0, a.1, a.2, true, net_id, radius, w, add);
            grid.crosstalk
                .stamp_step(a.0, a.1, a.2, false, net_id, radius, w, add);
        } else {
            grid.crosstalk
                .stamp_step(a.0, a.1, a.2, dx != 0, net_id, radius, w, add);
        }
    }
}

#[inline]
pub(crate) fn add_path_crosstalk(
    grid: &mut RoutingGrid,
    path: &[(usize, usize, usize)],
    net_id: NetId,
    width_nm: i64,
    w: u16,
) {
    stamp_path_directional(grid, path, net_id, width_nm, w, true);
}

#[inline]
pub(crate) fn remove_path_crosstalk(
    grid: &mut RoutingGrid,
    path: &[(usize, usize, usize)],
    net_id: NetId,
    width_nm: i64,
    w: u16,
) {
    stamp_path_directional(grid, path, net_id, width_nm, w, false);
}

pub(crate) fn stamp_segment_crosstalk(
    grid: &mut RoutingGrid,
    seg: &SegmentIR,
    weight: u16,
    add: bool,
) {
    if weight == 0 || seg.layer_idx >= grid.layers {
        return;
    }
    let (ax, ay) = grid.nm_to_cell_clamped(seg.ax_nm, seg.ay_nm);
    let (bx, by) = grid.nm_to_cell_clamped(seg.bx_nm, seg.by_nm);
    let steps = ax.abs_diff(bx).max(ay.abs_diff(by)).max(1);
    let mut cells: Vec<(usize, usize, usize)> = Vec::with_capacity(steps + 1);
    for k in 0..=steps {
        let x = (ax as f64 + (bx as f64 - ax as f64) * (k as f64 / steps as f64)).round() as usize;
        let y = (ay as f64 + (by as f64 - ay as f64) * (k as f64 / steps as f64)).round() as usize;
        cells.push((x.min(grid.width - 1), y.min(grid.height - 1), seg.layer_idx));
    }
    stamp_path_directional(grid, &cells, seg.net_id, seg.width_nm, weight, add);
}

pub(crate) fn segment_crosstalk_weight(
    board: &BoardIR,
    constraints: &CompiledConstraints,
    seg: &SegmentIR,
) -> u16 {
    if seg.net_id == 0 {
        return 0;
    }
    if constraints
        .diff_pairs
        .iter()
        .any(|dp| dp.pos_net == seg.net_id || dp.neg_net == seg.net_id)
    {
        return 2;
    }
    let Some(net) = board.nets.get((seg.net_id - 1) as usize) else {
        return 1;
    };
    if matches!(grid_core::net_tag(&net.name), "clock" | "diff_pair") {
        return 2;
    }
    let upper = net.name.to_ascii_uppercase();
    if [
        "SW", "BUCK", "BOOST", "MOSI", "MISO", "SCK", "USB", "PWM", "TX", "RX",
    ]
    .iter()
    .any(|k| upper.contains(k))
    {
        return 2;
    }
    1
}

pub(crate) fn stamp_segs_crosstalk(
    grid: &mut RoutingGrid,
    board: &BoardIR,
    constraints: &CompiledConstraints,
    segs: &[SegmentIR],
    add: bool,
) {
    for seg in segs {
        let w = segment_crosstalk_weight(board, constraints, seg);
        stamp_segment_crosstalk(grid, seg, w, add);
    }
}

pub(crate) fn stamp_drc_segs_crosstalk(
    grid: &mut RoutingGrid,
    board: &BoardIR,
    constraints: &CompiledConstraints,
    drc: &drc_check::DrcEngine,
    seg_ids: &[usize],
    add: bool,
) {
    let segs: Vec<SegmentIR> = seg_ids
        .iter()
        .filter_map(|&sid| drc.segs.get(sid).and_then(|o| o.clone()))
        .collect();
    stamp_segs_crosstalk(grid, board, constraints, &segs, add);
}

#[inline]
pub(crate) fn path_is_overused_halo(
    grid: &RoutingGrid,
    halo: &mut HaloStampScratch,
    pi: usize,
    path: &[(usize, usize, usize)],
    is_plane_drop: bool,
) -> bool {
    if path.is_empty() {
        return false;
    }
    let gen = halo.next_gen();
    let wire_stamp: &[(i32, i32)] = match grid.profile_wire_halo_stamps.get(pi) {
        Some(v) => v.as_slice(),
        None => &[],
    };
    let via_stamp: &[(i32, i32)] = match grid.profile_via_halo_stamps.get(pi) {
        Some(v) => v.as_slice(),
        None => &[],
    };
    let last_idx = path.len() - 1;
    let mut prev_layer: Option<usize> = None;
    for (i, &(x, y, l)) in path.iter().enumerate() {
        let is_term_plane = is_plane_drop && i == last_idx;
        if let Some(pl) = prev_layer {
            if pl != l {
                for &(dx, dy) in via_stamp {
                    let nx = x as i32 + dx;
                    let ny = y as i32 + dy;
                    if nx < 0 || ny < 0 || nx >= grid.width as i32 || ny >= grid.height as i32 {
                        continue;
                    }
                    let (nxu, nyu) = (nx as usize, ny as usize);
                    let c = grid.col_idx(nxu, nyu);
                    if halo.via_seen[c] != gen {
                        halo.via_seen[c] = gen;
                        if grid.via_occ_count[c] > 1 {
                            return true;
                        }
                        if !is_term_plane {
                            for ll in 0..grid.layers {
                                let idx = grid.cell_idx(nxu, nyu, ll);
                                if halo.wire_seen[idx] != gen {
                                    halo.wire_seen[idx] = gen;
                                    if grid.occ_count[idx] > 1 {
                                        return true;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        if !is_term_plane {
            for &(dx, dy) in wire_stamp {
                let nx = x as i32 + dx;
                let ny = y as i32 + dy;
                if nx < 0 || ny < 0 || nx >= grid.width as i32 || ny >= grid.height as i32 {
                    continue;
                }
                let idx = grid.cell_idx(nx as usize, ny as usize, l);
                if halo.wire_seen[idx] != gen {
                    halo.wire_seen[idx] = gen;
                    if grid.occ_count[idx] > 1 {
                        return true;
                    }
                }
            }
        }
        prev_layer = Some(l);
    }
    false
}

#[inline]
pub(crate) fn apply_path_occ_halo(
    grid: &mut RoutingGrid,
    halo: &mut HaloStampScratch,
    pi: usize,
    path: &[(usize, usize, usize)],
    add: bool,
) {
    let gen = halo.next_gen();
    // Clone stamp offsets (small) so we can mutate grid fields freely.
    let wire_stamp: Vec<(i32, i32)> = grid
        .profile_wire_halo_stamps
        .get(pi)
        .cloned()
        .unwrap_or_default();
    let via_stamp: Vec<(i32, i32)> = grid
        .profile_via_halo_stamps
        .get(pi)
        .cloned()
        .unwrap_or_default();
    let bump = |v: u16| -> u16 {
        if add {
            v.saturating_add(1)
        } else {
            v.saturating_sub(1)
        }
    };
    let mut prev_layer: Option<usize> = None;
    for &(x, y, l) in path {
        if let Some(pl) = prev_layer {
            if pl != l {
                for &(dx, dy) in &via_stamp {
                    let nx = x as i32 + dx;
                    let ny = y as i32 + dy;
                    if nx < 0 || ny < 0 || nx >= grid.width as i32 || ny >= grid.height as i32 {
                        continue;
                    }
                    let (nxu, nyu) = (nx as usize, ny as usize);
                    let c = grid.col_idx(nxu, nyu);
                    if halo.via_seen[c] != gen {
                        halo.via_seen[c] = gen;
                        grid.via_occ_count[c] = bump(grid.via_occ_count[c]);
                        for ll in 0..grid.layers {
                            let idx = grid.cell_idx(nxu, nyu, ll);
                            if halo.wire_seen[idx] != gen {
                                halo.wire_seen[idx] = gen;
                                grid.occ_count[idx] = bump(grid.occ_count[idx]);
                            }
                        }
                    }
                }
            }
        }
        for &(dx, dy) in &wire_stamp {
            let nx = x as i32 + dx;
            let ny = y as i32 + dy;
            if nx < 0 || ny < 0 || nx >= grid.width as i32 || ny >= grid.height as i32 {
                continue;
            }
            let idx = grid.cell_idx(nx as usize, ny as usize, l);
            if halo.wire_seen[idx] != gen {
                halo.wire_seen[idx] = gen;
                grid.occ_count[idx] = bump(grid.occ_count[idx]);
            }
        }
        prev_layer = Some(l);
    }
}

#[inline]
pub(crate) fn add_path_occ_halo(
    grid: &mut RoutingGrid,
    halo: &mut HaloStampScratch,
    pi: usize,
    path: &[(usize, usize, usize)],
) {
    apply_path_occ_halo(grid, halo, pi, path, true);
}

#[inline]
pub(crate) fn remove_path_occ_halo(
    grid: &mut RoutingGrid,
    halo: &mut HaloStampScratch,
    pi: usize,
    path: &[(usize, usize, usize)],
) {
    apply_path_occ_halo(grid, halo, pi, path, false);
}

/// Stamp one committed segment's clearance halo into grid occupancy (Phase A.5).
pub(crate) fn stamp_segment_halo(
    grid: &mut RoutingGrid,
    halo: &mut HaloStampScratch,
    pi: usize,
    s: &SegmentIR,
) {
    let gen = halo.next_gen();
    let wire_stamp: Vec<(i32, i32)> = grid
        .profile_wire_halo_stamps
        .get(pi)
        .cloned()
        .unwrap_or_default();
    let (ax, ay) = grid.nm_to_cell_clamped(s.ax_nm, s.ay_nm);
    let (bx, by) = grid.nm_to_cell_clamped(s.bx_nm, s.by_nm);
    let steps = ax.abs_diff(bx).max(ay.abs_diff(by)).max(1);
    for k in 0..=steps {
        let x = (ax as f64 + (bx as f64 - ax as f64) * (k as f64 / steps as f64)).round() as usize;
        let y = (ay as f64 + (by as f64 - ay as f64) * (k as f64 / steps as f64)).round() as usize;
        let (x, y) = (x.min(grid.width - 1), y.min(grid.height - 1));
        for &(dx, dy) in &wire_stamp {
            let nx = x as i32 + dx;
            let ny = y as i32 + dy;
            if nx < 0 || ny < 0 || nx >= grid.width as i32 || ny >= grid.height as i32 {
                continue;
            }
            let idx = grid.cell_idx(nx as usize, ny as usize, s.layer_idx);
            if halo.wire_seen[idx] != gen {
                halo.wire_seen[idx] = gen;
                grid.occ_count[idx] = grid.occ_count[idx].saturating_add(1);
            }
        }
    }
}

/// Stamp one committed via's clearance halo into grid occupancy (Phase A.5).
pub(crate) fn stamp_via_halo(
    grid: &mut RoutingGrid,
    halo: &mut HaloStampScratch,
    pi: usize,
    v: &ViaIR,
) {
    let gen = halo.next_gen();
    let via_stamp: Vec<(i32, i32)> = grid
        .profile_via_halo_stamps
        .get(pi)
        .cloned()
        .unwrap_or_default();
    let (x, y) = grid.nm_to_cell_clamped(v.x_nm, v.y_nm);
    for &(dx, dy) in &via_stamp {
        let nx = x as i32 + dx;
        let ny = y as i32 + dy;
        if nx < 0 || ny < 0 || nx >= grid.width as i32 || ny >= grid.height as i32 {
            continue;
        }
        let (nxu, nyu) = (nx as usize, ny as usize);
        let c = grid.col_idx(nxu, nyu);
        if halo.via_seen[c] != gen {
            halo.via_seen[c] = gen;
            grid.via_occ_count[c] = grid.via_occ_count[c].saturating_add(1);
            for ll in 0..grid.layers {
                let idx = grid.cell_idx(nxu, nyu, ll);
                if halo.wire_seen[idx] != gen {
                    halo.wire_seen[idx] = gen;
                    grid.occ_count[idx] = grid.occ_count[idx].saturating_add(1);
                }
            }
        }
    }
}

pub(crate) fn update_history(grid: &mut RoutingGrid) {
    for i in 0..grid.occ_count.len() {
        let occ = grid.occ_count[i];
        if occ > 1 {
            grid.hist_cost[i] = grid.hist_cost[i]
                .saturating_add(((occ - 1) as u32) * 40)
                .min(50_000);
        }
    }
    for i in 0..grid.via_occ_count.len() {
        let occ = grid.via_occ_count[i];
        if occ > 1 {
            grid.via_hist_cost[i] = grid.via_hist_cost[i]
                .saturating_add(((occ - 1) as u32) * 90)
                .min(50_000);
        }
    }
}
