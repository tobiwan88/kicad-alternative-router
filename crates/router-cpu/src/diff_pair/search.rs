use super::*;
#[derive(Copy, Clone, Eq, PartialEq)]
struct Entry {
    f: u32,
    g: u32,
    idx: usize,
    dir: u8,
}

impl Ord for Entry {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f
            .cmp(&self.f)
            .then_with(|| other.g.cmp(&self.g))
            .then_with(|| self.idx.cmp(&other.idx))
    }
}

impl PartialOrd for Entry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

const DIRS_8: [(i32, i32, u32); 8] = [
    (1, 0, 10),
    (-1, 0, 10),
    (0, 1, 10),
    (0, -1, 10),
    (1, 1, 14),
    (1, -1, 14),
    (-1, 1, 14),
    (-1, -1, 14),
];

#[inline]
fn octile(x: usize, y: usize, tx: usize, ty: usize) -> u32 {
    let dx = x.abs_diff(tx) as u32;
    let dy = y.abs_diff(ty) as u32;
    let (mn, mx) = if dx < dy { (dx, dy) } else { (dy, dx) };
    mn * 14 + (mx - mn) * 10
}

pub(super) struct Search<'a> {
    pub board: &'a BoardIR,
    pub grid: &'a RoutingGrid,
    pub dp: &'a CompiledDiffPair,
    pub constraints: &'a CompiledConstraints,
    pub pair_occ: &'a HashSet<(usize, usize, usize)>,
    pub via_cost: u32,
}
pub(super) fn astar_centerline(
    search: Search<'_>,
    start_nm: (i64, i64),
    goal_nm: (i64, i64),
    start_layer_mask: u64,
    goal_layer_mask: u64,
    banned: &HashSet<(usize, usize, usize)>,
) -> Option<Vec<(usize, usize, usize)>> {
    let Search {
        board,
        grid,
        dp,
        constraints,
        pair_occ,
        via_cost,
    } = search;
    let (sx, sy) = grid.nm_to_cell_clamped(start_nm.0, start_nm.1);
    let (tx, ty) = grid.nm_to_cell_clamped(goal_nm.0, goal_nm.1);
    let w = grid.width;
    let h = grid.height;
    let plane_sz = w * h;
    let total = grid.total_cells();

    let mut g_score = vec![u32::MAX; total];
    let mut parent = vec![u32::MAX; total];
    let mut closed = vec![false; total];
    let mut heap = BinaryHeap::with_capacity(2048);

    // `dp.allowed_layer_mask` forbids mid-span routing on other layers, but a
    // stripline pair must still *start* on its (outer) pad layer and escape via
    // a boundary via at the exact start/goal cell onto an allowed layer.
    let dp_allowed_mask = if dp.allowed_layer_mask == 0 {
        u64::MAX
    } else {
        dp.allowed_layer_mask
    };
    let dp_layer_allowed = |l: usize| (dp_allowed_mask & (1u64 << l)) != 0;
    let endpoint_layer_at = |l: usize, x: usize, y: usize| -> bool {
        ((start_layer_mask & (1u64 << l)) != 0 && x == sx && y == sy)
            || ((goal_layer_mask & (1u64 << l)) != 0 && x == tx && y == ty)
    };

    for l in 0..grid.layers {
        if (start_layer_mask & (1u64 << l)) == 0 {
            continue;
        }
        // Endpoint (pad-layer) seeds are exempt from the dp/net allowed-layer
        // restriction: they exist only so the search can via onto an allowed
        // layer at the start cell (see via-transition guard below).
        if !endpoint_layer_at(l, sx, sy)
            && (!constraints.is_layer_allowed(dp.pos_net, l)
                || !constraints.is_layer_allowed(dp.neg_net, l))
        {
            continue;
        }
        let idx = grid.cell_idx(sx, sy, l);
        g_score[idx] = 0;
        heap.push(Entry {
            f: octile(sx, sy, tx, ty),
            g: 0,
            idx,
            dir: 255,
        });
    }
    if heap.is_empty() {
        return None;
    }

    let mut expanded = 0usize;
    let pi_p = grid.net_to_profile[(dp.pos_net as usize - 1).min(grid.net_to_profile.len() - 1)];
    let pi_n = grid.net_to_profile[(dp.neg_net as usize - 1).min(grid.net_to_profile.len() - 1)];
    let pad_owner_p = &grid.profile_pad_owner[pi_p];
    let pad_owner_n = &grid.profile_pad_owner[pi_n];

    let cell_ok = |x: usize, y: usize, l: usize| -> bool {
        let extra_cells = ((dp.width_nm + dp.gap_for_layer(l) / 2 + grid.pitch_nm - 1)
            / grid.pitch_nm)
            .max(1) as usize;
        if grid.is_blocked(x, y, l) || banned.contains(&(x, y, l)) || pair_occ.contains(&(x, y, l))
        {
            return false;
        }
        let dist_start = x.abs_diff(sx).max(y.abs_diff(sy));
        let dist_goal = x.abs_diff(tx).max(y.abs_diff(ty));
        if dist_start <= extra_cells + 3 || dist_goal <= extra_cells + 3 {
            // Endpoint cells exempt only this pair's own pads from the bundle
            // radius check; foreign pads (or blocked-for-all cells) still fail.
            let idx = grid.cell_idx(x, y, l);
            let po_p = pad_owner_p[idx];
            let po_n = pad_owner_n[idx];
            if (po_p != 0 && po_p != dp.pos_net && po_p != dp.neg_net)
                || (po_n != 0 && po_n != dp.pos_net && po_n != dp.neg_net)
            {
                return false;
            }
            return true;
        }
        let idx = grid.cell_idx(x, y, l);
        let po_p = pad_owner_p[idx];
        let po_n = pad_owner_n[idx];
        if (po_p != 0 && po_p != dp.pos_net && po_p != dp.neg_net)
            || (po_n != 0 && po_n != dp.pos_net && po_n != dp.neg_net)
        {
            return false;
        }
        // Check full bundle-half radius around centerline so wider pairs avoid congested corridors.
        let r = extra_cells.min(3) as i32;
        for oy in -r..=r {
            for ox in -r..=r {
                if ox == 0 && oy == 0 {
                    continue;
                }
                let nx = x as i32 + ox;
                let ny = y as i32 + oy;
                if nx < 0 || ny < 0 || nx >= w as i32 || ny >= h as i32 {
                    return false;
                }
                let (nxu, nyu) = (nx as usize, ny as usize);
                if grid.is_blocked(nxu, nyu, l) || pair_occ.contains(&(nxu, nyu, l)) {
                    return false;
                }
                let nidx = grid.cell_idx(nxu, nyu, l);
                let p2 = pad_owner_p[nidx];
                let n2 = pad_owner_n[nidx];
                if (p2 != 0 && p2 != dp.pos_net && p2 != dp.neg_net)
                    || (n2 != 0 && n2 != dp.pos_net && n2 != dp.neg_net)
                {
                    return false;
                }
            }
        }
        true
    };

    while let Some(cur) = heap.pop() {
        if closed[cur.idx] {
            continue;
        }
        closed[cur.idx] = true;
        expanded += 1;
        if expanded > 120_000 {
            return None;
        }
        let l = cur.idx / plane_sz;
        let rem = cur.idx % plane_sz;
        let y = rem / w;
        let x = rem % w;

        if x == tx && y == ty && (goal_layer_mask & (1u64 << l)) != 0 {
            let mut rev = Vec::new();
            let mut ci = cur.idx;
            while ci != u32::MAX as usize {
                let cl = ci / plane_sz;
                let crem = ci % plane_sz;
                rev.push((crem % w, crem / w, cl));
                let p = parent[ci];
                if p == u32::MAX {
                    break;
                }
                ci = p as usize;
            }
            rev.reverse();
            return Some(rev);
        }

        // Mid-span routing on a layer outside `dp.allowed_layer_mask` is
        // forbidden: endpoint (pad) layers may only be entered/left by a via
        // at the exact start/goal cell, never trodden in-plane. Break out on
        // the first step, leaving the via expansion below unaffected.
        for (dir_i, &(dx, dy, base_step)) in DIRS_8.iter().enumerate() {
            if !dp_layer_allowed(l) {
                break;
            }
            let nx = x as i32 + dx;
            let ny = y as i32 + dy;
            if nx < 0 || ny < 0 || nx >= w as i32 || ny >= h as i32 {
                continue;
            }
            let (nxu, nyu) = (nx as usize, ny as usize);
            let nidx = grid.cell_idx(nxu, nyu, l);
            if closed[nidx] {
                continue;
            }
            if !cell_ok(nxu, nyu, l) {
                continue;
            }
            let mut step = base_step;
            if cur.dir != 255 && cur.dir != dir_i as u8 {
                step += 3;
            }
            if (dp.preferred_layer_mask & (1u64 << l)) == 0 {
                step += 28;
            }
            let p_owner = grid.plane_net[nidx];
            if p_owner != 0
                && p_owner != dp.pos_net
                && p_owner != dp.neg_net
                && board.layers[l].is_power_plane
            {
                step += base_step * constraints.layer_foreign_mult[l].max(6);
            }
            let ng = cur.g.saturating_add(step);
            if ng < g_score[nidx] {
                g_score[nidx] = ng;
                parent[nidx] = cur.idx as u32;
                heap.push(Entry {
                    f: ng.saturating_add(octile(nxu, nyu, tx, ty)),
                    g: ng,
                    idx: nidx,
                    dir: dir_i as u8,
                });
            }
        }

        // Strongly penalize vias to keep diff-pairs on preferred layers.
        if !grid.is_via_blocked(x, y) {
            let v_step = via_cost.saturating_mul(3);
            for nl in 0..grid.layers {
                if nl == l {
                    continue;
                }
                // Entering a non-allowed (pad) layer is only the boundary-via
                // escape/return at the exact start/goal cell; entering an
                // allowed layer from the pad layer there is the stripline
                // transition. Mid-span vias onto disallowed layers are barred.
                let at_endpoint = endpoint_layer_at(nl, x, y);
                if !dp_layer_allowed(nl) && !at_endpoint {
                    continue;
                }
                if !at_endpoint
                    && (!constraints.is_layer_allowed(dp.pos_net, nl)
                        || !constraints.is_layer_allowed(dp.neg_net, nl))
                {
                    continue;
                }
                let nidx = grid.cell_idx(x, y, nl);
                if closed[nidx] || !cell_ok(x, y, nl) {
                    continue;
                }
                let ng = cur.g.saturating_add(v_step);
                if ng < g_score[nidx] {
                    g_score[nidx] = ng;
                    parent[nidx] = cur.idx as u32;
                    heap.push(Entry {
                        f: ng.saturating_add(octile(x, y, tx, ty)),
                        g: ng,
                        idx: nidx,
                        dir: 255,
                    });
                }
            }
        }
    }
    None
}
