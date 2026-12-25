#include <metal_stdlib>
using namespace metal;

constant uint COST_MAX = 0xFFFFFFFFu;

inline uint sat_add(uint a, uint b) {
    if (a == COST_MAX || b == COST_MAX) return COST_MAX;
    uint s = a + b;
    return (s < a) ? COST_MAX : s;
}

struct BatchDims {
    uint w;
    uint h;
    uint layers;
    uint batch;
    uint via_cost;
    uint ortho_cost;
    uint diag_cost;
    uint pres_fac_q8; // fixed-point Q8 (1.0 == 256)
};

// Kernel 1: Build effective per-cell traversal cost multiplier on GPU from flat SoA inputs.
// Output `eff_cost[i]` = COST_MAX if blocked, else `max(1, ((hist * (256 + pres_fac_q8 * occ)) >> 8) + prox)`.
kernel void build_eff_cost(
    device const uint*  blocked_mask [[buffer(0)]],
    device const uint*  occ_count    [[buffer(1)]],
    device const uint*  hist_cost    [[buffer(2)]],
    device const uint*  prox_pen     [[buffer(3)]],
    device       uint*  eff_cost     [[buffer(4)]],
    constant BatchDims& dims         [[buffer(5)]],
    uint gid [[thread_position_in_grid]])
{
    uint plane = dims.w * dims.h;
    uint n = plane * dims.layers;
    uint total = n * dims.batch;
    if (gid >= total) return;

    if (blocked_mask[gid] != 0u) {
        eff_cost[gid] = COST_MAX;
        return;
    }
    uint occ = occ_count[gid];
    uint hist = hist_cost[gid];
    uint pres_q8 = 256u + dims.pres_fac_q8 * occ;
    uint c = (hist * pres_q8) >> 8;
    // Scale relative to ortho_cost baseline (hist base == 100)
    c = (dims.ortho_cost * c) / 100u;
    c = sat_add(c, prox_pen[gid]);
    eff_cost[gid] = max(1u, c);
}

// Kernel 2: GAMER-inspired separable bidirectional horizontal sweep.
// 1 thread per (batch, layer, y) scans left-to-right and right-to-left in-place.
// Entering cell `nx` incurs `cell_cost[nx]` (scaled from `ortho_cost`).
kernel void sweep_x_bidir(
    device       uint*        dist      [[buffer(0)]],
    device const uint*        cell_cost [[buffer(1)]],
    constant BatchDims&       dims      [[buffer(2)]],
    device atomic_uint*       changed   [[buffer(3)]],
    uint gid [[thread_position_in_grid]])
{
    uint rows = dims.batch * dims.layers * dims.h;
    if (gid >= rows) return;

    uint row_off = gid * dims.w;
    uint any = 0u;
    uint prev = dist[row_off];
    for (uint x = 1u; x < dims.w; ++x) {
        uint idx = row_off + x;
        uint c = cell_cost[idx];
        uint cur = dist[idx];
        if (c != COST_MAX && prev != COST_MAX) {
            uint cand = sat_add(prev, c);
            if (cand < cur) {
                cur = cand;
                any = 1u;
            }
        }
        dist[idx] = cur;
        prev = cur;
    }

    prev = dist[row_off + dims.w - 1u];
    for (int x = int(dims.w) - 2; x >= 0; --x) {
        uint idx = row_off + uint(x);
        uint c = cell_cost[idx];
        uint cur = dist[idx];
        if (c != COST_MAX && prev != COST_MAX) {
            uint cand = sat_add(prev, c);
            if (cand < cur) {
                cur = cand;
                any = 1u;
            }
        }
        dist[idx] = cur;
        prev = cur;
    }
    if (any != 0u) {
        atomic_store_explicit(changed, 1u, memory_order_relaxed);
    }
}

// Kernel 3: Separable bidirectional vertical sweep.
// 1 thread per (batch, layer, x) scans top-to-bottom and bottom-to-top in-place.
kernel void sweep_y_bidir(
    device       uint*        dist      [[buffer(0)]],
    device const uint*        cell_cost [[buffer(1)]],
    constant BatchDims&       dims      [[buffer(2)]],
    device atomic_uint*       changed   [[buffer(3)]],
    uint gid [[thread_position_in_grid]])
{
    uint cols = dims.batch * dims.layers * dims.w;
    if (gid >= cols) return;

    uint bl = gid / dims.w;
    uint x = gid - bl * dims.w;
    uint base = bl * dims.w * dims.h + x;
    uint stride = dims.w;
    uint any = 0u;

    uint prev = dist[base];
    for (uint y = 1u; y < dims.h; ++y) {
        uint idx = base + y * stride;
        uint c = cell_cost[idx];
        uint cur = dist[idx];
        if (c != COST_MAX && prev != COST_MAX) {
            uint cand = sat_add(prev, c);
            if (cand < cur) {
                cur = cand;
                any = 1u;
            }
        }
        dist[idx] = cur;
        prev = cur;
    }

    prev = dist[base + (dims.h - 1u) * stride];
    for (int y = int(dims.h) - 2; y >= 0; --y) {
        uint idx = base + uint(y) * stride;
        uint c = cell_cost[idx];
        uint cur = dist[idx];
        if (c != COST_MAX && prev != COST_MAX) {
            uint cand = sat_add(prev, c);
            if (cand < cur) {
                cur = cand;
                any = 1u;
            }
        }
        dist[idx] = cur;
        prev = cur;
    }
    if (any != 0u) {
        atomic_store_explicit(changed, 1u, memory_order_relaxed);
    }
}

// Kernel 4: Atomic-free ping-pong diagonal (45-deg) + through-hole via relaxation.
// Raises a single global relaxed flag when any cell strictly improves.
kernel void relax_diag_and_vias(
    device const uint*        old_dist      [[buffer(0)]],
    device       uint*        new_dist      [[buffer(1)]],
    device const uint*        cell_cost     [[buffer(2)]],
    device const uint*        via_cost_grid [[buffer(3)]],
    constant BatchDims&       dims          [[buffer(4)]],
    device atomic_uint*       changed       [[buffer(5)]],
    uint gid [[thread_position_in_grid]])
{
    uint plane = dims.w * dims.h;
    uint n = plane * dims.layers;
    uint total = n * dims.batch;
    if (gid >= total) return;

    uint c = cell_cost[gid];
    uint orig = old_dist[gid];
    if (c == COST_MAX) {
        new_dist[gid] = orig;
        return;
    }

    uint b = gid / n;
    uint rem = gid - b * n;
    uint l = rem / plane;
    uint local = rem - l * plane;
    uint y = local / dims.w;
    uint x = local - y * dims.w;

    uint best = orig;
    // Diagonal step scales cell entering cost by diag_cost / ortho_cost (14 / 10).
    // 64-bit intermediate, clamped to u32::MAX before the cast (avoids uint overflow wrap).
    uint diag_enter = uint(min((ulong(c) * ulong(dims.diag_cost)) / ulong(dims.ortho_cost), ulong(0xFFFFFFFFUL)));

    if (x > 0u && y > 0u) {
        best = min(best, sat_add(old_dist[gid - dims.w - 1u], diag_enter));
    }
    if (x + 1u < dims.w && y > 0u) {
        best = min(best, sat_add(old_dist[gid - dims.w + 1u], diag_enter));
    }
    if (x > 0u && y + 1u < dims.h) {
        best = min(best, sat_add(old_dist[gid + dims.w - 1u], diag_enter));
    }
    if (x + 1u < dims.w && y + 1u < dims.h) {
        best = min(best, sat_add(old_dist[gid + dims.w + 1u], diag_enter));
    }

    // Through-hole via transitions across all layers at `(b, y, x)`.
    uint vcol = b * plane + local;
    uint vc = via_cost_grid[vcol];
    if (vc != COST_MAX) {
        uint batch_base = b * n + local;
        for (uint ol = 0u; ol < dims.layers; ++ol) {
            if (ol == l) continue;
            uint od = old_dist[batch_base + ol * plane];
            best = min(best, sat_add(od, vc));
        }
    }

    new_dist[gid] = best;
    if (best < orig) {
        atomic_store_explicit(changed, 1u, memory_order_relaxed);
    }
}

// Kernel 5: Parallel PathFinder history cost update on GPU.
kernel void update_history_gpu(
    device const uint*  occ_count  [[buffer(0)]],
    device       uint*  hist_cost  [[buffer(1)]],
    constant uint&      count      [[buffer(2)]],
    constant uint&      increment  [[buffer(3)]],
    uint gid [[thread_position_in_grid]])
{
    if (gid >= count) return;
    uint occ = occ_count[gid];
    if (occ > 1u) {
        uint next = hist_cost[gid] + (occ - 1u) * increment;
        hist_cost[gid] = min(next, 50000u);
    }
}
