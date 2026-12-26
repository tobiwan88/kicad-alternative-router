#!/usr/bin/env python3
"""Clean-room Experienced-EE Routing Decision API (`routing_decision.v2`).

Evaluates and compares KiCad `.kicad_pcb` routing results (`orig_existing`, `freerouting_v2_6`,
`ours_v2`, or any candidate) across 6 Senior-EE pillars synthesized from Rick Hartley, Eric Bogatin,
Robert Feranec, and IPC-2221 / JLCPCB DFM checklists, scored deterministically on a 0-10 scale.

Read-only safety: NEVER mutates any input `.kicad_pcb`; all inspection runs on temp copies.
License: MIT OR Apache-2.0.
"""

from __future__ import annotations

import argparse
import collections
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
KICAD_CLI = Path("/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli")
KICAD_PYTHON = Path(
    "/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3"
)

SCHEMA_VERSION = "routing_decision.v2"

# Single shared power-net classification (matching Rust constraints.rs), used by
# both the outer scorer and (via placeholder injection below) the embedded
# pcbnew extractor script.
POWER_NET_KEYS = (
    "VSERVO", "V_SYS", "VSYS", "CELL_NEG", "V_EAR", "3V3", "3V0", "3V6", "5V",
    "1V8", "2V5", "12V", "VCC", "VDD", "VBAT", "VBUS", "VIN", "VOUT", "PWR",
    "AVDD", "VCOMH", "GND", "VSS",
)


def is_gnd(name: str) -> bool:
    u = (name or "").upper()
    return u in ("GND", "/GND", "VSS", "/VSS") or "GND" in u


def is_power(name: str) -> bool:
    u = (name or "").upper()
    return any(k in u for k in POWER_NET_KEYS)


_is_power_name = is_power  # backward-compatible alias (single shared helper)


def _are_diff_pair_nets(a: str, b: str) -> bool:
    ua = (a or "").strip().upper().lstrip("/")
    ub = (b or "").strip().upper().lstrip("/")
    if not ua or not ub or ua == ub:
        return False
    for pos, neg in (("_POS", "_NEG"), ("_DP", "_DM"), ("_P", "_N"), ("D+", "D-"), ("+", "-")):
        for x, y, suf_x, suf_y in ((ua, ub, pos, neg), (ub, ua, pos, neg)):
            if x.endswith(suf_x) and y.endswith(suf_y):
                stem_x = x[: -len(suf_x)]
                stem_y = y[: -len(suf_y)]
                if stem_x and stem_x == stem_y:
                    return True
    return False


def _is_clean_pass(m: dict[str, Any]) -> bool:
    if all(k in m for k in ("unconnected_count", "drc_errors_total", "overlapping_drills")):
        return (
            m["unconnected_count"] == 0
            and m["drc_errors_total"] == 0
            and m["overlapping_drills"] == 0
        )
    return bool(m.get("clean_pass", False))

# Runs inside KiCad bundled Python for fast exact geometry + drill-overlap extraction.
PCBNEW_EXTRACT_SCRIPT = r'''
import collections, json, math, sys
from pathlib import Path

io_dir = sys.argv[1]
pcb_path = sys.argv[2]
out_json = sys.argv[3]
if io_dir not in sys.path:
    sys.path.insert(0, io_dir)

import pcbnew
import kicad_board_io as bio

PAD_SHAPE_CIRCLE = getattr(pcbnew, "PAD_SHAPE_CIRCLE", -1001)
PAD_SHAPE_OVAL = getattr(pcbnew, "PAD_SHAPE_OVAL", -1002)
PAD_SHAPE_ROUNDRECT = getattr(pcbnew, "PAD_SHAPE_ROUNDRECT", -1003)
PAD_THROUGH_HOLE_ATTRS = tuple(
    v for v in (
        getattr(pcbnew, "PAD_ATTRIB_THT", None),
        getattr(pcbnew, "PAD_ATTRIB_PTH", None),
    ) if v is not None
)

def is_gnd(name: str) -> bool:
    u = (name or "").upper()
    return u in ("GND", "/GND", "VSS", "/VSS") or "GND" in u

def is_power(name: str) -> bool:
    u = (name or "").upper()
    if is_gnd(u):
        return True
    keys = __POWER_KEYS__
    return any(k in u for k in keys)

def _are_diff_pair_nets(a, b):
    ua = (a or "").strip().upper().lstrip("/")
    ub = (b or "").strip().upper().lstrip("/")
    if not ua or not ub or ua == ub:
        return False
    for pos, neg in (("_POS", "_NEG"), ("_DP", "_DM"), ("_P", "_N"), ("D+", "D-"), ("+", "-")):
        for x, y, suf_x, suf_y in ((ua, ub, pos, neg), (ub, ua, pos, neg)):
            if x.endswith(suf_x) and y.endswith(suf_y):
                stem_x = x[: -len(suf_x)]
                stem_y = y[: -len(suf_y)]
                if stem_x and stem_x == stem_y:
                    return True
    return False

def prim_mst_stats(pts):
    """Return (edge_count, manhattan_lb_nm) of Prim MST on 2D nm points."""
    n = len(pts)
    if n < 2:
        return 0, 0
    in_tree = [False] * n
    dist = [10**18] * n
    dist[0] = 0
    total = 0
    for _ in range(n):
        u = -1
        best = 10**18
        for i in range(n):
            if not in_tree[i] and dist[i] < best:
                best = dist[i]
                u = i
        if u < 0:
            break
        in_tree[u] = True
        total += best
        ux, uy = pts[u]
        for v in range(n):
            if not in_tree[v]:
                d = abs(ux - pts[v][0]) + abs(uy - pts[v][1])
                if d < dist[v]:
                    dist[v] = d
    return n - 1, total

def pt_in_box(px, py, cx, cy, hx, hy, pad_ang_deg):
    dx = px - cx
    dy = py - cy
    if abs(pad_ang_deg) > 1e-3:
        th = -math.radians(pad_ang_deg)
        c, s = math.cos(th), math.sin(th)
        rx = dx * c - dy * s
        ry = dx * s + dy * c
    else:
        rx, ry = dx, dy
    return abs(rx) <= hx and abs(ry) <= hy

def seg_seg_dist(ax, ay, bx, by, cx, cy, dx, dy):
    def pt_seg(px, py, x1, y1, x2, y2):
        vx, vy = x2 - x1, y2 - y1
        l2 = vx * vx + vy * vy
        if l2 <= 1e-6:
            return math.hypot(px - x1, py - y1)
        t = max(0.0, min(1.0, ((px - x1) * vx + (py - y1) * vy) / l2))
        return math.hypot(px - (x1 + t * vx), py - (y1 + t * vy))
    return min(
        pt_seg(ax, ay, cx, cy, dx, dy),
        pt_seg(bx, by, cx, cy, dx, dy),
        pt_seg(cx, cy, ax, ay, bx, by),
        pt_seg(dx, dy, ax, ay, bx, by),
    )

def pad_contains_via(px, py, cx, cy, hx, hy, pad_ang_deg, shape, corner_r_nm):
    """True if via centre lies in the pad copper, honouring circular/oval/roundrect shapes."""
    dx = px - cx
    dy = py - cy
    if shape == PAD_SHAPE_CIRCLE:
        r = max(hx, hy)
        return math.hypot(dx, dy) <= r
    if abs(pad_ang_deg) > 1e-3:
        th = -math.radians(pad_ang_deg)
        c, s = math.cos(th), math.sin(th)
        rx = dx * c - dy * s
        ry = dx * s + dy * c
    else:
        rx, ry = dx, dy
    if shape == PAD_SHAPE_OVAL:
        # Capsule: distance to the major-axis segment <= minor radius.
        if hx >= hy:
            seg_half = hx - hy
            qx = max(0.0, abs(rx) - seg_half)
            return math.hypot(qx, ry) <= hy
        seg_half = hy - hx
        qy = max(0.0, abs(ry) - seg_half)
        return math.hypot(rx, qy) <= hx
    if shape == PAD_SHAPE_ROUNDRECT:
        r = corner_r_nm if corner_r_nm and corner_r_nm > 0 else min(hx, hy) * 0.25
        r = min(r, hx, hy)
        qx = abs(rx) - (hx - r)
        qy = abs(ry) - (hy - r)
        if qx <= 0 and qy <= 0:
            return True
        if qx > 0 and qy > 0:
            return math.hypot(qx, qy) <= r
        return abs(rx) <= hx and abs(ry) <= hy
    return abs(rx) <= hx and abs(ry) <= hy

def _polys_from_polyset(ps):
    polys = []
    try:
        oc = ps.OutlineCount()
    except Exception:
        return polys
    for oi in range(oc):
        try:
            c = ps.COutline(oi)
            pts = [(int(c.CPoint(i).x), int(c.CPoint(i).y)) for i in range(c.PointCount())]
        except Exception:
            continue
        if len(pts) >= 3:
            polys.append(pts)
    return polys

def _pt_in_one_poly(px, py, pts):
    inside = False
    n = len(pts)
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        if (y1 > py) != (y2 > py):
            xinters = x1 + (py - y1) * (x2 - x1) / (y2 - y1 if y2 != y1 else 1)
            if px < xinters:
                inside = not inside
    return inside

def _pt_in_plane(px, py, entries):
    for (pset, polys, bbox) in entries:
        if bbox is not None and not (bbox[0] <= px <= bbox[2] and bbox[1] <= py <= bbox[3]):
            continue
        contains_checked = False
        if pset is not None:
            try:
                if pset.Contains(pcbnew.VECTOR2I(int(px), int(py))):
                    return True
                contains_checked = True
            except Exception:
                pass
        if contains_checked:
            # Contains() authoritatively answered False for this entry
            # (including holes); keep scanning remaining entries.
            continue
        for pts in polys:
            if _pt_in_one_poly(px, py, pts):
                return True
    return False

board = pcbnew.LoadBoard(pcb_path)
cu_stack = bio.cu_stack_of(pcbnew, board)
cu_names = [board.GetLayerName(l) for l in cu_stack]
n_layers = len(cu_names)
inner_layers = set(cu_names[1:-1]) if n_layers >= 3 else set()

bb = board.GetBoardEdgesBoundingBox()
board_area_mm2 = max(1.0, (bb.GetWidth() / 1e6) * (bb.GetHeight() / 1e6))

# Dominant copper zone net per inner layer (>= 20% board area)
zone_area_by_layer_net = collections.defaultdict(float)
for z in board.Zones():
    if z.GetIsRuleArea():
        continue
    net_n = z.GetNetname()
    if not net_n:
        continue
    ol = z.Outline()
    area_mm2 = 0.0
    for oi in range(ol.OutlineCount()):
        c = ol.COutline(oi)
        pts = [(c.CPoint(i).x / 1e6, c.CPoint(i).y / 1e6) for i in range(c.PointCount())]
        if len(pts) >= 3:
            s = 0.0
            for i in range(len(pts)):
                x1, y1 = pts[i]
                x2, y2 = pts[(i + 1) % len(pts)]
                s += x1 * y2 - x2 * y1
            area_mm2 += abs(s) * 0.5
    zlset = z.GetLayerSet()
    for l in cu_stack:
        if zlset.Contains(l):
            zone_area_by_layer_net[(board.GetLayerName(l), net_n)] += area_mm2

dominant_plane_net = {}
for ln in inner_layers:
    cands = [(area, net_n) for (zl, net_n), area in zone_area_by_layer_net.items() if zl == ln]
    if cands:
        cands.sort(reverse=True)
        if cands[0][0] >= 0.20 * board_area_mm2:
            dominant_plane_net[ln] = cands[0][1]

# Intended pour polygon per dominant inner plane layer. Use z.Outline()
# (pour polygon with explicit holes) instead of GetFilledPolysList(layer):
# KiCad's filled copper already subtracts clearance voids around foreign
# tracks, so centreline samples against filled polys would always miss.
# Wrapped safely: Contains() failures fall back to point lists in
# _pt_in_plane, and a degenerate outline falls back to filled polys.
plane_polys = collections.defaultdict(list)  # layer_name -> [(polyset|None, polys, bbox|None)]
for z in board.Zones():
    if z.GetIsRuleArea():
        continue
    net_n = z.GetNetname()
    if not net_n:
        continue
    zlset = z.GetLayerSet()
    for l in cu_stack:
        ln = board.GetLayerName(l)
        if ln not in dominant_plane_net or dominant_plane_net[ln] != net_n:
            continue
        if not zlset.Contains(l):
            continue
        entries = []
        try:
            ol = z.Outline()
            polys = _polys_from_polyset(ol)
            if polys:
                xs = [p[0] for poly in polys for p in poly]
                ys = [p[1] for poly in polys for p in poly]
                entries.append((ol, polys, (min(xs), min(ys), max(xs), max(ys))))
        except Exception:
            entries = []
        if not entries:
            try:
                filled = z.GetFilledPolysList(l)
                fsets = filled if isinstance(filled, (list, tuple)) else [filled]
                for fs in fsets:
                    if fs is None:
                        continue
                    polys = _polys_from_polyset(fs)
                    if polys:
                        xs = [p[0] for poly in polys for p in poly]
                        ys = [p[1] for poly in polys for p in poly]
                        entries.append((fs, polys, (min(xs), min(ys), max(xs), max(ys))))
            except Exception:
                entries = []
        plane_polys[ln].extend(entries)

# Pads & MST lower bounds
smd_pads = []
gnd_tht_pts = []
net_pts = collections.defaultdict(list)
for fp in board.GetFootprints():
    for pad in fp.Pads():
        nn = pad.GetNetname()
        p = pad.GetPosition()
        if nn:
            net_pts[nn].append((int(p.x), int(p.y)))
        if PAD_THROUGH_HOLE_ATTRS and pad.GetAttribute() in PAD_THROUGH_HOLE_ATTRS and nn and is_gnd(nn):
            gnd_tht_pts.append((int(p.x), int(p.y)))
        if pad.GetAttribute() == pcbnew.PAD_ATTRIB_SMD:
            sz = pad.GetSize()
            try:
                shape = int(pad.GetShape())
            except Exception:
                shape = -1
            corner_r = 0
            for _mname in ("GetCornerRadius", "GetRoundRectCornerRadius"):
                try:
                    _fn = getattr(pad, _mname, None)
                    if callable(_fn):
                        corner_r = int(_fn())
                        break
                except Exception:
                    corner_r = 0
            smd_pads.append((int(p.x), int(p.y), int(sz.x) * 0.5, int(sz.y) * 0.5, float(pad.GetOrientationDegrees()), nn, shape, corner_r, int(sz.x), int(sz.y)))

est_airwires = 0
mst_total_lb_nm = 0
mst_signal_lb_nm = 0
for nn, pts in net_pts.items():
    if len(pts) >= 2:
        e, lb = prim_mst_stats(pts)
        est_airwires += e
        mst_total_lb_nm += lb
        if not is_power(nn):
            mst_signal_lb_nm += lb

# Tracks & vias
segs = []  # (net, layer, ax, ay, bx, by, w, len_nm)
vias = []  # (net, x, y, dia, drill)
total_wl_nm = 0
signal_wl_nm = 0
outer_signal_wl_nm = 0
power_wl_nm = 0
power_w_sum = 0.0
power_w_len = 0.0
sig_w_sum = 0.0
sig_w_len = 0.0
inner_plane_foreign_segs = 0
inner_plane_foreign_nm = 0
tiny_stub_segs = 0
layer_hv_nm = collections.defaultdict(lambda: [0.0, 0.0, 0.0])  # [horiz, vert, total]

for t in board.GetTracks():
    tt = t.Type()
    nn = t.GetNetname() or ""
    if tt == pcbnew.PCB_VIA_T:
        p = t.GetPosition()
        vias.append((nn, int(p.x), int(p.y), int(t.GetWidth()), int(t.GetDrillValue())))
    elif tt == pcbnew.PCB_TRACE_T:
        s = t.GetStart()
        e = t.GetEnd()
        ax, ay, bx, by = int(s.x), int(s.y), int(e.x), int(e.y)
        w = int(t.GetWidth())
        ln = board.GetLayerName(t.GetLayer())
        l_nm = math.hypot(bx - ax, by - ay)
        if l_nm < 1.0:
            continue
        segs.append((nn, ln, ax, ay, bx, by, w, l_nm))
        total_wl_nm += l_nm
        if l_nm < 250_000.0:
            tiny_stub_segs += 1
        dx, dy = abs(bx - ax), abs(by - ay)
        if dx >= dy * 1.5:
            layer_hv_nm[ln][0] += l_nm
        elif dy >= dx * 1.5:
            layer_hv_nm[ln][1] += l_nm
        layer_hv_nm[ln][2] += l_nm
        if is_power(nn):
            power_wl_nm += l_nm
            power_w_sum += w * l_nm
            power_w_len += l_nm
        else:
            signal_wl_nm += l_nm
            sig_w_sum += w * l_nm
            sig_w_len += l_nm
            if ln not in inner_layers:
                outer_signal_wl_nm += l_nm
        if ln in dominant_plane_net and nn != dominant_plane_net[ln]:
            entries = plane_polys.get(ln) or []
            if entries:
                # Sample 5 points along the segment; count only the overlap
                # fraction actually inside a foreign copper zone polygon.
                hits = 0
                for _t in (0.0, 0.25, 0.5, 0.75, 1.0):
                    sx = ax + (bx - ax) * _t
                    sy = ay + (by - ay) * _t
                    if _pt_in_plane(sx, sy, entries):
                        hits += 1
                if hits > 0:
                    inner_plane_foreign_segs += 1
                    inner_plane_foreign_nm += l_nm * hits / 5.0
            else:
                # No polygon data available (unfilled/degenerate zone): fall
                # back to the plane-layer heuristic rather than undercounting.
                inner_plane_foreign_segs += 1
                inner_plane_foreign_nm += l_nm

signal_vias = sum(1 for v in vias if not is_power(v[0]))
power_gnd_vias = len(vias) - signal_vias

# Via-in-SMD-pad check (shape-aware; small-SMD vs large thermal/EPAD split)
via_in_small_smd_pad = 0
via_in_epad = 0
for (vnn, vx, vy, vdia, vdrill) in vias:
    for (px, py, hx, hy, ang, pnn, shape, corner_r, size_x, size_y) in smd_pads:
        if abs(vx - px) <= hx + hy + 50_000 and abs(vy - py) <= hx + hy + 50_000:
            if pad_contains_via(vx, vy, px, py, hx, hy, ang, shape, corner_r):
                if min(size_x, size_y) < 2_000_000:
                    via_in_small_smd_pad += 1
                else:
                    via_in_epad += 1
                break
via_in_smd_pad = via_in_small_smd_pad

# Return-path stitching coverage: signal vias near a GND via / GND THT pad
gnd_via_pts = [(vx, vy) for (vnn, vx, vy, vdia, vdrill) in vias if vnn and is_gnd(vnn)]
has_inner_gnd_plane = n_layers >= 4 and any(is_gnd(net_n) for net_n in dominant_plane_net.values())
return_via_coverage_pct = None
signal_vias_missing_return = 0
if has_inner_gnd_plane:
    sig_via_pts = [(vx, vy) for (vnn, vx, vy, vdia, vdrill) in vias if not is_power(vnn)]
    if not sig_via_pts:
        return_via_coverage_pct = 100.0
    else:
        _covered = 0
        for (vx, vy) in sig_via_pts:
            _found = False
            for (gx, gy) in gnd_via_pts:
                if math.hypot(vx - gx, vy - gy) <= 2_000_000:
                    _found = True
                    break
            if not _found:
                for (gx, gy) in gnd_tht_pts:
                    if math.hypot(vx - gx, vy - gy) <= 2_000_000:
                        _found = True
                        break
            if _found:
                _covered += 1
        signal_vias_missing_return = len(sig_via_pts) - _covered
        return_via_coverage_pct = round(100.0 * _covered / max(len(sig_via_pts), 1), 2)


# Acute angle (< 85 deg acid traps) & collinear duplicate/overlap segments
def ep_key(x, y):
    return (int(round(x / 5000.0)), int(round(y / 5000.0)))

adj = collections.defaultdict(list)
for idx, (nn, ln, ax, ay, bx, by, w, l_nm) in enumerate(segs):
    if l_nm < 10_000.0:
        continue
    ux, uy = (bx - ax) / l_nm, (by - ay) / l_nm
    adj[(nn, ln, ep_key(ax, ay))].append((idx, ux, uy))
    adj[(nn, ln, ep_key(bx, by))].append((idx, -ux, -uy))

acute_angles = 0
cos_85 = math.cos(math.radians(85.0))
seen_acute = set()
for key, items in adj.items():
    if len(items) < 2:
        continue
    for i in range(len(items)):
        for j in range(i + 1, len(items)):
            i1, u1x, u1y = items[i]
            i2, u2x, u2y = items[j]
            dot = max(-1.0, min(1.0, u1x * u2x + u1y * u2y))
            # Dot > cos(85 deg) means outgoing rays meet at an acute angle < 85 deg (acid trap).
            if dot > cos_85:
                pair = (min(i1, i2), max(i1, i2))
                if pair not in seen_acute:
                    seen_acute.add(pair)
                    acute_angles += 1

# Collinear duplicate / overlapping same-net segments (spatial bucketed)
BUCKET = 2_000_000  # 2 mm
MAX_3W_MARGIN = 2_000_000  # 2.0 mm bbox expansion (covers up to 0.67 mm traces at 3W) so near traces across grid lines are never missed
buckets = collections.defaultdict(list)
for idx, (nn, ln, ax, ay, bx, by, w, l_nm) in enumerate(segs):
    bx0 = (min(ax, bx) - MAX_3W_MARGIN) // BUCKET
    bx1 = (max(ax, bx) + MAX_3W_MARGIN) // BUCKET
    by0 = (min(ay, by) - MAX_3W_MARGIN) // BUCKET
    by1 = (max(ay, by) + MAX_3W_MARGIN) // BUCKET
    for gx in range(bx0, bx1 + 1):
        for gy in range(by0, by1 + 1):
            buckets[(ln, gx, gy)].append(idx)

checked_dup = set()
checked_3w = set()
duplicate_overlap_segs = 0
parallel_3w_violation_nm = 0.0
cos_5 = math.cos(math.radians(5.0))

for (ln, gx, gy), ids in buckets.items():
    m = len(ids)
    if m < 2:
        continue
    for ii in range(m):
        i = ids[ii]
        ni, _, ax1, ay1, bx1, by1, w1, l1 = segs[i]
        if l1 < 250_000.0:
            continue
        ux1, uy1 = (bx1 - ax1) / l1, (by1 - ay1) / l1
        for jj in range(ii + 1, m):
            j = ids[jj]
            pair = (i, j) if i < j else (j, i)
            nj, _, ax2, ay2, bx2, by2, w2, l2 = segs[j]
            if l2 < 250_000.0:
                continue
            ux2, uy2 = (bx2 - ax2) / l2, (by2 - ay2) / l2
            adot = abs(ux1 * ux2 + uy1 * uy2)
            if ni == nj:
                if pair in checked_dup:
                    continue
                checked_dup.add(pair)
                if adot >= 0.9999:
                    perp_a = abs((ax2 - ax1) * (-uy1) + (ay2 - ay1) * ux1)
                    perp_b = abs((bx2 - ax1) * (-uy1) + (by2 - ay1) * ux1)
                    if perp_a <= 5_000.0 and perp_b <= 5_000.0:
                        t0 = (ax2 - ax1) * ux1 + (ay2 - ay1) * uy1
                        t1 = (bx2 - ax1) * ux1 + (by2 - ay1) * uy1
                        ov = min(l1, max(t0, t1)) - max(0.0, min(t0, t1))
                        if ov > 20_000.0:
                            duplicate_overlap_segs += 1
            else:
                if _are_diff_pair_nets(ni, nj):
                    continue
                if is_power(ni) and is_power(nj):
                    continue
                if pair in checked_3w:
                    continue
                checked_3w.add(pair)
                if adot < cos_5:
                    continue
                # Check parallel projection overlap along segment 1
                t0 = (ax2 - ax1) * ux1 + (ay2 - ay1) * uy1
                t1 = (bx2 - ax1) * ux1 + (by2 - ay1) * uy1
                ov = min(l1, max(t0, t1)) - max(0.0, min(t0, t1))
                if ov <= 200_000.0:
                    continue
                d_cc = seg_seg_dist(ax1, ay1, bx1, by1, ax2, ay2, bx2, by2)
                req_3w = 3.0 * max(w1, w2)
                if d_cc < req_3w:
                    parallel_3w_violation_nm += ov

# 2L balance & orthogonality discipline
layer_balance = 1.0
ortho_discipline = 1.0
if n_layers == 2:
    t0 = layer_hv_nm[cu_names[0]][2]
    t1 = layer_hv_nm[cu_names[1]][2]
    mx = max(t0, t1, 1.0)
    layer_balance = min(t0, t1) / mx
    h0, v0, s0 = layer_hv_nm[cu_names[0]]
    h1, v1, s1 = layer_hv_nm[cu_names[1]]
    dom_f_h = (h0 + v1) / max(s0 + s1, 1.0)
    dom_f_v = (v0 + h1) / max(s0 + s1, 1.0)
    ortho_discipline = max(dom_f_h, dom_f_v)

overlaps = bio.audit_overlapping_drills(pcbnew, board)

res = {
    "cu_layers": cu_names,
    "num_layers": n_layers,
    "board_area_mm2": round(board_area_mm2, 2),
    "dominant_plane_nets": dominant_plane_net,
    "total_segs": len(segs),
    "total_vias": len(vias),
    "signal_vias": signal_vias,
    "power_gnd_vias": power_gnd_vias,
    "est_airwires": est_airwires,
    "signal_vias_per_airwire": round(signal_vias / max(est_airwires, 1), 3),
    "total_vias_per_airwire": round(len(vias) / max(est_airwires, 1), 3),
    "via_in_smd_pad_count": via_in_smd_pad,
    "via_in_small_smd_pad_count": via_in_small_smd_pad,
    "via_in_epad_count": via_in_epad,
    "return_via_coverage_pct": return_via_coverage_pct,
    "signal_vias_missing_return": signal_vias_missing_return,
    "total_wirelength_mm": round(total_wl_nm / 1e6, 3),
    "signal_wirelength_mm": round(signal_wl_nm / 1e6, 3),
    "power_wirelength_mm": round(power_wl_nm / 1e6, 3),
    "mst_total_lb_mm": round(mst_total_lb_nm / 1e6, 3),
    "mst_signal_lb_mm": round(mst_signal_lb_nm / 1e6, 3),
    "detour_ratio_total": round((total_wl_nm / 1e6) / max(mst_total_lb_nm / 1e6, 1.0), 3),
    "detour_ratio_signal": round((signal_wl_nm / 1e6) / max(mst_signal_lb_nm / 1e6, 1.0), 3),
    "inner_plane_foreign_segs": inner_plane_foreign_segs,
    "inner_plane_foreign_mm": round(inner_plane_foreign_nm / 1e6, 3),
    "inner_plane_foreign_pct": round(100.0 * inner_plane_foreign_nm / max(total_wl_nm, 1.0), 2),
    "outer_signal_share_pct": round(100.0 * outer_signal_wl_nm / max(signal_wl_nm, 1.0), 2) if signal_wl_nm > 0 else 100.0,
    "layer_balance_2l": round(layer_balance, 3),
    "ortho_discipline_2l": round(ortho_discipline, 3),
    "tiny_stub_segs": tiny_stub_segs,
    "acute_angle_count": acute_angles,
    "duplicate_overlap_segs": duplicate_overlap_segs,
    "parallel_3w_violation_mm": round(parallel_3w_violation_nm / 1e6, 3),
    "power_avg_width_mm": round((power_w_sum / max(power_w_len, 1.0)) / 1e6, 3) if power_w_len > 0 else 0.0,
    "signal_avg_width_mm": round((sig_w_sum / max(sig_w_len, 1.0)) / 1e6, 3) if sig_w_len > 0 else 0.0,
    "overlapping_drills": len(overlaps),
    "overlapping_drill_samples": overlaps[:5],
}
Path(out_json).write_text(json.dumps(res, indent=2), encoding="utf-8")
'''

PCBNEW_EXTRACT_SCRIPT = PCBNEW_EXTRACT_SCRIPT.replace("__POWER_KEYS__", repr(POWER_NET_KEYS))

PILLAR_WEIGHTS = {
    "q1_completeness_drc": 0.25,
    "q2_return_path_planes": 0.20,
    "q3_via_discipline": 0.15,
    "q4_topology_crosstalk": 0.15,
    "q5_dfm_yield": 0.15,
    "q6_power_agility": 0.10,
}

EE_QUESTIONS = [
    {
        "id": "q1_completeness_drc",
        "title": "Q1: Electrical Completeness & Hard DRC Sign-Off",
        "expert_basis": "IPC-2221 / JLCPCB / KiCad 10 Sign-Off Gate",
        "question": "Sind 100 % aller Netze verbunden, 0 geometrische DRC-Fehler (Shorts, Clearance, Annular Ring) und 0 physische Bohrungs-Überlappungen vorhanden?",
        "weight": PILLAR_WEIGHTS["q1_completeness_drc"],
    },
    {
        "id": "q2_return_path_planes",
        "title": "Q2: Return-Path & Reference Plane Integrity",
        "expert_basis": "Rick Hartley (Ground Planes & Return Current Physics)",
        "question": "Haben Signallagen eine ununterbrochene Referenzlage — ohne fremde Leiterbahnen, die GND/Power-Innenlagen zerschneiden?",
        "weight": PILLAR_WEIGHTS["q2_return_path_planes"],
    },
    {
        "id": "q3_via_discipline",
        "title": "Q3: Via Discipline, Inductance & Via-in-Pad",
        "expert_basis": "Eric Bogatin (SI/PI) & Reflow DFA",
        "question": "Ist die Signal-Via-Dichte moderat, frei von Dangling-Vias und vermeidet Via-in-SMD-Pad (Solder Wicking) ohne gefüllte/überkappte Vias?",
        "weight": PILLAR_WEIGHTS["q3_via_discipline"],
    },
    {
        "id": "q4_topology_crosstalk",
        "title": "Q4: Topology, Wirelength Efficiency & 3W Crosstalk",
        "expert_basis": "Eric Bogatin & Robert Feranec (SI & Bring-Up)",
        "question": "Sind Signalwege kompakt (Detour-Ratio ggü. MST), ohne unnötige Mini-Stubs und mit geringem 3W-Übersprechrisiko paralleler Fremdnetze?",
        "weight": PILLAR_WEIGHTS["q4_topology_crosstalk"],
    },
    {
        "id": "q5_dfm_yield",
        "title": "Q5: Manufacturing & Assembly Yield (DFM / DFA)",
        "expert_basis": "IPC-2221 / JLCPCB DFM / Reflow Yield",
        "question": "Gibt es keine Säurefallen (< 85° spitze Winkel), keine starved_thermals, keine Edge-Clearance-Fehler und keine doppelten Überlapp-Segmente?",
        "weight": PILLAR_WEIGHTS["q5_dfm_yield"],
    },
    {
        "id": "q6_power_agility",
        "title": "Q6: Power Distribution & Iteration Agility",
        "expert_basis": "Rick Hartley (PDN) & Hardware Engineering Workflow",
        "question": "Sind Power-Netze breiter/vollständig angebunden als Signale, und erlaubt der Router schnelle Design-Iterationen (< 10 s statt Minuten)?",
        "weight": PILLAR_WEIGHTS["q6_power_agility"],
    },
]


def _clamp10(val: float) -> float:
    return round(max(0.0, min(10.0, val)), 2)


def speedup_ratio(reference_s: float | None, candidate_s: float | None) -> float | None:
    if reference_s and reference_s > 0 and candidate_s and candidate_s > 0:
        return round(reference_s / candidate_s, 2)
    return None


def extract_board_metrics(
    pcb_path: Path,
    pro_path: Path | None = None,
    dru_path: Path | None = None,
    wall_clock_s: float | None = None,
    freerouting_wall_s: float | None = None,
    e2e_wall_clock_s: float | None = None,
    freerouting_e2e_s: float | None = None,
) -> dict[str, Any]:
    pcb_path = pcb_path.resolve()
    if not pcb_path.exists():
        raise FileNotFoundError(f"PCB not found: {pcb_path}")

    with tempfile.TemporaryDirectory(prefix="ee_decision_") as td:
        tmp = Path(td)
        tmp_pcb = tmp / "board.kicad_pcb"
        shutil.copy2(pcb_path, tmp_pcb)
        psrc = pro_path or pcb_path.with_suffix(".kicad_pro")
        if psrc.exists():
            shutil.copy2(psrc, tmp / "board.kicad_pro")
        dsrc = dru_path or pcb_path.with_suffix(".kicad_dru")
        if dsrc.exists():
            shutil.copy2(dsrc, tmp / "board.kicad_dru")

        geom_json = tmp / "geom.json"
        drc_json = tmp / "drc.json"

        subprocess.run(
            [str(KICAD_PYTHON), "-c", PCBNEW_EXTRACT_SCRIPT, str(HERE), str(tmp_pcb), str(geom_json)],
            check=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        geom = json.loads(geom_json.read_text(encoding="utf-8"))

        subprocess.run(
            [
                str(KICAD_CLI),
                "pcb",
                "drc",
                "--refill-zones",
                "--severity-all",
                "--format",
                "json",
                "--output",
                str(drc_json),
                str(tmp_pcb),
            ],
            check=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        drc_raw = json.loads(drc_json.read_text(encoding="utf-8"))

    unconn_items = drc_raw.get("unconnected_items", [])
    power_unconn = 0
    gnd_unconn = 0
    for u in unconn_items:
        txt = " ".join(it.get("description", "") for it in u.get("items", []))
        if "GND" in txt.upper() or "VSS" in txt.upper():
            gnd_unconn += 1
        if is_power(txt):
            power_unconn += 1

    errs = [v for v in drc_raw.get("violations", []) if v.get("severity") == "error"]
    warns = [v for v in drc_raw.get("violations", []) if v.get("severity") == "warning"]
    err_by_type = collections.Counter(v.get("type", "unknown") for v in errs)
    warn_by_type = collections.Counter(v.get("type", "unknown") for v in warns)

    starved_thermal = err_by_type.get("starved_thermal", 0)
    edge_clr_errs = err_by_type.get("copper_edge_clearance", 0)
    geo_errs = sum(cnt for t, cnt in err_by_type.items() if t != "starved_thermal")
    hole_warns = sum(cnt for t, cnt in warn_by_type.items() if "hole" in t.lower())
    dangling_vias = err_by_type.get("via_dangling", 0) + warn_by_type.get("via_dangling", 0)
    dangling_tracks = err_by_type.get("track_dangling", 0) + warn_by_type.get("track_dangling", 0)

    p_ratio = (
        round(geom["power_avg_width_mm"] / max(geom["signal_avg_width_mm"], 0.05), 2)
        if geom["power_avg_width_mm"] > 0 and geom["signal_avg_width_mm"] > 0
        else 1.0
    )
    speedup = speedup_ratio(freerouting_wall_s, wall_clock_s)
    e2e_speedup = speedup_ratio(freerouting_e2e_s, e2e_wall_clock_s)

    metrics = dict(geom)
    metrics.update(
        {
            "unconnected_count": len(unconn_items),
            "power_unconnected": power_unconn,
            "gnd_unconnected": gnd_unconn,
            "drc_errors_total": len(errs),
            "geometric_drc_errors": geo_errs,
            "starved_thermal_errors": starved_thermal,
            "edge_clearance_errors": edge_clr_errs,
            "drc_errors_by_type": dict(err_by_type),
            "hole_warnings": hole_warns,
            "dangling_vias": dangling_vias,
            "dangling_tracks": dangling_tracks,
            "clean_pass": len(unconn_items) == 0 and len(errs) == 0 and geom["overlapping_drills"] == 0,
            "power_width_ratio": p_ratio,
            "wall_clock_s": round(wall_clock_s, 3) if wall_clock_s is not None else None,
            "speedup_vs_freerouting": speedup,
            "e2e_wall_clock_s": round(e2e_wall_clock_s, 3) if e2e_wall_clock_s is not None else None,
            "e2e_speedup_vs_freerouting": e2e_speedup,
            "schema_version": SCHEMA_VERSION,
        }
    )
    # Legacy geom payloads (cached) may lack the v2 keys; default them here.
    metrics.setdefault("via_in_small_smd_pad_count", metrics.get("via_in_smd_pad_count", 0))
    metrics.setdefault("via_in_epad_count", 0)
    metrics.setdefault("return_via_coverage_pct", None)
    metrics.setdefault("signal_vias_missing_return", 0)
    return metrics


def score_ee_metrics(m: dict[str, Any]) -> dict[str, Any]:
    """Compute transparent 0-10 Experienced-EE scores + hard fab caps + Q1..Q6 answers."""
    # Q1: Electrical Completeness & Hard DRC Sign-Off
    q1 = 10.0
    q1 -= m["unconnected_count"] * 0.45
    q1 -= m["geometric_drc_errors"] * 2.0
    q1 -= m["starved_thermal_errors"] * 0.35
    q1 -= m["overlapping_drills"] * 2.5
    q1 -= min(2.0, m["hole_warnings"] * 0.12)
    if m["overlapping_drills"] > 0 or m["geometric_drc_errors"] > 0:
        q1 = min(q1, 3.5)
    if m["unconnected_count"] > 10:
        q1 = min(q1, 2.5)
    q1 = _clamp10(q1)

    # Q2: Return-Path & Reference Plane Integrity (Rick Hartley)
    if m["num_layers"] >= 3 and m["dominant_plane_nets"]:
        q2 = 10.0
        q2 -= m["inner_plane_foreign_pct"] * 0.25
        q2 -= min(2.5, (100.0 - m["outer_signal_share_pct"]) * 0.05)
        q2 -= m["gnd_unconnected"] * 1.0
        if m["num_layers"] >= 4:
            rpc = m.get("return_via_coverage_pct")
            if rpc is not None:
                if rpc < 50.0:
                    q2 -= (50.0 - rpc) / 50.0 * 0.6
                elif rpc >= 85.0:
                    q2 += min(0.3, (rpc - 85.0) / 15.0 * 0.3)
    else:
        # 2L board: reward balanced, orthogonal routing & connected GND
        q2 = 7.0 + m["layer_balance_2l"] * 1.5 + m["ortho_discipline_2l"] * 1.5
        q2 -= m["gnd_unconnected"] * 1.2
    q2 = _clamp10(q2)

    # Q3: Via Discipline, Inductance & Via-in-Pad (Eric Bogatin / DFA)
    vpa = m["signal_vias_per_airwire"]
    if vpa <= 0.45:
        q3 = 10.0
    else:
        q3 = 10.0 - (vpa - 0.45) * 4.5
    # Cap via-in-SMD-pad penalty reasonably (common in 0402/QFN auto-escapes, still discouraged without filled vias)
    # Only genuine small-SMD wicking risk penalizes Q3; large thermal EPADs are reported separately.
    q3 -= min(3.5, m.get("via_in_small_smd_pad_count", m.get("via_in_smd_pad_count", 0)) * 0.10)
    q3 -= min(2.0, m["dangling_vias"] * 0.4)
    q3 -= min(1.0, m["dangling_tracks"] * 0.15)
    q3 = _clamp10(q3)

    # Q4: Topology, Wirelength Efficiency & 3W Crosstalk (Bogatin / Feranec)
    det = m["detour_ratio_signal"] if m["mst_signal_lb_mm"] > 5.0 else m["detour_ratio_total"]
    q4 = 10.0
    if det > 1.25:
        q4 -= (det - 1.25) * 3.0
    elif det < 0.70 and m["unconnected_count"] > 0:
        q4 -= 2.5
    # Normalize 3W exposure relative to total signal wirelength
    c3w_ratio = m["parallel_3w_violation_mm"] / max(m["signal_wirelength_mm"], 10.0)
    q4 -= min(4.0, c3w_ratio * 3.0)
    stub_ratio = m["tiny_stub_segs"] / max(m["total_segs"], 1)
    q4 -= min(2.0, stub_ratio * 4.0)
    q4 = _clamp10(q4)

    # Q5: Manufacturing & Assembly Yield (DFM / DFA)
    q5 = 10.0
    q5 -= min(4.0, m["acute_angle_count"] * 0.15)
    q5 -= min(3.5, m["starved_thermal_errors"] * 0.45)
    q5 -= min(3.0, m["edge_clearance_errors"] * 0.8)
    q5 -= min(2.0, m["duplicate_overlap_segs"] * 0.15)
    q5 = _clamp10(q5)

    # Q6: Power Distribution & Engineering Iteration Agility
    p_score = 7.0
    if m["power_width_ratio"] >= 1.5:
        p_score += 2.0
    elif m["power_width_ratio"] >= 1.15:
        p_score += 1.0
    p_score -= min(5.0, m["power_unconnected"] * 0.6)
    p_score = max(0.0, min(9.0, p_score))

    wc = m.get("wall_clock_s")
    if wc is None:
        agility = 0.0  # manual / pre-existing (hours/days of layout work, not instant iteration)
    elif wc <= 1.0:
        agility = 1.0
    elif wc <= 10.0:
        agility = 0.85
    elif wc <= 60.0:
        agility = 0.45
    else:
        agility = 0.15
    q6 = _clamp10(p_score + agility)

    scores = {
        "q1_completeness_drc": q1,
        "q2_return_path_planes": q2,
        "q3_via_discipline": q3,
        "q4_topology_crosstalk": q4,
        "q5_dfm_yield": q5,
        "q6_power_agility": q6,
    }
    overall = sum(scores[k] * w for k, w in PILLAR_WEIGHTS.items())
    if m["overlapping_drills"] > 0 or m["geometric_drc_errors"] > 0:
        overall = min(overall, 5.5)
    overall = round(overall, 2)

    clean_pass = _is_clean_pass(m)
    if clean_pass and overall >= 9.0:
        grade = "A+ / Production Sign-Off"
    elif clean_pass and overall >= 8.5:
        grade = "A / Sign-Off Ready"
    elif not clean_pass and overall >= 7.0:
        grade = "B+ / Near-Sign-Off (Open/DRC Remaining)"
    elif overall >= 7.0:
        grade = "Strong First-Pass Draft"
    elif overall >= 5.0:
        grade = "Needs Targeted Rework"
    else:
        grade = "Blocked / Do Not Fab"

    _rpc = m.get("return_via_coverage_pct")
    _rpc_s = f"{_rpc}%" if _rpc is not None else "n/a (no inner GND plane)"

    answers = {
        "q1_completeness_drc": (
            f"unconn={m['unconnected_count']}, geo_drc={m['geometric_drc_errors']}, "
            f"starved_thermal={m['starved_thermal_errors']}, ovlp_drills={m['overlapping_drills']}, "
            f"hole_warns={m['hole_warnings']}, CP={m['clean_pass']}"
        ),
        "q2_return_path_planes": (
            f"inner_foreign={m['inner_plane_foreign_segs']} segs ({m['inner_plane_foreign_pct']}% WL), "
            f"outer_sig={m['outer_signal_share_pct']}%, gnd_unconn={m['gnd_unconnected']}, "
            f"return_via_cov={_rpc_s} "
            f"(missing={m.get('signal_vias_missing_return', 0)})"
            if m["num_layers"] >= 3 and m["dominant_plane_nets"]
            else f"2L balance={m['layer_balance_2l']}, ortho={m['ortho_discipline_2l']}, gnd_unconn={m['gnd_unconnected']}, "
            f"return_via_cov={_rpc_s}"
        ),
        "q3_via_discipline": (
            f"sig_vias={m['signal_vias']} ({m['signal_vias_per_airwire']}/airwire), "
            f"pwr_gnd_vias={m['power_gnd_vias']}, via_in_smd={m.get('via_in_small_smd_pad_count', m.get('via_in_smd_pad_count', 0))}, "
            f"via_in_epad={m.get('via_in_epad_count', 0)}, "
            f"dangling_vias={m['dangling_vias']}"
        ),
        "q4_topology_crosstalk": (
            f"wl={m['total_wirelength_mm']}mm, detour_sig={m['detour_ratio_signal']}x, "
            f"3w_exposure={m['parallel_3w_violation_mm']}mm, tiny_stubs={m['tiny_stub_segs']}"
        ),
        "q5_dfm_yield": (
            f"acute_<85deg={m['acute_angle_count']}, starved_thermal={m['starved_thermal_errors']}, "
            f"edge_err={m['edge_clearance_errors']}, dup_ovlp={m['duplicate_overlap_segs']}"
        ),
        "q6_power_agility": (
            f"pwr_w_ratio={m['power_width_ratio']}x ({m['power_avg_width_mm']}/{m['signal_avg_width_mm']}mm), "
            f"pwr_unconn={m['power_unconnected']}, wall={m.get('wall_clock_s')}s, e2e_wall={m.get('e2e_wall_clock_s')}s"
            + (f" ({m['speedup_vs_freerouting']}x router vs FR)" if m.get("speedup_vs_freerouting") else "")
            + (f" ({m['e2e_speedup_vs_freerouting']}x e2e vs FR)" if m.get("e2e_speedup_vs_freerouting") else "")
        ),
    }

    return {
        "pillars": scores,
        "overall_score": overall,
        "grade": grade,
        "clean_pass": clean_pass,
        "schema_version": SCHEMA_VERSION,
        "ee_review_answers": answers,
        "hard_cap_triggered": (m["overlapping_drills"] > 0 or m["geometric_drc_errors"] > 0 or m["unconnected_count"] > 10),
    }


def evaluate_board(
    pcb_path: Path,
    label: str = "candidate",
    pro_path: Path | None = None,
    dru_path: Path | None = None,
    wall_clock_s: float | None = None,
    freerouting_wall_s: float | None = None,
    e2e_wall_clock_s: float | None = None,
    freerouting_e2e_s: float | None = None,
) -> dict[str, Any]:
    metrics = extract_board_metrics(
        pcb_path, pro_path, dru_path, wall_clock_s, freerouting_wall_s, e2e_wall_clock_s=e2e_wall_clock_s,
        freerouting_e2e_s=freerouting_e2e_s,
    )
    scoring = score_ee_metrics(metrics)
    return {
        "schema_version": SCHEMA_VERSION,
        "label": label,
        "pcb_path": str(pcb_path.resolve()),
        "metrics": metrics,
        "scoring": scoring,
    }


def decide_comparison(old_eval: dict[str, Any], new_eval: dict[str, Any]) -> dict[str, Any]:
    om = old_eval["metrics"]
    nm = new_eval["metrics"]
    os_ = old_eval["scoring"]
    ns_ = new_eval["scoring"]

    delta = round(ns_["overall_score"] - os_["overall_score"], 2)
    wins: list[str] = []
    regressions: list[str] = []
    blockers: list[str] = []

    if nm["overlapping_drills"] > 0:
        blockers.append(f"{nm['overlapping_drills']} overlapping physical drills in new output")
    if nm["geometric_drc_errors"] > 0:
        blockers.append(f"{nm['geometric_drc_errors']} geometric DRC errors in new output")

    # Hard sign-off gate: never ADOPT_NEW after losing CleanPass or introducing a DRC error.
    old_cp = _is_clean_pass(om)
    new_cp = _is_clean_pass(nm)
    hard_gate = False
    if old_cp and not new_cp:
        hard_gate = True
        regressions.append(
            f"CleanPass lost: old_clean_pass=True -> new_clean_pass=False "
            f"(unconnected={nm.get('unconnected_count')}, drc_errors_total={nm.get('drc_errors_total')}, "
            f"overlapping_drills={nm.get('overlapping_drills')}); ADOPT_NEW forbidden"
        )
    if nm.get("drc_errors_total", 0) > om.get("drc_errors_total", 0):
        hard_gate = True
        regressions.append(
            f"Introduced DRC errors: drc_errors_total increased "
            f"{om.get('drc_errors_total')} -> {nm.get('drc_errors_total')}; ADOPT_NEW forbidden"
        )

    if nm["unconnected_count"] < om["unconnected_count"]:
        wins.append(f"unconnected reduced {om['unconnected_count']} -> {nm['unconnected_count']}")
    elif nm["unconnected_count"] > om["unconnected_count"]:
        regressions.append(f"unconnected increased {om['unconnected_count']} -> {nm['unconnected_count']}")

    if nm["drc_errors_total"] < om["drc_errors_total"]:
        wins.append(f"DRC errors reduced {om['drc_errors_total']} -> {nm['drc_errors_total']}")
    elif nm["drc_errors_total"] > om["drc_errors_total"]:
        regressions.append(f"DRC errors increased {om['drc_errors_total']} -> {nm['drc_errors_total']}")

    if nm["inner_plane_foreign_pct"] + 0.5 < om["inner_plane_foreign_pct"]:
        wins.append(
            f"inner-plane cuts reduced {om['inner_plane_foreign_pct']}% -> {nm['inner_plane_foreign_pct']}%"
        )
    elif nm["inner_plane_foreign_pct"] > om["inner_plane_foreign_pct"] + 1.0:
        regressions.append(
            f"inner-plane cuts increased {om['inner_plane_foreign_pct']}% -> {nm['inner_plane_foreign_pct']}%"
        )

    _ov = om.get("via_in_small_smd_pad_count", om.get("via_in_smd_pad_count", 0))
    _nv = nm.get("via_in_small_smd_pad_count", nm.get("via_in_smd_pad_count", 0))
    if _nv < _ov:
        wins.append(f"via-in-SMD-pad reduced {_ov} -> {_nv}")
    elif _nv > _ov + 3:
        regressions.append(f"via-in-SMD-pad increased {_ov} -> {_nv}")

    if nm["acute_angle_count"] < om["acute_angle_count"]:
        wins.append(f"acute angles (<85 deg) reduced {om['acute_angle_count']} -> {nm['acute_angle_count']}")
    elif nm["acute_angle_count"] > om["acute_angle_count"] + 5:
        regressions.append(f"acute angles increased {om['acute_angle_count']} -> {nm['acute_angle_count']}")

    if nm["parallel_3w_violation_mm"] + 5.0 < om["parallel_3w_violation_mm"]:
        wins.append(
            f"3W crosstalk exposure reduced {om['parallel_3w_violation_mm']}mm -> {nm['parallel_3w_violation_mm']}mm"
        )
    elif nm["parallel_3w_violation_mm"] > om["parallel_3w_violation_mm"] + 10.0:
        regressions.append(
            f"3W crosstalk exposure increased {om['parallel_3w_violation_mm']}mm -> {nm['parallel_3w_violation_mm']}mm"
        )

    if nm.get("speedup_vs_freerouting") and nm["speedup_vs_freerouting"] >= 2.0:
        wins.append(f"{nm['speedup_vs_freerouting']}x faster wall-clock vs Freerouting")

    if blockers:
        decision = "BLOCKED"
        action = "Fix geometric DRC / overlapping drills before using new output."
    elif hard_gate:
        if delta < -0.5:
            decision = "KEEP_OLD"
            action = "Retain existing routing; hard sign-off gate tripped (see regressions)."
        else:
            decision = "HYBRID_INCREMENTAL"
            action = "Lock curated power/plane/thermal copper from existing board and route remaining signals incrementally; hard sign-off gate tripped (see regressions)."
    elif delta >= 0.15 and nm["unconnected_count"] <= om["unconnected_count"] and nm["geometric_drc_errors"] == 0:
        decision = "ADOPT_NEW"
        action = "Use new routing directly as primary draft / sign-off base."
    elif nm["unconnected_count"] == 0 and nm["drc_errors_total"] == 0 and delta >= -0.3:
        decision = "ADOPT_NEW"
        action = "Comparable EE quality at dramatically faster iteration speed; verify critical nets."
    elif abs(delta) <= 1.2 or (nm["unconnected_count"] <= om["unconnected_count"] + 2 and ns_["overall_score"] >= 6.5):
        decision = "HYBRID_INCREMENTAL"
        action = "Lock curated power/plane/thermal copper from existing board and route remaining signals incrementally."
    else:
        decision = "KEEP_OLD"
        action = "Retain existing routing; address listed regressions before replacing."

    return {
        "schema_version": SCHEMA_VERSION,
        "old_label": old_eval["label"],
        "new_label": new_eval["label"],
        "decision": decision,
        "old_score": os_["overall_score"],
        "new_score": ns_["overall_score"],
        "score_delta": delta,
        "pillar_deltas": {
            k: round(ns_["pillars"][k] - os_["pillars"][k], 2) for k in PILLAR_WEIGHTS
        },
        "wins": wins,
        "regressions": regressions,
        "blockers": blockers,
        "recommended_action": action,
    }


def make_handler():
    class DecisionHandler(BaseHTTPRequestHandler):
        def _send(self, code: int, payload: dict[str, Any]) -> None:
            raw = json.dumps(payload, indent=2).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def log_message(self, fmt: str, *args: Any) -> None:
            return

        def do_GET(self) -> None:  # noqa: N802
            if self.path == "/health":
                self._send(200, {"status": "ok", "schema_version": SCHEMA_VERSION, "pillars": EE_QUESTIONS})
            else:
                self._send(404, {"error": "not found"})

        def do_POST(self) -> None:  # noqa: N802
            try:
                length = int(self.headers.get("Content-Length", "0"))
                body = json.loads(self.rfile.read(length).decode("utf-8")) if length > 0 else {}
                if self.path == "/v1/evaluate":
                    res = evaluate_board(
                        Path(body["pcb_path"]),
                        label=body.get("label", "candidate"),
                        pro_path=Path(body["pro_path"]) if body.get("pro_path") else None,
                        dru_path=Path(body["dru_path"]) if body.get("dru_path") else None,
                        wall_clock_s=body.get("wall_clock_s"),
                        freerouting_wall_s=body.get("freerouting_wall_s"),
                        e2e_wall_clock_s=body.get("e2e_wall_clock_s"),
                    )
                    self._send(200, res)
                elif self.path == "/v1/compare":
                    old_ev = evaluate_board(
                        Path(body["old_pcb"]),
                        label=body.get("old_label", "old"),
                        wall_clock_s=body.get("old_wall_clock_s"),
                    )
                    new_ev = evaluate_board(
                        Path(body["new_pcb"]),
                        label=body.get("new_label", "new"),
                        wall_clock_s=body.get("new_wall_clock_s"),
                        freerouting_wall_s=body.get("old_wall_clock_s"),
                        e2e_wall_clock_s=body.get("new_e2e_wall_clock_s"),
                    )
                    self._send(200, {"decision": decide_comparison(old_ev, new_ev), "old": old_ev, "new": new_ev})
                else:
                    self._send(404, {"error": "not found"})
            except Exception as exc:  # noqa: BLE001
                self._send(400, {"error": str(exc)})

    return DecisionHandler


def run_suite(spec_path: Path, out_json: Path) -> int:
    spec = json.loads(spec_path.read_text(encoding="utf-8"))
    boards_out: dict[str, Any] = {}
    agg_scores: dict[str, list[float]] = collections.defaultdict(list)
    agg_pillars: dict[str, dict[str, list[float]]] = collections.defaultdict(lambda: collections.defaultdict(list))
    decisions_vs_fr: list[dict[str, Any]] = []
    decisions_vs_orig: list[dict[str, Any]] = []
    decisions_v3_vs_freerouting: list[dict[str, Any]] = []
    decisions_v3_vs_v2: list[dict[str, Any]] = []
    decisions_v3_vs_orig: list[dict[str, Any]] = []
    decisions_v4_vs_freerouting: list[dict[str, Any]] = []
    decisions_v4_vs_orig: list[dict[str, Any]] = []
    decisions_v4_vs_v2: list[dict[str, Any]] = []
    decisions_v4_vs_v3_splus: list[dict[str, Any]] = []

    for bname, bcfg in spec["boards"].items():
        pro = Path(bcfg["pro_path"]) if bcfg.get("pro_path") else None
        dru = Path(bcfg["dru_path"]) if bcfg.get("dru_path") else None
        fr_wall = bcfg.get("freerouting_wall_s")
        evals: dict[str, Any] = {}
        for label, ccfg in bcfg["candidates"].items():
            ev = evaluate_board(
                Path(ccfg["pcb_path"]),
                label=label,
                pro_path=pro,
                dru_path=dru,
                wall_clock_s=ccfg.get("wall_clock_s"),
                freerouting_wall_s=fr_wall if label.startswith("ours_") else None,
                e2e_wall_clock_s=ccfg.get("e2e_wall_clock_s"),
            )
            evals[label] = ev
            agg_scores[label].append(ev["scoring"]["overall_score"])
            for pk, pv in ev["scoring"]["pillars"].items():
                agg_pillars[label][pk].append(pv)
        comps: dict[str, Any] = {}
        if "freerouting_v2_6" in evals and "ours_v2" in evals:
            d_fr = decide_comparison(evals["freerouting_v2_6"], evals["ours_v2"])
            comps["ours_v2_vs_freerouting_v2_6"] = d_fr
            decisions_vs_fr.append({"board": bname, **d_fr})
        if "orig_existing" in evals and "ours_v2" in evals:
            d_orig = decide_comparison(evals["orig_existing"], evals["ours_v2"])
            comps["ours_v2_vs_orig_existing"] = d_orig
            decisions_vs_orig.append({"board": bname, **d_orig})
        if "ours_v3_splus" in evals:
            if "freerouting_v2_6" in evals:
                d_v3_fr = decide_comparison(evals["freerouting_v2_6"], evals["ours_v3_splus"])
                comps["ours_v3_splus_vs_freerouting_v2_6"] = d_v3_fr
                decisions_v3_vs_freerouting.append({"board": bname, **d_v3_fr})
            if "ours_v2" in evals:
                d_v3_v2 = decide_comparison(evals["ours_v2"], evals["ours_v3_splus"])
                comps["ours_v3_splus_vs_ours_v2"] = d_v3_v2
                decisions_v3_vs_v2.append({"board": bname, **d_v3_v2})
            if "orig_existing" in evals:
                d_v3_orig = decide_comparison(evals["orig_existing"], evals["ours_v3_splus"])
                comps["ours_v3_splus_vs_orig_existing"] = d_v3_orig
                decisions_v3_vs_orig.append({"board": bname, **d_v3_orig})
        if "ours_v4_wave1" in evals:
            for _base, _lst in (
                ("freerouting_v2_6", decisions_v4_vs_freerouting),
                ("orig_existing", decisions_v4_vs_orig),
                ("ours_v2", decisions_v4_vs_v2),
                ("ours_v3_splus", decisions_v4_vs_v3_splus),
            ):
                if _base in evals:
                    d_v4 = decide_comparison(evals[_base], evals["ours_v4_wave1"])
                    comps[f"ours_v4_wave1_vs_{_base}"] = d_v4
                    _lst.append({"board": bname, **d_v4})
        boards_out[bname] = {"evaluations": evals, "comparisons": comps}

    summary = {
        label: {
            "boards_count": len(vals),
            "avg_overall_score": round(sum(vals) / max(len(vals), 1), 2),
            "avg_pillars": {
                pk: round(sum(pvs) / max(len(pvs), 1), 2) for pk, pvs in agg_pillars[label].items()
            },
        }
        for label, vals in agg_scores.items()
    }
    report = {
        "schema_version": SCHEMA_VERSION,
        "license": "MIT OR Apache-2.0",
        "questions": EE_QUESTIONS,
        "summary": summary,
        "decisions_vs_freerouting": decisions_vs_fr,
        "decisions_vs_orig": decisions_vs_orig,
        "decisions_v3_vs_freerouting": decisions_v3_vs_freerouting,
        "decisions_v3_vs_v2": decisions_v3_vs_v2,
        "decisions_v3_vs_orig": decisions_v3_vs_orig,
        "decisions_v4_vs_freerouting": decisions_v4_vs_freerouting,
        "decisions_v4_vs_orig": decisions_v4_vs_orig,
        "decisions_v4_vs_v2": decisions_v4_vs_v2,
        "decisions_v4_vs_v3_splus": decisions_v4_vs_v3_splus,
        "boards": boards_out,
    }
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"Wrote {out_json} ({out_json.stat().st_size} bytes)")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Experienced-EE Routing Decision API (0-10)")
    ap.add_argument("--compare-suite", type=Path, default=None, help="JSON suite spec")
    ap.add_argument("--out-json", type=Path, default=Path("benchmarks/reports/ee_decision_results.json"))
    ap.add_argument("--serve", default=None, help="Run HTTP Decision API server on HOST:PORT")
    args = ap.parse_args()

    if args.serve:
        host, port_s = args.serve.rsplit(":", 1)
        srv = ThreadingHTTPServer((host, int(port_s)), make_handler())
        print(f"[routing_decision_api] listening on http://{host}:{port_s}")
        try:
            srv.serve_forever()
        except KeyboardInterrupt:
            pass
        return 0
    if args.compare_suite:
        return run_suite(args.compare_suite, args.out_json)
    ap.print_help()
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
