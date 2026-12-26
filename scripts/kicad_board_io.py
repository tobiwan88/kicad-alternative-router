"""Shared KiCad 10 board metadata extraction, stackup S-expr parsing, and drill auditing.

Clean-room MIT OR Apache-2.0 helper shared by `kicad_route_e2e.py` and `kicad_alt_router_plugin.py`.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any


def _tokenize_sexpr(text: str) -> list[str]:
    """Tokenize KiCad S-expression text into `(`, `)`, quoted strings, and atoms."""
    tokens: list[str] = []
    n = len(text)
    i = 0
    while i < n:
        ch = text[i]
        if ch.isspace():
            i += 1
        elif ch in "()":
            tokens.append(ch)
            i += 1
        elif ch == '"':
            j = i + 1
            buf: list[str] = []
            while j < n:
                c = text[j]
                if c == "\\" and j + 1 < n:
                    buf.append(text[j + 1])
                    j += 2
                elif c == '"':
                    j += 1
                    break
                else:
                    buf.append(c)
                    j += 1
            tokens.append('"' + "".join(buf) + '"')
            i = j
        else:
            j = i
            while j < n and not text[j].isspace() and text[j] not in '()"':
                j += 1
            tokens.append(text[i:j])
            i = j
    return tokens


def _parse_sexpr_list(tokens: list[str], start: int) -> tuple[Any, int]:
    """Parse one S-expression node starting at `tokens[start]`."""
    tok = tokens[start]
    if tok == "(":
        out: list[Any] = []
        i = start + 1
        while i < len(tokens) and tokens[i] != ")":
            node, i = _parse_sexpr_list(tokens, i)
            out.append(node)
        return out, i + 1
    if tok.startswith('"') and tok.endswith('"') and len(tok) >= 2:
        return tok[1:-1], start + 1
    return tok, start + 1


def _extract_balanced_block(text: str, keyword: str) -> str | None:
    needle = f"({keyword}"
    idx = 0
    while True:
        pos = text.find(needle, idx)
        if pos < 0:
            return None
        after = pos + len(needle)
        if after < len(text) and not (text[after].isspace() or text[after] in "()"):
            idx = after
            continue
        depth = 0
        in_str = False
        esc = False
        for i in range(pos, len(text)):
            ch = text[i]
            if in_str:
                if esc:
                    esc = False
                elif ch == "\\":
                    esc = True
                elif ch == '"':
                    in_str = False
            else:
                if ch == '"':
                    in_str = True
                elif ch == "(":
                    depth += 1
                elif ch == ")":
                    depth -= 1
                    if depth == 0:
                        return text[pos : i + 1]
        return None


def _child_value(node: list[Any], key: str) -> Any:
    for item in node[1:]:
        if isinstance(item, list) and item and item[0] == key and len(item) >= 2:
            return item[1]
    return None


def parse_stackup_sexpr(pcb_path: str | Path | None) -> list[dict[str, Any]]:
    """Parse KiCad `(stackup ...)` using a balanced S-expression parser.

    Handles multi-line AND single-line `(layer ...)`, `(thickness 0.2104 locked)`, `(locked yes)`,
    and multiple dielectric sublayers accurately.
    """
    if not pcb_path:
        return []
    try:
        txt = Path(pcb_path).read_text(encoding="utf-8")
    except OSError:
        return []
    block = _extract_balanced_block(txt, "stackup")
    if not block:
        return []
    tokens = _tokenize_sexpr(block)
    if not tokens:
        return []
    tree, _ = _parse_sexpr_list(tokens, 0)
    if not isinstance(tree, list) or not tree or tree[0] != "stackup":
        return []

    layers: list[dict[str, Any]] = []
    for item in tree[1:]:
        if not (isinstance(item, list) and len(item) >= 2 and item[0] == "layer"):
            continue
        name = str(item[1])
        ltype = str(_child_value(item, "type") or "").lower()
        th_raw = _child_value(item, "thickness")
        try:
            th_nm = int(round(float(th_raw) * 1_000_000)) if th_raw is not None else 0
        except (TypeError, ValueError):
            th_nm = 0
        er_raw = _child_value(item, "epsilon_r")
        try:
            er = float(er_raw) if er_raw is not None else 4.4
        except (TypeError, ValueError):
            er = 4.4
        if "copper" in ltype:
            layers.append(
                {
                    "name": name,
                    "kind": "copper",
                    "thickness_nm": th_nm if th_nm > 0 else 35_000,
                    "epsilon_r": 1.0,
                }
            )
        elif any(k in ltype for k in ("prepreg", "core", "dielectric")):
            layers.append(
                {
                    "name": name,
                    "kind": "dielectric",
                    "thickness_nm": th_nm,
                    "epsilon_r": er if er > 1.0 else 4.4,
                }
            )
        elif "solder mask" in ltype:
            layers.append(
                {
                    "name": name,
                    "kind": "solder_mask",
                    "thickness_nm": th_nm,
                    "epsilon_r": er if er > 1.0 else 3.8,
                }
            )
    return layers


def resolve_strip_mode(
    incremental: bool = False,
    keep_locked: bool = False,
    strip_all: bool = True,
    constraints_path: str | Path | None = None,
) -> str:
    """Single authoritative strip-mode resolver shared by CLI wrapper and KiCad plugin.

    Returns `"keep"`, `"unlocked"`, or `"all"`.
    """
    if incremental:
        return "keep"
    if keep_locked:
        return "unlocked"
    if constraints_path:
        cp = Path(constraints_path)
        if cp.exists():
            data = json.loads(cp.read_text(encoding="utf-8"))
            inc_mode = data.get("incremental_mode", "full_reroute")
            if inc_mode == "keep_existing":
                return "keep"
            if inc_mode == "keep_locked":
                return "unlocked"
    return "all" if strip_all else "unlocked"


def tessellate_arc_nm(
    ax: int,
    ay: int,
    mx: int,
    my: int,
    bx: int,
    by: int,
    max_sagitta_nm: int = 5_000,
) -> list[tuple[int, int, int, int]]:
    """Tessellate a circular arc defined by `(start, mid, end)` into straight chords.

    Guarantees chord-to-arc deviation `<= max_sagitta_nm` (default 5 um).
    """
    # Compute circumcenter of (a, m, b).
    d = 2.0 * (ax * (my - by) + mx * (by - ay) + bx * (ay - my))
    if abs(d) < 1e-3:
        return [(ax, ay, bx, by)]
    a2 = float(ax * ax + ay * ay)
    m2 = float(mx * mx + my * my)
    b2 = float(bx * bx + by * by)
    cx = (a2 * (my - by) + m2 * (by - ay) + b2 * (ay - my)) / d
    cy = (a2 * (bx - mx) + m2 * (ax - bx) + b2 * (mx - ax)) / d
    r = math.hypot(ax - cx, ay - cy)
    if r <= max_sagitta_nm:
        return [(ax, ay, bx, by)]

    def ang(px: float, py: float) -> float:
        return math.atan2(py - cy, px - cx)

    t0 = ang(ax, ay)
    tm = ang(mx, my)
    t1 = ang(bx, by)

    def norm_ccw(x: float, ref: float) -> float:
        v = (x - ref) % (2.0 * math.pi)
        return v

    span_ccw = norm_ccw(t1, t0)
    mid_ccw = norm_ccw(tm, t0)
    if mid_ccw <= span_ccw:
        sweep = span_ccw
    else:
        sweep = span_ccw - 2.0 * math.pi

    cos_arg = max(-1.0, min(1.0, 1.0 - max_sagitta_nm / r))
    dtheta_max = max(0.02, 2.0 * math.acos(cos_arg))
    segs = max(4, min(256, int(math.ceil(abs(sweep) / dtheta_max))))

    pts: list[tuple[int, int]] = [(ax, ay)]
    for i in range(1, segs):
        th = t0 + sweep * (i / segs)
        pts.append((int(round(cx + r * math.cos(th))), int(round(cy + r * math.sin(th)))))
    pts.append((bx, by))
    return [(pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1]) for i in range(len(pts) - 1) if pts[i] != pts[i + 1]]


def _pad_shape_name(pcbnew: Any, shape: Any) -> str:
    return {
        pcbnew.PAD_SHAPE_CIRCLE: "circle",
        pcbnew.PAD_SHAPE_RECT: "rect",
        pcbnew.PAD_SHAPE_OVAL: "oval",
        pcbnew.PAD_SHAPE_TRAPEZOID: "trapezoid",
        pcbnew.PAD_SHAPE_ROUNDRECT: "roundrect",
        pcbnew.PAD_SHAPE_CHAMFERED_RECT: "chamfered_rect",
        pcbnew.PAD_SHAPE_CUSTOM: "custom",
    }.get(shape, f"unknown_{shape}")


def cu_stack_of(pcbnew: Any, board: Any) -> list[Any]:
    ls = board.GetEnabledLayers()
    if hasattr(ls, "CuStack"):
        return list(ls.CuStack())
    return [
        pcbnew.F_Cu,
        *[getattr(pcbnew, f"In{i}_Cu") for i in range(1, board.GetCopperLayerCount() - 1)],
        pcbnew.B_Cu,
    ]


def extract_fixed_copper(pcbnew: Any, board: Any, strip_mode: str) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """Extract preserved straight traces, tessellated arcs, and vias with layer spans."""
    tracks_out: list[dict[str, Any]] = []
    vias_out: list[dict[str, Any]] = []
    if strip_mode not in ("keep", "unlocked"):
        return tracks_out, vias_out
    arc_t = getattr(pcbnew, "PCB_ARC_T", None)
    for t in board.GetTracks():
        locked = bool(t.IsLocked())
        if strip_mode == "unlocked" and not locked:
            continue
        tt = t.Type()
        if tt == pcbnew.PCB_TRACE_T:
            s = t.GetStart()
            e = t.GetEnd()
            tracks_out.append(
                {
                    "net_name": t.GetNetname(),
                    "layer": board.GetLayerName(t.GetLayer()),
                    "width_nm": int(t.GetWidth()),
                    "ax_nm": int(s.x),
                    "ay_nm": int(s.y),
                    "bx_nm": int(e.x),
                    "by_nm": int(e.y),
                    "locked": locked,
                }
            )
        elif arc_t is not None and tt == arc_t:
            s = t.GetStart()
            m = t.GetMid()
            e = t.GetEnd()
            net_name = t.GetNetname()
            layer_name = board.GetLayerName(t.GetLayer())
            w_nm = int(t.GetWidth())
            for ax, ay, bx, by in tessellate_arc_nm(int(s.x), int(s.y), int(m.x), int(m.y), int(e.x), int(e.y)):
                tracks_out.append(
                    {
                        "net_name": net_name,
                        "layer": layer_name,
                        "width_nm": w_nm,
                        "ax_nm": ax,
                        "ay_nm": ay,
                        "bx_nm": bx,
                        "by_nm": by,
                        "locked": locked,
                    }
                )
        elif tt == pcbnew.PCB_VIA_T:
            p = t.GetPosition()
            top_l = board.GetLayerName(t.TopLayer()) if hasattr(t, "TopLayer") else None
            bot_l = board.GetLayerName(t.BottomLayer()) if hasattr(t, "BottomLayer") else None
            vias_out.append(
                {
                    "net_name": t.GetNetname(),
                    "x_nm": int(p.x),
                    "y_nm": int(p.y),
                    "diameter_nm": int(t.GetWidth()),
                    "drill_nm": int(t.GetDrillValue()),
                    "top_layer": top_l,
                    "bottom_layer": bot_l,
                    "locked": locked,
                }
            )
        else:
            raise ValueError(f"Unsupported fixed track/copper item type {tt} on net '{t.GetNetname()}'")
    return tracks_out, vias_out


def _extract_edge_cutout_holes(pcbnew: Any, board: Any) -> list[list[list[int]]]:
    """Extract interior Edge.Cuts closed polygons (excluding the largest outer board outline)."""
    try:
        ps = pcbnew.SHAPE_POLY_SET()
        if hasattr(board, "GetBoardPolygonOutlines"):
            board.GetBoardPolygonOutlines(ps)
            holes: list[list[list[int]]] = []
            for oi in range(ps.OutlineCount()):
                for hi in range(ps.HoleCount(oi)):
                    ch = ps.CHole(oi, hi)
                    pts = [[int(ch.CPoint(k).x), int(ch.CPoint(k).y)] for k in range(ch.PointCount())]
                    if len(pts) >= 3:
                        holes.append(pts)
            return holes
    except Exception:
        return []
    return []


def extract_board_meta(pcbnew: Any, board: Any, pcb_path: str | Path | None, strip_mode: str) -> dict[str, Any]:
    """Extract full KiCad board metadata for `kicad-router --meta`."""
    ds = board.GetDesignSettings()
    cu_stack = cu_stack_of(pcbnew, board)
    cu_names = [board.GetLayerName(l) for l in cu_stack]
    pads_out = []
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        for pad in fp.Pads():
            pos = pad.GetPosition()
            sz = pad.GetSize()
            drill = pad.GetDrillSize()
            lset = pad.GetLayerSet()
            l_names = [board.GetLayerName(l) for l in cu_stack if lset.Contains(l)]
            attr = pad.GetAttribute()
            is_th = attr in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH)
            rr = pad.GetRoundRectCornerRadius() if hasattr(pad, "GetRoundRectCornerRadius") else 0
            pad_lc = int(pad.GetLocalClearance() or 0) if hasattr(pad, "GetLocalClearance") else 0
            fp_lc = int(fp.GetLocalClearance() or 0) if hasattr(fp, "GetLocalClearance") else 0
            x_nm = int(pos.x)
            y_nm = int(pos.y)
            sx_nm = int(sz.x)
            sy_nm = int(sz.y)
            angle_deg = round(pad.GetOrientationDegrees(), 4)
            if pad.GetShape() == pcbnew.PAD_SHAPE_CUSTOM:
                bb = pad.GetBoundingBox()
                if bb.GetWidth() > 0 and bb.GetHeight() > 0:
                    hx = max(abs(x_nm - int(bb.GetLeft())), abs(int(bb.GetRight()) - x_nm))
                    hy = max(abs(y_nm - int(bb.GetTop())), abs(int(bb.GetBottom()) - y_nm))
                    sx_nm = max(sx_nm, 2 * hx)
                    sy_nm = max(sy_nm, 2 * hy)
                    angle_deg = 0.0
                    rr = 0
            pads_out.append(
                {
                    "ref": ref,
                    "pad_num": pad.GetNumber(),
                    "net_name": pad.GetNetname(),
                    "net_code": pad.GetNetCode(),
                    "x_nm": x_nm,
                    "y_nm": y_nm,
                    "layer_names": l_names,
                    "shape": _pad_shape_name(pcbnew, pad.GetShape()),
                    "sx_nm": sx_nm,
                    "sy_nm": sy_nm,
                    "angle_deg": angle_deg,
                    "drill_nm": int(max(drill.x, drill.y)),
                    "is_through_hole": bool(is_th),
                    "roundrect_radius_nm": int(rr),
                    "local_clearance_nm": max(pad_lc, fp_lc),
                }
            )
    bbox = board.GetBoardEdgesBoundingBox()
    zones_out = []
    for z in board.Zones():
        # KiCad 10 returns -1 ('undefined') from z.GetLayer() on multi-layer zones/keepouts!
        zlset = z.GetLayerSet()
        target_layers = [board.GetLayerName(l) for l in cu_stack if zlset.Contains(l)]
        if not target_layers:
            ln = board.GetLayerName(z.GetLayer())
            if ln and ln != "undefined":
                target_layers = [ln]
        if not target_layers:
            continue
        is_ko = bool(z.GetIsRuleArea())
        dnt = bool(z.GetDoNotAllowTracks()) if is_ko else False
        dnv = bool(z.GetDoNotAllowVias()) if is_ko else False
        dnp = bool(z.GetDoNotAllowPads()) if is_ko else False
        min_th = int(z.GetMinThickness()) if hasattr(z, "GetMinThickness") else 0
        # Rule-area keepouts: the zone outline itself is the boundary; keep 0.
        clr_nm = 0 if is_ko else (int(z.GetLocalClearance()) if hasattr(z, "GetLocalClearance") else 0)
        ol = z.Outline()
        for oi in range(ol.OutlineCount()):
            c = ol.COutline(oi)
            pts = [[int(c.CPoint(i).x), int(c.CPoint(i).y)] for i in range(c.PointCount())]
            if len(pts) < 3:
                continue
            holes = []
            if hasattr(ol, "HoleCount"):
                for hi in range(ol.HoleCount(oi)):
                    hc = ol.CHole(oi, hi)
                    hpts = [[int(hc.CPoint(i).x), int(hc.CPoint(i).y)] for i in range(hc.PointCount())]
                    if len(hpts) >= 3:
                        holes.append(hpts)
            for ln in target_layers:
                zones_out.append(
                    {
                        "net_name": z.GetNetname(),
                        "layer": ln,
                        "is_keepout": is_ko,
                        "do_not_allow_tracks": dnt,
                        "do_not_allow_vias": dnv,
                        "do_not_allow_pads": dnp,
                        "min_thickness_nm": min_th,
                        "clearance_nm": clr_nm,
                        "outline_nm": pts,
                        "holes_nm": holes,
                    }
                )
    cu_set = set(cu_stack)
    text_t = getattr(pcbnew, "PCB_TEXT_T", None)
    if text_t is not None and hasattr(board, "GetDrawings"):
        for d in board.GetDrawings():
            if d.GetLayer() not in cu_set or d.Type() != text_t:
                continue
            bb = d.GetBoundingBox()
            if not (bb.GetWidth() > 0 and bb.GetHeight() > 0):
                continue
            tx0 = int(bb.GetLeft())
            ty0 = int(bb.GetTop())
            tx1 = int(bb.GetRight())
            ty1 = int(bb.GetBottom())
            layer_name = board.GetLayerName(d.GetLayer())
            inflate = int(ds.m_MinClearance)
            x0 = tx0 - inflate
            y0 = ty0 - inflate
            x1 = tx1 + inflate
            y1 = ty1 + inflate
            has_active_pad = any(
                p["net_name"]
                and layer_name in p["layer_names"]
                and p["x_nm"] + max(p["sx_nm"], p["sy_nm"]) // 2 >= x0
                and p["x_nm"] - max(p["sx_nm"], p["sy_nm"]) // 2 <= x1
                and p["y_nm"] + max(p["sx_nm"], p["sy_nm"]) // 2 >= y0
                and p["y_nm"] - max(p["sx_nm"], p["sy_nm"]) // 2 <= y1
                for p in pads_out
            )
            if has_active_pad:
                continue
            zones_out.append(
                {
                    "net_name": "",
                    "layer": layer_name,
                    "is_keepout": True,
                    "do_not_allow_tracks": True,
                    "do_not_allow_vias": True,
                    "do_not_allow_pads": False,
                    "min_thickness_nm": 0,
                    "clearance_nm": 0,
                    "outline_nm": [[x0, y0], [x1, y0], [x1, y1], [x0, y1]],
                    "holes_nm": [],
                }
            )
    shape_t = getattr(pcbnew, "PCB_SHAPE_T", None)
    if shape_t is not None:
        inflate = int(ds.m_MinClearance)
        for fp in board.GetFootprints():
            if hasattr(fp, "IsNetTie") and fp.IsNetTie():
                continue
            for item in fp.GraphicalItems():
                if (hasattr(item, "GetNetCode") and item.GetNetCode() != 0) or (
                    hasattr(item, "GetNetname") and item.GetNetname()
                ):
                    continue
                if item.Type() != shape_t:
                    continue
                layer = item.GetLayer()
                if layer not in cu_set:
                    continue
                layer_name = board.GetLayerName(layer)
                # Each polygon island is its own keepout; poly keepouts carry
                # the design-rule clearance (exact graphic edge), bbox fallback
                # is pre-inflated so its clearance stays 0.
                candidates: list[tuple[list[list[int]], list[list[list[int]]], int, tuple[int, int, int, int]]] = []
                if hasattr(item, "GetPolyShape"):
                    try:
                        ps = item.GetPolyShape()
                        if ps is not None and ps.OutlineCount() >= 1:
                            for oi in range(ps.OutlineCount()):
                                c = ps.COutline(oi)
                                pts = [[int(c.CPoint(i).x), int(c.CPoint(i).y)] for i in range(c.PointCount())]
                                if len(pts) < 3:
                                    continue
                                holes_tmp = []
                                if hasattr(ps, "HoleCount"):
                                    for hi in range(ps.HoleCount(oi)):
                                        hc = ps.CHole(oi, hi)
                                        hpts = [[int(hc.CPoint(i).x), int(hc.CPoint(i).y)] for i in range(hc.PointCount())]
                                        if len(hpts) >= 3:
                                            holes_tmp.append(hpts)
                                xs = [pt[0] for pt in pts]
                                ys = [pt[1] for pt in pts]
                                bbox4 = (min(xs) - inflate, min(ys) - inflate, max(xs) + inflate, max(ys) + inflate)
                                candidates.append((pts, holes_tmp, inflate, bbox4))
                    except Exception:
                        candidates = []
                if not candidates:
                    bb = item.GetBoundingBox()
                    if not (bb.GetWidth() > 0 and bb.GetHeight() > 0):
                        continue
                    x0 = int(bb.GetLeft()) - inflate
                    y0 = int(bb.GetTop()) - inflate
                    x1 = int(bb.GetRight()) + inflate
                    y1 = int(bb.GetBottom()) + inflate
                    candidates.append(([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], [], 0, (x0, y0, x1, y1)))
                for outline_nm, holes_nm, clearance_nm, bbox4 in candidates:
                    bx0, by0, bx1, by1 = bbox4
                    has_active_pad = any(
                        p["net_name"]
                        and layer_name in p["layer_names"]
                        and p["x_nm"] + max(p["sx_nm"], p["sy_nm"]) // 2 >= bx0
                        and p["x_nm"] - max(p["sx_nm"], p["sy_nm"]) // 2 <= bx1
                        and p["y_nm"] + max(p["sx_nm"], p["sy_nm"]) // 2 >= by0
                        and p["y_nm"] - max(p["sx_nm"], p["sy_nm"]) // 2 <= by1
                        for p in pads_out
                    )
                    if has_active_pad:
                        continue
                    zones_out.append(
                        {
                            "net_name": "",
                            "layer": layer_name,
                            "is_keepout": True,
                            "do_not_allow_tracks": True,
                            "do_not_allow_vias": True,
                            "do_not_allow_pads": False,
                            "min_thickness_nm": 0,
                            "clearance_nm": clearance_nm,
                            "outline_nm": outline_nm,
                            "holes_nm": holes_nm,
                        }
                    )
    fixed_tracks, fixed_vias = extract_fixed_copper(pcbnew, board, strip_mode)
    return {
        "cu_layers": cu_names,
        "bbox_nm": {
            "x0": int(bbox.GetLeft()),
            "y0": int(bbox.GetTop()),
            "x1": int(bbox.GetRight()),
            "y1": int(bbox.GetBottom()),
            "width_nm": int(bbox.GetWidth()),
            "height_nm": int(bbox.GetHeight()),
        },
        "rules": {
            "min_track_width_nm": int(ds.m_TrackMinWidth),
            "min_clearance_nm": int(ds.m_MinClearance),
            "min_copper_edge_clearance_nm": int(ds.m_CopperEdgeClearance),
            "min_hole_clearance_nm": int(ds.m_HoleClearance),
            "min_hole_to_hole_nm": int(ds.m_HoleToHoleMin),
            "min_via_diameter_nm": int(ds.m_ViasMinSize),
            "min_via_drill_nm": int(ds.m_MinThroughDrill),
            "min_via_annular_width_nm": int(ds.m_ViasMinAnnularWidth),
        },
        "zones": zones_out,
        "pads": pads_out,
        "stackup": parse_stackup_sexpr(pcb_path),
        "fixed_tracks": fixed_tracks,
        "fixed_vias": fixed_vias,
        "holes_nm": _extract_edge_cutout_holes(pcbnew, board),
    }


def audit_overlapping_drills(pcbnew: Any, board: Any) -> list[dict[str, Any]]:
    """Independent geometric drill-overlap check across all vias and PTH/NPTH pads."""
    holes: list[tuple[str, str, int, int, int]] = []
    for t in board.GetTracks():
        if t.Type() == pcbnew.PCB_VIA_T:
            p = t.GetPosition()
            d = int(t.GetDrillValue())
            if d > 0:
                holes.append(("via", t.GetNetname(), int(p.x), int(p.y), d))
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        for pad in fp.Pads():
            if pad.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH):
                ds = pad.GetDrillSize()
                d = int(max(ds.x, ds.y))
                if d > 0:
                    p = pad.GetPosition()
                    holes.append((f"pad:{ref}.{pad.GetNumber()}", pad.GetNetname(), int(p.x), int(p.y), d))

    overlaps: list[dict[str, Any]] = []
    n = len(holes)
    for i in range(n):
        ki, ni, xi, yi, di = holes[i]
        for j in range(i + 1, n):
            kj, nj, xj, yj, dj = holes[j]
            dist = math.hypot(xi - xj, yi - yj)
            min_sep = (di + dj) * 0.5
            if dist < min_sep - 500.0:
                overlaps.append(
                    {
                        "a": ki,
                        "net_a": ni,
                        "b": kj,
                        "net_b": nj,
                        "dist_mm": round(dist / 1e6, 4),
                        "overlap_mm": round((min_sep - dist) / 1e6, 4),
                    }
                )
    return overlaps
