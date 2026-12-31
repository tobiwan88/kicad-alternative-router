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


def remove_route_teardrops(board: Any, strip_mode: str) -> int:
    """Discard generated copper from a replaced route before DSN export or SES import."""
    if strip_mode != "all":
        return 0
    # A stale teardrop can reassign an imported via to the zone's net.
    obsolete = [zone for zone in board.Zones()
                if zone.IsTeardropArea() and not zone.GetIsRuleArea() and not zone.IsLocked()]
    for zone in obsolete:
        board.Delete(zone)
    return len(obsolete)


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


def _vec_xy(v: Any) -> tuple[int, int] | None:
    if v is None:
        return None
    if isinstance(v, (tuple, list)) and len(v) >= 2:
        try:
            return int(v[0]), int(v[1])
        except (TypeError, ValueError):
            return None
    try:
        return int(v.x), int(v.y)
    except (AttributeError, TypeError, ValueError):
        return None


def pad_shape_position_nm(pcbnew: Any, pad: Any, layer_ids: Any = ()) -> tuple[int, int]:
    """Copper-shape centre of a pad: `ShapePos()` including offset, else rotated `GetOffset()`.

    KiCad 10 needs a layer (`ShapePos(F_Cu)`); some bindings/mocks expose a
    no-arg form. The anchor/drill position (`GetPosition()`) is deliberately
    not returned here -- callers preserve it separately.
    """
    pos = _vec_xy(pad.GetPosition()) if hasattr(pad, "GetPosition") else None
    if pos is None:
        pos = (0, 0)
    fn = getattr(pad, "ShapePos", None)
    if callable(fn):
        layers: list[Any] = []
        for lay in layer_ids or ():
            if lay not in layers:
                layers.append(lay)
        for name in ("F_Cu", "B_Cu"):
            lay = getattr(pcbnew, name, None) if pcbnew is not None else None
            if lay is not None and lay not in layers:
                layers.append(lay)
        for lay in layers:
            try:
                sp = _vec_xy(fn(lay))
            except Exception:
                sp = None
            if sp is not None:
                return sp
        try:
            sp = _vec_xy(fn())
        except Exception:
            sp = None
        if sp is not None:
            return sp
    off_fn = getattr(pad, "GetOffset", None)
    if callable(off_fn):
        off = None
        try:
            off = _vec_xy(off_fn())
        except Exception:
            off = None
        if off is not None and off != (0, 0):
            ang = 0.0
            try:
                ang = float(pad.GetOrientationDegrees())
            except Exception:
                ang = 0.0
            rad = math.radians(ang)
            # KiCad board coords (y down): pad-local offset rotates with the pad.
            rx = off[0] * math.cos(rad) + off[1] * math.sin(rad)
            ry = -off[0] * math.sin(rad) + off[1] * math.cos(rad)
            return int(round(pos[0] + rx)), int(round(pos[1] + ry))
    return pos


def _rotated_pts(local: list[tuple[float, float]], cx: int, cy: int, angle_deg: float) -> list[tuple[int, int]]:
    rad = math.radians(angle_deg)
    cos_a, sin_a = math.cos(rad), math.sin(rad)
    return [(int(round(cx + x * cos_a + y * sin_a)), int(round(cy - x * sin_a + y * cos_a))) for x, y in local]


def pad_polygon_nm(pad: dict[str, Any]) -> list[tuple[int, int]]:
    """Real-shape outline (nm) for a `pads_out` dict: disc/stadium/rect/rounded-rect."""
    cx, cy = int(pad.get("x_nm", 0)), int(pad.get("y_nm", 0))
    sx, sy = float(pad.get("sx_nm", 0) or 0), float(pad.get("sy_nm", 0) or 0)
    hw, hh = sx / 2.0, sy / 2.0
    ang = float(pad.get("angle_deg", 0.0) or 0.0)
    shape = str(pad.get("shape", "rect")).lower()
    if shape == "circle":
        r = max(hw, hh)
        local = [(r * math.cos(2 * math.pi * i / 48), r * math.sin(2 * math.pi * i / 48)) for i in range(48)]
    elif shape == "oval":
        if sx >= sy:
            ax, r = abs(sx - sy) / 2.0, hh
            local = [(ax + r * math.cos(math.radians(-90 + 180 * i / 12)), r * math.sin(math.radians(-90 + 180 * i / 12))) for i in range(13)]
            local += [(-ax + r * math.cos(math.radians(90 + 180 * i / 12)), r * math.sin(math.radians(90 + 180 * i / 12))) for i in range(13)]
        else:
            ax, r = abs(sy - sx) / 2.0, hw
            local = [(r * math.cos(math.radians(0 + 180 * i / 12)), ax + r * math.sin(math.radians(0 + 180 * i / 12))) for i in range(13)]
            local += [(r * math.cos(math.radians(180 + 180 * i / 12)), -ax + r * math.sin(math.radians(180 + 180 * i / 12))) for i in range(13)]
    elif shape in ("roundrect", "chamfered_rect") and int(pad.get("roundrect_radius_nm", 0) or 0) > 0:
        r = min(float(pad["roundrect_radius_nm"]), hw, hh)
        local = []
        for ccx, ccy, a0 in ((hw - r, hh - r, 0), (-(hw - r), hh - r, 90), (-(hw - r), -(hh - r), 180), (hw - r, -(hh - r), 270)):
            local += [(ccx + r * math.cos(math.radians(a0 + 90 * i / 4)), ccy + r * math.sin(math.radians(a0 + 90 * i / 4))) for i in range(5)]
    else:
        local = [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)]
    pts = _rotated_pts(local, cx, cy, ang)
    # Drop a duplicated closing point but keep >=3 distinct points.
    if len(pts) > 1 and pts[0] == pts[-1]:
        pts.pop()
    return pts


def _on_segment(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> bool:
    if abs((bx - ax) * (py - ay) - (by - ay) * (px - ax)) > 1e-9:
        return False
    return min(ax, bx) - 1e-9 <= px <= max(ax, bx) + 1e-9 and min(ay, by) - 1e-9 <= py <= max(ay, by) + 1e-9


def _point_in_poly(px: float, py: float, poly: list[tuple[int, int]]) -> bool:
    if len(poly) < 3:
        return False
    inside = False
    n = len(poly)
    for i in range(n):
        ax, ay = poly[i]
        bx, by = poly[(i + 1) % n]
        if _on_segment(px, py, ax, ay, bx, by):
            return True
        if (ay > py) != (by > py) and px < (bx - ax) * (py - ay) / (by - ay) + ax:
            inside = not inside
    return inside


def _point_strictly_in_poly(px: float, py: float, poly: list[tuple[int, int]]) -> bool:
    if not _point_in_poly(px, py, poly):
        return False
    n = len(poly)
    return not any(_on_segment(px, py, *poly[i], *poly[(i + 1) % n]) for i in range(n))


def _point_in_poly_with_holes(pt: tuple[int, int], outline: list[tuple[int, int]], holes: list[list[tuple[int, int]]]) -> bool:
    if not _point_in_poly(pt[0], pt[1], outline):
        return False
    return not any(_point_strictly_in_poly(pt[0], pt[1], h) for h in holes if len(h) >= 3)


def _pt_seg_dist(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    if length2 <= 0:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _seg_intersect(a: tuple[int, int], b: tuple[int, int], c: tuple[int, int], d: tuple[int, int]) -> bool:
    def cross(o: tuple[int, int], p: tuple[int, int], q: tuple[int, int]) -> int:
        return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
    d1, d2, d3, d4 = cross(c, d, a), cross(c, d, b), cross(a, b, c), cross(a, b, d)
    if ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0)) and d1 and d2 and d3 and d4:
        return True
    return (
        (d1 == 0 and _on_segment(a[0], a[1], c[0], c[1], d[0], d[1]))
        or (d2 == 0 and _on_segment(b[0], b[1], c[0], c[1], d[0], d[1]))
        or (d3 == 0 and _on_segment(c[0], c[1], a[0], a[1], b[0], b[1]))
        or (d4 == 0 and _on_segment(d[0], d[1], a[0], a[1], b[0], b[1]))
    )


def _seg_seg_dist(a: tuple[int, int], b: tuple[int, int], c: tuple[int, int], d: tuple[int, int]) -> float:
    if _seg_intersect(a, b, c, d):
        return 0.0
    return min(
        _pt_seg_dist(a[0], a[1], c[0], c[1], d[0], d[1]),
        _pt_seg_dist(b[0], b[1], c[0], c[1], d[0], d[1]),
        _pt_seg_dist(c[0], c[1], a[0], a[1], b[0], b[1]),
        _pt_seg_dist(d[0], d[1], a[0], a[1], b[0], b[1]),
    )


def polygons_overlap_nm(
    a_poly: list[tuple[int, int]],
    outline: list[tuple[int, int]],
    holes: list[list[tuple[int, int]]] | None = None,
    clearance_nm: int = 0,
) -> bool:
    """True iff polygon `a_poly` meets the hole-aware fill of outline/holes (within clearance)."""
    holes = [h for h in (holes or []) if len(h) >= 3]
    if len(a_poly) < 3 or len(outline) < 3:
        return False
    if any(_point_in_poly_with_holes(pt, outline, holes) for pt in a_poly):
        return True
    if any(_point_in_poly(pt[0], pt[1], a_poly) for pt in outline):
        return True
    graphic_rings = [outline, *holes]
    a_segs = [(a_poly[i], a_poly[(i + 1) % len(a_poly)]) for i in range(len(a_poly))]
    for ring in graphic_rings:
        for i in range(len(ring)):
            seg = (ring[i], ring[(i + 1) % len(ring)])
            for a in a_segs:
                if _seg_intersect(a[0], a[1], seg[0], seg[1]):
                    return True
                if clearance_nm > 0 and _seg_seg_dist(a[0], a[1], seg[0], seg[1]) <= clearance_nm:
                    return True
    return False


def pad_overlaps_graphic_nm(pad: dict[str, Any], outline_nm: Any, holes_nm: Any = (), clearance_nm: int = 0, pad_poly: Any = None) -> bool:
    outline = [(int(p[0]), int(p[1])) for p in outline_nm if len(p) >= 2]
    holes = [[(int(p[0]), int(p[1])) for p in h if len(p) >= 2] for h in (holes_nm or ())]
    if pad_poly is None:
        pad_poly = pad_polygon_nm(pad)
    return polygons_overlap_nm(pad_poly, outline, holes, int(clearance_nm or 0))


def _any_pad_overlaps_graphic(pads_out: list[dict[str, Any]], pad_polys: list[list[tuple[int, int]]], layer_name: str, outline_nm: Any, holes_nm: Any, clearance_nm: int) -> bool:
    if not outline_nm:
        return False
    xs = [int(p[0]) for p in outline_nm]
    ys = [int(p[1]) for p in outline_nm]
    min_x, max_x, min_y, max_y = min(xs), max(xs), min(ys), max(ys)
    clr = int(clearance_nm or 0)
    for pad, poly in zip(pads_out, pad_polys):
        if not pad.get("net_name") or layer_name not in pad.get("layer_names", []):
            continue
        reach = math.hypot(float(pad.get("sx_nm", 0) or 0), float(pad.get("sy_nm", 0) or 0)) / 2.0 + clr
        if (
            pad["x_nm"] + reach < min_x or pad["x_nm"] - reach > max_x
            or pad["y_nm"] + reach < min_y or pad["y_nm"] - reach > max_y
        ):
            continue
        if pad_overlaps_graphic_nm(pad, outline_nm, holes_nm, clr, pad_poly=poly):
            return True
    return False


def shape_is_filled(item: Any) -> bool:
    """Filled PCB_SHAPE test (KiCad 10: `IsSolidFill()`; fall back to shape kind)."""
    for name in ("IsSolidFill", "IsFilled", "IsAnyFill"):
        fn = getattr(item, name, None)
        if callable(fn):
            try:
                return bool(fn())
            except Exception:
                continue
    try:
        shape = item.GetShape()
    except Exception:
        return hasattr(item, "GetPolyShape")
    if isinstance(shape, str):
        return shape.lower() in ("circle", "rect", "rectangle", "poly", "polygon")
    try:
        return int(shape) in (1, 3, 4)  # SHAPE_T_RECT / _CIRCLE / _POLY
    except (TypeError, ValueError):
        return False


def circle_polygon_nm(cx: int, cy: int, radius_nm: int) -> list[tuple[int, int]]:
    r = float(radius_nm)
    if r <= 0:
        return []
    # Chord sagitta <= 5 um, bounded tessellation (mirrors tessellate_arc_nm).
    step = max(0.02, 2.0 * math.acos(max(-1.0, min(1.0, 1.0 - 5_000.0 / r)))) if r > 5_000 else 0.5
    n = max(32, min(256, int(math.ceil(2 * math.pi / step))))
    return [(int(round(cx + r * math.cos(2 * math.pi * i / n))), int(round(cy + r * math.sin(2 * math.pi * i / n)))) for i in range(n)]


def _shape_circle_outline(item: Any) -> list[list[int]]:
    centre = None
    radius = 0
    for meth in ("GetCenter", "GetStart"):
        fn = getattr(item, meth, None)
        if callable(fn):
            try:
                centre = _vec_xy(fn())
            except Exception:
                centre = None
            if centre is not None:
                break
    try:
        radius = int(item.GetRadius())
    except Exception:
        radius = 0
    try:
        radius += int(item.GetWidth()) // 2
    except Exception:
        pass
    if centre is None or radius <= 0:
        try:
            bb = item.GetBoundingBox()
            radius = max(int(bb.GetWidth()), int(bb.GetHeight())) // 2
            centre = (int(bb.GetLeft()) + radius, int(bb.GetTop()) + radius) if centre is None else centre
            if radius <= 0:
                radius = int(bb.GetWidth()) // 2
        except Exception:
            return []
    if centre is None or radius <= 0:
        return []
    return [[x, y] for x, y in circle_polygon_nm(centre[0], centre[1], radius)]


Candidate = tuple[list[list[int]], list[list[list[int]]], int, tuple[int, int, int, int]]


def _poly_set_candidates(ps: Any, clearance_nm: int) -> list[Candidate]:
    out: list[Candidate] = []
    if ps is None or not hasattr(ps, "OutlineCount"):
        return out
    for oi in range(ps.OutlineCount()):
        c = ps.COutline(oi)
        pts = [[int(c.CPoint(i).x), int(c.CPoint(i).y)] for i in range(c.PointCount())]
        if len(pts) > 1 and pts[0] == pts[-1]:
            pts.pop()
        if len(pts) < 3:
            continue
        holes_tmp = []
        if hasattr(ps, "HoleCount"):
            for hi in range(ps.HoleCount(oi)):
                hc = ps.CHole(oi, hi)
                hpts = [[int(hc.CPoint(i).x), int(hc.CPoint(i).y)] for i in range(hc.PointCount())]
                if len(hpts) > 1 and hpts[0] == hpts[-1]:
                    hpts.pop()
                if len(hpts) >= 3:
                    holes_tmp.append(hpts)
        xs = [pt[0] for pt in pts]
        ys = [pt[1] for pt in pts]
        out.append((pts, holes_tmp, int(clearance_nm), (min(xs) - clearance_nm, min(ys) - clearance_nm, max(xs) + clearance_nm, max(ys) + clearance_nm)))
    return out


def shape_graphic_candidates(pcbnew: Any, item: Any, inflate_nm: int, exact_only: bool = False) -> list[Candidate]:
    """Exact-polygon candidates for a PCB_SHAPE graphic; bbox fallback unless `exact_only`."""
    inflate_nm = int(inflate_nm or 0)
    candidates: list[Candidate] = []
    try:
        shape_val: Any = item.GetShape()
    except Exception:
        shape_val = None
    poly_t = getattr(pcbnew, "SHAPE_T_POLY", 4) if pcbnew is not None else 4
    circle_t = getattr(pcbnew, "SHAPE_T_CIRCLE", 3) if pcbnew is not None else 3
    rect_t = getattr(pcbnew, "SHAPE_T_RECT", 1) if pcbnew is not None else 1
    if shape_val == poly_t and hasattr(item, "GetPolyShape"):
        try:
            candidates = _poly_set_candidates(item.GetPolyShape(), inflate_nm)
        except Exception:
            candidates = []
    if not candidates and (shape_val == circle_t or (isinstance(shape_val, str) and shape_val.lower() == "circle")):
        pts = _shape_circle_outline(item)
        if len(pts) >= 3:
            xs, ys = [p[0] for p in pts], [p[1] for p in pts]
            candidates = [(pts, [], inflate_nm, (min(xs) - inflate_nm, min(ys) - inflate_nm, max(xs) + inflate_nm, max(ys) + inflate_nm))]
    if not candidates and (shape_val == rect_t or (isinstance(shape_val, str) and shape_val.lower() in ("rect", "rectangle"))):
        # Rotated rectangles: the poly shape carries the true corners; the
        # axis-aligned bbox would over-cover concave neighbourhoods.
        if hasattr(item, "GetPolyShape"):
            try:
                candidates = _poly_set_candidates(item.GetPolyShape(), inflate_nm)
            except Exception:
                candidates = []
        if not candidates:
            try:
                bb = item.GetBoundingBox()
                x0, y0, x1, y1 = int(bb.GetLeft()), int(bb.GetTop()), int(bb.GetRight()), int(bb.GetBottom())
                if x1 > x0 and y1 > y0:
                    candidates = [([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], [], inflate_nm, (x0 - inflate_nm, y0 - inflate_nm, x1 + inflate_nm, y1 + inflate_nm))]
            except Exception:
                candidates = []
    if not candidates and not exact_only:
        try:
            bb = item.GetBoundingBox()
            if bb.GetWidth() > 0 and bb.GetHeight() > 0:
                x0 = int(bb.GetLeft()) - inflate_nm
                y0 = int(bb.GetTop()) - inflate_nm
                x1 = int(bb.GetRight()) + inflate_nm
                y1 = int(bb.GetBottom()) + inflate_nm
                candidates.append(([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], [], 0, (x0, y0, x1, y1)))
        except Exception:
            pass
    return candidates


def _graphic_item_id(item: Any) -> str | None:
    def clean(raw: Any) -> str | None:
        s = str(raw).strip()
        if not s:
            return None
        compact = s.strip("{}").replace("-", "").strip()
        if compact and all(c == "0" for c in compact):
            return None
        return s

    val = getattr(item, "m_Uuid", None)
    if val is not None:
        fn = getattr(val, "AsString", None)
        if callable(fn):
            try:
                return clean(fn())
            except Exception:
                pass
        try:
            got = clean(val)
            if got is not None:
                return got
        except Exception:
            pass
    for name in ("GetUUID", "GetUuid", "GetId"):
        fn = getattr(item, name, None)
        if callable(fn):
            try:
                got = fn()
            except Exception:
                continue
            if got is not None:
                inner = getattr(got, "AsString", None)
                if callable(inner):
                    try:
                        return clean(inner())
                    except Exception:
                        pass
                cleaned = clean(got)
                if cleaned is not None:
                    return cleaned
    return None


def _item_is_netted(item: Any) -> bool:
    fn = getattr(item, "GetNetCode", None)
    if callable(fn):
        try:
            if int(fn()) != 0:
                return True
        except Exception:
            pass
    fn = getattr(item, "GetNetname", None)
    if callable(fn):
        try:
            if fn():
                return True
        except Exception:
            pass
    return False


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
                    "diameter_nm": int(t.GetWidth(t.TopLayer())),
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


def _safe_zone_int(obj: Any, names: tuple[str, ...], default: int = 0) -> int:
    for name in names:
        try:
            v = getattr(obj, name, None)
            if v is None:
                continue
            if callable(v):
                v = v()
            if v is None:
                continue
            return int(v)
        except Exception:
            continue
    return default


_ZONE_CONNECTION_BY_INT = {
    -1: "inherited",
    0: "none",
    1: "thermal",
    2: "solid",
    3: "tht_thermal",
}

_ZONE_CONNECTION_BY_NAME = {
    "inherited": "inherited",
    "inherit": "inherited",
    "none": "none",
    "thermal": "thermal",
    "solid": "solid",
    "tht_thermal": "tht_thermal",
    "thtthermal": "tht_thermal",
    "tht_thermal_relief": "tht_thermal",
}


def zone_connection_name(value: Any, default: str) -> str:
    if isinstance(value, str):
        key = value.strip().lower().rsplit(".", 1)[-1].replace(" ", "_").replace("-", "_")
        if key in _ZONE_CONNECTION_BY_NAME:
            return _ZONE_CONNECTION_BY_NAME[key]
        try:
            ivalue = int(key)
        except Exception:
            return default
        return _ZONE_CONNECTION_BY_INT.get(ivalue, default)
    if isinstance(value, bool):
        return default
    try:
        return _ZONE_CONNECTION_BY_INT.get(int(value), default)
    except Exception:
        return default


def _safe_zone_connection(obj: Any, names: tuple[str, ...], default: str) -> str:
    for name in names:
        try:
            v = getattr(obj, name, None)
            if v is None:
                continue
            if callable(v):
                v = v()
            if v is None:
                continue
            return zone_connection_name(v, default)
        except Exception:
            continue
    return default


def pad_thermal_fields(pad: Any, footprint: Any = None) -> dict[str, Any]:
    getters = ("GetLocalZoneConnection", "GetZoneConnection")
    mode = _safe_zone_connection(pad, getters, "inherited")
    if mode == "inherited":
        mode = _safe_zone_connection(footprint, getters, "inherited")
    fields: dict[str, Any] = {"zone_connection": mode}
    for key, getters in (
        ("thermal_gap_nm", ("GetLocalThermalGapOverride", "GetThermalGap")),
        ("thermal_bridge_width_nm", ("GetLocalThermalSpokeWidthOverride", "GetLocalSpokeWidthOverride")),
    ):
        value = _safe_zone_int(pad, getters)
        if value > 0:
            fields[key] = value
    # Zero degrees is a real direction, unlike zero-width inherited dimensions.
    for getter in ("GetThermalSpokeAngleDegrees", "GetThermalSpokeAngle"):
        try:
            value = getattr(pad, getter)()
            degrees = float(value.AsDegrees() if hasattr(value, "AsDegrees") else value)
        except (AttributeError, TypeError, ValueError, RuntimeError, OverflowError):
            continue
        if math.isfinite(degrees):
            fields["thermal_spoke_angle_deg"] = degrees
            break
    return fields


def zone_thermal_fields(z: Any) -> dict[str, Any]:
    return {
        "thermal_gap_nm": _safe_zone_int(z, ("GetThermalReliefGap",)),
        "thermal_bridge_width_nm": _safe_zone_int(z, ("GetThermalReliefWidth",)),
        "min_thickness_nm": _safe_zone_int(z, ("GetMinThickness",)),
        "priority": _safe_zone_int(z, ("GetAssignedPriority", "GetPriority")),
        "thermal_min_spokes": 2,
        "pad_connection": _safe_zone_connection(z, ("GetPadConnection",), "thermal"),
    }


def _delay_to_fs_per_mm(entry: dict[str, Any]) -> int:
    if "delay_fs_per_mm" in entry:
        try:
            return int(entry["delay_fs_per_mm"])
        except Exception:
            return 0
    try:
        return int(round(float(entry.get("delay", 0) or 0) / 1000.0))
    except Exception:
        return 0


def _via_delay_to_fs_per_mm(profile: dict[str, Any]) -> int:
    if "via_prop_delay_fs_per_mm" in profile:
        try:
            return int(profile["via_prop_delay_fs_per_mm"])
        except Exception:
            return 0
    try:
        return int(round(float(profile.get("via_prop_delay", 0) or 0) / 1000.0))
    except Exception:
        return 0


def _int_field(entry: dict[str, Any], *keys: str) -> int:
    for k in keys:
        if k in entry:
            try:
                return int(entry[k])
            except Exception:
                return 0
    return 0


def _kicad_pro_candidates(board: Any, pcb_path: Any) -> list[Path]:
    out: list[Path] = []
    seen: set[str] = set()

    def _add(p: Any) -> None:
        try:
            if not p:
                return
            path = Path(str(p))
            if path.suffix == ".kicad_pro":
                cand = path
            else:
                cand = path.with_suffix(".kicad_pro")
            key = str(cand)
            if key not in seen:
                seen.add(key)
                out.append(cand)
        except Exception:
            return

    _add(pcb_path)
    try:
        fn = getattr(board, "GetFileName", None)
        if callable(fn):
            _add(fn())
        elif fn:
            _add(fn)
    except Exception:
        pass
    return out


def parse_tuning_profiles(
    board: Any = None, pcb_path: str | Path | None = None
) -> tuple[list[dict[str, Any]], dict[str, str]]:
    """Parse sibling ``.kicad_pro`` tuning profiles; never raises."""
    data: Any = None
    for cand in _kicad_pro_candidates(board, pcb_path):
        try:
            if cand.is_file():
                data = json.loads(cand.read_text(encoding="utf-8"))
                break
        except Exception:
            continue
    if not isinstance(data, dict):
        return [], {}
    try:
        tp = data.get("tuning_profiles")
        raw: Any = []
        if isinstance(tp, dict):
            raw = tp.get("tuning_profiles_impedance_geometric") or []
        elif isinstance(tp, list):
            raw = tp
        if not isinstance(raw, list):
            raw = []
        profiles: list[dict[str, Any]] = []
        for prof in raw:
            if not isinstance(prof, dict):
                continue
            entries_raw = prof.get("layer_entries") or prof.get("layers") or []
            if not isinstance(entries_raw, list):
                entries_raw = []
            entries: list[dict[str, Any]] = []
            for e in entries_raw:
                if not isinstance(e, dict):
                    continue
                entries.append(
                    {
                        "signal_layer": str(e.get("signal_layer") or e.get("layer") or ""),
                        "delay_fs_per_mm": _delay_to_fs_per_mm(e),
                        "width_nm": _int_field(e, "width_nm", "width"),
                        "diff_pair_gap_nm": _int_field(e, "diff_pair_gap_nm", "diff_pair_gap"),
                    }
                )
            profiles.append(
                {
                    "profile_name": str(prof.get("profile_name") or prof.get("name") or ""),
                    "enable_time_domain_tuning": bool(prof.get("enable_time_domain_tuning", False)),
                    "via_prop_delay_fs_per_mm": _via_delay_to_fs_per_mm(prof),
                    "layer_entries": entries,
                }
            )
        netclass_map: dict[str, str] = {}
        classes = (data.get("net_settings") or {}).get("classes") if isinstance(data.get("net_settings"), dict) else None
        if isinstance(classes, dict):
            for cname, cdef in classes.items():
                prof_name = ""
                if isinstance(cdef, dict):
                    prof_name = str(cdef.get("tuning_profile") or "")
                elif isinstance(cdef, str):
                    prof_name = cdef
                if prof_name:
                    netclass_map[str(cname)] = prof_name
        elif isinstance(classes, list):
            for cdef in classes:
                if not isinstance(cdef, dict):
                    continue
                cname = str(cdef.get("name") or "")
                prof_name = str(cdef.get("tuning_profile") or "")
                if cname and prof_name:
                    netclass_map[cname] = prof_name
        return profiles, netclass_map
    except Exception:
        return [], {}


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
            # Copper centre includes pad offset; anchor (drill) stays at GetPosition().
            shape_pos = pad_shape_position_nm(pcbnew, pad, [l for l in cu_stack if lset.Contains(l)])
            attr = pad.GetAttribute()
            is_th = attr in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH)
            rr = pad.GetRoundRectCornerRadius() if hasattr(pad, "GetRoundRectCornerRadius") else 0
            pad_lc = int(pad.GetLocalClearance() or 0) if hasattr(pad, "GetLocalClearance") else 0
            fp_lc = int(fp.GetLocalClearance() or 0) if hasattr(fp, "GetLocalClearance") else 0
            # SMD copper centre follows ShapePos (offset pads); PTH/NPTH keep
            # x_nm/y_nm at the drill anchor so hole-clearance stays centred.
            drill_nm = int(max(drill.x, drill.y))
            if drill_nm == 0:
                x_nm, y_nm = shape_pos
            else:
                x_nm, y_nm = int(pos.x), int(pos.y)
            drill_x_nm, drill_y_nm = int(pos.x), int(pos.y)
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
                    "drill_x_nm": drill_x_nm,
                    "drill_y_nm": drill_y_nm,
                    "layer_names": l_names,
                    "shape": _pad_shape_name(pcbnew, pad.GetShape()),
                    "sx_nm": sx_nm,
                    "sy_nm": sy_nm,
                    "angle_deg": angle_deg,
                    "drill_nm": drill_nm,
                    "is_through_hole": bool(is_th),
                    "is_npth": bool(attr == pcbnew.PAD_ATTRIB_NPTH),
                    "roundrect_radius_nm": int(rr),
                    "local_clearance_nm": max(pad_lc, fp_lc),
                    **pad_thermal_fields(pad, fp),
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
        thermal_fields = {} if is_ko else zone_thermal_fields(z)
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
                        **thermal_fields,
                    }
                )
    cu_set = set(cu_stack)
    pad_polys = [pad_polygon_nm(p) for p in pads_out]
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
            outline_nm = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
            if _any_pad_overlaps_graphic(pads_out, pad_polys, layer_name, outline_nm, [], 0):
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
                    "outline_nm": outline_nm,
                    "holes_nm": [],
                }
            )
    shape_t = getattr(pcbnew, "PCB_SHAPE_T", None)
    if shape_t is not None:
        inflate = int(ds.m_MinClearance)
        # Filled F.Mask/B.Mask graphics (e.g. PolarFire board circles) block the
        # matching outer copper layer; other layers keep the legacy Cu behaviour.
        mask_to_cu: dict[Any, str] = {}
        for mask_name, cu_const in (("F_Mask", "F_Cu"), ("B_Mask", "B_Cu")):
            mask_id = getattr(pcbnew, mask_name, None)
            cu_id = getattr(pcbnew, cu_const, None)
            if mask_id is not None and cu_id is not None:
                mask_to_cu[mask_id] = board.GetLayerName(cu_id)
        graphic_items: list[Any] = []
        if hasattr(board, "GetDrawings"):
            graphic_items.extend(board.GetDrawings())
        for fp in board.GetFootprints():
            if hasattr(fp, "IsNetTie") and fp.IsNetTie():
                continue
            if hasattr(fp, "GraphicalItems"):
                graphic_items.extend(fp.GraphicalItems())
        seen_item_ids: set[str] = set()
        seen_keepouts: set[tuple[Any, ...]] = set()
        for item in graphic_items:
            item_id = _graphic_item_id(item)
            if item_id is not None:
                if item_id in seen_item_ids:
                    continue
                seen_item_ids.add(item_id)
            try:
                if item.Type() != shape_t:
                    continue
                layer = item.GetLayer()
            except Exception:
                continue
            is_mask = layer in mask_to_cu
            if is_mask:
                if _item_is_netted(item) or not shape_is_filled(item):
                    continue
                layer_name = mask_to_cu[layer]
                candidates = shape_graphic_candidates(pcbnew, item, inflate, exact_only=True)
            elif layer in cu_set:
                if _item_is_netted(item):
                    continue
                layer_name = board.GetLayerName(layer)
                # Exact islands carry design-rule clearance; bbox fallback is
                # pre-inflated so its clearance stays 0 (legacy behaviour).
                candidates = shape_graphic_candidates(pcbnew, item, inflate, exact_only=False)
            else:
                continue
            for outline_nm, holes_nm, clearance_nm, _bbox4 in candidates:
                # Skip only on a real-shape overlap; the emitted keepout still
                # carries clearance_nm for downstream DRC expansion.
                if _any_pad_overlaps_graphic(pads_out, pad_polys, layer_name, outline_nm, holes_nm, 0):
                    continue
                keepout_key = (
                    layer_name,
                    tuple(tuple(pt) for pt in outline_nm),
                    tuple(tuple(tuple(pt) for pt in h) for h in holes_nm),
                    int(clearance_nm),
                )
                if keepout_key in seen_keepouts:
                    continue
                seen_keepouts.add(keepout_key)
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
    tuning_profiles, netclass_tuning_profiles = parse_tuning_profiles(board, pcb_path)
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
        "tuning_profiles": tuning_profiles,
        "netclass_tuning_profiles": netclass_tuning_profiles,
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
