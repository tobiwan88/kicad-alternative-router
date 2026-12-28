"""Rank hypothetical signal removals by local escape at both pads (KiCad Python)."""
import argparse
from collections import defaultdict
from itertools import combinations
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from pad_connectivity import pad_components


class Access:
    """Each bit is one sample. The fixed mask includes a border against row wrapping."""

    def __init__(self, radius):
        self.size = w = radius * 2 + 3
        self.start = 1 << (w * w // 2)
        self.wire = defaultdict(int)
        self.via = defaultdict(int)
        self.edge = 0
        for i in range(w):
            for j in range(w):
                margin = min(i, j, w - 1 - i, w - 1 - j)
                if margin == 0:
                    self.wire[None] |= 1 << (i * w + j)
                elif margin == 1:
                    self.edge |= 1 << (i * w + j)

    def escape(self, removed):
        wire = via = 0
        for owner, mask in self.wire.items():
            if owner not in removed:
                wire |= mask
        for owner, mask in self.via.items():
            if owner not in removed:
                via |= mask
        reachable = self.start & ~wire
        while reachable:
            if reachable & (self.edge | ~via):
                return True
            row = reachable | reachable << 1 | reachable >> 1
            expanded = (row | row << self.size | row >> self.size) & ~wire
            if expanded == reachable:
                break
            reachable = expanded
        return False


def candidates(ends):
    names = sorted(set().union(*(e.wire.keys() | e.via.keys() for e in ends)) - {None})
    found = []
    for count in range(3):
        for removal in combinations(names, count):
            if any(set(prev) <= set(removal) for prev in found):
                continue
            if all(end.escape(removal) for end in ends):
                found.append(removal)
    return found


def smd_layer(pad):
    # KiCad GetLayer() can report F.Cu for a back-only SMD.
    layer, = pad.GetLayerSet().CuStack()
    return layer


def raster(board, pad, movable, pitch, wire_gap, via_gap):
    import pcbnew as api

    access = Access(2_500_000 // pitch)
    mid = access.size // 2
    pos = pad.GetPosition()
    layer = smd_layer(pad)
    left, top = pos.x - mid * pitch, pos.y - mid * pitch
    bounds = board.GetBoardEdgesBoundingBox()
    x_min, x_max = bounds.GetLeft(), bounds.GetRight()
    y_min, y_max = bounds.GetTop(), bounds.GetBottom()
    for i in range(1, access.size - 1):
        for j in range(1, access.size - 1):
            x, y = left + j * pitch, top + i * pitch
            gap = min(x - x_min, x_max - x, y - y_min, y_max - y)
            if gap < via_gap:
                access.via[None] |= 1 << (i * access.size + j)
            if gap < wire_gap:
                access.wire[None] |= 1 << (i * access.size + j)

    for item in [*board.GetTracks(), *(p for fp in board.GetFootprints() for p in fp.Pads())]:
        is_pad = item.Type() == api.PCB_PAD_T
        if is_pad and not item.GetLayerSet().CuStack():
            continue
        name = item.GetNetname()
        owner = name if not is_pad and name in movable else None
        planar = item.IsOnLayer(layer) and name != pad.GetNetname()
        box = item.GetBoundingBox()
        def span(lo, hi, origin):
            return range(max(1, (lo - via_gap - origin) // pitch),
                         min(access.size - 1, (hi + via_gap - origin) // pitch + 1))
        xs = span(box.GetLeft(), box.GetRight(), left)
        ys = span(box.GetTop(), box.GetBottom(), top)
        if not xs or not ys:
            continue
        if (is_pad and len(item.GetLayerSet().CuStack()) == 1
                and item.GetShape() == api.PAD_SHAPE_CIRCLE
                and box.GetWidth() == box.GetHeight()):
            ax = (box.GetLeft() + box.GetRight()) / 2
            ay = (box.GetTop() + box.GetBottom()) / 2
            dx = dy = 0
            norm = 1
            radius = box.GetWidth() / 2
        elif not is_pad and item.Type() in (api.PCB_TRACE_T, api.PCB_VIA_T):
            a, b = item.GetStart(), item.GetEnd()
            ax, ay = a.x, a.y
            dx, dy = b.x - ax, b.y - ay
            norm = dx * dx + dy * dy or 1
            radius = (item.GetWidth(item.TopLayer()) if item.Type() == api.PCB_VIA_T
                      else item.GetWidth()) / 2
        else:
            x1, x2, y1, y2 = box.GetLeft(), box.GetRight(), box.GetTop(), box.GetBottom()
            radius = None
        via_limit = ((radius or 0) + via_gap)**2
        wire_limit = ((radius or 0) + wire_gap)**2
        for i in ys:
            y = top + i * pitch
            for j in xs:
                x = left + j * pitch
                if radius is None:
                    dist = max(x1 - x, 0, x - x2)**2 + max(y1 - y, 0, y - y2)**2
                else:
                    t = min(1, max(0, ((x - ax)*dx + (y - ay)*dy) / norm))
                    dist = (x - ax - t * dx)**2 + (y - ay - t * dy)**2
                if dist < via_limit:
                    access.via[owner] |= 1 << (i * access.size + j)
                if planar and dist < wire_limit:
                    access.wire[owner] |= 1 << (i * access.size + j)
    return access


def rank(board, targets, allowed, pitch, wire_gap, via_gap):
    import pcbnew as api

    pads = defaultdict(list)
    for fp in board.GetFootprints():
        for p in fp.Pads():
            if p.GetNetCode() > 0:
                pads[p.GetNetname()].append(p)
    groups = pad_components(board, set(pads))
    fixed = {z.GetNetname() for z in board.Zones()}
    for t in board.GetTracks():
        if t.IsLocked() or t.Type() not in (api.PCB_TRACE_T, api.PCB_VIA_T):
            fixed.add(t.GetNetname())
    movable = {n for n in allowed - fixed if len(pads[n]) == 2 and len(groups[n]) == 1}
    for target in targets:
        if (target in fixed or len(pads[target]) != 2 or len(groups[target]) != 2
                or any(len(p.GetLayerSet().CuStack()) != 1 for p in pads[target])):
            raise ValueError(f"Expected open two-SMD signal: {target}")
        ends = [raster(board, p, movable, pitch, wire_gap, via_gap) for p in pads[target]]
        yield dict(target=target, minimal_removals=candidates(ends))


if __name__ == "__main__":
    import pcbnew
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("board", type=Path)
    parser.add_argument("targets", nargs="+")
    parser.add_argument("--allow", nargs="+", required=True, help="Eligible unconstrained signals")
    parser.add_argument("--pitch-um", type=int, default=50)
    parser.add_argument("--wire-gap-um", type=int, required=True, help="Clearance plus trace radius")
    parser.add_argument("--via-gap-um", type=int, required=True, help="Clearance plus via radius")
    args = parser.parse_args()
    if not (25 <= args.pitch_um <= 250 and 0 < args.wire_gap_um <= args.via_gap_um):
        parser.error("Expected pitch 25..250 µm and positive gaps with wire <= via")
    pcb = pcbnew.LoadBoard(str(args.board.resolve()))
    print(json.dumps(list(rank(pcb, args.targets, set(args.allow), args.pitch_um * 1000,
                               args.wire_gap_um * 1000, args.via_gap_um * 1000))))
