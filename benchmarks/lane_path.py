"""Deterministic single-layer escape probe, in mm. Requires NumPy and independent DRC."""
from collections import deque
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Window:
    origin: tuple = (144.185, 79.699)
    width: int = 800
    height: int = 796
    pitch: float = 0.025
    wire_gap: float = 0.1605  # Clearance + trace radius + sampling margin.

    def __post_init__(self):
        if (min(self.width, self.height) < 3 or self.width * self.height > 4_000_000
                or min(self.pitch, self.wire_gap) <= 0
                or not all(map(math.isfinite, (*self.origin, self.pitch, self.wire_gap)))):
            raise ValueError("Invalid escape window")

    def index(self, point):
        x, y = (round((p - o) / self.pitch) for p, o in zip(point, self.origin))
        if not (0 < x < self.width - 1 and 0 < y < self.height - 1):
            raise ValueError("Terminal outside usable window")
        return y * self.width + x

    def point(self, index):
        y, x = divmod(index, self.width)
        return [round(o + i * self.pitch, 5) for i, o in zip((x, y), self.origin)]


def _pad_layer(layer):
    if layer == "F.Cu":
        return 0
    if layer == "B.Cu":
        return 2
    if layer.startswith("In") and layer.endswith(".Cu") and layer[2:-3].isdigit():
        return 2 * (1 + int(layer[2:-3]))
    raise ValueError(f"Unknown copper layer {layer}")


def _mask(obstacles, net, layer, window):
    import numpy as np

    pad_layer = _pad_layer(layer)
    free = np.ones((window.height, window.width), dtype=bool)
    free[[0, -1], :] = False
    free[:, [0, -1]] = False

    def span(i, size, a, b, margin):
        low, high = sorted((a[i], b[i]))
        origin = window.origin[i]
        return slice(max(0, math.floor((low - margin - origin) / window.pitch)),
                     min(size, math.ceil((high + margin - origin) / window.pitch) + 1))

    for owner, kind, a, b, radius in obstacles:
        if owner == net or kind == "pad[]":
            continue
        pad = kind.startswith("pad[")
        if pad:
            if pad_layer not in map(int, kind[4:-1].split(",")):
                continue
        elif kind not in (layer, "via"):
            continue
        margin = window.wire_gap + radius
        xs = span(0, window.width, a, b, margin)
        ys = span(1, window.height, a, b, margin)
        if xs.start >= xs.stop or ys.start >= ys.stop:
            continue
        x = window.origin[0] + np.arange(xs.start, xs.stop)[None, :] * window.pitch
        y = window.origin[1] + np.arange(ys.start, ys.stop)[:, None] * window.pitch
        if pad:
            distance = np.hypot(np.maximum(0, np.maximum(a[0] - x, x - b[0])),
                                np.maximum(0, np.maximum(a[1] - y, y - b[1])))
        else:
            dx, dy = b[0] - a[0], b[1] - a[1]
            t = np.clip(((x - a[0]) * dx + (y - a[1]) * dy) / (dx * dx + dy * dy or 1), 0, 1)
            distance = np.hypot(x - a[0] - dx * t, y - a[1] - dy * t) - radius
        free[ys, xs] &= distance >= window.wire_gap
    return free.ravel().tolist()


def route(obstacles, net, layer, start, end, *, window=Window()):
    """Return sampled bends from end to start, or [] if unreachable.

    Obstacles are [net, layer/via/pad[layer IDs], a, b, radius]. Vias are
    through holes, pads are bounding boxes. Only grid points are checked.
    """
    source, goal = window.index(start), window.index(end)
    free = _mask(obstacles, net, layer, window)
    if not free[source] or not free[goal]:
        return []
    width = window.width
    offsets = (-1, 1, -width, width, width + 1, width - 1, 1 - width, -width - 1)
    queue = deque([source])
    parent = {source: None}
    free[source] = False
    while queue:
        cell = queue.popleft()
        if cell == goal:
            break
        for offset in offsets:
            neighbor = cell + offset
            if free[neighbor]:
                free[neighbor] = False
                parent[neighbor] = cell
                queue.append(neighbor)
    else:
        return []

    bends = [window.point(goal)]
    previous_step = None
    while cell != source:
        step = parent[cell] - cell
        if previous_step is not None and previous_step != step:
            bends.append(window.point(cell))
        previous_step = step
        cell = parent[cell]
    if goal != source:
        bends.append(window.point(source))
    return bends
