"""Plan a same-side bypass around an opposite-side pad's plane drop."""


def bypass(start, target, first, anchor, clearance):
    """Return a plane drop and a monotone 45-degree bypass in board coordinates."""
    x, y = start
    if first[1] == y and first[0] != x:
        drop, path = bypass(*(pt[::-1] for pt in (start, target, first, anchor)), clearance)
        return drop[::-1], [pt[::-1] for pt in path]
    if first[0] != x or first[1] == y or target[1] != y or target[0] == x:
        raise ValueError("Expected aligned pad row and perpendicular escape")
    sx = 1 if x > target[0] else -1
    sy = 1 if first[1] > y else -1
    gap = abs(x - target[0])
    depth = abs(first[1] - y)
    run = (anchor[0] - x) * sx
    rise = (anchor[1] - y) * sy
    offset = clearance - gap
    elbow = rise - (run - offset)
    if not (0 < offset < run and clearance < depth < elbow and rise <= 5_000_000):
        raise ValueError("No bounded outward bypass")
    # Perpendicular distance from the via to the first diagonal.
    if (gap + clearance) ** 2 < 2 * clearance ** 2:
        raise ValueError("First diagonal cuts the via clearance circle")
    path = [(0, 0), (0, depth - clearance), (offset, depth - clearance + offset),
            (offset, elbow), (run, rise)]
    return (target[0], first[1]), [(x + sx * u, y + sy * v) for u, v in path]


def xy(v):
    return v.x, v.y


def bridge(api, board, signal, layer, via_count=2):
    tracks = [t for t in board.GetTracks() if t.GetNetCode() == signal.GetNetCode()]
    current = xy(signal.GetPosition())
    chain, vias = [], []
    while len(chain) < 24:
        adjacent = [t for t in tracks if current in (xy(t.GetStart()), xy(t.GetEnd()))]
        at = [t for t in adjacent if t.Type() == api.PCB_VIA_T]
        if at:
            if len(at) != 1 or not chain:
                raise ValueError("Ambiguous via")
            via = at[0]
            if not (via.IsOnLayer(api.F_Cu) and via.IsOnLayer(api.B_Cu)):
                raise ValueError("Expected through via")
            if len(vias) == via_count:
                return chain, vias, current
            if via.IsLocked() or len(adjacent) != 2:
                raise ValueError("Locked or branched bridge")
            vias.append(via)
            tracks.remove(via)
            adjacent.remove(via)
            layer = api.F_Cu if layer == api.B_Cu else api.B_Cu
        if len(adjacent) != 1:
            raise ValueError("Expected simple chain")
        t = adjacent[0]
        if t.IsLocked() or t.Type() != api.PCB_TRACE_T or t.GetLayer() != layer:
            raise ValueError("Unsupported trace")
        if chain and t.GetWidth() != chain[0].GetWidth():
            raise ValueError("Mixed widths")
        chain.append(t)
        tracks.remove(t)
        a, b = xy(t.GetStart()), xy(t.GetEnd())
        current = b if a == current else a
        if sum((a-b)**2 for a, b in zip(current, xy(signal.GetPosition()))) > 5_000_000**2:
            raise ValueError("Outside local window")
    raise ValueError("Bridge too long")


def connect(api, board, width, pad, side, points):
    for a, b in zip(points, points[1:]):
        track = api.PCB_TRACK(board)
        track.SetLayer(side)
        track.SetWidth(width)
        track.SetStart(api.VECTOR2I(*a))
        track.SetEnd(api.VECTOR2I(*b))
        track.SetNet(pad.GetNet())
        board.Add(track)


def apply_bypass(api, board, target, signal):
    if any(p.GetAttribute() != api.PAD_ATTRIB_SMD for p in (target, signal)):
        raise ValueError("Expected SMD pads")
    if min(target.GetNetCode(), signal.GetNetCode()) <= 0 or target.GetNetCode() == signal.GetNetCode():
        raise ValueError("Expected distinct assigned nets")
    front, back = api.F_Cu, api.B_Cu
    sides = [list(p.GetLayerSet().CuStack()) for p in (target, signal)]
    if sides[0] == sides[1] and sides[0] in ([front], [back]):
        from via_shift import shift_escape
        return shift_escape(api, board, target, signal, sides[0][0])
    if sides not in ([[front], [back]], [[back], [front]]):
        raise ValueError("Expected opposite SMD pads")
    chain, vias, anchor = bridge(api, board, signal, sides[1][0])
    width = chain[0].GetWidth()
    radius = vias[0].GetWidth(sides[1][0]) // 2
    clearance = radius + width // 2 + board.GetDesignSettings().m_MinClearance
    # Round up to a 25 um step. KiCad checks the full rule set.
    clearance = ((clearance + 24999) // 25000) * 25000
    drop, path = bypass(xy(signal.GetPosition()), xy(target.GetPosition()),
                        xy(vias[0].GetPosition()), anchor, clearance)
    for t in [*chain, vias[1]]:
        board.Delete(t)
    vias[0].SetPosition(api.VECTOR2I(*drop))
    vias[0].SetNet(target.GetNet())

    connect(api, board, width, target, sides[0][0], [xy(target.GetPosition()), drop])
    connect(api, board, width, signal, sides[1][0], path)
