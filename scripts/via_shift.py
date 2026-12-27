"""Move one signal via inward to free its site for an adjacent plane drop."""
from bridge_escape import bridge, connect, xy


def corridor(drop, entry, anchor, neighbor, width, diameter, clearance):
    """Coordinates relative to the pad, with positive y toward the board interior."""
    x, y = drop
    ex, ey = entry
    ax, ay = anchor
    nx, ny = neighbor
    margin = 3_000
    spacing = (diameter + width) // 2 + clearance + margin
    ground_x = nx - spacing
    signal_x = ground_x - width - clearance - margin
    depart = ny - spacing
    shift = diameter + 5 * clearance // 2
    new_y = y + shift
    if not (0 < x < nx and ex < signal_x < ground_x < 0 and
            0 < depart < depart - ground_x < y - (x - ground_x) and
            0 < ey < ey + signal_x - ex < new_y - (x - signal_x) and
            0 < ay - new_y < ax - x and shift <= 1_000_000):
        raise ValueError("No monotone clearance corridor")
    ground = [(0, 0), (0, depart), (ground_x, depart - ground_x),
              (ground_x, y - x + ground_x), drop]
    incoming = [entry, (signal_x, ey + signal_x - ex),
                (signal_x, new_y - x + signal_x), (x, new_y)]
    outgoing = [(x, new_y), (x + ay - new_y, ay), anchor]
    return ground, incoming, outgoing


def shift_escape(api, board, target, signal, layer):
    start = xy(target.GetPosition())
    sx, sy = xy(signal.GetPosition())
    if sy != start[1] or sx == start[0] or target.GetNetCode() == signal.GetNetCode():
        raise ValueError("Expected distinct aligned pads")
    chain, vias, anchor = bridge(api, board, signal, layer, via_count=1)
    if len(chain) < 2:
        raise ValueError("Missing signal approach")
    via, incoming, outgoing = vias[0], chain[-2], chain[-1]
    drop = xy(via.GetPosition())
    if drop not in (xy(incoming.GetStart()), xy(incoming.GetEnd())):
        raise ValueError("Expected a single opposite-side segment")
    entry = next((p for p in (xy(incoming.GetStart()), xy(incoming.GetEnd())) if p != drop), None)
    if entry is None:
        raise ValueError("Degenerate approach")
    dx = 1 if sx < start[0] else -1
    dy = 1 if drop[1] > start[1] else -1

    def local(p):
        return ((p[0] - start[0]) * dx, (p[1] - start[1]) * dy)

    def world(p):
        return (start[0] + p[0] * dx, start[1] + p[1] * dy)

    width = incoming.GetWidth()
    diameter = via.GetWidth(layer)
    obstacles = [local(xy(t.GetPosition())) for t in board.GetTracks()
                 if t.Type() == api.PCB_VIA_T and t.IsOnLayer(layer)
                 and t.GetWidth(layer) == diameter
                 and t.GetNetCode() not in (signal.GetNetCode(), target.GetNetCode())]
    neighbor = min((p for p in obstacles if 0 < p[0] < diameter and 0 < p[1] < local(drop)[1]),
                   key=lambda p: (p[1], p[0]), default=None)
    if neighbor is None:
        raise ValueError("Missing adjacent via")
    paths = corridor(local(drop), local(entry), local(anchor), neighbor,
                     width, diameter, board.GetDesignSettings().m_MinClearance)
    ground, first, last = [[world(p) for p in path] for path in paths]
    other = outgoing.GetLayer()
    board.Delete(incoming)
    board.Delete(outgoing)
    via.SetPosition(api.VECTOR2I(*last[0]))
    new = api.PCB_VIA(board)
    new.SetPosition(api.VECTOR2I(*drop))
    new.SetWidth(diameter)
    new.SetDrill(via.GetDrillValue())
    new.SetNet(target.GetNet())
    board.Add(new)
    connect(api, board, width, target, layer, ground)
    connect(api, board, width, signal, layer, first)
    connect(api, board, width, signal, other, last)
