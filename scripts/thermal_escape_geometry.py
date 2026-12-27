"""Center a short pad escape on an isolated candidate before KiCad refill."""

MAX_REACH_NM = 2_000_000


def centered_path(start, via, first):
    # Preserve the first segment's axial reach, then join the via at 45 degrees.
    x, y = start
    dx, dy = via[0] - x, via[1] - y
    if abs(dy) > abs(dx):
        result = centered_path(start[::-1], via[::-1], first[::-1])
        return [point[::-1] for point in result]
    reach = first[0] - x
    if not dy or reach * dx <= 0 or abs(reach) >= abs(dx) - abs(dy):
        return []
    return [(first[0], y), (via[0] - (1 if dx > 0 else -1) * abs(dy), y)]


def xy(point):
    return point.x, point.y


def center_escape(api, board, pad):
    if pad.IsLocked() or pad.GetParentFootprint().IsLocked():
        raise ValueError("Locked pad or footprint")
    layer = pad.GetLayer()
    start = current = xy(pad.GetPosition())
    if pad.GetNetCode() <= 0:
        raise ValueError("Unassigned pad")
    tracks = [t for t in board.GetTracks() if t.GetNetCode() == pad.GetNetCode()
              and (t.IsOnLayer(layer) if t.Type() == api.PCB_VIA_T else t.GetLayer() == layer)]
    chain = []
    while True:
        touching = [t for t in tracks if current in (xy(t.GetStart()), xy(t.GetEnd()))]
        if len(touching) != 1:
            raise ValueError("Expected unbranched escape")
        track = touching[0]
        if track.Type() == api.PCB_VIA_T:
            if len(chain) not in (2, 3) or xy(track.GetPosition()) != current:
                raise ValueError("Invalid terminal via")
            break
        if len(chain) == 3:
            raise ValueError("No terminal via")
        if track.Type() != api.PCB_TRACE_T or track.IsLocked():
            raise ValueError("Expected unlocked straight track")
        if track.GetWidth() <= 0 or (chain and track.GetWidth() != chain[0][0].GetWidth()):
            raise ValueError("Expected uniform positive track width")
        tracks.remove(track)
        flipped = xy(track.GetEnd()) == current
        current = xy(track.GetStart() if flipped else track.GetEnd())
        if sum((a - b) ** 2 for a, b in zip(current, start)) > MAX_REACH_NM ** 2:
            raise ValueError("Escape exceeds 2 mm reach")
        chain.append((track, flipped, current))
    bends = centered_path(start, current, chain[0][2])
    if not bends:
        raise ValueError("No centered escape")
    points = [start, *bends[-(len(chain) - 1):], current]
    for i, (track, flipped, _) in enumerate(chain):
        track.SetStart(api.VECTOR2I(*points[i + int(flipped)]))
        track.SetEnd(api.VECTOR2I(*points[i + int(not flipped)]))
