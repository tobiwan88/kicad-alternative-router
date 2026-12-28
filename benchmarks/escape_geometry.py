"""KiCad geometry for disposable DDR5 escape experiments. Coordinates in nm."""
import json
from pathlib import Path
import subprocess


def xy(point):
    return [point.x, point.y]


def describe(api, item):
    if item.Type() == api.PCB_VIA_T:
        if (item.GetDrillValue() != 150000 or item.TopLayer() != api.F_Cu
                or item.BottomLayer() != api.B_Cu or item.GetWidth(api.F_Cu) != 450000):
            raise ValueError("Unexpected via stack")
        return ["via", *xy(item.GetPosition())]
    if item.Type() != api.PCB_TRACE_T or item.GetWidth() != 120000:
        raise ValueError("Expected 120 µm straight trace")
    a, b = sorted([xy(item.GetStart()), xy(item.GetEnd())])
    return [item.GetLayerName(), *a, *b]


def insert(api, board, name, row):
    layer, x, y, *end = row
    if layer == "via":
        item = api.PCB_VIA(board)
        item.SetPosition(api.VECTOR2I(x, y))
        item.SetWidth(450000)
        item.SetDrill(150000)
        item.SetLayerPair(api.F_Cu, api.B_Cu)
    else:
        if layer not in ("F.Cu", "B.Cu", "In2.Cu", "In4.Cu") or end == [x, y]:
            raise ValueError("Invalid trace")
        item = api.PCB_TRACK(board)
        item.SetLayer(board.GetLayerID(layer))
        item.SetWidth(120000)
        item.SetStart(api.VECTOR2I(x, y))
        item.SetEnd(api.VECTOR2I(*end))
    item.SetNet(board.FindNet(name))
    board.Add(item)


def replace(api, board, edits):
    for name, changes in edits.items():
        remaining = list(changes["remove"])
        for item in list(board.GetTracks()):
            if item.GetNetname() != name:
                continue
            row = describe(api, item)
            if row in remaining:
                if item.IsLocked():
                    raise ValueError("Locked item")
                remaining.remove(row)
                board.Delete(item)
        if remaining:
            raise ValueError(f"Missing original copper for {name}")
        for row in changes["insert"]:
            insert(api, board, name, row)


def obstacles(api, board):
    def mm(point):
        return [v / 1e6 for v in xy(point)]

    for t in board.GetTracks():
        via = t.Type() == api.PCB_VIA_T
        if not via and t.Type() != api.PCB_TRACE_T:
            raise ValueError("Expected straight traces")
        radius = (t.GetWidth(t.TopLayer()) if via else t.GetWidth()) / 2e6
        yield [t.GetNetname(), "via" if via else t.GetLayerName(), mm(t.GetStart()), mm(t.GetEnd()), radius]
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            box = pad.GetBoundingBox()
            yield [pad.GetNetname(), "pad" + str(list(pad.GetLayerSet().CuStack())),
                   mm(box.GetOrigin()), mm(box.GetEnd()), 0]


def lane_edits(api, board, python):
    edits = {n: dict(remove=[], insert=[]) for n in ("DQ5", "DQ6", "DQ7")}
    for item in board.GetTracks():
        if item.GetNetname() in edits:
            edits[item.GetNetname()]["remove"].append(describe(api, item))
    worker = Path(__file__).with_name("ddr5_lane.py")
    run = subprocess.run([python, str(worker)], input=json.dumps(list(obstacles(api, board))),
                         text=True, stdout=subprocess.PIPE, check=True)
    for net, layer, start, end, radius in json.loads(run.stdout):
        if radius != (.225 if layer == "via" else .06):
            raise ValueError("Unexpected width")
        coords = start if layer == "via" else start + end
        edits[net]["insert"].append([layer, *(round(x * 1e6) for x in coords)])
    return edits
