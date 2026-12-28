"""Replay a diagnostic DQ4 or DQS_P escape using KiCad Python."""
import argparse
import json
from pathlib import Path
import shutil
import subprocess
import sys

from ddr5_escape import copy_rules, inspect, verify
from escape_geometry import insert, obstacles, replace
from pad_connectivity import refill


def detours():
    def chain(points):
        return [["In2.Cu", *a, *b] for a, b in zip(points, points[1:])]

    a, z = [151969500, 81763300], [153684000, 83134900]
    old = [149923000, 96699000]
    new = [150080000, 96220000]

    def ca9(via, back):
        a, b = sorted(([149923000, 98699000], via))
        return [["via", *via], ["F.Cu", *a, *b],
                ["B.Cu", 149912100, 95250700, *back]]

    return {
        "/DDR5/R_ODT_CA_A": {
            "remove": chain([a, [152426700, 82220500], [152769600, 82220500], z]),
            "insert": chain([a, [152254200, 82048000], [152597100, 82048000], z]),
        },
        "CA9": {"remove": ca9(old, [149912100, 96736600]), "insert": ca9(new, new)},
    }


def path_rows(geometry, dqs=False):
    from lane_path import route, Window

    if dqs:
        anchors = [[154.448, 84.674], [154.473, 85.474], [154.998, 89.924],
                   [156.248, 92.099], [157.623, 91.149], [153.423, 98.699]]
        layers = ("In2.Cu", "B.Cu", "F.Cu", "B.Cu", "F.Cu")
        origin, net = (144.173, 79.699), "DQS_P"
    else:
        anchors = [[152.418, 82.449], [158.973, 89.899], [150.723, 94.699], [149.673, 98.699]]
        layers = ("In4.Cu", "In2.Cu", "B.Cu")
        origin, net = (141.173, 79.699), "DQ4"
    for i, layer in enumerate(layers):
        window = Window(origin, 800, 412 if layer == "In4.Cu" else 796)
        path = route(geometry, net, layer, anchors[i + 1], anchors[i], window=window)
        if len(path) < 2:
            raise ValueError(f"No {net} path on {layer}")
        yield ["via", *(round(x * 1e6) for x in anchors[i])]
        for a, b in zip(path, path[1:]):
            yield [layer, *(round(x * 1e6) for x in a + b)]


def zones(api, path):
    board = api.LoadBoard(str(path))
    refill(api, board)
    return {(z.m_Uuid.AsString(), z.GetNetname(), layer): z.GetFilledPolysList(layer).OutlineCount()
            for z in board.Zones() if z.GetNetname()
            for layer in board.GetEnabledLayers().CuStack() if z.IsOnLayer(layer)}


def verify_zones(before, after):
    if not before or before != after or any(count != 1 for count in after.values()):
        raise ValueError("Missing or split zone after refill")


def measure(source, directory, python, dqs=False):
    import pcbnew as api

    target = "DQS_P" if dqs else "DQ4"
    directory.mkdir()
    base, result = [directory / (name + ".kicad_pcb") for name in ("base", target.lower())]
    shutil.copy2(source, base)
    copy_rules(source, base)
    initial = inspect(api, base)
    if initial[2]["error_count"] or initial[2]["overlapping_drills"] or initial[1].get(target):
        raise ValueError(f"Expected violation-free control with unassigned {target}")
    board = api.LoadBoard(str(base))
    if dqs:
        edits = json.loads(Path(__file__).with_name("dqs_escape.json").read_text())
        stub = [154427000, 83649000, 154448000, 84674000]
    else:
        edits = detours()
        stub = [152418000, 82449000, 152826000, 82850000]
    replace(api, board, edits)
    insert(api, board, target, ["F.Cu", *stub])
    worker = subprocess.run([python, __file__, "--paths", target], check=True, text=True,
                            input=json.dumps(list(obstacles(api, board))), stdout=subprocess.PIPE)
    for row in json.loads(worker.stdout):
        insert(api, board, target, row)
    if not api.SaveBoard(str(result), board):
        raise ValueError("KiCad save failed")
    copy_rules(base, result)
    final = inspect(api, result)
    report = verify(initial, final, set(edits) | {target}, target)
    verify_zones(zones(api, base), zones(api, result))
    return report


if __name__ == "__main__":
    if sys.argv[1:] in (["--paths", "DQ4"], ["--paths", "DQS_P"]):
        print(json.dumps(list(path_rows(json.load(sys.stdin), sys.argv[2] == "DQS_P"))))
    else:
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument("board", type=Path)
        parser.add_argument("directory", type=Path)
        parser.add_argument("--python", required=True, help="Python interpreter with NumPy")
        parser.add_argument("--dqs", action="store_true", help="Route DQS_P on a W75e output")
        args = parser.parse_args()
        print(json.dumps(measure(args.board.resolve(), args.directory.resolve(), args.python, args.dqs)))
