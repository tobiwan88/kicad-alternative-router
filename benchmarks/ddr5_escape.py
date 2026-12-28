"""Replay the W75d CA6 and DQ7 experiments in a new directory with KiCad Python."""
import argparse
from collections import Counter
import json
from pathlib import Path
import shutil
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from copper_inventory import compare, totals
from escape_geometry import lane_edits, replace
from kicad_route_e2e import _open_nets
from pad_connectivity import preserves_components
from signal_repair import copy_rules, incremental, inspect


def verify(before, after, owners, target=None):
    old, copper, initial = before
    new, routed, final = after
    expected = _open_nets(initial)
    if sum(expected.values()) != initial["unconnected_count"]:
        raise ValueError("Unidentified open")
    if target:
        if expected[target] != 1 or len(old[target]) != 2 or len(new.get(target, ())) != 1:
            raise ValueError("Expected one target merge")
        del expected[target]
    if (final["unconnected_count"] != sum(expected.values()) or _open_nets(final) != expected
            or final["error_count"] or final["overlapping_drills"]):
        raise ValueError("Refill or drill check failed")
    if not preserves_components(old, new) or any(old[n] != new[n] for n in old if n != target):
        raise ValueError("Unexpected pad partition change")
    changes = compare(copper, routed, [])["changes"]
    if set(changes) != set(owners):
        raise ValueError("Unexpected copper change")
    for name in owners:
        if len(new.get(name, ())) != 1:
            raise ValueError("Disconnected participant")
        removed = copper.get(name, Counter()) - routed.get(name, Counter())
        if (name == target and removed) or any(k[3 if k[0] == "track" else 7] for k in removed):
            raise ValueError("Protected copper removed")
    return dict(opens=sorted(expected.elements()), changes=changes, nets=len(new),
                **totals(sum(routed.values(), Counter())))


def measure(source, router, directory, python, grid):
    import pcbnew as api

    start = time.monotonic()
    directory.mkdir()
    base, stage, routed, lane = [directory / (name + ".kicad_pcb")
                                 for name in ("base", "stage", "ca6", "dq7")]
    shutil.copy2(source, base)
    copy_rules(source, base)
    initial = inspect(api, base)
    if initial[2]["error_count"] or initial[2]["overlapping_drills"]:
        raise ValueError("Expected a violation-free control")
    edits = json.loads(Path(__file__).with_name("ca6_escape.json").read_text())

    def apply(path, dest, changes):
        board = api.LoadBoard(str(path))
        if any(z.GetNetname() in changes for z in board.Zones()):
            raise ValueError("Unexpected zone participant")
        replace(api, board, changes)
        if not api.SaveBoard(str(dest), board):
            raise ValueError("KiCad save failed")
        copy_rules(path, dest)
        return inspect(api, dest)

    staged = apply(base, stage, edits)
    report = {"stage": verify(initial, staged, edits)}
    incremental(stage, router, routed, directory / "route.json", grid)
    for suffix in (".kicad_pro", ".kicad_dru"):
        rules = base.with_suffix(suffix)
        if rules.exists() and rules.read_bytes() != routed.with_suffix(suffix).read_bytes():
            raise ValueError("Changed project rules")
    ca6 = inspect(api, routed)
    report["ca6"] = verify(staged, ca6, {"CA6"}, "CA6")
    changes = lane_edits(api, api.LoadBoard(str(routed)), python)
    dq7 = apply(routed, lane, changes)
    report["dq7"] = verify(ca6, dq7, changes, "DQ7")
    report["elapsed_s"] = round(time.monotonic() - start, 3)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("board", type=Path)
    parser.add_argument("router", type=Path)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--python", required=True, help="Python interpreter with NumPy")
    parser.add_argument("--grid-um", type=int, default=50)
    args = parser.parse_args()
    result = measure(args.board.resolve(), args.router.resolve(), args.directory.resolve(),
                     args.python, args.grid_um)
    print(json.dumps(result, indent=2))
