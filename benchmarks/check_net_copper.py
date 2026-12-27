"""Run with KiCad Python. Compare exported track and via geometry by net."""
import argparse
import collections
import json
import math
from pathlib import Path
import sys


def inventory(tracks, vias):
    nets = collections.defaultdict(collections.Counter)
    for trace in tracks:
        ends = sorted(((trace["ax_nm"], trace["ay_nm"]), (trace["bx_nm"], trace["by_nm"])))
        key = ("track", trace["layer"], trace["width_nm"], trace["locked"], *ends)
        nets[trace["net_name"]][key] += 1
    for via in vias:
        key = ("via", via["x_nm"], via["y_nm"], via["diameter_nm"], via["drill_nm"],
               via["top_layer"], via["bottom_layer"], via["locked"])
        nets[via["net_name"]][key] += 1
    return dict(nets)


def load_copper(path):
    import pcbnew
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
    from kicad_board_io import extract_fixed_copper

    board = pcbnew.LoadBoard(str(path.resolve()))
    if board is None:
        raise ValueError(f"Unreadable board {path}")
    return inventory(*extract_fixed_copper(pcbnew, board, "keep"))


def totals(items):
    length = math.fsum(math.dist(key[-2], key[-1]) * count for key, count in items.items()
                       if key[0] == "track")
    return {"planar_mm": round(length / 1e6, 6),
            "vias": sum(count for key, count in items.items() if key[0] == "via")}


def compare(before, after, required):
    changed = {}
    for net in sorted(before.keys() | after.keys()):
        old = before.get(net, collections.Counter())
        new = after.get(net, collections.Counter())
        if old != new:
            changed[net] = {"before": totals(old), "after": totals(new),
                            "removed": sum((old - new).values()), "added": sum((new - old).values())}
    return {"changes": changed, "protected_changes": sorted(set(required) & changed.keys()),
            "missing_reference_copper": sorted(set(required) - before.keys())}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("--protect", nargs="+", required=True, help="Exact net names")
    args = parser.parse_args()
    result = compare(load_copper(args.reference), load_copper(args.candidate), args.protect)
    print(json.dumps(result, indent=2))
    if result["missing_reference_copper"]:
        return 2
    return int(bool(result["protected_changes"]))


if __name__ == "__main__":
    sys.exit(main())
