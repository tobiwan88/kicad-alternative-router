"""Use KiCad Python to verify pad partitions on each same-router control pair."""
import json
from pathlib import Path
import sys
import subprocess
import tempfile

from check_controls import audit

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from copper_inventory import inventory, compare
from kicad_board_io import extract_fixed_copper
from pad_connectivity import pad_components, preserves_components
from kicad_route_e2e import run_drc, _thermal_sites


def verified_sites(report, expected):
    sites = _thermal_sites(report)
    if sum(sites.values()) != expected or report["starved_thermal_count"] != expected:
        raise ValueError("Incomplete or changed thermal site evidence")
    return sites


def thermal_sites(path, expected):
    with tempfile.TemporaryDirectory() as temp:
        report = run_drc(path, Path(temp) / "drc.json", True, [])
        return verified_sites(report, expected)


def board_state(path):
    import pcbnew

    board = pcbnew.LoadBoard(str(path))
    if not board:
        raise ValueError(f"Failed to load {path}")
    names = {p.GetNetname() for fp in board.GetFootprints() for p in fp.Pads()
             if p.GetNetCode() > 0}
    if not names:
        raise ValueError(f"No named pads in {path}")
    tracks, vias = extract_fixed_copper(pcbnew, board, "keep")
    locked = inventory([t for t in tracks if t["locked"]], [v for v in vias if v["locked"]])
    return pad_components(board, names), inventory(tracks, vias), locked


def losses(before, after):
    return sorted(net for net in before.keys() | after.keys()
                  if not preserves_components({net: before.get(net, set())},
                                              {net: after.get(net, set())}))


def check(directory):
    doc, manifest = (json.loads((directory / f"{name}.json").read_text())
                     for name in ("result", "manifest"))
    boards = audit(doc, manifest)
    candidate, filename = {
        "swap": ("swap", "out_metal_v4.kicad_pcb"),
        "swap-dsn": ("swap", "out_router.kicad_pcb"),
        "thermal-minimum": ("dogbone", "out_metal_v4.kicad_pcb"),
        "thermal-fixed": ("dogbone", "out_metal_v4.kicad_pcb"),
        "thermal": ("dogbone", "out_metal_v4.kicad_pcb"),
    }[doc["mode"]]
    counts = {(r["board"], r["iteration"], r["arm"]): r["result"]["eval"]["metrics"]["starved_thermal_errors"]
              for r in doc["runs"]}
    failed = False
    for board in boards:
        for iteration in range(doc["repeats"]):
            root = directory / "boards" / board / str(iteration)
            before, old_copper, old_locked = board_state(root / "default" / filename)
            after, new_copper, new_locked = board_state(root / candidate / filename)
            lost = losses(before, after)
            sites = {}
            for arm in ("default", candidate):
                expected = counts[board, iteration, arm]
                sites[arm] = thermal_sites(root / arm / filename, expected) if expected else {}
            new = sum(max(0, n - sites["default"].get(key, 0)) for key, n in sites[candidate].items())
            locked_changes = sorted(compare(old_locked, new_locked, ())["changes"])
            changed = len(compare(old_copper, new_copper, ())["changes"])
            failed |= bool(lost or new or locked_changes)
            print(json.dumps(dict(board=board, iteration=iteration, nets=len(before),
                                  changed_copper_nets=changed, locked_changes=locked_changes,
                                  lost_or_reassigned=lost, new_thermal_sites=new)), flush=True)
    return int(failed)


if __name__ == "__main__":
    try:
        sys.exit(check(Path(sys.argv[1])))
    except (OSError, KeyError, TypeError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
        print(f"Incomplete pad evidence: {exc}", file=sys.stderr)
        sys.exit(2)
