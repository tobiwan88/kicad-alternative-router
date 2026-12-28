"""Measure one explicit signal rip-up using KiCad Python and the incremental wrapper."""
import argparse
from collections import Counter
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from check_net_copper import compare, load_copper

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from kicad_board_io import audit_overlapping_drills
from kicad_route_e2e import _accept_feedback, _open_nets, run_drc
from pad_connectivity import pad_components, preserves_components


def inspect(api, path):
    board = api.LoadBoard(str(path))
    nets = {p.GetNetname() for fp in board.GetFootprints() for p in fp.Pads() if p.GetNetCode() > 0}
    components = pad_components(board, nets)
    drc = run_drc(path, path.with_suffix(".drc.json"), True, audit_overlapping_drills(api, board))
    return components, load_copper(path), drc


def accepted(before, after, blocker, target):
    old, copper, initial = before
    new, routed, final = after
    if not preserves_components(old, new) or not _accept_feedback(initial, final):
        return False
    if final["error_count"] or final["overlapping_drills"] or blocker == target:
        return False
    if len(old.get(target, ())) != 2 or len(new[target]) != 1 or len(new.get(blocker, ())) != 1:
        return False
    if _open_nets(initial)[target] <= _open_nets(final)[target]:
        return False
    for net in copper.keys() | routed.keys():
        original, candidate = copper.get(net, Counter()), routed.get(net, Counter())
        if net not in (blocker, target) and original != candidate:
            return False
        if net == target and original - candidate:
            return False
        if any(key[3 if key[0] == "track" else 7] for key in (original - candidate)):
            return False
    return True


def copy_rules(source, dest):
    for suffix in (".kicad_pro", ".kicad_dru"):
        rules = source.with_suffix(suffix)
        if rules.exists():
            shutil.copy2(rules, dest.with_suffix(suffix))


def probe(source, router, blocker, target, grid, selected=None):
    import pcbnew as api
    with tempfile.TemporaryDirectory() as tmp:
        base = Path(tmp) / "base.kicad_pcb"
        stripped = Path(tmp) / "stripped.kicad_pcb"
        output = Path(tmp) / "routed.kicad_pcb"
        report = Path(tmp) / "route.json"
        shutil.copy2(source, base)
        copy_rules(source, base)
        before = inspect(api, base)
        board = api.LoadBoard(str(base))
        items = [t for t in board.GetTracks() if t.GetNetname() == blocker]
        if not items or any(t.IsLocked() for t in items):
            raise ValueError("Blocker absent or contains locked copper")
        if len(before[0].get(blocker, ())) != 1 or len(next(iter(before[0][blocker]))) != 2:
            raise ValueError("Expected connected two-pad blocker")
        if any(z.GetNetname() == blocker for z in board.Zones()):
            raise ValueError("Zone nets cannot be displaced")
        for t in items:
            board.Delete(t)
        api.SaveBoard(str(stripped), board)
        copy_rules(source, stripped)
        wrapper = Path(__file__).resolve().parents[1] / "scripts/kicad_route_e2e.py"
        cmd = [sys.executable, str(wrapper), str(stripped), "-o", str(output),
               "--incremental", "--allow-drc-fail", "--report-json", str(report),
               "--router-bin", str(router), "--portfolio", "1",
               "--router-arg=--policy-arm=split_m1_fast", "--router-arg=--p6-fixed-rounds=13"]
        if grid:
            cmd.append(f"--router-arg=--grid-um={grid}")
        subprocess.run(cmd, check=True, stdout=sys.stderr)
        after = inspect(api, output)
        result = json.loads(report.read_text())
        passed = accepted(before, after, blocker, target)
        if passed and selected is not None:
            shutil.copy2(output, selected)
            copy_rules(source, selected)
        return dict(accepted=passed, target=target,
                    blocker=blocker, grid_nm=result["router_metrics"]["grid_pitch_nm"],
                    preserved=preserves_components(before[0], after[0]), checked_nets=len(before[0]),
                    changes=compare(before[1], after[1], [])["changes"],
                    attempts=[{k: v for k, v in d.items() if not k.startswith("_")}
                              for d in (before[2], after[2])], stats=result["stats"])


def sequence(source, router, steps):
    records = []
    with tempfile.TemporaryDirectory() as tmp:
        for index, (blocker, target, grid) in enumerate(steps):
            selected = Path(tmp) / f"step{index}.kicad_pcb"
            record = probe(source, router, blocker, target, grid, selected)
            records.append(record)
            if record["accepted"]:
                source = selected
    return records


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("board", type=Path)
    parser.add_argument("router", type=Path)
    parser.add_argument("blocker")
    parser.add_argument("target")
    parser.add_argument("--grid-um", type=int)
    parser.add_argument("--then", nargs=3, action="append", default=[],
                        metavar=("BLOCKER", "TARGET", "GRID_UM"),
                        help="Try a further repair on the last accepted board (0 for auto pitch)")
    args = parser.parse_args()
    steps = [(args.blocker, args.target, args.grid_um)]
    for blocker, target, pitch in args.then:
        if not pitch.isdecimal():
            parser.error("Expected nonnegative grid pitch in micrometers")
        steps.append((blocker, target, int(pitch)))
    records = sequence(args.board.resolve(), args.router.resolve(), steps)
    print(json.dumps(records if args.then else records[0], indent=2))
