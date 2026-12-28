"""Measure a bounded signal rip-up using KiCad Python and the incremental wrapper."""
from collections import Counter
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from copper_inventory import compare, inventory

from kicad_board_io import audit_overlapping_drills, extract_fixed_copper
from kicad_route_e2e import _accept_feedback, _open_nets, run_drc
from pad_connectivity import pad_components, preserves_components


def inspect(api, path):
    board = api.LoadBoard(str(path))
    nets = {p.GetNetname() for fp in board.GetFootprints() for p in fp.Pads() if p.GetNetCode() > 0}
    copper = inventory(*extract_fixed_copper(api, board, "keep"))
    components = pad_components(board, nets)
    drc = run_drc(path, path.with_suffix(".drc.json"), True, audit_overlapping_drills(api, board))
    return components, copper, drc


def _blockers(blocker, second):
    return (blocker,) if second is None else (blocker, second)


def accepted(before, after, blocker, target, second=None):
    blockers = _blockers(blocker, second)
    old, copper, initial = before
    new, routed, final = after
    if not preserves_components(old, new) or not _accept_feedback(initial, final):
        return False
    if final["error_count"] or final["overlapping_drills"] or target in blockers or blocker == second:
        return False
    if len(old.get(target, ())) != 2 or len(new[target]) != 1 or any(len(new.get(n, ())) != 1 for n in blockers):
        return False
    if final["unconnected_count"] >= initial["unconnected_count"] or _open_nets(final)[target]:
        return False
    for net in copper.keys() | routed.keys():
        original, candidate = copper.get(net, Counter()), routed.get(net, Counter())
        if net != target and net not in blockers and original != candidate:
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


def incremental(source, router, output, report, grid):
    wrapper = Path(__file__).with_name("kicad_route_e2e.py")
    cmd = [sys.executable, str(wrapper), str(source), "-o", str(output),
           "--incremental", "--allow-drc-fail", "--report-json", str(report),
           "--router-bin", str(router), "--portfolio", "1",
           "--router-arg=--policy-arm=split_m1_fast", "--router-arg=--p6-fixed-rounds=13"]
    if grid:
        cmd.append(f"--router-arg=--grid-um={grid}")
    subprocess.run(cmd, check=True, stdout=sys.stderr)


def probe(source, router, blocker, target, grid, selected=None, *, second=None):
    blockers = _blockers(blocker, second)
    import pcbnew as api
    with tempfile.TemporaryDirectory() as tmp:
        base = Path(tmp) / "base.kicad_pcb"
        stripped = Path(tmp) / "stripped.kicad_pcb"
        output = Path(tmp) / "routed.kicad_pcb"
        report = Path(tmp) / "route.json"
        shutil.copy2(source, base)
        copy_rules(source, base)
        before = inspect(api, base)
        if (target in blockers or blocker == second or len(before[0].get(target, ())) != 2
                or sum(map(len, before[0][target])) != 2 or not _open_nets(before[2])[target]):
            raise ValueError("Expected distinct blocker and open target")
        board = api.LoadBoard(str(base))
        items = [t for t in board.GetTracks() if t.GetNetname() in blockers]
        if {t.GetNetname() for t in items} != set(blockers) or any(t.IsLocked() for t in items):
            raise ValueError("Blocker absent or contains locked copper")
        for net in blockers:
            groups = before[0].get(net, ())
            if len(groups) != 1 or len(next(iter(groups))) != 2:
                raise ValueError("Expected connected two-pad blocker")
        if any(z.GetNetname() in (*blockers, target) for z in board.Zones()):
            raise ValueError("Zone nets cannot be displaced")
        for t in items:
            board.Delete(t)
        api.SaveBoard(str(stripped), board)
        copy_rules(source, stripped)
        incremental(stripped, router, output, report, grid)
        after = inspect(api, output)
        result = json.loads(report.read_text())
        passed = accepted(before, after, blocker, target, second)
        if passed and selected is not None:
            shutil.copy2(output, selected)
            copy_rules(source, selected)
        return dict(accepted=passed, target=target,
                    blocker=blocker, second_blocker=second, route_wall_ms=result["route_wall_ms"],
                    grid_nm=result["router_metrics"]["grid_pitch_nm"],
                    preserved=preserves_components(before[0], after[0]), checked_nets=len(before[0]),
                    changes=compare(before[1], after[1], [])["changes"],
                    attempts=[{k: v for k, v in d.items() if not k.startswith("_")}
                              for d in (before[2], after[2])], stats=result["stats"])



if __name__ == "__main__":
    source, router, selected, report = map(Path, sys.argv[1:5])
    blocker, target, grid = sys.argv[5:8]
    try:
        record = probe(source, router, blocker, target, int(grid), selected)
    except (ValueError, subprocess.CalledProcessError) as error:
        record = dict(accepted=False, blocker=blocker, target=target, reason=str(error))
    report.write_text(json.dumps(record))
