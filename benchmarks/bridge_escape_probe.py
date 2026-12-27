"""Verify one local bridge replacement on disposable board copies with KiCad Python."""
import argparse
import json
from pathlib import Path
import shutil
import sys
import tempfile

from check_net_copper import compare, load_copper
from pad_connectivity import pad_components, preserves_components

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from bridge_escape import apply_bypass
from kicad_board_io import audit_overlapping_drills
from kicad_route_e2e import _accept_feedback, _open_nets, run_drc


def find_pad(board, name):
    pad, = [pad for fp in board.GetFootprints() for pad in fp.Pads()
            if fp.GetReference() + "." + pad.GetNumber() == name]
    return pad


def inspect(api, source, path):
    for suffix in (".kicad_pro", ".kicad_dru"):
        rules = source.with_suffix(suffix)
        if rules.exists():
            shutil.copy2(rules, path.with_suffix(suffix))
    board = api.LoadBoard(str(path))
    nets = {p.GetNetname() for fp in board.GetFootprints() for p in fp.Pads() if p.GetNetCode() > 0}
    components = pad_components(board, nets)
    drills = audit_overlapping_drills(api, board)
    drc = run_drc(path, path.with_suffix(".json"), True, drills)
    return components, drc


def joined_main(old, new, uid):
    if frozenset([uid]) not in old:
        return False
    largest = max(map(len, old))
    main = [group for group in old if len(group) == largest]
    return (largest > 1 and len(main) == 1
            and any(uid in group and main[0] <= group for group in new))


def probe(source, target, signal):
    import pcbnew as api
    with tempfile.TemporaryDirectory() as tmp:
        base = Path(tmp) / "base.kicad_pcb"
        candidate = Path(tmp) / "candidate.kicad_pcb"
        shutil.copy2(source, base)
        old, before = inspect(api, source, base)
        board = api.LoadBoard(str(base))
        pad, blocker = find_pad(board, target), find_pad(board, signal)
        net, other = pad.GetNetname(), blocker.GetNetname()
        uid = pad.m_Uuid.AsString()
        apply_bypass(api, board, pad, blocker)
        api.SaveBoard(str(candidate), board)
        new, after = inspect(api, source, candidate)
        diff = compare(load_copper(base), load_copper(candidate), [])["changes"]
        preserved = preserves_components(old, new)
        merged = joined_main(old[net], new[net], uid)
        accepted = (preserved and merged and set(diff) == {net, other}
                    and len(new[other]) == 1 and len(next(iter(new[other]))) >= 2
                    and not after["error_count"]
                    and not after["overlapping_drills"] and _accept_feedback(before, after)
                    and _open_nets(after)[net] < _open_nets(before)[net])
        return dict(accepted=accepted, checked_nets=len(old), preserved=preserved,
                    target_joined=merged, changes=diff,
                    components={n: [sorted(map(len, old[n])), sorted(map(len, new[n]))]
                                for n in (net, other)},
                    attempts=[{k: v for k, v in d.items() if not k.startswith("_")}
                              for d in (before, after)])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("board", type=Path)
    parser.add_argument("target")
    parser.add_argument("signal")
    args = parser.parse_args()
    print(json.dumps(probe(args.board.resolve(), args.target, args.signal), indent=2))
