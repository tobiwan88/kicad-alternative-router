"""Probe one pad-to-via escape on a disposable board copy using KiCad Python."""
import argparse
import json
from pathlib import Path
import shutil
import sys
import tempfile

from check_net_copper import compare, load_copper

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from kicad_board_io import audit_overlapping_drills
from kicad_route_e2e import _accept_feedback, _open_nets, _thermal_sites, run_drc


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
    tracks = [t for t in board.GetTracks() if t.GetNetCode() == pad.GetNetCode()]
    chain = []
    for _ in range(3):
        touching = [t for t in tracks if t.GetLayer() == layer
                    and current in (xy(t.GetStart()), xy(t.GetEnd()))]
        if len(touching) != 1:
            raise ValueError("Expected unbranched escape")
        track = touching[0]
        if track.Type() == api.PCB_VIA_T and len(chain) == 2:
            break
        if track.Type() != api.PCB_TRACE_T or track.IsLocked():
            raise ValueError("Expected unlocked straight track")
        tracks.remove(track)
        flipped = xy(track.GetEnd()) == current
        current = xy(track.GetStart() if flipped else track.GetEnd())
        chain.append((track, flipped, current))
    if not any(t.Type() == api.PCB_VIA_T and xy(t.GetPosition()) == current for t in tracks):
        raise ValueError("No terminal via")
    bends = centered_path(start, current, chain[0][2])
    if not bends:
        raise ValueError("No centered escape")
    points = [start, *bends[-(len(chain) - 1):], current]
    for i, (track, flipped, _) in enumerate(chain):
        track.SetStart(api.VECTOR2I(*points[i + int(flipped)]))
        track.SetEnd(api.VECTOR2I(*points[i + int(not flipped)]))


def probe(source, ref, number):
    import pcbnew as api
    with tempfile.TemporaryDirectory() as tmp:
        base = Path(tmp) / "base.kicad_pcb"
        candidate = Path(tmp) / "candidate.kicad_pcb"
        shutil.copy2(source, base)

        def verify(path):
            for suffix in (".kicad_pro", ".kicad_dru"):
                rules = source.with_suffix(suffix)
                if rules.exists():
                    shutil.copy2(rules, path.with_suffix(suffix))
            board = api.LoadBoard(str(path))
            overlaps = audit_overlapping_drills(api, board)
            return run_drc(path, path.with_suffix(".json"), True, overlaps)

        before = verify(base)
        board = api.LoadBoard(str(base))
        pad, = [p for fp in board.GetFootprints() if fp.GetReference() == ref
                for p in fp.Pads() if p.GetNumber() == number]
        uid = pad.m_Uuid.AsString()
        sites = _thermal_sites(before)
        if not any(uid in site[1:] for site in sites):
            raise ValueError("No thermal error on requested pad")
        center_escape(api, board, pad)
        api.SaveBoard(str(candidate), board)
        after = verify(candidate)
        changes = compare(load_copper(base), load_copper(candidate), [])["changes"]
        cleared = sites - _thermal_sites(after)
        improved = (_accept_feedback(before, after) and set(changes) == {pad.GetNetname()}
                    and any(uid in site[1:] for site in cleared))
        return dict(improved=improved, changes=changes, cleared=list(cleared.elements()),
                    increased_opens=dict(_open_nets(after) - _open_nets(before)),
                    attempts=[{k: v for k, v in report.items() if not k.startswith("_")}
                              for report in (before, after)])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("board", type=Path)
    parser.add_argument("reference")
    parser.add_argument("pad")
    args = parser.parse_args()
    print(json.dumps(probe(args.board.resolve(), args.reference, args.pad), indent=2))
