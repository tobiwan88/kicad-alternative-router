"""Measure signal repair sequences on disposable copies using KiCad Python."""
import argparse
import json
from pathlib import Path
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from signal_repair import probe


def sequence(source, router, steps, second=None):
    records = []
    with tempfile.TemporaryDirectory() as tmp:
        for index, (blocker, target, grid) in enumerate(steps):
            selected = Path(tmp) / f"step{index}.kicad_pcb"
            record = probe(source, router, blocker, target, grid, selected, second=second if index == 0 else None)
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
    parser.add_argument("--second-blocker", help="Displace a second two-pad signal in the first attempt")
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
    records = sequence(args.board.resolve(), args.router.resolve(), steps, args.second_blocker)
    print(json.dumps(records if args.then else records[0], indent=2))
