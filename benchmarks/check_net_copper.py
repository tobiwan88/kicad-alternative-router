"""Run with KiCad Python. Compare exported track and via geometry by net."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from copper_inventory import compare, inventory, load_copper, totals

__all__ = ["compare", "inventory", "load_copper", "totals", "main"]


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
