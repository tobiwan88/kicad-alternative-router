"""Audit paired runs. Exit 2 for missing evidence, 1 for regressions, 0 for parity or better."""
import json
import math
import statistics
import sys
from pathlib import Path


COUNTS = ("overlapping_drills", "drc_errors_total", "starved_thermal_errors", "unconnected_count")


def audit(doc, manifest):
    mode = doc["mode"]
    ref = {"dsn": "freerouting_v2_6", "defaults": "off"}[mode]
    boards = manifest["prepared_input_sha256"]
    repeats = doc["repeats"]
    if not boards or type(repeats) is not int or repeats < 3:
        raise ValueError("need a frozen corpus and at least three repeats")
    if any(not inputs.get("unrouted.dsn") or not inputs.get("unrouted.kicad_pcb")
           for inputs in boards.values()):
        raise ValueError("missing input hashes")
    expected = ["-mp", "10"] if mode == "dsn" else ["--p6-off"]
    if doc["arms"] != {"default": [], ref: expected}:
        raise ValueError("unexpected control arms")
    if not manifest.get("router_bin_sha256") or (mode == "dsn" and not doc.get("freerouting_sha256")):
        raise ValueError("missing executable identity")
    pending = {(b, i, a) for b in boards for i in range(repeats) for a in doc["arms"]}
    data = {}
    for row in doc["runs"]:
        key = row["board"], row["iteration"], row["arm"]
        if key not in pending:
            raise ValueError(f"duplicate or unexpected row {key}")
        pending.remove(key)
        result = row["result"]
        if result["status"] != "ok" or result.get("returncode") != 0:
            raise ValueError(f"{key} failed ({result['status']})")
        m = result["eval"]["metrics"]
        wall = result["router_wall_s"]
        if type(wall) not in (float, int) or not math.isfinite(wall) or wall <= 0:
            raise ValueError(f"invalid time {key}")
        if any(type(m[k]) is not int or m[k] < 0 for k in COUNTS):
            raise ValueError(f"invalid counts {key}")
        clean = all(m[k] == 0 for k in COUNTS)
        if m["clean_pass"] is not clean or m["starved_thermal_errors"] > m["drc_errors_total"]:
            raise ValueError(f"inconsistent DRC {key}")
        data[key] = (m, wall)
    if pending:
        raise ValueError(f"missing {len(pending)} measurements")
    summary = {}
    for board in boards:
        arms = {a: [data[board, i, a] for i in range(repeats)] for a in doc["arms"]}
        worse = set()
        for (new, _), (old, _) in zip(arms["default"], arms[ref]):
            worse.update(k for k in COUNTS if new[k] > old[k])
            if new["drc_errors_total"] - new["starved_thermal_errors"] > (
                old["drc_errors_total"] - old["starved_thermal_errors"]
            ):
                worse.add("non_thermal_errors")
        medians = {a: statistics.median(t for _, t in rows) for a, rows in arms.items()}
        passes = {a: sum(m["clean_pass"] for m, _ in rows) for a, rows in arms.items()}
        summary[board] = dict(regressions=sorted(worse), clean_passes=passes,
                              median_seconds=medians, clean_speedup=(
                                  medians[ref] / medians["default"]
                                  if min(passes.values()) == repeats else None))
    return summary


def main(directory):
    try:
        summary = audit(*(json.loads((directory / f"{name}.json").read_text())
                          for name in ("result", "manifest")))
    except (OSError, KeyError, TypeError, ValueError, AttributeError) as exc:
        print(f"Incomplete control evidence: {exc}", file=sys.stderr)
        return 2
    print(json.dumps(summary, indent=2))
    return int(any(row["regressions"] for row in summary.values()))


if __name__ == "__main__":
    raise SystemExit(main(Path(sys.argv[1])))
