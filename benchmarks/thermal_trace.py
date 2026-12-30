"""Run with KiCad Python on a routed board and its --trace-thermals report."""
from collections import Counter
import json
from pathlib import Path
import re
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from kicad_board_io import cu_stack_of, pad_shape_position_nm, zone_thermal_fields
from kicad_route_e2e import run_drc


def state(row, phase):
    site = row[phase]
    if site["available"] < row["minimum"]:
        return "insufficient"
    return "isolated" if site["isolated"] else "no_predicted_fault"


def match(rows, key):
    fields = ("reference", "pad", "net", "layer", "priority", "x_nm", "y_nm")
    candidates = [r for r in rows if tuple(r[k] for k in fields) == key]
    if len(candidates) != 1:
        return {"match": "ambiguous" if candidates else "missing"}
    row = candidates[0]
    return dict(match="unique", before=state(row, "before"), after=state(row, "after"),
                minimum=row["minimum"], static=row["before"]["available"],
                routed=row["after"]["available"])


def validate_report(path, report):
    if Path(report["output_pcb"]).resolve() != path.resolve():
        raise ValueError("Report belongs to another output")
    retry = report.get("retry") or {}
    if (report.get("router_metrics_scope") or retry.get("router_metrics_scope")
            or retry.get("accepted") or any(r.get("accepted") for r in report.get("signal_retries", []))):
        raise ValueError("Post-routing edits invalidate the trace")
    rows = report["router_metrics"]["phase6"]["thermal_trace"]
    if not isinstance(rows, list) or not rows:
        raise ValueError("Missing or empty thermal trace")
    return rows


def diagnose(path, report):
    import pcbnew
    board = pcbnew.LoadBoard(str(path.resolve()))
    if not board:
        raise ValueError("Board could not be read")
    rows = validate_report(path, report)
    layers = cu_stack_of(pcbnew, board)
    pads = {p.m_Uuid.AsString(): (fp.GetReference(), p) for fp in board.GetFootprints()
            for p in fp.Pads()}
    zones = {z.m_Uuid.AsString(): z for z in board.Zones()}
    with tempfile.TemporaryDirectory() as temp:
        drc = run_drc(path, Path(temp) / "sites.json", True, [])
    for k in ("starved_thermal_count", "unconnected_count", "error_count"):
        if report["drc"][k] != drc[k]:
            raise ValueError(f"Refill disagrees with report on {k}")
    findings = []
    keys = []
    for violation in drc["_violations"]:
        if violation["type"] != "starved_thermal":
            continue
        desc = violation["description"]
        layer = re.search(r"\blayer ([^;)]+)", desc)
        ids = [item["uuid"] for item in violation["items"]]
        pid, = [uid for uid in ids if uid in pads]
        zid, = [uid for uid in ids if uid in zones]
        ref, pad = pads[pid]
        zone = zones[zid]
        if not layer or zone.GetNetname() != pad.GetNetname():
            raise ValueError(f"Unresolved site {ids}")
        name = layer.group(1)
        pos = pad.GetPosition()
        center = (int(pos.x), int(pos.y)) if max(pad.GetDrillSize().x, pad.GetDrillSize().y) else (
            pad_shape_position_nm(pcbnew, pad, [l for l in layers if pad.GetLayerSet().Contains(l)]))
        priority = zone_thermal_fields(zone)["priority"]
        key = (ref, pad.GetNumber(), pad.GetNetname(), name, priority, *center)
        reason = "isolated" if "isolated island" in desc else (
            "insufficient" if "min spoke count" in desc else "unknown")
        keys.append(key)
        findings.append(dict(ref=ref, pad=pad.GetNumber(), layer=name, pad_uuid=pid,
                             zone_uuid=zid, kicad=reason))
    counts = Counter(keys)
    for finding, key in zip(findings, keys):
        finding.update(match(rows, key) if counts[key] == 1 else {"match": "ambiguous"})
    return dict(observed=len(rows), predicted=sum(state(r,"after") != "no_predicted_fault" for r in rows),
                findings=findings)


if __name__ == "__main__":
    result = diagnose(Path(sys.argv[1]), json.loads(Path(sys.argv[2]).read_text()))
    print(json.dumps(result, indent=2))
    sys.exit(2 if any(f["match"] != "unique" for f in result["findings"]) else 0)
