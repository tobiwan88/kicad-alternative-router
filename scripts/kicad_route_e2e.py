#!/usr/bin/env python3
"""One-command E2E KiCad PCB autorouting wrapper (drop-in Freerouting replacement).

Transactional & safe:
- Never overwrites input.kicad_pcb unless `--in-place` is explicitly passed.
- Checks path identity across `-o`, `--report-json`, `--export-trace`, and `--export-dru`.
- Runs KiCad 10 DRC + independent geometric drill-overlap audit BEFORE publishing output.
- Creates `<stem>.kicad_pcb.bak` before `--in-place` atomic replacement.
- Copies `.kicad_pro`/`.kicad_dru` beside renamed outputs (without clobbering existing foreign projects).
- Exit codes: 0 = CleanPass (or --no-drc / --allow-drc-fail), 2 = unconnected items, 3 = DRC/drill-overlap errors.
"""

from __future__ import annotations

import argparse
import collections
import math
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any

# Ensure sibling/installed `kicad_board_io.py` is importable regardless of cwd or symlink location.
# Repo `scripts/` wins; `~/.local/lib/kicad-router` is fallback only if no sibling copy exists.
_HERE = Path(__file__).resolve().parent
_FALLBACK_IO_DIR = Path.home() / ".local" / "lib" / "kicad-router"
if (_HERE / "kicad_board_io.py").exists():
    if str(_HERE) in sys.path:
        sys.path.remove(str(_HERE))
    sys.path.insert(0, str(_HERE))
elif (_FALLBACK_IO_DIR / "kicad_board_io.py").exists() and str(_FALLBACK_IO_DIR) not in sys.path:
    sys.path.insert(0, str(_FALLBACK_IO_DIR))

import kicad_board_io  # noqa: E402


def resolve_board_io_path() -> str:
    return str(Path(kicad_board_io.__file__).resolve())

KICAD_CLI = Path("/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli")
KICAD_PYTHON = Path(
    "/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3"
)

PCBNEW_E2E_SCRIPT = r'''
import json, sys
from pathlib import Path
import pcbnew

io_dir = sys.argv[1]
if io_dir not in sys.path:
    sys.path.insert(0, io_dir)
import kicad_board_io as bio

cmd = sys.argv[2]

def board_stats(board):
    tracks = list(board.GetTracks())
    vias = [t for t in tracks if t.Type() == pcbnew.PCB_VIA_T]
    segs = [t for t in tracks if t.Type() == pcbnew.PCB_TRACE_T]
    wl_nm = sum(int(round(t.GetLength())) for t in segs)
    return {"total_segs": len(segs), "total_vias": len(vias), "total_wirelength_mm": round(wl_nm / 1e6, 3)}

if cmd == "prepare":
    in_pcb, prep_pcb, out_dsn, out_meta, strip_mode = sys.argv[3:8]
    b = pcbnew.LoadBoard(in_pcb)
    bio.remove_route_teardrops(b, strip_mode)
    meta = bio.extract_board_meta(pcbnew, b, in_pcb, strip_mode)
    with open(out_meta, "w", encoding="utf-8") as f:
        json.dump(meta, f)
    if strip_mode != "keep":
        to_del = []
        for t in list(b.GetTracks()):
            if strip_mode == "unlocked" and t.IsLocked():
                continue
            to_del.append(t)
        for t in to_del:
            b.Delete(t)
    pcbnew.SaveBoard(prep_pcb, b)
    if not pcbnew.ExportSpecctraDSN(b, out_dsn):
        raise RuntimeError(f"ExportSpecctraDSN failed for {prep_pcb}")
elif cmd == "bridge":
    import bridge_guard
    source, output, target, signal, info = sys.argv[3:8]
    b = pcbnew.LoadBoard(source)
    try:
        state = bridge_guard.prepare(pcbnew, b, target, signal)
        pcbnew.SaveBoard(output, b)
        saved = pcbnew.LoadBoard(output)
        result = bridge_guard.verify(pcbnew, saved, state)
        result.update(stats=board_stats(saved), overlaps=bio.audit_overlapping_drills(pcbnew, saved))
    except ValueError as exc:
        result = {"reason": str(exc)}
    Path(info).write_text(json.dumps(result))
elif cmd == "center":
    from thermal_escape_geometry import center_escape
    source, output, target, info = sys.argv[3:7]
    b = pcbnew.LoadBoard(source)
    pads = [pad for fp in b.GetFootprints() for pad in fp.Pads()
            if fp.GetReference() + "." + pad.GetNumber() == target]
    try:
        if len(pads) != 1 or pads[0].GetAttribute() != pcbnew.PAD_ATTRIB_SMD:
            raise ValueError("Expected one SMD pad")
        pad = pads[0]
        center_escape(pcbnew, b, pad)
    except ValueError as exc:
        result = {"reason": str(exc)}
    else:
        filler = pcbnew.ZONE_FILLER(b)
        filler.Fill(b.Zones())
        pcbnew.SaveBoard(output, b)
        saved = pcbnew.LoadBoard(output)
        result = dict(uid=pad.m_Uuid.AsString(), net=pad.GetNetname(), stats=board_stats(saved),
                      overlaps=bio.audit_overlapping_drills(pcbnew, saved))
    Path(info).write_text(json.dumps(result))
elif cmd == "import":
    prep_pcb, ses_path, out_pcb, refill_flag, stats_json, preserve_flag, overlap_json = sys.argv[3:10]
    b = pcbnew.LoadBoard(prep_pcb)
    temp_locked = []
    if preserve_flag == "1":
        for t in list(b.GetTracks()):
            if not t.IsLocked():
                t.SetLocked(True)
                temp_locked.append(t)
    try:
        if not pcbnew.ImportSpecctraSES(b, ses_path):
            raise RuntimeError(f"ImportSpecctraSES failed for {ses_path}")
    finally:
        for t in temp_locked:
            t.SetLocked(False)
    if refill_flag == "1":
        zones = b.Zones()
        if len(zones) > 0:
            filler = pcbnew.ZONE_FILLER(b)
            filler.Fill(zones)
    pcbnew.SaveBoard(out_pcb, b)
    with open(stats_json, "w", encoding="utf-8") as f:
        json.dump(board_stats(b), f)
    overlaps = bio.audit_overlapping_drills(pcbnew, b)
    with open(overlap_json, "w", encoding="utf-8") as f:
        json.dump(overlaps, f)
'''


def _same_path(a: Path, b: Path) -> bool:
    try:
        if a.exists() and b.exists():
            return os.path.samefile(a, b)
    except OSError:
        pass
    return a.resolve() == b.resolve()


def find_router_bin(explicit: str | None) -> Path:
    if explicit:
        explicit_path = Path(explicit)
        if not (explicit_path.is_file() and os.access(explicit_path, os.X_OK)):
            raise FileNotFoundError(
                f"Explicit --router-bin {explicit_path} is not an existing executable regular file."
            )
        return explicit_path
    candidates: list[Path] = []
    env_bin = os.environ.get("KICAD_ALT_ROUTER_BIN")
    if env_bin:
        candidates.append(Path(env_bin))
    candidates.extend(
        [
            Path.home() / ".local" / "bin" / "kicad-router",
            _HERE.parent / "target" / "release" / "kicad-router",
            _HERE.parent / "target" / "release" / "router-cli",
        ]
    )
    for c in candidates:
        if c.exists() and os.access(c, os.X_OK):
            return c
    raise FileNotFoundError(
        "Could not find executable kicad-router binary. Run integrations/kicad/install_macos.sh --rebuild."
    )


def initial_search_settings(args):
    """Record search controls separately from retry metrics and private sidecar settings."""
    flags = []
    skipped = 0
    values = iter(args.router_arg)
    for token in values:
        name, sep, value = token.partition("=")
        if name in ("--policy-arm", "--thermal-exit-cost"):
            flags.append(name + "=" + (value if sep else next(values, "")))
        elif name.startswith(("--p6-", "--p6c-")) or name in ("--thermal-dogbone", "--trace-thermals", "--thermal-relief", "--thermal-anchor"):
            flags.append(token)
        else:
            skipped += 1
    return dict(backend=args.backend, policy=args.policy, portfolio=args.portfolio,
                threads=args.threads, max_iter=args.max_iter, window_opt=not args.no_window_opt,
                search_flags=flags, unrecorded_router_tokens=skipped)


def run_drc(pcb_path: Path, drc_json: Path, refill: bool, overlaps: list[dict[str, Any]]) -> dict[str, Any]:
    cmd = [str(KICAD_CLI), "pcb", "drc"]
    if refill:
        cmd.append("--refill-zones")
    cmd.extend(["--severity-all", "--format", "json", "--output", str(drc_json), str(pcb_path)])
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    data = json.loads(drc_json.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or any(
        not isinstance(data.get(key), list) or not all(isinstance(item, dict) for item in data[key])
        for key in ("unconnected_items", "violations")
    ) or any(item.get("severity") not in ("warning", "error", "ignore", "info")
             or not isinstance(item.get("type"), str) or not item["type"].strip()
             for item in data["violations"]):
        raise ValueError(f"Incomplete KiCad DRC report: {drc_json}")
    unconn = data["unconnected_items"]
    errs = [v for v in data["violations"] if v.get("severity") == "error"]
    hole_warns = [
        v
        for v in data["violations"]
        if v.get("severity") == "warning" and "hole" in v.get("type", "").lower()
    ]
    by_type = collections.Counter(v.get("type", "unknown") for v in errs)
    overlap_cnt = len(overlaps)
    starved = by_type.get("starved_thermal", 0)
    return {
        "unconnected_count": len(unconn),
        "error_count": len(errs),
        "geometric_drc_errors": len(errs) - starved,
        "starved_thermal_count": starved,
        "_unconnected_items": unconn,
        "_violations": errs,
        "hole_warning_count": len(hole_warns),
        "overlapping_drills": overlap_cnt,
        "overlapping_drill_samples": overlaps[:5],
        "by_type": dict(by_type),
        "clean_pass": len(unconn) == 0 and len(errs) == 0 and overlap_cnt == 0,
    }


def _net_label(item: dict[str, Any]) -> str:
    for key in ("net_name", "netname", "net"):
        value = item.get(key)
        if isinstance(value, str) and value.strip():
            return value.strip()
    # Quoted zone names may contain brackets. Bus indices belong to the net.
    desc = str(item.get("description", "")).split(" on ", 1)[0]
    matches = re.findall(r"\[((?:[^\[\]]|\[[^\[\]]*\])+)\](?=\s|$)", desc)
    return matches[-1].strip() if matches else ""


def _open_nets(drc: dict[str, Any]) -> collections.Counter:
    nets = collections.Counter()
    for entry in drc.get("_unconnected_items", []):
        names = {_net_label(item) for item in entry.get("items", [])}
        if len(names) == 1 and "" not in names:
            nets[names.pop()] += 1
    return nets


def _thermal_sites(drc: dict[str, Any]) -> collections.Counter:
    sites = collections.Counter()
    for entry in drc.get("_violations", []):
        if entry.get("type") != "starved_thermal":
            continue
        # A through pad can lose spokes on different layers of the same zone.
        layer = re.search(r"\blayer ([^;)]+)", entry.get("description", ""))
        ids = [item.get("uuid") for item in entry.get("items", [])]
        if layer and len(ids) == 2 and all(isinstance(uid, str) and uid.strip() for uid in ids):
            sites[(layer.group(1), *sorted(ids))] += 1
    return sites


def _accept_feedback(current: dict[str, Any], retry: dict[str, Any]) -> bool:
    # A thermal fix cannot pay for a new open, drill overlap or other error type.
    keys = ("overlapping_drills", "unconnected_count", "error_count")
    if any(retry[k] > current[k] for k in keys):
        return False
    if any(count > current["by_type"].get(kind, 0) for kind, count in retry["by_type"].items()):
        return False
    sites = _thermal_sites(retry)
    if sum(sites.values()) != retry["by_type"].get("starved_thermal", 0) or sites - _thermal_sites(current):
        return False
    before, after = _open_nets(current), _open_nets(retry)
    if sum(after.values()) != retry["unconnected_count"] or after - before:
        return False
    return any(retry[k] < current[k] for k in keys)


def _accept_center(before, after, uid, net):
    # KiCad may choose different ratsnest representatives after refill.
    cleared = _thermal_sites(before) - _thermal_sites(after)
    return bool(net and not _open_nets(after)[net]
                and not after["geometric_drc_errors"] and not after["overlapping_drills"]
                and any(uid in site[1:] for site in cleared)
                and _accept_feedback(before, after))


def _accept_bridge(before, after, data):
    net, signal = data["net"], data["signal_net"]
    remaining = _open_nets(after)
    return bool(net and signal and net != signal and data["target_joined"]
                and data["checked_nets"] >= 2 and not remaining[signal]
                and not after["error_count"] and not after["overlapping_drills"]
                and remaining[net] < _open_nets(before)[net]
                and after["unconnected_count"] < before["unconnected_count"]
                and _accept_feedback(before, after))


def _local_retry(source, target, before, signal=None, index=0):
    mode = "bridge" if signal else "center"
    candidate = source.with_name(f"local_retry_{index}.kicad_pcb")
    info = source.with_name(f"local_retry_{index}.json")
    report = dict(mode=mode, target=target, accepted=False)
    if signal:
        report["signal"] = signal

    def sync_rules():
        for suffix in (".kicad_pro", ".kicad_dru"):
            rules = source.with_suffix(suffix)
            if rules.exists():
                shutil.copy2(rules, candidate.with_suffix(suffix))

    sync_rules()
    subprocess.run([str(KICAD_PYTHON), "-c", PCBNEW_E2E_SCRIPT,
                    str(Path(resolve_board_io_path()).parent), mode,
                    str(source), str(candidate), target, *([signal] if signal else []), str(info)], check=True)
    data = json.loads(info.read_text())
    if "reason" in data:
        report["reason"] = data["reason"]
        return report, None
    sync_rules()
    after = run_drc(candidate, info.with_suffix(".drc.json"), True, data["overlaps"])
    report["attempts"] = [{k: v for k, v in d.items() if not k.startswith("_")}
                          for d in (before, after)]
    report["edited_net"] = data["net"]
    report["remaining_net_opens"] = _open_nets(after)[data["net"]]
    report["increased_opens"] = dict(_open_nets(after) - _open_nets(before))
    if signal:
        report.update({k: data[k] for k in ("signal_net", "checked_nets", "target_joined")})
        report["accepted"] = _accept_bridge(before, after, data)
    else:
        report["accepted"] = _accept_center(before, after, data["uid"], data["net"])
    if report["accepted"]:
        report["router_metrics_scope"] = f"before_{mode}"
        report["constraint_report_scope"] = f"before_{mode}"
        return report, (candidate, data["stats"], after)
    report["reason"] = ("Edited net still open" if not signal and report["remaining_net_opens"]
                        else "Target clearance or regression check failed")
    return report, None


def _repair_sequence(source, stats, drc, requests):
    records = []
    for index, (target, signal) in enumerate(requests):
        report, selected = _local_retry(source, target, drc, signal, index)
        records.append(report)
        if selected:
            source, stats, drc = selected
        if drc["clean_pass"]:
            break
    if len(records) == 1:
        return records[0], source, stats, drc
    summary = dict(mode="bridge", steps=records, accepted=any(r["accepted"] for r in records))
    if summary["accepted"]:
        summary.update(router_metrics_scope="before_bridge", constraint_report_scope="before_bridge")
    return summary, source, stats, drc


def _signal_result(source, candidate, record, before):
    if not isinstance(record, dict) or type(record.get("accepted")) is not bool:
        raise ValueError("Invalid signal retry status")
    elapsed = record.get("route_wall_ms", 0)
    if type(elapsed) not in (int, float) or not math.isfinite(elapsed) or elapsed < 0:
        raise ValueError("Invalid signal retry time")
    if not record["accepted"]:
        return None
    if not candidate.is_file() or not candidate.stat().st_size:
        raise ValueError("Missing signal candidate")
    for suffix in (".kicad_pro", ".kicad_dru"):
        rules = source.with_suffix(suffix)
        if rules.exists() and rules.read_bytes() != candidate.with_suffix(suffix).read_bytes():
            raise ValueError("Signal candidate changed project rules")
    stats = record.get("stats")
    attempts = record.get("attempts")
    if not isinstance(stats, dict) or not isinstance(attempts, list) or len(attempts) != 2:
        raise ValueError("Incomplete signal retry report")
    final = attempts[-1]
    if (not isinstance(final, dict) or final.get("error_count") != 0
            or final.get("overlapping_drills") != 0 or type(final.get("clean_pass")) is not bool
            or type(final.get("unconnected_count")) is not int
            or not 0 <= final["unconnected_count"] < before["unconnected_count"]
            or final["clean_pass"] != (final["unconnected_count"] == 0)
            or any(type(stats.get(key)) not in (float, int) or not math.isfinite(stats[key])
                   or stats[key] < 0 for key in ("total_segs", "total_vias", "total_wirelength_mm"))):
        raise ValueError("Invalid signal retry measurements")
    return candidate, stats, final


def _signal_sequence(source, router, requests, stats, drc):
    records = []
    worker = Path(resolve_board_io_path()).with_name("signal_repair.py")
    for index, (blocker, target, grid) in enumerate(requests):
        if not drc["unconnected_count"]:
            break
        candidate = source.with_name(f"signal_{index}.kicad_pcb")
        info = candidate.with_suffix(".json")
        try:
            subprocess.run([str(KICAD_PYTHON), str(worker), str(source), str(router),
                            str(candidate), str(info), blocker, target, grid], check=True)
            record = json.loads(info.read_text())
            result = _signal_result(source, candidate, record, drc)
            if result:
                source, stats, drc = result
        except (OSError, ValueError, subprocess.CalledProcessError) as exc:
            record = dict(accepted=False, blocker=blocker, target=target, reason=str(exc))
        records.append(record)
    return records, source, stats, drc


def _focus_from_drc(drc_res: dict[str, Any]) -> list[dict[str, Any]]:
    out: list[dict[str, Any]] = []

    def add(item: dict[str, Any], default_kind: str) -> None:
        desc = str(item.get("description", ""))
        typ = str(item.get("type", ""))
        net_name = _net_label(item)
        if not net_name:
            for sub in item.get("items", []) or []:
                net_name = _net_label(sub)
                if net_name:
                    break
        pos = item.get("pos") or item.get("position")
        if typ == "starved_thermal":
            # KiCad lists the zone anchor before the affected pad.
            for sub in item.get("items", []) or []:
                if not re.search(r"\bpad\b", str(sub.get("description", "")), re.I):
                    continue
                pad_pos = sub.get("pos") or sub.get("position")
                if isinstance(pad_pos, dict) and all(pad_pos.get(k) is not None for k in ("x", "y")):
                    pos = pad_pos
                    break
        x = y = None
        if isinstance(pos, dict):
            x, y = pos.get("x"), pos.get("y")
        if x is None:
            for sub in item.get("items", []) or []:
                spos = sub.get("pos") or sub.get("position")
                if isinstance(spos, dict) and spos.get("x") is not None:
                    x, y = spos.get("x"), spos.get("y")
                    break
        if net_name and x is not None and y is not None:
            low = f"{typ} {desc}".lower()
            if "starved_thermal" in typ or "thermal" in low:
                kind = "starved_thermal"
            elif "plane" in low:
                kind = "plane_cut"
            else:
                kind = default_kind
            out.append(
                {
                    "kind": kind,
                    "net_name": str(net_name),
                    "x_mm": float(x),
                    "y_mm": float(y),
                    "radius_mm": 2.5,
                }
            )

    for it in drc_res.get("_unconnected_items", []) or []:
        add(it, "open")
    for v in drc_res.get("_violations", []) or []:
        add(v, "open")
    return out


def _copy_project_sidecars(
    pro_src: Path,
    dru_src: Path,
    has_dru: bool,
    in_pcb: Path,
    out_pcb: Path,
    overwrite_project: bool,
    exported_dru: Path | None = None,
) -> None:
    if _same_path(out_pcb, in_pcb):
        return
    dst_pro = out_pcb.with_suffix(".kicad_pro")
    dst_dru = out_pcb.with_suffix(".kicad_dru")
    same_dir = out_pcb.parent.resolve() == in_pcb.parent.resolve()
    if pro_src.exists() and (overwrite_project or same_dir or not dst_pro.exists()):
        if not _same_path(pro_src, dst_pro):
            shutil.copy2(pro_src, dst_pro)
    if has_dru and (overwrite_project or same_dir or not dst_dru.exists()):
        # An exported DRU destined for dst_dru must win: never overwrite it
        # with the input dru_src.
        if exported_dru is not None and _same_path(dst_dru, exported_dru):
            return
        if not _same_path(dru_src, dst_dru):
            shutil.copy2(dru_src, dst_dru)


def main() -> int:
    ap = argparse.ArgumentParser(description="E2E KiCad PCB autorouter (Rust + Metal)")
    ap.add_argument("input_pcb", type=Path, help="Input .kicad_pcb file")
    ap.add_argument("-o", "--output", type=Path, default=None, help="Output .kicad_pcb path")
    ap.add_argument("--in-place", action="store_true", help="Overwrite input_pcb directly (creates .bak)")
    ap.add_argument(
        "--incremental",
        "--keep-existing",
        dest="incremental",
        action="store_true",
        help="Keep ALL existing tracks/vias as fixed obstacles and route only remaining airwires",
    )
    ap.add_argument(
        "--keep-locked",
        action="store_true",
        help="Keep locked tracks/vias as fixed obstacles and re-route unlocked nets",
    )
    ap.add_argument("--constraints", type=Path, default=None, help="constraints.v1 JSON file")
    ap.add_argument("--auto-diff-pairs", action="store_true")
    ap.add_argument("--gnd-layer", action="append", default=[])
    ap.add_argument("--layer-role", action="append", default=[])
    ap.add_argument("--prefer-layer", action="append", default=[])
    ap.add_argument("--diff-pair", action="append", default=[])
    ap.add_argument("--length-match", action="append", default=[])
    ap.add_argument("--impedance", action="append", default=[])
    ap.add_argument("--no-refill-zones", action="store_true", help="Skip zone refill after import")
    ap.add_argument("--no-drc", action="store_true", help="Skip kicad-cli DRC verification")
    ap.add_argument("--allow-drc-fail", action="store_true", help="Still publish output and exit 0 when DRC fails")
    ap.add_argument("--overwrite-project", action="store_true", help="Overwrite existing .kicad_pro/.kicad_dru in output folder")
    ap.add_argument("--dsn-only", action="store_true", help="Do not pass --meta (test pure DSN parity)")
    ap.add_argument("--backend", choices=["auto", "cpu", "metal"], default="auto")
    ap.add_argument("--policy", choices=["heuristic", "sidecar"], default="heuristic")
    ap.add_argument("--sidecar-url", default="http://127.0.0.1:8787/policy")
    ap.add_argument("--sidecar-model", default=None)
    ap.add_argument("--portfolio", type=int, default=0)
    ap.add_argument("--threads", type=int, default=0)
    ap.add_argument("--max-iter", type=int, default=16)
    ap.add_argument("--dru", type=Path, default=None, help="Override .kicad_dru rules path")
    ap.add_argument("--router-bin", default=None, help="Override path to kicad-router binary")
    ap.add_argument(
        "--router-arg",
        action="append",
        default=[],
        help="Extra argument appended verbatim to the kicad-router command (repeatable)",
    )
    ap.add_argument("--export-trace", type=Path, default=None)
    ap.add_argument("--report-json", type=Path, default=None)
    ap.add_argument("--allow-via-in-pad", action="store_true", help="Allow vias inside small SMD pads (default: avoid)")
    ap.add_argument("--no-return-vias", action="store_true", help="Disable automatic GND return-path vias")
    ap.add_argument("--no-crosstalk-halo", action="store_true", help="Disable 3W/5W crosstalk halo cost")
    ap.add_argument("--no-window-opt", action="store_true", help="Disable exact-oracle Metal window optimization")
    ap.add_argument("--focus-windows", type=Path, default=None, help="JSON focus windows for window optimization")
    ap.add_argument("--signal-retry", nargs=3, action="append", metavar=("BLOCKER", "TARGET", "GRID_UM"),
                    help="Reroute one unlocked two-pad blocker to close a signal (repeatable, 0 for auto pitch)")
    retry = ap.add_mutually_exclusive_group()
    retry.add_argument("--bridge-retry", action="append", nargs=2, metavar=("TARGET", "SIGNAL"),
                       help="Try a local plane drop around a signal bridge (two REF.PAD selectors, repeatable)")
    retry.add_argument("--thermal-center-retry", metavar="REF.PAD",
                       help="Try a centered SMD escape on one starved pad after full routing")
    retry.add_argument("--thermal-access-retry", action="store_true",
                       help="On starved thermals, retry once without extra tap ports")
    retry.add_argument("--drc-feedback-pass", action="store_true", help="One targeted retry routing pass from KiCad DRC focus windows")
    ap.add_argument(
        "--export-dru",
        type=Path,
        default=None,
        help="Export compiled constraints.v1 rules as KiCad 10 .kicad_dru",
    )
    args = ap.parse_args()
    selectors = [pad for pair in args.bridge_retry or [] for pad in pair]
    if args.thermal_center_retry is not None:
        selectors.append(args.thermal_center_retry)
    for blocker, target, grid in args.signal_retry or []:
        if not blocker or not target or blocker == target or not grid.isdecimal() or len(grid) > 5:
            ap.error("--signal-retry requires distinct nets and an unsigned grid pitch (0 for auto)")
    if (selectors or args.signal_retry) and (
        any(not re.fullmatch(r".+\..+", pad) for pad in selectors) or any(a == b for a, b in args.bridge_retry or [])
        or args.no_drc or args.no_refill_zones
        or args.incremental or args.keep_locked or args.constraints or args.auto_diff_pairs
        or args.diff_pair or args.length_match or args.impedance or args.export_trace
        or any(flag.split("=", 1)[0] in {
            "--export-trace", "--constraints", "--incremental", "--keep-locked",
            "--auto-diff-pairs", "--diff-pair", "--length-match", "--impedance",
        } for flag in args.router_arg)
    ):
        ap.error("Local repair requires valid selectors, full routing, refill, DRC and no trace or pair/length constraints")
    if args.thermal_access_retry and (args.no_drc or any(
        flag.split("=")[0] in ("--p6-off", "--p6-access") for flag in args.router_arg
    )):
        ap.error("--thermal-access-retry requires DRC and automatic access selection")

    in_pcb = args.input_pcb.resolve()
    if not in_pcb.exists():
        print(f"Input PCB not found: {in_pcb}", file=sys.stderr)
        return 1

    # Compute sidecar sources BEFORE the collision checks so every output
    # (-o, --export-dru, --report-json, --export-trace) is checked against
    # in_pcb, pro_src (if it exists) and dru_src (if has_dru).
    pro_src = in_pcb.with_suffix(".kicad_pro")
    dru_src = args.dru.resolve() if args.dru else in_pcb.with_suffix(".kicad_dru")
    has_dru = dru_src.exists()
    input_paths = [in_pcb]
    if pro_src.exists():
        input_paths.append(pro_src)
    if has_dru:
        input_paths.append(dru_src)
    if args.focus_windows is not None:
        input_paths.append(args.focus_windows.resolve())

    if args.in_place:
        out_pcb = in_pcb
    elif args.output is not None:
        out_pcb = args.output.resolve()
        for input_path in input_paths:
            if _same_path(out_pcb, input_path):
                print(
                    f"Refusing to let -o/--output overwrite input file `{input_path}` "
                    "without --in-place.",
                    file=sys.stderr,
                )
                return 1
    else:
        out_pcb = in_pcb.with_name(f"{in_pcb.stem}_routed.kicad_pcb")

    for label, p in (
        ("-o/--output", out_pcb if (args.output is not None and not args.in_place) else None),
        ("--report-json", args.report_json),
        ("--export-trace", args.export_trace),
        ("--export-dru", args.export_dru),
    ):
        if p is None:
            continue
        for input_path in input_paths:
            if _same_path(p, input_path):
                print(
                    f"Refusing to let {label} overwrite input file `{input_path}`.",
                    file=sys.stderr,
                )
                return 1

    # Cross-output alias guard: refuse if ANY two outputs resolve to the
    # same path (they would clobber each other mid-publish).
    all_outputs = [("-o/--output", out_pcb)]
    for label, p in (
        ("--export-dru", args.export_dru),
        ("--report-json", args.report_json),
        ("--export-trace", args.export_trace),
    ):
        if p is not None:
            all_outputs.append((label, p))
    for i in range(len(all_outputs)):
        for j in range(i + 1, len(all_outputs)):
            label_a, path_a = all_outputs[i]
            label_b, path_b = all_outputs[j]
            if _same_path(path_a, path_b):
                print(
                    f"Refusing: outputs {label_a} and {label_b} resolve to the same path "
                    f"`{path_a.resolve()}`.",
                    file=sys.stderr,
                )
                return 1

    router_bin = find_router_bin(args.router_bin)
    io_dir = str(Path(resolve_board_io_path()).parent)
    strip_mode = kicad_board_io.resolve_strip_mode(
        incremental=args.incremental,
        keep_locked=args.keep_locked,
        strip_all=True,
        constraints_path=args.constraints,
    )
    if args.dsn_only and strip_mode == "unlocked":
        print("Error: --keep-locked cannot be combined with --dsn-only (DSN omits lock flags).", file=sys.stderr)
        return 1
    refill = not args.no_refill_zones

    t_e2e = time.perf_counter()
    with tempfile.TemporaryDirectory(prefix="kicad_alt_router_") as td:
        tmp = Path(td)
        src_copy = tmp / f"{in_pcb.stem}.kicad_pcb"
        shutil.copy2(in_pcb, src_copy)
        if pro_src.exists():
            shutil.copy2(pro_src, tmp / f"{in_pcb.stem}.kicad_pro")
        if has_dru:
            shutil.copy2(dru_src, tmp / f"{in_pcb.stem}.kicad_dru")

        prep_pcb = tmp / "prepared.kicad_pcb"
        dsn_path = tmp / f"{in_pcb.stem}.dsn"
        meta_path = tmp / "board_meta.json"
        ses_path = tmp / "routed.ses"
        router_rep = tmp / "router_report.json"
        stats_path = tmp / "stats.json"
        overlap_path = tmp / "overlaps.json"
        tmp_out_pcb = tmp / f"{in_pcb.stem}_out.kicad_pcb"

        subprocess.run(
            [
                str(KICAD_PYTHON),
                "-c",
                PCBNEW_E2E_SCRIPT,
                io_dir,
                "prepare",
                str(src_copy),
                str(prep_pcb),
                str(dsn_path),
                str(meta_path),
                strip_mode,
            ],
            check=True,
        )

        cmd = [
            str(router_bin),
            "-de",
            str(dsn_path),
            "-do",
            str(ses_path),
            "--backend",
            args.backend,
            "--policy",
            args.policy,
            "--sidecar-url",
            args.sidecar_url,
            "--portfolio",
            str(args.portfolio),
            "--threads",
            str(args.threads),
            "--max-iter",
            str(args.max_iter),
            "--report",
            str(router_rep),
        ]
        if not args.dsn_only:
            cmd.extend(["--meta", str(meta_path)])
        if has_dru:
            cmd.extend(["--dru", str(dru_src)])
        if args.constraints:
            cmd.extend(["--constraints", str(args.constraints.resolve())])
        if strip_mode == "keep":
            cmd.append("--incremental")
        elif strip_mode == "unlocked":
            cmd.append("--keep-locked")
        if args.auto_diff_pairs:
            cmd.append("--auto-diff-pairs")
        for v in args.gnd_layer:
            cmd.extend(["--gnd-layer", v])
        for v in args.layer_role:
            cmd.extend(["--layer-role", v])
        for v in args.prefer_layer:
            cmd.extend(["--prefer-layer", v])
        for v in args.diff_pair:
            cmd.extend(["--diff-pair", v])
        for v in args.length_match:
            cmd.extend(["--length-match", v])
        for v in args.impedance:
            cmd.extend(["--impedance", v])
        if args.sidecar_model:
            cmd.extend(["--sidecar-model", args.sidecar_model])
        if args.export_trace:
            cmd.extend(["--export-trace", str(args.export_trace)])
        if args.allow_via_in_pad:
            cmd.append("--allow-via-in-pad")
        if args.no_return_vias:
            cmd.append("--no-return-vias")
        if args.no_crosstalk_halo:
            cmd.append("--no-crosstalk-halo")
        if args.no_window_opt:
            cmd.append("--no-window-opt")
        if args.focus_windows is not None:
            cmd.extend(["--focus-windows", str(args.focus_windows.resolve())])
        cmd.extend(args.router_arg)
        if args.export_dru:
            # Stage inside the temp dir; published atomically after DRC/publish
            # checks below so a failed run cannot clobber an input-side file.
            cmd.extend(["--export-dru", str(tmp / "exported.kicad_dru")])

        t_route = time.perf_counter()
        subprocess.run(cmd, check=True)
        route_wall_ms = round((time.perf_counter() - t_route) * 1000.0, 2)

        subprocess.run(
            [
                str(KICAD_PYTHON),
                "-c",
                PCBNEW_E2E_SCRIPT,
                io_dir,
                "import",
                str(prep_pcb),
                str(ses_path),
                str(tmp_out_pcb),
                "1" if refill else "0",
                str(stats_path),
                "1" if strip_mode == "keep" else "0",
                str(overlap_path),
            ],
            check=True,
        )

        # Re-sync project/DRU rules AFTER pcbnew.SaveBoard so default rules never clobber DRC.
        if pro_src.exists():
            shutil.copy2(pro_src, tmp_out_pcb.with_suffix(".kicad_pro"))
        staged_dru = tmp / "exported.kicad_dru"
        if args.export_dru and staged_dru.exists():
            # Stage the EXACT exported custom rules beside the temp PCB BEFORE
            # run_drc so KiCad 10 DRC validates them.
            shutil.copy2(staged_dru, tmp_out_pcb.with_suffix(".kicad_dru"))
        elif has_dru:
            # No staged export (router wrote none): fall back cleanly to the
            # input custom rules instead of running DRC with no rules at all.
            shutil.copy2(dru_src, tmp_out_pcb.with_suffix(".kicad_dru"))

        stats = json.loads(stats_path.read_text(encoding="utf-8"))
        overlaps = json.loads(overlap_path.read_text(encoding="utf-8"))
        rrep = json.loads(router_rep.read_text(encoding="utf-8"))

        # Verify BEFORE publishing to destination!
        drc_res = None
        if not args.no_drc:
            drc_res = run_drc(tmp_out_pcb, tmp / "drc.json", refill=refill, overlaps=overlaps)

        retry_report = None
        if drc_res is not None:
            thermal = drc_res.get("starved_thermal_count", 0) > 0
            if (args.thermal_center_retry and thermal) or (args.bridge_retry and drc_res["unconnected_count"]):
                if (rrep.get("constraint_report") or {}).get("active") is not False or strip_mode != "all":
                    retry_report = dict(mode="bridge" if args.bridge_retry else "center", accepted=False, reason="Active or unknown constraints or preserved copper")
                else:
                    retry_report, tmp_out_pcb, stats, drc_res = _repair_sequence(
                        tmp_out_pcb, stats, drc_res, args.bridge_retry or [(args.thermal_center_retry, None)])
            disable_access = args.thermal_access_retry and thermal
            focus = []
            if args.drc_feedback_pass and (thermal or drc_res["unconnected_count"] > 0):
                focus = _focus_from_drc(drc_res)
            if disable_access or focus:
                ses2 = tmp / "routed2.ses"
                rep2 = tmp / "router_report2.json"
                stats2_path = tmp / "stats2.json"
                overlap2_path = tmp / "overlaps2.json"
                out2_pcb = tmp / f"{in_pcb.stem}_out2.kicad_pcb"
                cmd2 = list(cmd)
                repl = {str(ses_path): str(ses2), str(router_rep): str(rep2)}
                cmd2 = [repl.get(a, a) for a in cmd2]
                for flag, newval in (
                    ("--export-trace", str(tmp / "trace2.jsonl")),
                    ("--export-dru", str(tmp / "exported2.kicad_dru")),
                ):
                    if flag in cmd2:
                        cmd2[cmd2.index(flag) + 1] = newval
                if disable_access:
                    cmd2.append("--p6-access=off")
                else:
                    focus_path = tmp / "focus_windows.json"
                    if args.focus_windows is not None:
                        user_focus = json.loads(args.focus_windows.resolve().read_text(encoding="utf-8"))
                        if isinstance(user_focus, list):
                            focus = user_focus + focus
                        elif isinstance(user_focus, dict):
                            focus = [user_focus] + focus
                        cmd2[cmd2.index("--focus-windows") + 1] = str(focus_path)
                    else:
                        cmd2.extend(["--focus-windows", str(focus_path)])
                    focus_path.write_text(json.dumps(focus), encoding="utf-8")
                t_retry = time.perf_counter()
                subprocess.run(cmd2, check=True)
                retry_ms = round((time.perf_counter() - t_retry) * 1000.0, 2)
                route_wall_ms = round(route_wall_ms + retry_ms, 2)
                subprocess.run(
                    [
                        str(KICAD_PYTHON),
                        "-c",
                        PCBNEW_E2E_SCRIPT,
                        io_dir,
                        "import",
                        str(prep_pcb),
                        str(ses2),
                        str(out2_pcb),
                        "1" if refill else "0",
                        str(stats2_path),
                        "1" if strip_mode == "keep" else "0",
                        str(overlap2_path),
                    ],
                    check=True,
                )
                if pro_src.exists():
                    shutil.copy2(pro_src, out2_pcb.with_suffix(".kicad_pro"))
                staged2 = tmp / "exported2.kicad_dru"
                if args.export_dru and staged2.exists():
                    shutil.copy2(staged2, out2_pcb.with_suffix(".kicad_dru"))
                elif has_dru:
                    shutil.copy2(dru_src, out2_pcb.with_suffix(".kicad_dru"))
                stats2 = json.loads(stats2_path.read_text(encoding="utf-8"))
                overlaps2 = json.loads(overlap2_path.read_text(encoding="utf-8"))
                rrep2 = json.loads(rep2.read_text(encoding="utf-8"))
                drc2 = run_drc(out2_pcb, tmp / "drc2.json", refill=refill, overlaps=overlaps2)
                trace2 = tmp / "trace2.jsonl"
                missing = [name for name, requested, path in (
                    ("trace", args.export_trace, trace2), ("dru", args.export_dru, staged2)
                ) if requested and not path.is_file()]
                retry_report = {
                    "missing_exports": missing,
                    "new_thermal_sites": list((_thermal_sites(drc2) - _thermal_sites(drc_res)).elements()),
                    "increased_opens": dict(_open_nets(drc2) - _open_nets(drc_res)),
                    "mode": "access_off" if disable_access else "focus",
                    "route_wall_ms": retry_ms,
                    "accepted": not missing and _accept_feedback(drc_res, drc2),
                    "attempts": [{k: d[k] for k in ("unconnected_count", "error_count",
                                                   "by_type", "overlapping_drills")}
                                 for d in (drc_res, drc2)],
                }
                if retry_report["accepted"]:
                    stats, overlaps, rrep, drc_res = stats2, overlaps2, rrep2, drc2
                    tmp_out_pcb = out2_pcb
                    if staged2.exists():
                        shutil.copy2(staged2, tmp / "exported.kicad_dru")
                    if args.export_trace:
                        args.export_trace.parent.mkdir(parents=True, exist_ok=True)
                        shutil.copy2(trace2, args.export_trace)

        signal_report = []
        if args.signal_retry and drc_res["unconnected_count"]:
            if (rrep.get("constraint_report") or {}).get("active") is not False or strip_mode != "all":
                signal_report.append(dict(accepted=False, reason="Active or unknown constraints or preserved copper"))
            else:
                signal_report, tmp_out_pcb, stats, drc_res = _signal_sequence(
                    tmp_out_pcb, router_bin, args.signal_retry, stats, drc_res)
                route_wall_ms = round(route_wall_ms + sum(r.get("route_wall_ms", 0) for r in signal_report), 2)

        published_path = out_pcb
        blocked_in_place = False
        if drc_res is not None and not drc_res["clean_pass"] and args.in_place and not args.allow_drc_fail:
            # Never clobber the user's original file with a failing in-place run.
            published_path = in_pcb.with_name(f"{in_pcb.stem}_failed_candidate.kicad_pcb")
            blocked_in_place = True
        else:
            published_path.parent.mkdir(parents=True, exist_ok=True)
            if args.in_place and in_pcb.exists():
                bak = in_pcb.with_name(f"{in_pcb.name}.bak")
                shutil.copy2(in_pcb, bak)

        stage_dst = published_path.with_name(f".{published_path.name}.tmp.{os.getpid()}")
        shutil.copy2(tmp_out_pcb, stage_dst)
        os.replace(stage_dst, published_path)
        exported_dru_path = args.export_dru.resolve() if args.export_dru else None
        effective_dru_path = exported_dru_path
        if exported_dru_path is not None:
            drc_failed = drc_res is not None and not drc_res["clean_pass"] and not args.allow_drc_fail
            staged_dru = tmp / "exported.kicad_dru"
            if blocked_in_place or drc_failed:
                # Never overwrite the user's --export-dru final path on a
                # failed/blocked run. Publish the candidate DRU beside the
                # published (candidate) PCB, unless that would collide with
                # the requested --export-dru path, in which case skip it.
                candidate_dru_path = published_path.with_name(
                    f"{published_path.stem}_failed_candidate.kicad_dru"
                )
                if staged_dru.exists() and not _same_path(candidate_dru_path, exported_dru_path):
                    effective_dru_path = candidate_dru_path
                else:
                    effective_dru_path = None
            if effective_dru_path is not None and staged_dru.exists():
                effective_dru_path.parent.mkdir(parents=True, exist_ok=True)
                dru_stage_dst = effective_dru_path.with_name(
                    f".{effective_dru_path.name}.tmp.{os.getpid()}"
                )
                shutil.copy2(staged_dru, dru_stage_dst)
                os.replace(dru_stage_dst, effective_dru_path)
                if _same_path(effective_dru_path, exported_dru_path):
                    pass
                else:
                    print(
                        f"[kicad-route-pcb] Exported DRU diverted to candidate {effective_dru_path} "
                        f"(DRC {'blocked in-place' if blocked_in_place else 'failed'} without --allow-drc-fail; "
                        f"final {exported_dru_path} left untouched)",
                        file=sys.stderr,
                    )
            elif (blocked_in_place or drc_failed) and staged_dru.exists():
                print(
                    f"[kicad-route-pcb] Skipping candidate DRU publish on failed DRC: "
                    f"candidate path would collide with --export-dru {exported_dru_path}; "
                    f"final path left untouched",
                    file=sys.stderr,
                )
        # Published exported DRU first; guard ensures this never overwrites it.
        _copy_project_sidecars(
            pro_src,
            dru_src,
            has_dru,
            in_pcb,
            published_path,
            args.overwrite_project,
            exported_dru=effective_dru_path,
        )

    total_e2e_ms = round((time.perf_counter() - t_e2e) * 1000.0, 2)
    drc_public = (
        {k: v for k, v in drc_res.items() if not k.startswith("_")} if drc_res is not None else None
    )
    summary = {
        "board_io_path": resolve_board_io_path(),
        "input_pcb": str(in_pcb),
        "output_pcb": str(published_path),
        "blocked_in_place": blocked_in_place,
        "strip_mode": strip_mode,
        "dsn_only": args.dsn_only,
        "initial_search": initial_search_settings(args),
        "route_wall_ms": route_wall_ms,
        "total_e2e_ms": total_e2e_ms,
        "stats": stats,
        "router_metrics": rrep["metrics"],
        "constraint_report": rrep.get("constraint_report"),
        "drc": drc_public,
        "retry": retry_report,
    }
    if args.signal_retry:
        summary["signal_retries"] = signal_report
        if any(record["accepted"] for record in signal_report):
            summary["router_metrics_scope"] = "before_local_repairs"
            summary["constraint_report_scope"] = "before_local_repairs"
    if args.report_json:
        args.report_json.parent.mkdir(parents=True, exist_ok=True)
        args.report_json.write_text(json.dumps(summary, indent=2), encoding="utf-8")

    drc_str = (
        f"unconn={drc_res['unconnected_count']} drc={drc_res['error_count']} "
        f"ovlp_drills={drc_res['overlapping_drills']} CP={drc_res['clean_pass']}"
        if drc_res is not None
        else "drc=skipped"
    )
    print(
        f"[kicad-route-pcb] {in_pcb.name} -> {published_path} | mode={strip_mode} | "
        f"route={route_wall_ms:.1f}ms e2e={total_e2e_ms:.1f}ms | "
        f"arm={rrep['metrics']['winning_arm']} vias={stats['total_vias']} "
        f"wl={stats['total_wirelength_mm']}mm | {drc_str}"
    )
    if blocked_in_place:
        print(
            f"[kicad-route-pcb] In-place overwrite blocked because DRC failed; saved candidate to {published_path}",
            file=sys.stderr,
        )
    if drc_res is None or args.allow_drc_fail or drc_res["clean_pass"]:
        return 0
    if drc_res["error_count"] > 0 or drc_res["overlapping_drills"] > 0:
        return 3
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
