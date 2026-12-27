#!/usr/bin/env python3
"""Wave 4 External Real-World KiCad Benchmark Campaign (13 boards, 4L-14L).

Downloads 13 pinned, mostly permissively licensed, production-shipped KiCad PCBs into
`benchmarks/external_corpus/` (gitignored; `mnt_reform2_mb30` CERN-OHL-S-2.0 is local eval only),
prepares identical unrouted boards and Specctra DSN files via KiCad 10 `pcbnew`, benchmarks:
  - orig_human        (real shipped human layout, read-only)
  - freerouting_v2_6  (tools/freerouting/freerouting-cli -mp 10)
  - metal_pcb_v4      (scripts/kicad_route_e2e.py --router-bin <required>)
and evaluates all outputs with `scripts/routing_decision_api.py` (routing_decision.v2).
"""

from __future__ import annotations

import argparse
import collections
import json
import math
import os
import shutil
import signal
import statistics
import subprocess
import sys
import time
import urllib.request
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent
CORPUS_DIR = ROOT / "benchmarks" / "external_corpus"
REPORTS_DIR = ROOT / "benchmarks" / "reports"
SCRIPTS_DIR = ROOT / "scripts"
FREEROUTING_BIN = ROOT / "tools" / "freerouting" / "freerouting-cli"
KICAD_CLI = Path("/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli")
KICAD_PYTHON = Path(
    "/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3"
)

if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import routing_decision_api as rda  # noqa: E402

_BENCH_DIR = Path(__file__).resolve().parent
if str(_BENCH_DIR) not in sys.path:
    sys.path.insert(0, str(_BENCH_DIR))

from prepared import PreparedInputError, validate_prepared  # noqa: E402
import bench_runs  # noqa: E402
from bench_runs import (  # noqa: E402
    compute_new_error_instances_by_type,
    hash_unrouted_files,
    interleaved_repeat_schedule,
    open_run,
    record_prepared_inputs,
    summarize_metric_repeats,
    summarize_repeats,
)

RUNS_ROOT = ROOT / "benchmarks" / "runs"
E2E_SCRIPT = SCRIPTS_DIR / "kicad_route_e2e.py"

BOARD_SPECS: list[dict[str, Any]] = [
    {
        "name": "glasgow_revC3",
        "tier": "A",
        "title": "Glasgow Interface Explorer revC3",
        "repo": "GlasgowEmbedded/glasgow",
        "sha": "dea426cd629d",
        "license": "0BSD",
        "description": "4L Lattice iCE40HX8K FPGA + Cypress FX2LP USB + dual level shifters",
        "pcb": "hardware/boards/glasgow/revC3/glasgow.kicad_pcb",
        "pro": "hardware/boards/glasgow/revC3/glasgow.kicad_pro",
        "dru": None,
        "license_file": "LICENSE-0BSD.txt",
    },
    {
        "name": "buspirate5_rev10a",
        "tier": "A",
        "title": "Bus Pirate 5 rev10A",
        "repo": "DangerousPrototypes/BusPirate5-hardware",
        "sha": "acb9cd667ce6",
        "license": "MIT",
        "description": "4L RP2040 multi-protocol bus debugger, programmable PSU, LCD, level shifters",
        "pcb": "bus_pirate_pcb/5-REV10A/REV10a.kicad_pcb",
        "pro": "bus_pirate_pcb/5-REV10A/REV10a.kicad_pro",
        "dru": None,
        "license_file": "LICENSE.TXT",
    },
    {
        "name": "olimex_esp32_poe_m2",
        "tier": "A",
        "title": "Olimex ESP32-PoE Rev M2",
        "repo": "OLIMEX/ESP32-POE",
        "sha": "a48aefca610e",
        "license": "Apache-2.0",
        "description": "4L ESP32 + LAN8710 100Mbps Ethernet PHY + isolated PoE + LiPo charger",
        "pcb": "HARDWARE/ESP32-PoE-hardware-revision-M2/ESP32-PoE_Rev_M2.kicad_pcb",
        "pro": "HARDWARE/ESP32-PoE-hardware-revision-M2/ESP32-PoE_Rev_M2.kicad_pro",
        "dru": None,
        "license_file": "LICENSE",
    },
    {
        "name": "cynthion",
        "tier": "A",
        "title": "Great Scott Gadgets Cynthion",
        "repo": "greatscottgadgets/cynthion-hardware",
        "sha": "40cbd9df5fc5",
        "license": "CERN-OHL-P-2.0",
        "description": "6L Lattice ECP5 FPGA + triple USB 2.0 HS protocol analyzer with custom DRU",
        "pcb": "cynthion.kicad_pcb",
        "pro": "cynthion.kicad_pro",
        "dru": "cynthion.kicad_dru",
        "license_file": "LICENSE",
    },
    {
        "name": "antmicro_ddr5_testbed",
        "tier": "B",
        "title": "Antmicro DDR5 BGA Testbed",
        "repo": "antmicro/ddr5-testbed",
        "sha": "5db9286b45b5",
        "license": "Apache-2.0",
        "description": "6L Micron MT60B2G8HB DDR5 BGA testbed",
        "pcb": "ddr5-testbed.kicad_pcb",
        "pro": "ddr5-testbed.kicad_pro",
        "dru": None,
        "license_file": "LICENSE",
    },
    {
        "name": "antmicro_lpddr5_testbed",
        "tier": "B",
        "title": "Antmicro LPDDR5 BGA Testbed",
        "repo": "antmicro/lpddr5-testbed",
        "sha": "cea331b8c5e3",
        "license": "Apache-2.0",
        "description": "6L LPDDR5 BGA testbed",
        "pcb": "lpddr5-testbed.kicad_pcb",
        "pro": "lpddr5-testbed.kicad_pro",
        "dru": None,
        "license_file": "LICENSE",
    },
    {
        "name": "h616_ddr3_8l",
        "tier": "B",
        "title": "Allwinner H616 DDR3 8L SBC",
        "repo": "Bogdan8266/h616-board",
        "sha": "a36f341dcf8b",
        "license": "CERN-OHL-P-2.0",
        "description": "8L Allwinner H616 BGA + DDR3 Linux SBC with custom DRU",
        "pcb": "Hardware/H616_DDR3/H616_devboard.kicad_pcb",
        "pro": "Hardware/H616_DDR3/H616_devboard.kicad_pro",
        "dru": "Hardware/H616_DDR3/H616_devboard.kicad_dru",
        "license_file": "LICENSE",
    },
    {
        "name": "antmicro_jetson_orin_8l",
        "tier": "B",
        "title": "Antmicro Jetson Orin Baseboard",
        "repo": "antmicro/jetson-orin-baseboard",
        "sha": "34f0e7f5fbca",
        "license": "Apache-2.0",
        "description": "8L NVIDIA Jetson Orin carrier (PCIe, MIPI CSI, GbE, USB3) with custom DRU",
        "pcb": "jetson-orin-baseboard.kicad_pcb",
        "pro": "jetson-orin-baseboard.kicad_pro",
        "dru": "jetson-orin-baseboard.kicad_dru",
        "license_file": "LICENSE",
    },
    {
        "name": "antmicro_sodimm_ddr5_12l",
        "tier": "B",
        "title": "Antmicro SO-DIMM DDR5 Tester",
        "repo": "antmicro/sodimm-ddr5-tester",
        "sha": "05b265a75b87",
        "license": "Apache-2.0",
        "description": "12L FPGA BGA + SO-DIMM DDR5 high-speed tester with custom DRU",
        "pcb": "sodimm-ddr5-tester.kicad_pcb",
        "pro": "sodimm-ddr5-tester.kicad_pro",
        "dru": "sodimm-ddr5-tester.kicad_dru",
        "license_file": "LICENSE",
    },
    {
        "name": "mnt_reform2_mb30",
        "tier": "B",
        "title": "MNT Reform 2 Motherboard v3.0",
        "repo": "reform/reform",
        "raw_base_url": "https://source.mnt.re/reform/reform/-/raw/73c561875a54",
        "sha": "73c561875a54",
        "license": "CERN-OHL-S-2.0 (local gitignored eval only)",
        "description": "MNT Reform 2 laptop motherboard (PCIe, USB3, GbE, HDMI, SoM)",
        "pcb": "reform2-motherboard30-pcb/reform2-motherboard30.kicad_pcb",
        "pro": "reform2-motherboard30-pcb/reform2-motherboard30.kicad_pro",
        "dru": None,
        "license_file": "LICENSE",
    },
    {
        "name": "antmicro_kintex_410t_10l",
        "tier": "B",
        "title": "Antmicro Kintex-7 410T Devboard",
        "repo": "antmicro/kintex-410t-devboard",
        "sha": "aeacd840ec3d",
        "license": "Apache-2.0",
        "description": "10L Xilinx Kintex-7 410T BGA + DDR + PCIe with custom DRU",
        "pcb": "k410t-devboard.kicad_pcb",
        "pro": "k410t-devboard.kicad_pro",
        "dru": "k410t-devboard.kicad_dru",
        "license_file": "LICENSE",
    },
    {
        "name": "antmicro_rdimm_ddr5_12l",
        "tier": "B",
        "title": "Antmicro RDIMM DDR5 Tester",
        "repo": "antmicro/rdimm-ddr5-tester",
        "sha": "85de45ca7921",
        "license": "Apache-2.0",
        "description": "12L FPGA BGA + RDIMM DDR5 data-center tester with custom DRU",
        "pcb": "data-center-rdimm-ddr5-tester.kicad_pcb",
        "pro": "data-center-rdimm-ddr5-tester.kicad_pro",
        "dru": "data-center-rdimm-ddr5-tester.kicad_dru",
        "license_file": "LICENSE",
    },
    {
        "name": "antmicro_polarfire_som_14l",
        "tier": "B",
        "title": "Antmicro PolarFire SoM",
        "repo": "antmicro/polarfire-som",
        "sha": "1c787f6b8bb9",
        "license": "Apache-2.0",
        "description": "14L Microchip PolarFire MPFS250T RISC-V FPGA BGA + DDR4/LPDDR4 SoM",
        "pcb": "polarfire-som.kicad_pcb",
        "pro": "polarfire-som.kicad_pro",
        "dru": "polarfire-som.kicad_dru",
        "license_file": "LICENSE",
    },
]

FALLBACK_SPECS: list[dict[str, Any]] = [
    {
        "name": "antmicro_stm32h7_hdmi_8l",
        "tier": "B",
        "title": "Antmicro STM32H7 HDMI Board",
        "repo": "antmicro/stm32h7-hdmi-board",
        "sha": "bc07c51c77ee",
        "license": "Apache-2.0",
        "description": "8L STM32H7 BGA + HDMI with custom DRU",
        "pcb": "stm32h7-hdmi-board.kicad_pcb",
        "pro": "stm32h7-hdmi-board.kicad_pro",
        "dru": "stm32h7-hdmi-board.kicad_dru",
        "license_file": "LICENSE",
    },
    {
        "name": "antmicro_artix_dc_scm_8l",
        "tier": "B",
        "title": "Antmicro Artix-7 DC-SCM",
        "repo": "antmicro/artix-dc-scm",
        "sha": "b9856f78179f",
        "license": "Apache-2.0",
        "description": "8L Xilinx Artix-7 BGA DC-SCM",
        "pcb": "artix-dc-scm.kicad_pcb",
        "pro": "artix-dc-scm.kicad_pro",
        "dru": None,
        "license_file": "LICENSE",
    },
]

PCBNEW_HELPER = r'''
import json, sys
import pcbnew
sys.path.insert(0, sys.argv.pop())
from kicad_board_io import remove_route_teardrops

cmd = sys.argv[1]

def extract_summary(board):
    tracks = list(board.GetTracks())
    vias = [t for t in tracks if t.Type() == pcbnew.PCB_VIA_T]
    segs = [t for t in tracks if t.Type() == pcbnew.PCB_TRACE_T]
    wl_nm = sum(int(round(t.GetLength())) for t in segs)
    net_pads = {}
    pads = list(board.GetPads())
    for p in pads:
        nc = p.GetNetCode()
        if nc != 0:
            net_pads[nc] = net_pads.get(nc, 0) + 1
    routable = {nc: c for nc, c in net_pads.items() if c >= 2}
    airwires = sum(c - 1 for c in routable.values())
    bb = board.GetBoardEdgesBoundingBox()
    zones = list(board.Zones())
    cu_zones = sum(1 for z in zones if not z.GetIsRuleArea())
    return {
        "layers": int(board.GetCopperLayerCount()),
        "width_mm": round(bb.GetWidth() / 1e6, 2),
        "height_mm": round(bb.GetHeight() / 1e6, 2),
        "pads": len(pads),
        "routable_nets": len(routable),
        "airwires": airwires,
        "zones": cu_zones,
        "segs": len(segs),
        "vias": len(vias),
        "wirelength_mm": round(wl_nm / 1e6, 2),
    }

if cmd == "summary":
    b = pcbnew.LoadBoard(sys.argv[2])
    print(json.dumps({"ok": True, "summary": extract_summary(b)}))
elif cmd == "prepare":
    orig_pcb, unrouted_pcb, unrouted_dsn = sys.argv[2:5]
    b = pcbnew.LoadBoard(orig_pcb)
    summary = extract_summary(b)
    remove_route_teardrops(b, "all")
    for t in list(b.GetTracks()):
        b.Delete(t)
    pcbnew.SaveBoard(unrouted_pcb, b)
    ok = pcbnew.ExportSpecctraDSN(b, unrouted_dsn)
    if not ok:
        raise RuntimeError(f"ExportSpecctraDSN failed for {orig_pcb}")
    print(json.dumps({"ok": True, "summary": summary}))
elif cmd == "import_ses":
    unrouted_pcb, ses_path, out_pcb = sys.argv[2:5]
    b = pcbnew.LoadBoard(unrouted_pcb)
    remove_route_teardrops(b, "all")
    ok = pcbnew.ImportSpecctraSES(b, ses_path)
    if not ok:
        raise RuntimeError(f"ImportSpecctraSES failed for {ses_path}")
    zones = b.Zones()
    if len(zones) > 0:
        filler = pcbnew.ZONE_FILLER(b)
        filler.Fill(zones)
    pcbnew.SaveBoard(out_pcb, b)
    print(json.dumps({"ok": True, "summary": extract_summary(b)}))
else:
    raise ValueError(f"Unknown cmd: {cmd}")
'''


def raw_url(spec: dict[str, Any], path: str) -> str:
    base = spec.get("raw_base_url") or f"https://raw.githubusercontent.com/{spec['repo']}/{spec['sha']}"
    return f"{base.rstrip('/')}/{path}"


def download_file(url: str, dst: Path) -> None:
    if dst.exists() and dst.stat().st_size > 0:
        return
    dst.parent.mkdir(parents=True, exist_ok=True)
    req = urllib.request.Request(url, headers={"User-Agent": "kicad-alt-router-bench/1.0"})
    with urllib.request.urlopen(req, timeout=150) as resp:
        data = resp.read()
    dst.write_bytes(data)


def run_pcbnew(args: list[str]) -> dict[str, Any]:
    env = os.environ.copy()
    env["WXSUPPRESS_SIZER_FLAGS_CHECK"] = "1"
    proc = subprocess.run(
        [str(KICAD_PYTHON), "-c", PCBNEW_HELPER, *args, str(ROOT / "scripts")],
        capture_output=True,
        text=True,
        env=env,
        timeout=300,
        check=False,
    )
    if proc.returncode != 0:
        raise RuntimeError(
            f"pcbnew {args[0]} failed ({proc.returncode}):\nSTDOUT: {proc.stdout[-800:]}\nSTDERR: {proc.stderr[-800:]}"
        )
    for line in reversed(proc.stdout.splitlines()):
        line = line.strip()
        if line.startswith("{"):
            return json.loads(line)
    raise RuntimeError(f"No JSON output from pcbnew {args[0]}: {proc.stdout[-400:]}")


def run_kicad_drc_types(pcb_path: Path, out_json: Path) -> dict[str, Any]:
    cmd = [
        str(KICAD_CLI),
        "pcb",
        "drc",
        "--refill-zones",
        "--severity-all",
        "--format",
        "json",
        "--units",
        "mm",
        "-o",
        str(out_json),
        str(pcb_path),
    ]
    out_json.unlink(missing_ok=True)
    subprocess.run(cmd, capture_output=True, text=True, timeout=300, check=True)
    if not out_json.exists():
        return {"error": "drc_json_missing"}
    raw = json.loads(out_json.read_text(encoding="utf-8"))
    errs = [v for v in raw.get("violations", []) if v.get("severity") == "error"]
    by_type = collections.Counter(v.get("type", "unknown") for v in errs)
    sigs = {(v.get("type", "unknown"), v.get("description", "")) for v in errs}
    return {
        "unconnected": len(raw.get("unconnected_items", [])),
        "errors_total": len(errs),
        "errors_by_type": dict(sorted(by_type.items())),
        "_sigs": sigs,
        "_violations": errs,
    }


def local_specs(root: Path) -> list[dict[str, Any]]:
    specs = []
    directories = sorted(d for d in root.iterdir() if d.is_dir() and not d.name.startswith("."))
    if not directories:
        raise FileNotFoundError(f"No prepared local boards in {root}")
    for directory in directories:
        name = directory.name
        for filename in ("orig.kicad_pcb", "unrouted.kicad_pcb", "unrouted.dsn"):
            if not (directory / filename).is_file():
                raise FileNotFoundError(directory / filename)
        spec = dict(name=name, title=name, repo="local", sha="prepared", tier="local",
                    license="private", local=True)
        for key in ("pro", "dru"):
            original = directory / f"orig.kicad_{key}"
            prepared = directory / f"unrouted.kicad_{key}"
            if original.exists() != prepared.exists():
                raise ValueError(f"{name}: mismatched {key} sidecars")
            spec[key] = original.name if original.exists() else None
        specs.append(spec)
    return specs


def fetch_and_prepare(spec: dict[str, Any], reuse_prepared: bool = False) -> dict[str, Any]:
    local = spec.get("local", False)
    bdir = (ROOT / "benchmarks" / "local_boards" if local else CORPUS_DIR) / spec["name"]
    bdir.mkdir(parents=True, exist_ok=True)
    orig_pcb = bdir / "orig.kicad_pcb"
    orig_pro = bdir / "orig.kicad_pro" if spec["pro"] else None
    orig_dru = bdir / "orig.kicad_dru" if spec["dru"] else None
    unrouted_pcb = bdir / "unrouted.kicad_pcb"
    unrouted_pro = bdir / "unrouted.kicad_pro" if spec["pro"] else None
    unrouted_dru = bdir / "unrouted.kicad_dru" if spec["dru"] else None
    unrouted_dsn = bdir / "unrouted.dsn"

    if (local or reuse_prepared) and unrouted_pcb.exists() and unrouted_dsn.exists():
        validate_prepared(unrouted_pcb, KICAD_PYTHON)
        summary: dict[str, Any] = {
            "layers": 0, "width_mm": 0, "height_mm": 0, "pads": 0,
            "routable_nets": 0, "airwires": 0, "zones": 0,
            "segs": 0, "vias": 0, "wirelength_mm": 0,
        }
        if orig_pcb.exists() and KICAD_PYTHON.exists():
            try:
                summary = run_pcbnew(["summary", str(orig_pcb)])["summary"]
            except Exception:
                pass
        return {
            "spec": spec, "bdir": bdir, "orig_pcb": orig_pcb,
            "orig_pro": orig_pro, "orig_dru": orig_dru,
            "unrouted_pcb": unrouted_pcb, "unrouted_pro": unrouted_pro,
            "unrouted_dru": unrouted_dru, "unrouted_dsn": unrouted_dsn,
            "dsn_export_s": 0.0, "summary": summary,
        }

    if local:
        raise FileNotFoundError(f"Missing prepared local input in {bdir}")
    lic_dst = bdir / spec["license_file"]
    download_file(raw_url(spec, spec["pcb"]), orig_pcb)
    download_file(raw_url(spec, spec["license_file"]), lic_dst)
    if spec["pro"] and orig_pro and unrouted_pro:
        download_file(raw_url(spec, spec["pro"]), orig_pro)
        shutil.copy2(orig_pro, unrouted_pro)
    if spec["dru"] and orig_dru and unrouted_dru:
        download_file(raw_url(spec, spec["dru"]), orig_dru)
        shutil.copy2(orig_dru, unrouted_dru)

    t0 = time.perf_counter()
    prep = run_pcbnew(["prepare", str(orig_pcb), str(unrouted_pcb), str(unrouted_dsn)])
    dsn_export_s = round(time.perf_counter() - t0, 3)
    summary = prep["summary"]
    if summary["routable_nets"] <= 0:
        raise RuntimeError(f"{spec['name']} has 0 routable nets")
    return {
        "spec": spec,
        "bdir": bdir,
        "orig_pcb": orig_pcb,
        "orig_pro": orig_pro,
        "orig_dru": orig_dru,
        "unrouted_pcb": unrouted_pcb,
        "unrouted_pro": unrouted_pro,
        "unrouted_dru": unrouted_dru,
        "unrouted_dsn": unrouted_dsn,
        "dsn_export_s": dsn_export_s,
        "summary": summary,
    }


def evaluate_new_drc_vs_orig(
    pcb_path: Path,
    out_json: Path,
    orig_sigs: set[tuple[str, str]],
    orig_violations: Any = None,
) -> dict[str, Any]:
    raw_info = run_kicad_drc_types(pcb_path, out_json)
    if "error" in raw_info:
        return raw_info
    sigs = raw_info.pop("_sigs", set())
    cand_violations = raw_info.pop("_violations", {"violations": []})
    new_sigs = sigs - orig_sigs
    new_by_type = collections.Counter(t for t, _ in new_sigs)
    instances = compute_new_error_instances_by_type(
        cand_violations, orig_violations if orig_violations is not None else []
    )
    return {
        "total_drc_errors": raw_info["errors_total"],
        "preexisting_matching_orig": len(sigs & orig_sigs),
        "newly_introduced_drc_errors": len(new_sigs),
        "newly_introduced_by_type": dict(sorted(new_by_type.items())),
        "new_error_instances_by_type": instances,
        "new_error_instances_total": sum(instances.values()),
    }


def _run_with_pgroup_timeout(cmd: list[str], timeout_s: int) -> tuple[int | None, bool, str]:
    proc = subprocess.Popen(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        start_new_session=True,
    )
    try:
        out, err = proc.communicate(timeout=timeout_s)
        return proc.returncode, False, (err or out or "")
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            proc.communicate(timeout=2)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            proc.communicate()
        return None, True, ""


def run_freerouting(entry: dict[str, Any], max_passes: int, timeout_s: int) -> dict[str, Any]:
    result = run_dsn(entry, FREEROUTING_BIN, ("-mp", str(max_passes)), timeout_s, "freerouting_v2_6")
    result["max_passes"] = max_passes
    return result


def run_dsn(entry: dict[str, Any], binary: Path, router_args: tuple[str, ...],
            timeout_s: int, label: str) -> dict[str, Any]:
    bdir: Path = entry.get("out_bdir", entry["bdir"])
    bdir.mkdir(parents=True, exist_ok=True)
    stem = "freerouting" if label == "freerouting_v2_6" else "router"
    ses_out = bdir / f"{stem}.ses"
    pcb = bdir / f"out_{stem}.kicad_pcb"
    pro = bdir / f"out_{stem}.kicad_pro"
    dru = bdir / f"out_{stem}.kicad_dru"
    for p in (ses_out, pcb, pro, dru):
        if p.exists():
            p.unlink()

    cmd = [
        str(binary),
        "-de",
        str(entry["unrouted_dsn"]),
        "-do",
        str(ses_out),
        *router_args,
    ]
    t_e2e0 = time.perf_counter()
    t0 = time.perf_counter()
    rc, timed_out, out_err = _run_with_pgroup_timeout(cmd, timeout_s)
    err_tail = out_err[-400:]
    router_wall_s = round(time.perf_counter() - t0, 3)

    if timed_out:
        return {
            "status": "timeout",
            "timed_out": True,
            "failed": True,
            "router_wall_s": router_wall_s,
            "e2e_wall_s": round(entry["dsn_export_s"] + router_wall_s, 3),
            "timeout_s": timeout_s,
        }
    if rc != 0 or not ses_out.exists() or ses_out.stat().st_size == 0:
        return {
            "status": "failed_process" if rc != 0 else "failed_no_ses",
            "timed_out": False,
            "failed": True,
            "returncode": rc,
            "router_wall_s": router_wall_s,
            "e2e_wall_s": round(entry["dsn_export_s"] + router_wall_s, 3),
            "error_tail": err_tail,
        }

    try:
        run_pcbnew(["import_ses", str(entry["unrouted_pcb"]), str(ses_out), str(pcb)])
    except Exception as exc:
        return {
            "status": "failed_import_ses",
            "timed_out": False,
            "failed": True,
            "returncode": rc,
            "router_wall_s": router_wall_s,
            "e2e_wall_s": round(entry["dsn_export_s"] + (time.perf_counter() - t_e2e0), 3),
            "error_tail": str(exc)[-400:],
        }

    if entry["unrouted_pro"] and entry["unrouted_pro"].exists():
        shutil.copy2(entry["unrouted_pro"], pro)
    if entry["unrouted_dru"] and entry["unrouted_dru"].exists():
        shutil.copy2(entry["unrouted_dru"], dru)

    t_eval0 = time.perf_counter()
    ev = rda.evaluate_board(
        pcb,
        label=label,
        pro_path=pro if pro.exists() else None,
        dru_path=dru if dru.exists() else None,
        wall_clock_s=router_wall_s,
        e2e_wall_clock_s=None,
    )
    e2e_wall_s = round(entry["dsn_export_s"] + (time.perf_counter() - t_e2e0), 3)
    ev["metrics"]["e2e_wall_clock_s"] = e2e_wall_s
    eval_s = round(time.perf_counter() - t_eval0, 3)
    return {
        "status": "ok",
        "timed_out": False,
        "failed": False,
        "returncode": rc,
        "router_wall_s": router_wall_s,
        "e2e_wall_s": e2e_wall_s,
        "eval_s": eval_s,
        "eval": ev,
        "pcb_path": str(pcb),
    }


def run_metal_v4(
    entry: dict[str, Any],
    fr_router_wall_s: float | None,
    timeout_s: int,
    router_bin: Path | str | None = None,
    router_args: tuple[str, ...] | list[str] = (),
    e2e_script: Path | str | None = None,
) -> dict[str, Any]:
    if router_bin is None:
        raise ValueError("--router-bin is required (no silent fallback to ~/.local/bin)")
    bdir: Path = entry.get("out_bdir", entry["bdir"])
    bdir.mkdir(parents=True, exist_ok=True)
    out_pcb = bdir / "out_metal_v4.kicad_pcb"
    out_pro = bdir / "out_metal_v4.kicad_pro"
    out_dru = bdir / "out_metal_v4.kicad_dru"
    rep_json = bdir / "metal_v4_report.json"
    for p in (out_pcb, out_pro, out_dru, rep_json):
        if p.exists():
            p.unlink()

    script = str(e2e_script) if e2e_script is not None else str(E2E_SCRIPT)
    cmd = [
        script,
        str(entry["unrouted_pcb"]),
        "-o",
        str(out_pcb),
        "--allow-drc-fail",
        "--report-json",
        str(rep_json),
        "--router-bin",
        str(router_bin),
    ]
    for rarg in router_args or ():
        cmd.append(f"--router-arg={rarg}")
    t0 = time.perf_counter()
    rc, timed_out, out_err = _run_with_pgroup_timeout(cmd, timeout_s)
    err_tail = out_err[-500:]
    e2e_wall_s = round(time.perf_counter() - t0, 3)

    if timed_out:
        return {
            "status": "timeout",
            "timed_out": True,
            "failed": True,
            "e2e_wall_s": e2e_wall_s,
            "timeout_s": timeout_s,
        }
    if rc != 0 or not out_pcb.exists() or out_pcb.stat().st_size == 0:
        return {
            "status": "failed_process" if rc != 0 else "failed_no_pcb",
            "timed_out": False,
            "failed": True,
            "returncode": rc,
            "e2e_wall_s": e2e_wall_s,
            "error_tail": err_tail,
        }

    report: dict[str, Any] = {}
    rm: dict[str, Any] = {}
    if rep_json.exists():
        report = json.loads(rep_json.read_text(encoding="utf-8"))
        rm = report.get("router_metrics") or {}
    wall_ms = report.get("route_wall_ms")
    if type(wall_ms) not in (int, float) or not math.isfinite(wall_ms) or wall_ms <= 0:
        return {"status": "invalid_router_time", "failed": True, "timed_out": False,
                "e2e_wall_s": e2e_wall_s, "returncode": rc}
    router_wall_s = wall_ms / 1000.0

    ev = rda.evaluate_board(
        out_pcb,
        label="metal_pcb_v4",
        pro_path=out_pro if out_pro.exists() else (entry["unrouted_pro"] if entry["unrouted_pro"] and entry["unrouted_pro"].exists() else None),
        dru_path=out_dru if out_dru.exists() else (entry["unrouted_dru"] if entry["unrouted_dru"] and entry["unrouted_dru"].exists() else None),
        wall_clock_s=router_wall_s,
        freerouting_wall_s=fr_router_wall_s,
        e2e_wall_clock_s=e2e_wall_s,
    )
    meta = {
        "board_io_path": report.get("board_io_path"),
        "winning_arm": rm.get("winning_arm"),
        "backend_used": rm.get("backend_used"),
        "portfolio_arms_run": rm.get("portfolio_arms_run"),
        "metal_batches": rm.get("metal_batches", 0),
        "metal_ms": rm.get("metal_ms", 0.0),
        "window_opt_windows_tried": rm.get("window_opt_windows_tried", 0),
        "window_opt_accepted": rm.get("window_opt_accepted", 0),
        "window_opt_ms": rm.get("window_opt_ms", 0.0),
        "grid_pitch_nm": rm.get("grid_pitch_nm"),
        "grid_cells": rm.get("grid_cells"),
        "unrouted_tasks": rm.get("unrouted_tasks"),
        "total_tasks": rm.get("total_tasks"),
        "pathfinder_iterations": rm.get("pathfinder_iterations"),
        "repair_rounds": rm.get("repair_rounds"),
        "grid_ms": rm.get("grid_ms"),
        "pathfinder_ms": rm.get("pathfinder_ms"),
        "repair_polish_ms": rm.get("repair_polish_ms"),
        "drc_ms": rm.get("drc_ms"),
        "total_ms": rm.get("total_ms"),
        "acute_angles_fixed": rm.get("acute_angles_fixed"),
        "vias_pruned_ml": rm.get("vias_pruned_ml"),
        "return_vias_added": rm.get("return_vias_added"),
        "via_in_smd_pad_relocated": rm.get("via_in_smd_pad_relocated"),
        "stitch_vias_added": rm.get("stitch_vias_added"),
        "window_opt_rejects": rm.get("window_opt_rejects"),
        "window_opt_unique_blocking_vias": rm.get("window_opt_unique_blocking_vias"),
        "window_opt_shove_diagnostics": rm.get("window_opt_shove_diagnostics"),
        "window_opt_attempted": rm.get("window_opt_attempted"),
        "open_components_final": rm.get("open_components_final"),
        "phase6": rm.get("phase6"),
        "e2e_exit_code": rc,
        "e2e_drc_summary": report.get("drc"),
        "overlapping_drills_audit": (report.get("drc") or {}).get("overlapping_drills"),
    }
    return {
        "status": "ok",
        "timed_out": False,
        "failed": False,
        "returncode": rc,
        "router_wall_s": router_wall_s,
        "e2e_wall_s": e2e_wall_s,
        "router_meta": meta,
        "eval": ev,
        "pcb_path": str(out_pcb),
    }


def avg_evals(evals: list[dict[str, Any]]) -> dict[str, Any] | None:
    if not evals:
        return None
    pillars = list(rda.PILLAR_WEIGHTS.keys())
    return {
        "n": len(evals),
        "overall_score": round(statistics.mean(e["scoring"]["overall_score"] for e in evals), 2),
        "clean_pass_count": sum(1 for e in evals if e["scoring"]["clean_pass"]),
        "pillars": {
            p: round(statistics.mean(e["scoring"]["pillars"][p] for e in evals), 2)
            for p in pillars
        },
        "avg_unconnected": round(statistics.mean(e["metrics"]["unconnected_count"] for e in evals), 2),
        "avg_geo_drc": round(statistics.mean(e["metrics"]["geometric_drc_errors"] for e in evals), 2),
        "avg_starved_thermal": round(statistics.mean(e["metrics"]["starved_thermal_errors"] for e in evals), 2),
        "avg_ovlp_drills": round(statistics.mean(e["metrics"]["overlapping_drills"] for e in evals), 2),
        "avg_small_smd_vip": round(statistics.mean(e["metrics"].get("via_in_small_smd_pad_count", 0) for e in evals), 2),
        "avg_acute": round(statistics.mean(e["metrics"]["acute_angle_count"] for e in evals), 2),
        "avg_inner_plane_foreign_pct": round(statistics.mean(e["metrics"]["inner_plane_foreign_pct"] for e in evals), 2),
        "avg_3w_mm": round(statistics.mean(e["metrics"]["parallel_3w_violation_mm"] for e in evals), 2),
        "avg_router_wall_s": (
            round(statistics.mean(e["metrics"]["wall_clock_s"] for e in evals if e["metrics"]["wall_clock_s"] is not None), 2)
            if any(e["metrics"]["wall_clock_s"] is not None for e in evals)
            else None
        ),
        "avg_e2e_wall_s": (
            round(statistics.mean(e["metrics"]["e2e_wall_clock_s"] for e in evals if e["metrics"]["e2e_wall_clock_s"] is not None), 2)
            if any(e["metrics"]["e2e_wall_clock_s"] is not None for e in evals)
            else None
        ),
    }


PREEXISTING_NON_ROUTING_TYPES = {
    "footprint_type_mismatch",
    "invalid_outline",
    "courtyards_overlap",
    # NOTE: solder_mask_bridge deliberately absent — it is excluded only
    # up to the original board's actual instance count (see below).
}


def compute_routing_only_eval(
    ev: dict[str, Any],
    board_err_by_type: dict[str, int] | None,
    orig_sigs: set[tuple[str, str]],
    drc_json_path: Path | None,
    orig_violations: Any = None,
    orig_counts_by_type: dict[str, int] | None = None,
) -> dict[str, Any]:
    """Secondary honest view removing ONLY pre-existing non-routing KiCad 7->10 errors."""
    excluded_total = 0
    excluded_by_type: dict[str, int] = {}
    if orig_counts_by_type is None:
        orig_counts_by_type = {}
        if orig_violations is not None:
            for v in bench_runs._violations(orig_violations):
                if v.get("severity") != "error":
                    continue
                t = str(v.get("type", ""))
                orig_counts_by_type[t] = orig_counts_by_type.get(t, 0) + 1
        elif orig_sigs:
            # Fall back to distinct-signature count when instances unknown.
            for t, _d in orig_sigs:
                orig_counts_by_type[t] = orig_counts_by_type.get(t, 0) + 1
    smb_allowance = int(orig_counts_by_type.get("solder_mask_bridge", 0) or 0)
    orig_info_present = orig_violations is not None or bool(orig_sigs)
    sig_remaining: collections.Counter[tuple[str, str]] = collections.Counter()
    if orig_violations is not None:
        for v in bench_runs._violations(orig_violations):
            if v.get("severity") != "error":
                continue
            sig_remaining[(str(v.get("type", "")), str(v.get("description", "")))] += 1
    elif orig_sigs:
        for sig in orig_sigs:
            sig_remaining[(str(sig[0]), str(sig[1]))] += 1
    type_remaining: collections.Counter[str] = collections.Counter(
        {str(k): int(v or 0) for k, v in orig_counts_by_type.items()}
    )
    if drc_json_path and drc_json_path.exists():
        raw = json.loads(drc_json_path.read_text(encoding="utf-8"))
        errs = [v for v in raw.get("violations", []) if v.get("severity") == "error"]
        for v in errs:
            vt = str(v.get("type", "unknown"))
            sig = (vt, str(v.get("description", "")))
            excluded = False
            if sig_remaining[sig] > 0:
                sig_remaining[sig] -= 1
                if type_remaining[vt] > 0:
                    type_remaining[vt] -= 1
                excluded = True
            elif vt == "solder_mask_bridge" and type_remaining[vt] > 0:
                type_remaining[vt] -= 1
                excluded = True
            elif vt in PREEXISTING_NON_ROUTING_TYPES:
                if not orig_info_present:
                    excluded = True
                elif type_remaining[vt] > 0:
                    type_remaining[vt] -= 1
                    excluded = True
            if excluded:
                excluded_total += 1
                excluded_by_type[vt] = excluded_by_type.get(vt, 0) + 1
    elif board_err_by_type:
        for vt, cnt in board_err_by_type.items():
            cnt = int(cnt)
            if vt == "solder_mask_bridge":
                take = min(cnt, smb_allowance)
            elif vt in PREEXISTING_NON_ROUTING_TYPES and not orig_info_present:
                take = cnt
            else:
                take = min(cnt, int(type_remaining.get(vt, 0)))
            if take > 0:
                excluded_total += take
                excluded_by_type[vt] = take
    adj = dict(ev["metrics"])
    adj["drc_errors_total"] = max(0, int(adj.get("drc_errors_total", 0)) - excluded_total)
    adj["geometric_drc_errors"] = max(0, int(adj.get("geometric_drc_errors", 0)) - excluded_total)
    adj["clean_pass"] = (
        adj.get("unconnected_count", 0) == 0
        and adj["drc_errors_total"] == 0
        and adj.get("overlapping_drills", 0) == 0
    )
    sc = rda.score_ee_metrics(adj)
    return {
        "excluded_preexisting_count": excluded_total,
        "excluded_by_type": dict(sorted(excluded_by_type.items())),
        "routing_score_excl_preexisting": sc["overall_score"],
        "routing_grade_excl_preexisting": sc["grade"],
        "routing_clean_pass_excl_preexisting": sc["clean_pass"],
        "routing_pillars_excl_preexisting": sc["pillars"],
    }


_REPEAT_METRIC_SOURCES = (
    ("metrics", ("unconnected_count", "drc_errors_total", "geometric_drc_errors",
                 "total_vias", "wall_clock_s", "e2e_wall_clock_s", "starved_thermal_errors")),
    ("router_meta", ("total_ms", "open_components_final", "unrouted_tasks", "total_tasks")),
    ("metal", ("router_wall_s", "e2e_wall_s")),
)


def _board_repeat_metrics(entry: dict[str, Any]) -> dict[str, Any]:
    metal = entry.get("metal_pcb_v4") or {}
    if metal.get("status") != "ok":
        return {}
    ev = metal.get("eval") or {}
    sources = {
        "metrics": ev.get("metrics") or {},
        "router_meta": metal.get("router_meta") or {},
        "metal": metal,
    }
    out: dict[str, Any] = {}
    for src_name, keys in _REPEAT_METRIC_SOURCES:
        src = sources[src_name]
        for k in keys:
            v = src.get(k) if isinstance(src, dict) else None
            if isinstance(v, (int, float)) and not isinstance(v, bool):
                out[k] = v
    return out


def build_repeat_summary(
    repeat_boards: dict[int, dict[str, dict[str, Any]]], repeats: int
) -> dict[str, Any]:
    """Per-board medians/ranges plus aggregate (cross-board total) ranges."""
    names: list[str] = []
    for idx in range(repeats):
        for name in repeat_boards.get(idx, {}):
            if name not in names:
                names.append(name)
    per_board: dict[str, Any] = {}
    for name in names:
        rows = [
            _board_repeat_metrics(repeat_boards[idx][name])
            for idx in range(repeats)
            if name in repeat_boards.get(idx, {})
        ]
        per_board[name] = summarize_metric_repeats(rows)
    aggregate: dict[str, Any] = {}
    keys: list[str] = []
    for rows in per_board.values():
        for k in rows:
            if k not in keys:
                keys.append(k)
    for k in keys:
        totals = []
        for idx in range(repeats):
            vals = [
                _board_repeat_metrics(repeat_boards[idx][name]).get(k)
                for name in names
                if name in repeat_boards.get(idx, {})
            ]
            vals = [v for v in vals if isinstance(v, (int, float))]
            if len(vals) == len(names):
                totals.append(sum(vals))
        if totals:
            aggregate[k] = summarize_repeats(totals)
    return {
        "repeat": repeats,
        "incomplete_by_repeat": {
            str(idx): [name for name in names if not _board_repeat_metrics(
                repeat_boards.get(idx, {}).get(name, {}))]
            for idx in range(repeats)
        },
        "boards": per_board,
        "aggregate": aggregate,
        "boards_by_repeat": {
            str(idx): repeat_boards.get(idx, {}) for idx in range(repeats)
        },
    }


def _build_out_doc(
    boards_out: dict[str, Any],
    substitutions: list[dict[str, str]],
    fr_max_passes: int,
    fr_timeout_s: int,
    metal_timeout_s: int,
    repeat_summary: dict[str, Any] | None = None,
) -> dict[str, Any]:
    orig_evals = [b["orig_human"] for b in boards_out.values() if isinstance(b.get("orig_human"), dict) and "scoring" in b["orig_human"]]
    fr_evals = [b["freerouting_v2_6"]["eval"] for b in boards_out.values() if b.get("freerouting_v2_6", {}).get("status") == "ok" and "eval" in b["freerouting_v2_6"]]
    metal_evals = [b["metal_pcb_v4"]["eval"] for b in boards_out.values() if b.get("metal_pcb_v4", {}).get("status") == "ok" and "eval" in b["metal_pcb_v4"]]

    def tier_averages(tier: str) -> dict[str, Any]:
        names = [n for n, b in boards_out.items() if b["spec"].get("tier", "A") == tier]
        return {
            "board_names": names,
            "orig_human": avg_evals([boards_out[n]["orig_human"] for n in names if isinstance(boards_out[n].get("orig_human"), dict) and "scoring" in boards_out[n]["orig_human"]]),
            "freerouting_v2_6": avg_evals(
                [boards_out[n]["freerouting_v2_6"]["eval"] for n in names if boards_out[n].get("freerouting_v2_6", {}).get("status") == "ok" and "eval" in boards_out[n]["freerouting_v2_6"]]
            ),
            "metal_pcb_v4": avg_evals(
                [boards_out[n]["metal_pcb_v4"]["eval"] for n in names if boards_out[n].get("metal_pcb_v4", {}).get("status") == "ok" and "eval" in boards_out[n]["metal_pcb_v4"]]
            ),
        }

    both_names = [
        n
        for n, b in boards_out.items()
        if b.get("freerouting_v2_6", {}).get("status") == "ok" and b.get("metal_pcb_v4", {}).get("status") == "ok"
    ]
    doc = {
        "schema_version": rda.SCHEMA_VERSION,
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "hardware": "Apple M4 (arm64), 10-Core GPU, Metal 4, 32 GB Unified Memory",
        "kicad_version": "10.0.7",
        "freerouting_version": "2.6.0 (native macOS arm64 CLI)",
        "freerouting_max_passes": fr_max_passes,
        "fr_timeout_s": fr_timeout_s,
        "metal_timeout_s": metal_timeout_s,
        "substitutions": substitutions,
        "completion_counts": {
            "total_boards": len(boards_out),
            "orig_human": len(orig_evals),
            "freerouting_v2_6": len(fr_evals),
            "metal_pcb_v4": len(metal_evals),
            "both_routers_ok": len(both_names),
        },
        "averages_all_completed": {
            "orig_human": avg_evals(orig_evals),
            "freerouting_v2_6": avg_evals(fr_evals),
            "metal_pcb_v4": avg_evals(metal_evals),
        },
        "averages_by_tier": {
            **({"local": tier_averages("local")} if any(b["spec"].get("local") for b in boards_out.values()) else {}),
            "A": tier_averages("A"),
            "B": tier_averages("B"),
        },
        "averages_matched_both_ok": {
            "board_names": both_names,
            "orig_human": avg_evals([boards_out[n]["orig_human"] for n in both_names if "scoring" in boards_out[n].get("orig_human", {})]),
            "freerouting_v2_6": avg_evals([boards_out[n]["freerouting_v2_6"]["eval"] for n in both_names]),
            "metal_pcb_v4": avg_evals([boards_out[n]["metal_pcb_v4"]["eval"] for n in both_names]),
        },
        "boards": boards_out,
    }
    if repeat_summary is not None:
        doc["repeat"] = repeat_summary.get("repeat")
        doc["repeat_summary"] = repeat_summary
        doc["repeat_medians"] = repeat_summary.get("boards")
        doc["repeat_ranges"] = {
            name: {k: v.get("range") for k, v in metrics.items()}
            for name, metrics in (repeat_summary.get("boards") or {}).items()
        }
    return doc


def _flush_out(out_path: Path, doc: dict[str, Any]) -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = out_path.with_suffix(out_path.suffix + ".tmp")
    tmp_path.write_text(json.dumps(doc, indent=2), encoding="utf-8")
    os.replace(tmp_path, out_path)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--timeout", type=int, default=None, help="Fallback timeout for both routers")
    ap.add_argument("--metal-timeout", type=int, default=300)
    ap.add_argument("--fr-timeout", type=int, default=240)
    ap.add_argument("--fr-max-passes", type=int, default=10)
    ap.add_argument("--skip-freerouting", action="store_true")
    ap.add_argument("--skip-metal", action="store_true", help="Skip the Metal/router run (then --router-bin is not required)")
    ap.add_argument("--resume", action="store_true", help="Resume an existing run (manifest-checked) and reuse completed boards")
    ap.add_argument("--include-local", action="store_true", help="Include prepared boards from benchmarks/local_boards")
    ap.add_argument("--only", nargs="*", help="Optional subset of board names")
    ap.add_argument("--out-json", type=Path, default=None, help="Optional extra copy of result.json (primary output is benchmarks/runs/<run-id>/result.json)")
    ap.add_argument("--run-id", default=None, help="Run id (timestamped if omitted); wave5_baseline is always refused")
    ap.add_argument("--router-bin", type=Path, default=None, help="Path to kicad-router binary (required unless --skip-metal)")
    ap.add_argument("--router-arg", action="append", default=[], help="Extra arg passed verbatim to kicad-router (repeatable, e.g. --router-arg=--p6-roi-stamp)")
    ap.add_argument("--reuse-prepared", action="store_true", help="Reuse existing unrouted.* in the corpus without re-exporting")
    ap.add_argument("--repeat", type=int, default=1, help="Interleaved repeat passes per board (default 1; output format unchanged when 1)")
    args = ap.parse_args()
    if args.repeat < 1:
        ap.error("--repeat must be >= 1")
    if not args.skip_metal and not args.router_bin:
        ap.error("--router-bin is required unless --skip-metal is given")
    metal_timeout_s = args.timeout if args.timeout is not None else args.metal_timeout
    fr_timeout_s = args.timeout if args.timeout is not None else args.fr_timeout

    # Open the isolated run BEFORE touching the corpus: invalid --router-bin,
    # wave5_baseline, or an existing run without --resume fail closed here.
    router_bin_for_run = Path(args.router_bin) if args.router_bin is not None else Path("")
    run_ctx = open_run(
        args.run_id,
        router_bin_for_run,
        tuple(args.router_arg),
        args.resume,
        runs_root=Path(RUNS_ROOT),
        require_router_bin=(not args.skip_metal),
    )
    run_result_path = run_ctx.root / "result.json"

    CORPUS_DIR.mkdir(parents=True, exist_ok=True)
    REPORTS_DIR.mkdir(parents=True, exist_ok=True)

    specs = (local_specs(ROOT / "benchmarks" / "local_boards") if args.include_local else []) + BOARD_SPECS
    candidates = [s for s in specs if not args.only or s["name"] in args.only]
    prepared: list[dict[str, Any]] = []
    substitutions: list[dict[str, str]] = []
    boards_out: dict[str, Any] = {}
    repeat_boards: dict[int, dict[str, dict[str, Any]]] = {}
    # Resume loads ONLY from this run's own result.json (never --out-json).
    if args.resume:
        src = run_ctx.root / "result.json"
        if src.exists():
            prev = json.loads(src.read_text(encoding="utf-8"))
            if prev.get("repeat", 1) != args.repeat:
                ap.error("cannot resume with a different repeat count")
            if args.repeat > 1:
                saved = prev["repeat_summary"]["boards_by_repeat"]
                repeat_boards = {int(idx): rows for idx, rows in saved.items()}
            boards_out.update(prev.get("boards") or {})
            substitutions.extend(prev.get("substitutions") or [])
            print(f"[resume] Loaded {len(boards_out)} completed board(s) from {src}", flush=True)

    def _record(ctx: Any, entry: dict[str, Any]) -> None:
        record_prepared_inputs(ctx, {entry["spec"]["name"]: hash_unrouted_files(entry["bdir"])})

    for spec in candidates:
        print(f"[prepare] {spec['name']} ({spec['repo']}@{spec['sha']}, {spec['license']})...", flush=True)
        try:
            entry = fetch_and_prepare(spec, reuse_prepared=args.reuse_prepared)
        except PreparedInputError:
            raise
        except Exception as exc:
            print(f"  FAIL {spec['name']}: {exc}", flush=True)
            substitutions.append({"failed": spec["name"], "reason": str(exc)[:300]})
            continue
        # Validate/record prepared inputs before skipping completed boards,
        # so a deleted/modified unrouted.* fails --resume (fail-closed).
        _record(run_ctx, entry)
        if args.resume and args.repeat == 1 and spec["name"] in boards_out:
            print(f"[resume] Skipping already-completed {spec['name']}", flush=True)
            continue
        s = entry["summary"]
        print(
            f"  OK: {s['layers']}L {s['width_mm']}x{s['height_mm']}mm pads={s['pads']} "
            f"nets={s['routable_nets']} airwires={s['airwires']} zones={s['zones']} "
            f"orig_segs={s['segs']} orig_vias={s['vias']} orig_wl={s['wirelength_mm']}mm "
            f"dsn_export={entry['dsn_export_s']}s",
            flush=True,
        )
        prepared.append(entry)

    if not args.only and not args.include_local:
        fb_idx = 0
        target_count = len(BOARD_SPECS)
        have_count = len(set(boards_out) | {item["spec"]["name"] for item in prepared})
        while have_count < target_count and fb_idx < len(FALLBACK_SPECS):
            fb = FALLBACK_SPECS[fb_idx]
            fb_idx += 1
            print(f"[fallback prepare] {fb['name']}...", flush=True)
            try:
                entry = fetch_and_prepare(fb, reuse_prepared=args.reuse_prepared)
            except PreparedInputError:
                raise
            except Exception as exc:
                print(f"  FAIL fallback {fb['name']}: {exc}", flush=True)
                continue
            _record(run_ctx, entry)
            if fb["name"] in boards_out and args.resume and args.repeat == 1:
                continue
            prepared.append(entry)
            have_count += 1
            substitutions.append({"added_fallback": fb["name"], "repo": fb["repo"]})

    def _flush_all(out_doc: dict[str, Any]) -> None:
        _flush_out(run_result_path, out_doc)
        if args.out_json is not None and Path(args.out_json) != run_result_path:
            _flush_out(Path(args.out_json), out_doc)

    def _repeat_summary() -> dict[str, Any] | None:
        if args.repeat <= 1:
            return None
        return build_repeat_summary(repeat_boards, args.repeat)

    schedule = interleaved_repeat_schedule(prepared, args.repeat)
    for repeat_idx, entry in schedule:
        spec = entry["spec"]
        name = spec["name"]
        if name in repeat_boards.get(repeat_idx, {}):
            continue
        bdir: Path = run_ctx.board_dir(name)
        if args.repeat > 1:
            bdir = bdir / f"repeat_{repeat_idx}"
        bdir.mkdir(parents=True, exist_ok=True)
        entry["out_bdir"] = bdir
        if args.repeat > 1:
            print(f"\n=== BENCHMARKING {name} ({spec['title']}) repeat={repeat_idx} ===", flush=True)
        else:
            print(f"\n=== BENCHMARKING {name} ({spec['title']}) ===", flush=True)

        # 1) orig_human
        print("  [1/3] orig_human...", flush=True)
        orig_drc_json = bdir / "orig_drc_types.json"
        orig_sigs: set[tuple[str, str]] = set()
        orig_violations: Any = None
        try:
            orig_drc_info = run_kicad_drc_types(entry["orig_pcb"], orig_drc_json)
            orig_sigs = orig_drc_info.pop("_sigs", set())
            orig_violations = orig_drc_info.pop("_violations", None)
            orig_ev = rda.evaluate_board(
                entry["orig_pcb"],
                label="orig_human",
                pro_path=entry["orig_pro"],
                dru_path=entry["orig_dru"],
            )
            orig_ev["routing_only_eval"] = compute_routing_only_eval(
                orig_ev, orig_drc_info.get("errors_by_type"), orig_sigs, orig_drc_json,
                orig_violations=orig_violations,
            )
            print(
                f"    raw={orig_ev['scoring']['overall_score']} routing_only={orig_ev['routing_only_eval']['routing_score_excl_preexisting']} "
                f"CP={orig_ev['scoring']['clean_pass']} unconn={orig_ev['metrics']['unconnected_count']} "
                f"drc={orig_ev['metrics']['drc_errors_total']} types={orig_drc_info.get('errors_by_type')}",
                flush=True,
            )
        except Exception as exc:
            orig_drc_info = {"error": str(exc)[:300]}
            orig_ev = {"status": "error", "error": str(exc)[:300]}
            print(f"    ERROR orig_human: {exc}", flush=True)

        # 2) freerouting_v2_6
        fr_router_wall_s: float | None = None
        if args.skip_freerouting:
            print("  [2/3] freerouting_v2_6 skipped (--skip-freerouting)", flush=True)
            fr_res: dict[str, Any] = {"status": "skipped", "timed_out": False, "failed": False}
        else:
            print(f"  [2/3] freerouting_v2_6 (-mp {args.fr_max_passes}, timeout={fr_timeout_s}s)...", flush=True)
            try:
                fr_res = run_freerouting(entry, args.fr_max_passes, fr_timeout_s)
                if fr_res["status"] == "ok":
                    fr_ev = fr_res["eval"]
                    fr_router_wall_s = fr_res["router_wall_s"]
                    fr_drc_json = bdir / "fr_drc_types.json"
                    fr_res["drc_vs_orig"] = evaluate_new_drc_vs_orig(
                        Path(fr_res["pcb_path"]), fr_drc_json, orig_sigs, orig_violations
                    )
                    fr_ev["routing_only_eval"] = compute_routing_only_eval(
                        fr_ev, fr_ev["metrics"].get("drc_errors_by_type"), orig_sigs, fr_drc_json,
                        orig_violations=orig_violations,
                    )
                    print(
                        f"    OK wall={fr_res['router_wall_s']}s e2e={fr_res['e2e_wall_s']}s "
                        f"raw={fr_ev['scoring']['overall_score']} routing_only={fr_ev['routing_only_eval']['routing_score_excl_preexisting']} "
                        f"CP={fr_ev['scoring']['clean_pass']} unconn={fr_ev['metrics']['unconnected_count']} "
                        f"drc={fr_ev['metrics']['drc_errors_total']} new_error_instances={fr_res['drc_vs_orig'].get('new_error_instances_total')}",
                        flush=True,
                    )
                else:
                    print(
                        f"    {fr_res['status'].upper()} wall={fr_res.get('router_wall_s')}s "
                        f"{fr_res.get('error_tail', '')[:160]}",
                        flush=True,
                    )
            except Exception as exc:
                fr_res = {"status": "error", "timed_out": False, "failed": True, "error_tail": str(exc)[:300]}
                print(f"    ERROR freerouting: {exc}", flush=True)

        # 3) metal_pcb_v4
        if args.skip_metal:
            print("  [3/3] metal_pcb_v4 skipped (--skip-metal)", flush=True)
            m_res = {"status": "skipped", "timed_out": False, "failed": False}
        else:
            print(f"  [3/3] metal_pcb_v4 (timeout={metal_timeout_s}s)...", flush=True)
            try:
                m_res = run_metal_v4(
                    entry, fr_router_wall_s, metal_timeout_s,
                    router_bin=args.router_bin, router_args=tuple(args.router_arg),
                )
                if m_res["status"] == "ok":
                    m_ev = m_res["eval"]
                    m_drc_json = bdir / "metal_drc_types.json"
                    m_res["drc_vs_orig"] = evaluate_new_drc_vs_orig(
                        Path(m_res["pcb_path"]), m_drc_json, orig_sigs, orig_violations
                    )
                    m_ev["routing_only_eval"] = compute_routing_only_eval(
                        m_ev, m_ev["metrics"].get("drc_errors_by_type"), orig_sigs, m_drc_json,
                        orig_violations=orig_violations,
                    )
                    rm = m_res["router_meta"]
                    print(
                        f"    OK wall={m_res['router_wall_s']}s e2e={m_res['e2e_wall_s']}s "
                        f"raw={m_ev['scoring']['overall_score']} routing_only={m_ev['routing_only_eval']['routing_score_excl_preexisting']} "
                        f"CP={m_ev['scoring']['clean_pass']} tasks={rm.get('total_tasks', 0) - rm.get('unrouted_tasks', 0)}/{rm.get('total_tasks')} "
                        f"unconn={m_ev['metrics']['unconnected_count']} drc={m_ev['metrics']['drc_errors_total']} "
                        f"new_error_instances={m_res['drc_vs_orig'].get('new_error_instances_total')} "
                        f"vias={m_ev['metrics']['total_vias']} "
                        f"backend={rm.get('backend_used')} arm={rm.get('winning_arm')} "
                        f"metal_batches={rm.get('metal_batches')} wo={rm.get('window_opt_windows_tried')}/{rm.get('window_opt_accepted')} "
                        f"pitch={rm.get('grid_pitch_nm')} cells={rm.get('grid_cells')}",
                        flush=True,
                    )
                else:
                    print(
                        f"    {m_res['status'].upper()} e2e={m_res.get('e2e_wall_s')}s "
                        f"{m_res.get('error_tail', '')[:200]}",
                        flush=True,
                    )
            except Exception as exc:
                m_res = {"status": "error", "timed_out": False, "failed": True, "error_tail": str(exc)[:300]}
                print(f"    ERROR metal_pcb_v4: {exc}", flush=True)

        decisions: dict[str, Any] = {}
        if m_res["status"] == "ok" and fr_res["status"] == "ok":
            decisions["metal_v4_vs_freerouting"] = rda.decide_comparison(fr_res["eval"], m_res["eval"])
        if m_res["status"] == "ok" and "scoring" in orig_ev:
            decisions["metal_v4_vs_orig_human"] = rda.decide_comparison(orig_ev, m_res["eval"])
        if fr_res["status"] == "ok" and "scoring" in orig_ev:
            decisions["freerouting_vs_orig_human"] = rda.decide_comparison(orig_ev, fr_res["eval"])

        board_entry = {
            "spec": spec,
            "summary": entry["summary"],
            "dsn_export_s": entry["dsn_export_s"],
            "orig_drc_types": orig_drc_info,
            "orig_human": orig_ev,
            "freerouting_v2_6": {k: v for k, v in fr_res.items() if k != "pcb_path"},
            "metal_pcb_v4": {k: v for k, v in m_res.items() if k != "pcb_path"},
            "decisions": decisions,
        }
        if args.repeat > 1:
            board_entry["repeat_index"] = repeat_idx
            repeat_boards.setdefault(repeat_idx, {})[name] = board_entry
        if args.repeat <= 1 or repeat_idx == 0:
            boards_out[name] = board_entry
        _flush_all(
            _build_out_doc(boards_out, substitutions, args.fr_max_passes, fr_timeout_s, metal_timeout_s, repeat_summary=_repeat_summary()),
        )

    _flush_all(
        _build_out_doc(boards_out, substitutions, args.fr_max_passes, fr_timeout_s, metal_timeout_s, repeat_summary=_repeat_summary()),
    )
    print(f"\n[done] Wrote {run_result_path}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
