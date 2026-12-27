#!/usr/bin/env python3
"""Benchmark & KiCad DRC verification harness for kicad-alternative-router.

Uses standard Python 3 for orchestration and shells out to KiCad's bundled
Python (pcbnew) for DSN export / SES import / metadata extraction and to
kicad-cli 10.x for authoritative ground-truth DRC scoring.
"""

from __future__ import annotations

import argparse
import collections
import hashlib
import json
import os
import re
import shutil
import statistics
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any

if __package__:
    from .prepared import validate_prepared
else:
    from prepared import validate_prepared

ROOT = Path(__file__).resolve().parent.parent
KICAD_CLI = Path("/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli")
KICAD_PYTHON = Path(
    "/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3"
)

LOCAL_BOARDS_DIR = ROOT / "benchmarks" / "local_boards"
CORPUS_DIR = ROOT / "benchmarks" / "corpus"
RUNS_DIR = ROOT / "benchmarks" / "runs"
FREEROUTING_DIR = ROOT / "tools" / "freerouting"

BOARD_SOURCES: dict[str, dict[str, Any]] = {
    "tier1_2layer": {
        "kind": "synthetic",
        "dir": CORPUS_DIR / "tier1_2layer",
    },
    "crabby_face": {
        "kind": "local",
        "dir": LOCAL_BOARDS_DIR / "crabby_face",
        "pcb": Path("/Users/tobi/Documents/crabby/track-c-hw-fw/ecad-face-d/crabby-face.kicad_pcb"),
        "pro": Path("/Users/tobi/Documents/crabby/track-c-hw-fw/ecad-face-d/crabby-face.kicad_pro"),
        "dru": None,
    },
    "bunny_mainboard": {
        "kind": "local",
        "dir": LOCAL_BOARDS_DIR / "bunny_mainboard",
        "pcb": Path(
            "/Users/tobi/Documents/worskpace/cute_bipedal_robot-rev3/track-c-hw-fw/mainboard/kicad/bunny_mainboard.kicad_pcb"
        ),
        "pro": Path(
            "/Users/tobi/Documents/worskpace/cute_bipedal_robot-rev3/track-c-hw-fw/mainboard/kicad/bunny_mainboard.kicad_pro"
        ),
        "dru": None,
    },
    "crabby_1s": {
        "kind": "local",
        "dir": LOCAL_BOARDS_DIR / "crabby_1s",
        "pcb": Path("/Users/tobi/Documents/crabby/track-c-hw-fw/ecad-1s/crabby.kicad_pcb"),
        "pro": Path("/Users/tobi/Documents/crabby/track-c-hw-fw/ecad-1s/crabby.kicad_pro"),
        "dru": Path("/Users/tobi/Documents/crabby/track-c-hw-fw/ecad-1s/crabby.kicad_dru"),
    },
}

# Embedded helper script executed under KiCad's bundled Python (with pcbnew).
PCBNEW_HELPER = r'''
import json, math, os, sys
import pcbnew
sys.path.insert(0, sys.argv.pop())
from kicad_board_io import remove_route_teardrops

cmd = sys.argv[1]

def pad_shape_name(shape):
    mapping = {
        pcbnew.PAD_SHAPE_CIRCLE: "circle",
        pcbnew.PAD_SHAPE_RECT: "rect",
        pcbnew.PAD_SHAPE_OVAL: "oval",
        pcbnew.PAD_SHAPE_TRAPEZOID: "trapezoid",
        pcbnew.PAD_SHAPE_ROUNDRECT: "roundrect",
        pcbnew.PAD_SHAPE_CHAMFERED_RECT: "chamfered_rect",
        pcbnew.PAD_SHAPE_CUSTOM: "custom",
    }
    return mapping.get(shape, f"unknown_{shape}")

def extract_stats(board):
    tracks = list(board.GetTracks())
    vias = [t for t in tracks if t.Type() == pcbnew.PCB_VIA_T]
    segs = [t for t in tracks if t.Type() == pcbnew.PCB_TRACE_T]
    wl_nm = sum(int(round(t.GetLength())) for t in segs)
    net_pads = {}
    for pad in board.GetPads():
        nc = pad.GetNetCode()
        if nc != 0:
            net_pads[nc] = net_pads.get(nc, 0) + 1
    routable = {nc: c for nc, c in net_pads.items() if c >= 2}
    airwires = sum(c - 1 for c in routable.values())
    return {
        "total_segs": len(segs),
        "total_vias": len(vias),
        "total_wirelength_mm": round(wl_nm / 1e6, 3),
        "routable_nets": len(routable),
        "est_airwires": airwires,
        "vias_per_airwire": round(len(vias) / airwires, 3) if airwires > 0 else 0.0,
    }

def extract_meta(board):
    ds = board.GetDesignSettings()
    ls = board.GetEnabledLayers()
    cu_stack = list(board.GetEnabledLayers().CuStack()) if hasattr(ls, "CuStack") else [
        pcbnew.F_Cu,
        *[getattr(pcbnew, f"In{i}_Cu") for i in range(1, board.GetCopperLayerCount() - 1)],
        pcbnew.B_Cu,
    ]
    cu_names = [board.GetLayerName(l) for l in cu_stack]
    cu_set = set(cu_stack)

    pads_out = []
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        for pad in fp.Pads():
            pos = pad.GetPosition()
            sz = pad.GetSize()
            drill = pad.GetDrillSize()
            lset = pad.GetLayerSet()
            l_names = [board.GetLayerName(l) for l in cu_stack if lset.Contains(l)]
            attr = pad.GetAttribute()
            is_th = attr in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH)
            rr = pad.GetRoundRectCornerRadius() if hasattr(pad, "GetRoundRectCornerRadius") else 0
            pads_out.append({
                "ref": ref,
                "pad_num": pad.GetNumber(),
                "net_name": pad.GetNetname(),
                "net_code": pad.GetNetCode(),
                "x_nm": int(pos.x),
                "y_nm": int(pos.y),
                "layer_names": l_names,
                "shape": pad_shape_name(pad.GetShape()),
                "sx_nm": int(sz.x),
                "sy_nm": int(sz.y),
                "angle_deg": round(pad.GetOrientationDegrees(), 4),
                "drill_nm": int(max(drill.x, drill.y)),
                "is_through_hole": bool(is_th),
                "roundrect_radius_nm": int(rr),
            })

    bbox = board.GetBoardEdgesBoundingBox()
    outline_pts = []
    for d in board.GetDrawings():
        if d.GetLayer() == pcbnew.Edge_Cuts:
            pass

    zones_out = []
    for z in board.Zones():
        ln = board.GetLayerName(z.GetLayer())
        ol = z.Outline()
        pts = []
        if ol.OutlineCount() > 0:
            c = ol.COutline(0)
            for i in range(c.PointCount()):
                p = c.CPoint(i)
                pts.append([int(p.x), int(p.y)])
        zones_out.append({
            "net_name": z.GetNetname(),
            "layer": ln,
            "is_keepout": bool(z.GetIsRuleArea()),
            "do_not_allow_tracks": bool(z.GetDoNotAllowTracks()) if z.GetIsRuleArea() else False,
            "do_not_allow_vias": bool(z.GetDoNotAllowVias()) if z.GetIsRuleArea() else False,
            "do_not_allow_pads": bool(z.GetDoNotAllowPads()) if z.GetIsRuleArea() else False,
            "min_thickness_nm": int(z.GetMinThickness()) if hasattr(z, "GetMinThickness") else 0,
            "clearance_nm": int(z.GetLocalClearance()) if hasattr(z, "GetLocalClearance") else 0,
            "outline_nm": pts,
        })

    # Extract netclasses from board design settings if available
    net_classes = {}
    if hasattr(ds, "m_NetSettings") and ds.m_NetSettings is not None:
        ns = ds.m_NetSettings
        try:
            for name, nc in ns.GetNetclasses().items():
                net_classes[str(name)] = {
                    "track_width_nm": int(nc.GetTrackWidth()),
                    "clearance_nm": int(nc.GetClearance()),
                    "via_diameter_nm": int(nc.GetViaDiameter()),
                    "via_drill_nm": int(nc.GetViaDrill()),
                }
        except Exception:
            pass

    return {
        "cu_layers": cu_names,
        "bbox_nm": {
            "x0": int(bbox.GetLeft()),
            "y0": int(bbox.GetTop()),
            "x1": int(bbox.GetRight()),
            "y1": int(bbox.GetBottom()),
            "width_nm": int(bbox.GetWidth()),
            "height_nm": int(bbox.GetHeight()),
        },
        "rules": {
            "min_track_width_nm": int(ds.m_TrackMinWidth),
            "min_clearance_nm": int(ds.m_MinClearance),
            "min_copper_edge_clearance_nm": int(ds.m_CopperEdgeClearance),
            "min_hole_clearance_nm": int(ds.m_HoleClearance),
            "min_hole_to_hole_nm": int(ds.m_HoleToHoleMin),
            "min_via_diameter_nm": int(ds.m_ViasMinSize),
            "min_via_drill_nm": int(ds.m_MinThroughDrill),
            "min_via_annular_width_nm": int(ds.m_ViasMinAnnularWidth),
        },
        "netclasses": net_classes,
        "stats": extract_stats(board),
        "zones": zones_out,
        "pads": pads_out,
    }

def mm(v):
    return int(round(v * 1_000_000))

if cmd == "generate_tier1":
    out_pcb = sys.argv[2]
    b = pcbnew.CreateEmptyBoard()
    b.SetCopperLayerCount(2)
    ds = b.GetDesignSettings()
    ds.m_TrackMinWidth = mm(0.15)
    ds.m_MinClearance = mm(0.20)
    ds.m_CopperEdgeClearance = mm(0.30)
    ds.m_HoleClearance = mm(0.25)
    ds.m_HoleToHoleMin = mm(0.30)
    ds.m_ViasMinSize = mm(0.50)
    ds.m_MinThroughDrill = mm(0.30)
    ds.m_ViasMinAnnularWidth = mm(0.10)

    # Board outline: 34 x 26 mm rectangle on Edge.Cuts
    pts = [(mm(0), mm(0)), (mm(34), mm(0)), (mm(34), mm(26)), (mm(0), mm(26))]
    for i in range(4):
        seg = pcbnew.PCB_SHAPE(b)
        seg.SetShape(pcbnew.SHAPE_T_SEGMENT)
        seg.SetLayer(pcbnew.Edge_Cuts)
        seg.SetStart(pcbnew.VECTOR2I(pts[i][0], pts[i][1]))
        seg.SetEnd(pcbnew.VECTOR2I(pts[(i + 1) % 4][0], pts[(i + 1) % 4][1]))
        seg.SetWidth(mm(0.10))
        b.Add(seg)

    # Create nets
    net_names = [
        "GND", "VCC", "SIG0", "SIG1", "SIG2", "SIG3",
        "SIG4", "SIG5", "SIG6", "SIG7", "CLK", "RST",
    ]
    nets = {}
    for idx, nn in enumerate(net_names, start=1):
        ni = pcbnew.NETINFO_ITEM(b, nn)
        b.Add(ni)
        nets[nn] = ni

    def add_smd_fp(ref, val, cx, cy, pads_spec):
        fp = pcbnew.FOOTPRINT(b)
        fp.SetReference(ref)
        fp.SetValue(val)
        fp.SetPosition(pcbnew.VECTOR2I(mm(cx), mm(cy)))
        fp.Reference().SetVisible(False)
        fp.Value().SetVisible(False)
        for num, px, py, sx, sy, net_name in pads_spec:
            pad = pcbnew.PAD(fp)
            pad.SetNumber(str(num))
            pad.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
            pad.SetShape(pcbnew.PAD_SHAPE_ROUNDRECT)
            pad.SetRoundRectRadiusRatio(0.20)
            pad.SetSize(pcbnew.VECTOR2I(mm(sx), mm(sy)))
            pad.SetPosition(pcbnew.VECTOR2I(mm(cx + px), mm(cy + py)))
            pad.SetLayerSet(pad.SMDMask())
            if net_name:
                pad.SetNet(nets[net_name])
            fp.Add(pad)
        b.Add(fp)

    def add_tht_header(ref, val, cx, cy, net_list):
        fp = pcbnew.FOOTPRINT(b)
        fp.SetReference(ref)
        fp.SetValue(val)
        fp.SetPosition(pcbnew.VECTOR2I(mm(cx), mm(cy)))
        fp.Reference().SetVisible(False)
        fp.Value().SetVisible(False)
        for i, nn in enumerate(net_list):
            pad = pcbnew.PAD(fp)
            pad.SetNumber(str(i + 1))
            pad.SetAttribute(pcbnew.PAD_ATTRIB_PTH)
            pad.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
            pad.SetSize(pcbnew.VECTOR2I(mm(1.6), mm(1.6)))
            pad.SetDrillSize(pcbnew.VECTOR2I(mm(0.9), mm(0.9)))
            pad.SetPosition(pcbnew.VECTOR2I(mm(cx), mm(cy + i * 2.54)))
            pad.SetLayerSet(pad.PTHMask())
            pad.SetNet(nets[nn])
            fp.Add(pad)
        b.Add(fp)

    # U1: SOIC-16-like IC on left (pitch 1.27 mm)
    u1_left = ["GND", "VCC", "SIG0", "SIG1", "SIG2", "SIG3", "CLK", "RST"]
    u1_right = ["SIG4", "SIG5", "SIG6", "SIG7", "SIG0", "SIG1", "VCC", "GND"]
    u1_pads = []
    for i, nn in enumerate(u1_left):
        u1_pads.append((i + 1, -2.7, (i - 3.5) * 1.27, 1.5, 0.65, nn))
    for i, nn in enumerate(u1_right):
        u1_pads.append((i + 9, 2.7, (3.5 - i) * 1.27, 1.5, 0.65, nn))
    add_smd_fp("U1", "MCU_SOIC16", 10.5, 13.0, u1_pads)

    # U2: SOIC-16-like IC on right (deliberately swapped net order to force crossings!)
    u2_left = ["SIG7", "SIG4", "SIG2", "CLK", "SIG5", "RST", "SIG6", "SIG3"]
    u2_right = ["SIG1", "SIG0", "VCC", "GND", "SIG3", "SIG2", "GND", "VCC"]
    u2_pads = []
    for i, nn in enumerate(u2_left):
        u2_pads.append((i + 1, -2.7, (i - 3.5) * 1.27, 1.5, 0.65, nn))
    for i, nn in enumerate(u2_right):
        u2_pads.append((i + 9, 2.7, (3.5 - i) * 1.27, 1.5, 0.65, nn))
    add_smd_fp("U2", "IO_SOIC16", 22.5, 13.0, u2_pads)

    # Decoupling caps and pullups (0603-like)
    add_smd_fp("C1", "100nF", 10.5, 4.5, [(1, -0.8, 0.0, 0.9, 0.9, "VCC"), (2, 0.8, 0.0, 0.9, 0.9, "GND")])
    add_smd_fp("C2", "100nF", 22.5, 4.5, [(1, -0.8, 0.0, 0.9, 0.9, "VCC"), (2, 0.8, 0.0, 0.9, 0.9, "GND")])
    add_smd_fp("R1", "10k", 16.5, 6.0, [(1, -0.8, 0.0, 0.9, 0.9, "VCC"), (2, 0.8, 0.0, 0.9, 0.9, "RST")])
    add_smd_fp("R2", "33R", 16.5, 20.5, [(1, -0.8, 0.0, 0.9, 0.9, "CLK"), (2, 0.8, 0.0, 0.9, 0.9, "SIG0")])

    # Pin headers on left/right edges
    add_tht_header("J1", "HDR_1x6", 3.0, 6.65, ["VCC", "GND", "SIG0", "SIG1", "CLK", "RST"])
    add_tht_header("J2", "HDR_1x6", 31.0, 6.65, ["SIG4", "SIG5", "SIG6", "SIG7", "GND", "VCC"])

    # Create a matching .kicad_pro with netclass defaults
    pcbnew.SaveBoard(out_pcb, b)
    pro_path = out_pcb.replace(".kicad_pcb", ".kicad_pro")
    pro_data = {
        "board": {
            "design_settings": {
                "rules": {
                    "min_clearance": 0.2,
                    "min_copper_edge_clearance": 0.3,
                    "min_hole_clearance": 0.25,
                    "min_hole_to_hole": 0.3,
                    "min_through_hole_diameter": 0.3,
                    "min_track_width": 0.15,
                    "min_via_annular_width": 0.1,
                    "min_via_diameter": 0.5,
                }
            }
        },
        "meta": {"filename": os.path.basename(pro_path), "version": 1},
        "net_settings": {
            "classes": [
                {
                    "name": "Default",
                    "clearance": 0.2,
                    "track_width": 0.2,
                    "via_diameter": 0.6,
                    "via_drill": 0.3,
                    "priority": 2147483647,
                }
            ],
            "meta": {"version": 3},
            "netclass_assignments": None,
        },
    }
    with open(pro_path, "w") as f:
        json.dump(pro_data, f, indent=2)
    print(json.dumps(extract_stats(b)))

elif cmd == "prepare_board":
    orig_pcb, unrouted_pcb, unrouted_dsn, meta_json = sys.argv[2:6]
    b = pcbnew.LoadBoard(orig_pcb)
    orig_stats = extract_stats(b)
    remove_route_teardrops(b, "all")
    meta = extract_meta(b)
    meta["orig_stats"] = orig_stats
    with open(meta_json, "w") as f:
        json.dump(meta, f, indent=2)
    # Preserve footprints, pads, outlines, keepouts and user zones.
    for t in list(b.GetTracks()):
        b.Delete(t)
    pcbnew.SaveBoard(unrouted_pcb, b)
    ok = pcbnew.ExportSpecctraDSN(b, unrouted_dsn)
    if not ok:
        raise RuntimeError(f"ExportSpecctraDSN failed for {orig_pcb}")
    print(json.dumps({"dsn_ok": bool(ok), "orig_stats": orig_stats, "pads": len(meta["pads"])}))

elif cmd == "import_ses":
    unrouted_pcb, ses_path, out_pcb, stats_json = sys.argv[2:6]
    b = pcbnew.LoadBoard(unrouted_pcb)
    remove_route_teardrops(b, "all")
    ok = pcbnew.ImportSpecctraSES(b, ses_path)
    if not ok:
        raise RuntimeError(f"ImportSpecctraSES failed for {ses_path}")
    pcbnew.SaveBoard(out_pcb, b)
    stats = extract_stats(b)
    with open(stats_json, "w") as f:
        json.dump(stats, f, indent=2)
    print(json.dumps(stats))

else:
    raise ValueError(f"Unknown helper command: {cmd}")
'''


def run_pcbnew(args: list[str]) -> str:
    env = os.environ.copy()
    env["WXSUPPRESS_SIZER_FLAGS_CHECK"] = "1"
    proc = subprocess.run(
        [str(KICAD_PYTHON), "-c", PCBNEW_HELPER, *args, str(ROOT / "scripts")],
        capture_output=True,
        text=True,
        env=env,
        check=False,
    )
    if proc.returncode != 0:
        raise RuntimeError(
            f"pcbnew helper failed ({proc.returncode}): {' '.join(args)}\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
        )
    lines = [ln for ln in proc.stdout.splitlines() if ln.strip().startswith("{")]
    return lines[-1] if lines else proc.stdout.strip()


def run_kicad_drc(pcb_path: Path, out_json: Path, save_board: bool = False) -> dict[str, Any]:
    cmd = [
        str(KICAD_CLI),
        "pcb",
        "drc",
        "--refill-zones",
        "--severity-error",
        "--format",
        "json",
        "--units",
        "mm",
        "-o",
        str(out_json),
    ]
    if save_board:
        cmd.append("--save-board")
    cmd.append(str(pcb_path))
    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if not out_json.exists():
        raise RuntimeError(
            f"kicad-cli drc failed ({proc.returncode}): {proc.stdout}\n{proc.stderr}"
        )
    return json.loads(out_json.read_text())


def violation_signature(v: dict[str, Any]) -> tuple[str, str]:
    """Coarse signature to distinguish pre-existing footprint/board errors from routing errors."""
    desc = v.get("description", "")
    # Normalize coordinate/net details slightly? Keep exact description + type for exact pre-existing match.
    return (v.get("type", "unknown"), desc)


def summarize_drc(drc: dict[str, Any], orig_sigs: set[tuple[str, str]] | None = None) -> dict[str, Any]:
    violations = drc.get("violations", [])
    unconnected = drc.get("unconnected_items", [])
    by_type = collections.Counter(v.get("type", "unknown") for v in violations)
    if orig_sigs is not None:
        new_viols = [v for v in violations if violation_signature(v) not in orig_sigs]
    else:
        new_viols = violations
    new_by_type = collections.Counter(v.get("type", "unknown") for v in new_viols)
    return {
        "unconnected_items": len(unconnected),
        "drc_errors_total": len(violations),
        "drc_errors_by_type": dict(sorted(by_type.items())),
        "routing_drc_errors": len(new_viols),
        "routing_drc_errors_by_type": dict(sorted(new_by_type.items())),
        "sample_violations": [
            {
                "type": v.get("type"),
                "description": v.get("description"),
                "items": [it.get("description") for it in v.get("items", [])[:2]],
            }
            for v in new_viols[:8]
        ],
    }


def copy_project_sidecars(src_stem_dir: Path, src_stem: str, dst_dir: Path, dst_stem: str, dru_path: Path | None) -> None:
    src_pro = src_stem_dir / f"{src_stem}.kicad_pro"
    if src_pro.exists():
        shutil.copy2(src_pro, dst_dir / f"{dst_stem}.kicad_pro")
    if dru_path and dru_path.exists():
        shutil.copy2(dru_path, dst_dir / f"{dst_stem}.kicad_dru")


def cmd_prepare(args: argparse.Namespace) -> None:
    boards = args.boards or list(BOARD_SOURCES.keys())
    for name in boards:
        spec = BOARD_SOURCES[name]
        bdir: Path = spec["dir"]
        bdir.mkdir(parents=True, exist_ok=True)
        print(f"[prepare] {name} -> {bdir}")

        if spec["kind"] == "synthetic":
            src_pcb = bdir / f"{name}.kicad_pcb"
            stats_s = run_pcbnew(["generate_tier1", str(src_pcb)])
            print(f"  generated tier1: {stats_s}")
            shutil.copy2(src_pcb, bdir / "orig.kicad_pcb")
            copy_project_sidecars(bdir, name, bdir, "orig", None)
            copy_project_sidecars(bdir, name, bdir, "unrouted", None)
        else:
            src_pcb: Path = spec["pcb"]
            src_pro: Path | None = spec["pro"]
            src_dru: Path | None = spec["dru"]
            if not src_pcb.exists():
                raise FileNotFoundError(src_pcb)
            shutil.copy2(src_pcb, bdir / "orig.kicad_pcb")
            if src_pro and src_pro.exists():
                shutil.copy2(src_pro, bdir / "orig.kicad_pro")
                shutil.copy2(src_pro, bdir / "unrouted.kicad_pro")
            if src_dru and src_dru.exists():
                shutil.copy2(src_dru, bdir / "orig.kicad_dru")
                shutil.copy2(src_dru, bdir / "unrouted.kicad_dru")

        res = json.loads(
            run_pcbnew(
                [
                    "prepare_board",
                    str(bdir / "orig.kicad_pcb"),
                    str(bdir / "unrouted.kicad_pcb"),
                    str(bdir / "unrouted.dsn"),
                    str(bdir / "board_meta.json"),
                ]
            )
        )
        orig_drc = run_kicad_drc(bdir / "orig.kicad_pcb", bdir / "orig_drc.json", save_board=False)
        orig_summary = summarize_drc(orig_drc)
        (bdir / "orig_summary.json").write_text(
            json.dumps({"stats": res["orig_stats"], "drc": orig_summary}, indent=2)
        )
        print(
            f"  orig: pads={res['pads']} nets={res['orig_stats']['routable_nets']} "
            f"airwires={res['orig_stats']['est_airwires']} vias={res['orig_stats']['total_vias']} "
            f"wl={res['orig_stats']['total_wirelength_mm']}mm "
            f"unconn={orig_summary['unconnected_items']} drc_err={orig_summary['drc_errors_total']} "
            f"({orig_summary['drc_errors_by_type']})"
        )


def parse_peak_rss_mb(stderr_text: str) -> float | None:
    # macOS `/usr/bin/time -l` prints `<bytes>  maximum resident set size`
    m = re.search(r"(\d+)\s+maximum resident set size", stderr_text)
    if m:
        return round(int(m.group(1)) / (1024 * 1024), 2)
    return None


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    h.update(path.read_bytes())
    return h.hexdigest()


def ses_routes_sha256(path: Path) -> str:
    text = path.read_text(errors="replace")
    idx = text.find("(routes")
    payload = text[idx:] if idx >= 0 else text
    return hashlib.sha256(payload.encode("utf-8", errors="replace")).hexdigest()


def find_freerouting_cmd() -> list[str]:
    # Prefer extracted native CLI binary, else jar
    for candidate in sorted(FREEROUTING_DIR.rglob("freerouting-cli*")):
        if candidate.is_file() and os.access(candidate, os.X_OK) and not candidate.name.endswith(".tar.gz"):
            return [str(candidate)]
    for candidate in sorted(FREEROUTING_DIR.rglob("freerouting*.jar")):
        return ["java", "-Xmx4g", "-jar", str(candidate)]
    raise FileNotFoundError(f"No freerouting CLI binary or JAR found in {FREEROUTING_DIR}")


def build_router_cmd(router: str, board_name: str, bdir: Path, ses_out: Path, report_out: Path, extra_args: list[str]) -> list[str]:
    dsn = bdir / "unrouted.dsn"
    if router == "freerouting":
        base = find_freerouting_cmd()
        return [
            *base,
            "-de",
            str(dsn),
            "-do",
            str(ses_out),
            *extra_args,
        ]
    elif router in ("rust_m1", "rust_m2_st", "rust_m2_auto", "rust_m2_metal"):
        bin_path = ROOT / "target" / "release" / "router-cli"
        cmd = [
            str(bin_path),
            "-de",
            str(dsn),
            "-do",
            str(ses_out),
            "--meta",
            str(bdir / "board_meta.json"),
            "--report",
            str(report_out),
        ]
        dru = bdir / "unrouted.kicad_dru"
        if dru.exists():
            cmd.extend(["--dru", str(dru)])
        if router == "rust_m2_st":
            cmd.extend(["--threads", "1", "--backend", "cpu"])
        elif router == "rust_m2_auto":
            cmd.extend(["--threads", "0", "--backend", "auto"])
        elif router == "rust_m2_metal":
            cmd.extend(["--threads", "0", "--backend", "metal"])
        cmd.extend(extra_args)
        return cmd
    else:
        raise ValueError(f"Unknown router: {router}")


def cmd_eval(args: argparse.Namespace) -> None:
    boards = args.boards or list(BOARD_SOURCES.keys())
    extra_args = args.extra_arg or []
    results: dict[str, Any] = {
        "router": args.router,
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "extra_args": extra_args,
        "boards": {},
    }

    for name in boards:
        bdir = BOARD_SOURCES[name]["dir"]
        prepared = bdir / "unrouted.kicad_pcb"
        validate_prepared(prepared, KICAD_PYTHON)
        run_dir = RUNS_DIR / args.router / name
        if run_dir.exists():
            shutil.rmtree(run_dir)
        run_dir.mkdir(parents=True, exist_ok=True)

        orig_drc = json.loads((bdir / "orig_drc.json").read_text())
        orig_sigs = {violation_signature(v) for v in orig_drc.get("violations", [])}
        orig_summary = json.loads((bdir / "orig_summary.json").read_text())
        airwires = orig_summary["stats"]["est_airwires"]

        print(f"[eval:{args.router}] {name} (runs={args.runs}, timeout={args.timeout}s)")
        timings_ms: list[float] = []
        rss_values: list[float] = []
        raw_hashes: list[str] = []
        routes_hashes: list[str] = []
        last_ses: Path | None = None
        last_report: dict[str, Any] | None = None
        timed_out = False
        rc_error: str | None = None

        for r in range(args.runs):
            ses_out = run_dir / f"run{r}.ses"
            report_out = run_dir / f"run{r}_router.json"
            cmd = build_router_cmd(args.router, name, bdir, ses_out, report_out, extra_args)
            timed_cmd = ["/usr/bin/time", "-l", *cmd]
            t0 = time.perf_counter()
            try:
                proc = subprocess.run(
                    timed_cmd,
                    capture_output=True,
                    text=True,
                    timeout=args.timeout,
                    check=False,
                )
            except subprocess.TimeoutExpired:
                timed_out = True
                elapsed = (time.perf_counter() - t0) * 1000.0
                print(f"  run {r}: TIMEOUT after {elapsed:.0f} ms")
                break
            elapsed_ms = (time.perf_counter() - t0) * 1000.0
            rss = parse_peak_rss_mb(proc.stderr)
            if proc.returncode != 0 or not ses_out.exists():
                rc_error = f"rc={proc.returncode} stdout={proc.stdout[-400:]} stderr={proc.stderr[-600:]}"
                print(f"  run {r}: FAILED ({rc_error[:200]})")
                break
            timings_ms.append(round(elapsed_ms, 2))
            if rss is not None:
                rss_values.append(rss)
            raw_hashes.append(sha256_file(ses_out))
            routes_hashes.append(ses_routes_sha256(ses_out))
            last_ses = ses_out
            if report_out.exists():
                last_report = json.loads(report_out.read_text())
            print(f"  run {r}: {elapsed_ms:.1f} ms, rss={rss} MB, ses={ses_out.stat().st_size} B")

        entry: dict[str, Any] = {
            "timed_out": timed_out,
            "error": rc_error,
            "runs_completed": len(timings_ms),
            "timings_ms": timings_ms,
            "wall_clock_ms": round(statistics.median(timings_ms), 2) if timings_ms else None,
            "peak_rss_mb": max(rss_values) if rss_values else None,
            "determinism_raw_match": (len(set(raw_hashes)) == 1) if len(raw_hashes) >= 2 else None,
            "determinism_routes_match": (len(set(routes_hashes)) == 1) if len(routes_hashes) >= 2 else None,
            "determinism_sha256": routes_hashes[0] if routes_hashes else None,
            "orig": orig_summary,
            "router_report": last_report,
        }

        if last_ses and last_ses.exists():
            routed_pcb = run_dir / "routed.kicad_pcb"
            shutil.copy2(bdir / "unrouted.kicad_pcb", routed_pcb)
            for ext in (".kicad_pro", ".kicad_dru"):
                src = bdir / f"unrouted{ext}"
                if src.exists():
                    shutil.copy2(src, run_dir / f"routed{ext}")
            try:
                stats = json.loads(
                    run_pcbnew(
                        [
                            "import_ses",
                            str(bdir / "unrouted.kicad_pcb"),
                            str(last_ses),
                            str(routed_pcb),
                            str(run_dir / "pcb_stats.json"),
                        ]
                    )
                )
                drc = run_kicad_drc(routed_pcb, run_dir / "drc.json", save_board=True)
                drc_summary = summarize_drc(drc, orig_sigs=orig_sigs)
                stats["vias_per_airwire"] = round(stats["total_vias"] / airwires, 3) if airwires > 0 else 0.0
                entry["stats"] = stats
                entry["drc"] = drc_summary
                entry["clean_pass"] = (
                    drc_summary["unconnected_items"] == 0 and drc_summary["routing_drc_errors"] == 0
                )
                entry["strict_clean_pass"] = (
                    drc_summary["unconnected_items"] == 0 and drc_summary["drc_errors_total"] == 0
                )
                print(
                    f"  => med={entry['wall_clock_ms']} ms | unconn={drc_summary['unconnected_items']} "
                    f"| drc_total={drc_summary['drc_errors_total']} | drc_route={drc_summary['routing_drc_errors']} "
                    f"| vias={stats['total_vias']} | wl={stats['total_wirelength_mm']} mm "
                    f"| CP={entry['clean_pass']} | types={drc_summary['routing_drc_errors_by_type']}"
                )
            except Exception as exc:
                entry["import_or_drc_error"] = str(exc)
                entry["clean_pass"] = False
                entry["strict_clean_pass"] = False
                print(f"  => IMPORT/DRC ERROR: {exc}")

        results["boards"][name] = entry

    out_path = Path(args.output)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(results, indent=2))
    print(f"[eval:{args.router}] wrote {out_path}")


def main() -> None:
    p = argparse.ArgumentParser()
    sub = p.add_subparsers(dest="cmd", required=True)

    p_prep = sub.add_parser("prepare")
    p_prep.add_argument("--boards", nargs="*")

    p_eval = sub.add_parser("eval")
    p_eval.add_argument(
        "--router",
        choices=["freerouting", "rust_m1", "rust_m2_st", "rust_m2_auto", "rust_m2_metal"],
        required=True,
    )
    p_eval.add_argument("--boards", nargs="*")
    p_eval.add_argument("--runs", type=int, default=1)
    p_eval.add_argument("--timeout", type=int, default=180)
    p_eval.add_argument("--output", required=True)
    p_eval.add_argument("--extra-arg", action="append", default=[])

    args = p.parse_args()
    if args.cmd == "prepare":
        cmd_prepare(args)
    elif args.cmd == "eval":
        cmd_eval(args)


if __name__ == "__main__":
    main()
