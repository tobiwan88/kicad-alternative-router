"""KiCad 10 Action Plugin for KiCad Alternative Router (Rust + Apple Silicon Metal).

Drop-in replacement for the Freerouting plugin inside KiCad PCB Editor:
  Tools -> External Plugins -> KiCad Alternative Router (Rust+Metal)

Also exposes `route_pcbnew_board(board, options)` for headless automated verification
under KiCad's bundled Python.
"""

from __future__ import annotations

import collections
import json
import os
import re
import shutil
import subprocess
import tempfile
import time
from pathlib import Path
from typing import Any

import pcbnew  # type: ignore

# Load shared KiCad board extraction / stackup / drill-audit module.
import sys as _sys
_PLUGIN_DIR = Path(__file__).resolve().parent
for _cand in (_PLUGIN_DIR, _PLUGIN_DIR.parent.parent / "scripts", Path.home() / ".local" / "lib" / "kicad-router"):
    if (_cand / "kicad_board_io.py").exists() and str(_cand) not in _sys.path:
        _sys.path.insert(0, str(_cand))
import kicad_board_io as _bio  # noqa: E402

KICAD_CLI = Path("/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli")


def _bio_resolve_strip_mode(
    incremental: bool,
    keep_locked: bool,
    strip_all: bool,
    constraints_path: str | Path | None,
) -> str:
    return _bio.resolve_strip_mode(incremental, keep_locked, strip_all, constraints_path)


def _bio_extract_board_meta(board: Any, board_file: str | Path | None, strip_mode: str) -> dict[str, Any]:
    return _bio.extract_board_meta(pcbnew, board, board_file, strip_mode)


def _bio_audit_drills(board: Any) -> list[dict[str, Any]]:
    return _bio.audit_overlapping_drills(pcbnew, board)


def _pad_shape_name(shape: int) -> str:
    return {
        pcbnew.PAD_SHAPE_CIRCLE: "circle",
        pcbnew.PAD_SHAPE_RECT: "rect",
        pcbnew.PAD_SHAPE_OVAL: "oval",
        pcbnew.PAD_SHAPE_TRAPEZOID: "trapezoid",
        pcbnew.PAD_SHAPE_ROUNDRECT: "roundrect",
        pcbnew.PAD_SHAPE_CHAMFERED_RECT: "chamfered_rect",
        pcbnew.PAD_SHAPE_CUSTOM: "custom",
    }.get(shape, f"unknown_{shape}")


def _cu_stack_of(board: Any) -> list[int]:
    ls = board.GetEnabledLayers()
    if hasattr(ls, "CuStack"):
        return list(ls.CuStack())
    return [
        pcbnew.F_Cu,
        *[getattr(pcbnew, f"In{i}_Cu") for i in range(1, board.GetCopperLayerCount() - 1)],
        pcbnew.B_Cu,
    ]


def _parse_stackup(board_file: Path | None) -> list[dict[str, Any]]:
    if not board_file or not board_file.exists():
        return []
    try:
        txt = board_file.read_text(encoding="utf-8")
    except Exception:
        return []
    m = re.search(r"\(stackup\b", txt)
    if not m:
        return []
    start = m.start()
    depth = 0
    end = start
    for i in range(start, len(txt)):
        if txt[i] == "(":
            depth += 1
        elif txt[i] == ")":
            depth -= 1
            if depth == 0:
                end = i + 1
                break
    block = txt[start:end]
    layers: list[dict[str, Any]] = []
    for lm in re.finditer(r'\(layer\s+"([^"]+)"(.*?)\n\s*\)', block, re.S):
        name, body = lm.group(1), lm.group(2)
        tm = re.search(r'\(type\s+"([^"]+)"\)', body)
        ltype = (tm.group(1) if tm else "").lower()
        thm = re.search(r"\(thickness\s+([0-9.eE+-]+)\)", body)
        th_nm = int(round(float(thm.group(1)) * 1_000_000)) if thm else 0
        erm = re.search(r"\(epsilon_r\s+([0-9.eE+-]+)\)", body)
        er = float(erm.group(1)) if erm else 4.4
        if "copper" in ltype:
            layers.append({"name": name, "kind": "copper", "thickness_nm": th_nm or 35000, "epsilon_r": 1.0})
        elif any(k in ltype for k in ("prepreg", "core", "dielectric")):
            layers.append({"name": name, "kind": "dielectric", "thickness_nm": th_nm, "epsilon_r": er})
        elif "solder mask" in ltype:
            layers.append({"name": name, "kind": "solder_mask", "thickness_nm": th_nm, "epsilon_r": er})
    return layers


def _extract_fixed_copper(board: Any, mode: str) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    tracks_out: list[dict[str, Any]] = []
    vias_out: list[dict[str, Any]] = []
    if mode not in ("keep", "unlocked"):
        return tracks_out, vias_out
    for t in board.GetTracks():
        locked = bool(t.IsLocked())
        if mode == "unlocked" and not locked:
            continue
        if t.Type() == pcbnew.PCB_TRACE_T:
            s = t.GetStart()
            e = t.GetEnd()
            tracks_out.append(
                {
                    "net_name": t.GetNetname(),
                    "layer": board.GetLayerName(t.GetLayer()),
                    "width_nm": int(t.GetWidth()),
                    "ax_nm": int(s.x),
                    "ay_nm": int(s.y),
                    "bx_nm": int(e.x),
                    "by_nm": int(e.y),
                    "locked": locked,
                }
            )
        elif t.Type() == pcbnew.PCB_VIA_T:
            p = t.GetPosition()
            vias_out.append(
                {
                    "net_name": t.GetNetname(),
                    "x_nm": int(p.x),
                    "y_nm": int(p.y),
                    "diameter_nm": int(t.GetWidth()),
                    "drill_nm": int(t.GetDrillValue()),
                    "locked": locked,
                }
            )
    return tracks_out, vias_out


def extract_board_meta(board: Any, board_file: Path | None = None, strip_mode: str = "all") -> dict[str, Any]:
    ds = board.GetDesignSettings()
    cu_stack = _cu_stack_of(board)
    cu_names = [board.GetLayerName(l) for l in cu_stack]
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
            pads_out.append(
                {
                    "ref": ref,
                    "pad_num": pad.GetNumber(),
                    "net_name": pad.GetNetname(),
                    "net_code": pad.GetNetCode(),
                    "x_nm": int(pos.x),
                    "y_nm": int(pos.y),
                    "layer_names": l_names,
                    "shape": _pad_shape_name(pad.GetShape()),
                    "sx_nm": int(sz.x),
                    "sy_nm": int(sz.y),
                    "angle_deg": round(pad.GetOrientationDegrees(), 4),
                    "drill_nm": int(max(drill.x, drill.y)),
                    "is_through_hole": bool(is_th),
                    "roundrect_radius_nm": int(rr),
                }
            )
    bbox = board.GetBoardEdgesBoundingBox()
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
        zones_out.append(
            {
                "net_name": z.GetNetname(),
                "layer": ln,
                "is_keepout": bool(z.GetIsRuleArea()),
                "do_not_allow_tracks": bool(z.GetDoNotAllowTracks()) if z.GetIsRuleArea() else False,
                "do_not_allow_vias": bool(z.GetDoNotAllowVias()) if z.GetIsRuleArea() else False,
                "do_not_allow_pads": bool(z.GetDoNotAllowPads()) if z.GetIsRuleArea() else False,
                "min_thickness_nm": int(z.GetMinThickness()) if hasattr(z, "GetMinThickness") else 0,
                "clearance_nm": int(z.GetLocalClearance()) if hasattr(z, "GetLocalClearance") else 0,
                "outline_nm": pts,
            }
        )
    fixed_tracks, fixed_vias = _extract_fixed_copper(board, strip_mode)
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
        "zones": zones_out,
        "pads": pads_out,
        "stackup": _parse_stackup(board_file),
        "fixed_tracks": fixed_tracks,
        "fixed_vias": fixed_vias,
    }


def locate_router_binary() -> Path:
    candidates: list[Path] = []
    env_bin = os.environ.get("KICAD_ALT_ROUTER_BIN")
    if env_bin:
        candidates.append(Path(env_bin))
    plugin_dir = Path(__file__).resolve().parent
    candidates.extend(
        [
            Path.home() / ".local" / "bin" / "kicad-router",
            plugin_dir / "bin" / "kicad-router",
            plugin_dir.parent.parent / "target" / "release" / "kicad-router",
            plugin_dir.parent.parent / "target" / "release" / "router-cli",
        ]
    )
    for c in candidates:
        if c.exists() and os.access(c, os.X_OK):
            return c
    raise FileNotFoundError(
        "kicad-router binary not found. Run integrations/kicad/install_macos.sh "
        "or set KICAD_ALT_ROUTER_BIN."
    )


def route_pcbnew_board(board: Any, options: dict[str, Any] | None = None) -> dict[str, Any]:
    """Route a loaded `pcbnew.BOARD` in-place using `kicad-router` (clean temp dir)."""
    opts = options or {}
    backend = opts.get("backend", "auto")
    policy = opts.get("policy", "heuristic")
    sidecar_url = opts.get("sidecar_url", "http://127.0.0.1:8787/policy")
    portfolio = int(opts.get("portfolio", 0))
    incremental = bool(opts.get("incremental", False))
    keep_locked = bool(opts.get("keep_locked", False))
    strip_all = bool(opts.get("strip_all", not incremental and not keep_locked))
    constraints_path = opts.get("constraints_path") or None
    refill_zones = bool(opts.get("refill_zones", True))
    run_drc = bool(opts.get("run_drc", False))

    strip_mode = "keep" if incremental else ("unlocked" if keep_locked else ("all" if strip_all else "unlocked"))
    router_bin = locate_router_binary()
    board_file = Path(board.GetFileName()) if board.GetFileName() else None

    # Extract snapshot & meta BEFORE modifying the live board!
    strip_mode = _bio_resolve_strip_mode(incremental, keep_locked, strip_all, constraints_path)
    if constraints_path and not Path(constraints_path).exists():
        raise FileNotFoundError(f"Constraints file not found: {constraints_path}")

    t0 = time.perf_counter()
    with tempfile.TemporaryDirectory(prefix="kicad_alt_plugin_") as td:
        tmp = Path(td)
        snapshot_pcb = tmp / "snapshot.kicad_pcb"
        dsn_path = tmp / "design.dsn"
        meta_path = tmp / "board_meta.json"
        ses_path = tmp / "routed.ses"
        report_path = tmp / "report.json"

        # Save live board snapshot to temp file so live `board` is NEVER mutated on failure.
        pcbnew.SaveBoard(str(snapshot_pcb), board)
        work_board = pcbnew.LoadBoard(str(snapshot_pcb))
        _bio.remove_route_teardrops(work_board, strip_mode)
        meta = _bio_extract_board_meta(work_board, board_file or snapshot_pcb, strip_mode)
        meta_path.write_text(json.dumps(meta), encoding="utf-8")

        if strip_mode != "keep":
            for t in list(work_board.GetTracks()):
                if strip_mode == "unlocked" and t.IsLocked():
                    continue
                work_board.Delete(t)

        if not pcbnew.ExportSpecctraDSN(work_board, str(dsn_path)):
            raise RuntimeError("pcbnew.ExportSpecctraDSN failed")

        cmd = [
            str(router_bin),
            "-de",
            str(dsn_path),
            "-do",
            str(ses_path),
            "--meta",
            str(meta_path),
            "--backend",
            backend,
            "--policy",
            policy,
            "--sidecar-url",
            sidecar_url,
            "--portfolio",
            str(portfolio),
            "--report",
            str(report_path),
        ]
        if board_file and board_file.with_suffix(".kicad_dru").exists():
            cmd.extend(["--dru", str(board_file.with_suffix(".kicad_dru"))])
        if constraints_path:
            cmd.extend(["--constraints", str(constraints_path)])
        if strip_mode == "keep":
            cmd.append("--incremental")
        elif strip_mode == "unlocked":
            cmd.append("--keep-locked")

        proc = subprocess.run(cmd, capture_output=True, text=True)
        if proc.returncode != 0:
            raise RuntimeError(f"kicad-router failed (rc={proc.returncode}):\n{proc.stderr}")

        # Verify import succeeds on `work_board` before mutating the live `board`.
        temp_locked_w = []
        if strip_mode == "keep":
            for t in list(work_board.GetTracks()):
                if not t.IsLocked():
                    t.SetLocked(True)
                    temp_locked_w.append(t)
        try:
            if not pcbnew.ImportSpecctraSES(work_board, str(ses_path)):
                raise RuntimeError("pcbnew.ImportSpecctraSES failed on staging copy")
        finally:
            for t in temp_locked_w:
                t.SetLocked(False)

        # Router + staging import succeeded: now apply to live `board`!
        _bio.remove_route_teardrops(board, strip_mode)
        if strip_mode != "keep":
            for t in list(board.GetTracks()):
                if strip_mode == "unlocked" and t.IsLocked():
                    continue
                board.Delete(t)
        temp_locked = []
        if strip_mode == "keep":
            for t in list(board.GetTracks()):
                if not t.IsLocked():
                    t.SetLocked(True)
                    temp_locked.append(t)
        try:
            if not pcbnew.ImportSpecctraSES(board, str(ses_path)):
                raise RuntimeError("pcbnew.ImportSpecctraSES failed")
        finally:
            for t in temp_locked:
                t.SetLocked(False)

        if refill_zones:
            zones = board.Zones()
            if len(zones) > 0:
                filler = pcbnew.ZONE_FILLER(board)
                filler.Fill(zones)

        report = json.loads(report_path.read_text(encoding="utf-8"))
        drc_summary = None
        if run_drc:
            if not KICAD_CLI.exists():
                drc_summary = {"error": f"kicad-cli not found at {KICAD_CLI}", "clean_pass": False}
            else:
                tmp_pcb = tmp / "drc_check.kicad_pcb"
                drc_json = tmp / "drc.json"
                pcbnew.SaveBoard(str(tmp_pcb), board)
                # Copy project/DRU rules AFTER SaveBoard so default rules never clobber DRC.
                if board_file and board_file.with_suffix(".kicad_pro").exists():
                    shutil.copy2(board_file.with_suffix(".kicad_pro"), tmp / "drc_check.kicad_pro")
                if board_file and board_file.with_suffix(".kicad_dru").exists():
                    shutil.copy2(board_file.with_suffix(".kicad_dru"), tmp / "drc_check.kicad_dru")
                drc_cmd = [str(KICAD_CLI), "pcb", "drc"]
                if refill_zones:
                    drc_cmd.append("--refill-zones")
                drc_cmd.extend(
                    ["--severity-all", "--format", "json", "--output", str(drc_json), str(tmp_pcb)]
                )
                subprocess.run(drc_cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                ddata = json.loads(drc_json.read_text(encoding="utf-8"))
                unconn = len(ddata.get("unconnected_items", []))
                errs = [v for v in ddata.get("violations", []) if v.get("severity") == "error"]
                by_type = dict(collections.Counter(v.get("type", "unknown") for v in errs))
                overlaps = _bio_audit_drills(board)
                drc_summary = {
                    "unconnected_count": unconn,
                    "error_count": len(errs),
                    "overlapping_drills": len(overlaps),
                    "by_type": by_type,
                    "clean_pass": unconn == 0 and len(errs) == 0 and len(overlaps) == 0,
                }

    elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 2)
    return {
        "elapsed_ms": elapsed_ms,
        "router_metrics": report["metrics"],
        "constraint_report": report.get("constraint_report"),
        "drc": drc_summary,
    }


class KiCadAltRouterPlugin(pcbnew.ActionPlugin):
    def defaults(self) -> None:
        self.name = "KiCad Alternative Router (Rust+Metal)"
        self.category = "Routing"
        self.description = (
            "Drop-in Freerouting replacement powered by Rust PathFinder, "
            "Apple Silicon Metal Compute, and optional MLX policy sidecar."
        )
        self.show_toolbar_button = True

    def Run(self) -> None:  # noqa: N802
        import wx  # type: ignore

        dlg = wx.Dialog(None, title="KiCad Alternative Router (Rust+Metal)", size=(460, 410))
        sizer = wx.BoxSizer(wx.VERTICAL)

        row_be = wx.BoxSizer(wx.HORIZONTAL)
        row_be.Add(wx.StaticText(dlg, label="Backend:"), 0, wx.ALL | wx.ALIGN_CENTER_VERTICAL, 6)
        cb_be = wx.Choice(dlg, choices=["auto", "cpu", "metal"])
        cb_be.SetSelection(0)
        row_be.Add(cb_be, 1, wx.ALL, 6)
        sizer.Add(row_be, 0, wx.EXPAND)

        row_pol = wx.BoxSizer(wx.HORIZONTAL)
        row_pol.Add(wx.StaticText(dlg, label="Policy:"), 0, wx.ALL | wx.ALIGN_CENTER_VERTICAL, 6)
        cb_pol = wx.Choice(dlg, choices=["heuristic", "sidecar"])
        cb_pol.SetSelection(0)
        row_pol.Add(cb_pol, 1, wx.ALL, 6)
        sizer.Add(row_pol, 0, wx.EXPAND)

        row_url = wx.BoxSizer(wx.HORIZONTAL)
        row_url.Add(wx.StaticText(dlg, label="Sidecar URL:"), 0, wx.ALL | wx.ALIGN_CENTER_VERTICAL, 6)
        txt_url = wx.TextCtrl(dlg, value="http://127.0.0.1:8787/policy")
        row_url.Add(txt_url, 1, wx.ALL, 6)
        sizer.Add(row_url, 0, wx.EXPAND)

        row_pf = wx.BoxSizer(wx.HORIZONTAL)
        row_pf.Add(wx.StaticText(dlg, label="Portfolio Arms (0=auto):"), 0, wx.ALL | wx.ALIGN_CENTER_VERTICAL, 6)
        sp_pf = wx.SpinCtrl(dlg, min=0, max=4, initial=0)
        row_pf.Add(sp_pf, 1, wx.ALL, 6)
        sizer.Add(row_pf, 0, wx.EXPAND)

        row_con = wx.BoxSizer(wx.HORIZONTAL)
        row_con.Add(wx.StaticText(dlg, label="Constraints JSON:"), 0, wx.ALL | wx.ALIGN_CENTER_VERTICAL, 6)
        txt_con = wx.TextCtrl(dlg, value="")
        row_con.Add(txt_con, 1, wx.ALL, 6)
        sizer.Add(row_con, 0, wx.EXPAND)

        chk_inc = wx.CheckBox(dlg, label="Incremental (keep ALL existing tracks/vias as fixed obstacles)")
        chk_inc.SetValue(False)
        chk_strip = wx.CheckBox(dlg, label="Strip all existing tracks/vias before routing (clean re-route)")
        chk_strip.SetValue(True)
        chk_keep_locked = wx.CheckBox(dlg, label="Keep locked tracks/vias as fixed obstacles")
        chk_keep_locked.SetValue(False)
        chk_refill = wx.CheckBox(dlg, label="Refill copper zones after import")
        chk_refill.SetValue(True)
        chk_drc = wx.CheckBox(dlg, label="Run KiCad CLI DRC check after routing")
        chk_drc.SetValue(True)
        sizer.Add(chk_inc, 0, wx.ALL, 6)
        sizer.Add(chk_strip, 0, wx.ALL, 6)
        sizer.Add(chk_keep_locked, 0, wx.ALL, 6)
        sizer.Add(chk_refill, 0, wx.ALL, 6)
        sizer.Add(chk_drc, 0, wx.ALL, 6)

        btns = dlg.CreateButtonSizer(wx.OK | wx.CANCEL)
        sizer.Add(btns, 0, wx.ALL | wx.ALIGN_RIGHT, 8)
        dlg.SetSizer(sizer)

        if dlg.ShowModal() != wx.ID_OK:
            dlg.Destroy()
            return

        opts = {
            "backend": cb_be.GetStringSelection(),
            "policy": cb_pol.GetStringSelection(),
            "sidecar_url": txt_url.GetValue().strip(),
            "portfolio": sp_pf.GetValue(),
            "constraints_path": txt_con.GetValue().strip() or None,
            "incremental": chk_inc.GetValue(),
            "strip_all": chk_strip.GetValue() and not chk_keep_locked.GetValue() and not chk_inc.GetValue(),
            "keep_locked": chk_keep_locked.GetValue() and not chk_inc.GetValue(),
            "refill_zones": chk_refill.GetValue(),
            "run_drc": chk_drc.GetValue(),
        }
        dlg.Destroy()

        board = pcbnew.GetBoard()
        try:
            res = route_pcbnew_board(board, opts)
            pcbnew.Refresh()
            m = res["router_metrics"]
            drc_line = ""
            if res["drc"] is not None:
                d = res["drc"]
                if "error" in d:
                    drc_line = f"\nKiCad DRC: UNAVAILABLE ({d['error']})"
                else:
                    drc_line = (
                        f"\nKiCad DRC: unconnected={d['unconnected_count']}, "
                        f"errors={d['error_count']}, ovlp_drills={d.get('overlapping_drills', 0)}, "
                        f"CleanPass={d['clean_pass']}"
                    )
            cr_line = ""
            cr = res.get("constraint_report")
            if cr and cr.get("active"):
                coupled_cnt = sum(1 for dp in cr.get("diff_pairs", []) if dp.get("coupled"))
                dp_tot = len(cr.get("diff_pairs", []))
                lm_ok = sum(1 for lg in cr.get("length_match_groups", []) if lg.get("met"))
                lm_tot = len(cr.get("length_match_groups", []))
                w_cnt = len(cr.get("warnings", []))
                cr_line = (
                    f"\nConstraints: stackup={cr.get('stackup_source')}, "
                    f"strict_foreign={cr.get('strict_plane_foreign_segs', 0)}, "
                    f"diff={coupled_cnt}/{dp_tot}, lm={lm_ok}/{lm_tot}, warnings={w_cnt}"
                )
            msg = (
                f"Routing finished in {res['elapsed_ms']:.1f} ms\n"
                f"Arm: {m['winning_arm']} ({m['portfolio_arms_run']} arms)\n"
                f"Tasks: {m['routed_tasks']}/{m['total_tasks']}\n"
                f"Vias: {m['total_vias']} | Wirelength: {m['total_wirelength_mm']} mm"
                f"{cr_line}{drc_line}"
            )
            wx.MessageBox(msg, "KiCad Alternative Router", wx.OK | wx.ICON_INFORMATION)
        except Exception as exc:  # noqa: BLE001
            wx.MessageBox(str(exc), "KiCad Alternative Router Error", wx.OK | wx.ICON_ERROR)


KiCadAltRouterPlugin().register()
