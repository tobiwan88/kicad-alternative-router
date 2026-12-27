#!/usr/bin/env python3
"""Batch 6A-0 / T21: run isolation tests (temp dirs, fake router, no KiCad)."""

from __future__ import annotations

import hashlib
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

BENCH_DIR = Path(__file__).resolve().parent
ROOT = BENCH_DIR.parent
if str(BENCH_DIR) not in sys.path:
    sys.path.insert(0, str(BENCH_DIR))
if str(ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(ROOT / "scripts"))

import bench_runs  # noqa: E402
import run_external_benchmark as reb  # noqa: E402

E2E_SCRIPT = ROOT / "scripts" / "kicad_route_e2e.py"


def _sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _snapshot(directory: Path) -> dict[str, str]:
    return {
        str(p.relative_to(directory)): _sha(p)
        for p in sorted(directory.rglob("*"))
        if p.is_file()
    }


def _violations(vtype: str, desc: str, count: int, severity: str = "error"):
    return [
        {"type": vtype, "description": desc, "severity": severity}
        for _ in range(count)
    ]


class BenchRunsTest(unittest.TestCase):
    def setUp(self) -> None:
        self._td = tempfile.TemporaryDirectory()
        self.td = Path(self._td.name)
        self.runs_root = self.td / "runs"
        self.fake_bin = self.td / "fake-router"
        self.fake_bin.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
        self.fake_bin.chmod(0o755)

    def tearDown(self) -> None:
        self._td.cleanup()

    def _open(self, run_id="run1", router_args=(), resume=False, hashes=None, bin_path=None,
              require_router_bin=False, python_scripts_sha256=None):
        return bench_runs.open_run(
            run_id,
            bin_path if bin_path is not None else self.fake_bin,
            tuple(router_args),
            resume,
            runs_root=self.runs_root,
            input_hashes=hashes,
            require_router_bin=require_router_bin,
            python_scripts_sha256=python_scripts_sha256,
        )

    def test_existing_run_refused_without_resume(self):
        ctx = self._open()
        self.assertEqual(ctx.board_dir("b"), ctx.root / "boards" / "b")
        manifest = json.loads((ctx.root / "manifest.json").read_text())
        for key in ("run_id", "git_sha", "git_dirty", "router_bin",
                    "router_bin_sha256", "router_args", "prepared_input_sha256",
                    "python_scripts_sha256"):
            self.assertIn(key, manifest)
        with self.assertRaises(ValueError):
            self._open()

    def test_wave5_baseline_always_refused(self):
        for resume in (False, True):
            with self.subTest(resume=resume):
                with self.assertRaises(ValueError):
                    self._open(run_id="wave5_baseline", resume=resume)

    def test_path_traversal_run_ids_refused(self):
        for bad in ("../evil", "a/b", "", "a\\b", "..", "."):
            with self.subTest(run_id=bad):
                with self.assertRaises(ValueError):
                    self._open(run_id=bad)

    def test_timestamped_run_id_when_omitted(self):
        ctx = self._open(run_id=None)
        self.assertRegex(ctx.run_id, r"^\d{8}-\d{6}$")
        self.assertTrue((ctx.root / "manifest.json").exists())

    def test_mismatched_resume_refused_and_matching_succeeds(self):
        hashes = {"boardA": {"unrouted.kicad_pcb": "a" * 64, "unrouted.dsn": "b" * 64}}
        self._open(router_args=("--p6-roi-stamp",), hashes=hashes)

        with self.assertRaises(ValueError):  # different router_args
            self._open(router_args=(), resume=True, hashes=hashes)

        other_bin = self.td / "other-router"
        other_bin.write_text("#!/bin/sh\necho different\n", encoding="utf-8")
        other_bin.chmod(0o755)
        with self.assertRaises(ValueError):  # different binary hash
            self._open(router_args=("--p6-roi-stamp",), resume=True,
                       hashes=hashes, bin_path=other_bin)

        bad_hashes = {"boardA": {"unrouted.kicad_pcb": "c" * 64}}
        with self.assertRaises(ValueError):  # mismatched prepared hash
            self._open(router_args=("--p6-roi-stamp",), resume=True, hashes=bad_hashes)

        ctx = self._open(router_args=("--p6-roi-stamp",), resume=True, hashes=hashes)
        self.assertEqual(ctx.run_id, "run1")

    def test_require_router_bin_fails_closed(self):
        missing = self.td / "no-such-router"
        with self.assertRaises(ValueError):
            self._open(run_id="req1", bin_path=missing, require_router_bin=True)
        nonexec = self.td / "nonexec-router"
        nonexec.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
        nonexec.chmod(0o644)
        with self.assertRaises(ValueError):
            self._open(run_id="req2", bin_path=nonexec, require_router_bin=True)
        with self.assertRaises(ValueError):  # directory is not a regular file
            self._open(run_id="req3", bin_path=self.td, require_router_bin=True)
        # Compatibility: without the requirement a missing dummy bin is accepted.
        ctx = self._open(run_id="req4", bin_path=missing, require_router_bin=False)
        self.assertEqual(ctx.run_id, "req4")
        ctx2 = self._open(run_id="req5", require_router_bin=True)
        self.assertEqual(ctx2.router_bin, self.fake_bin.resolve())

    def test_find_router_bin_explicit_fails_closed(self):
        # Lazy: top-level import would let kicad_route_e2e's sys.path inserts
        # shadow scripts/kicad_board_io.py for test_board_meta in same process.
        import kicad_route_e2e as e2e

        self.assertEqual(e2e.find_router_bin(str(self.fake_bin)), self.fake_bin)
        with self.assertRaises(FileNotFoundError):
            e2e.find_router_bin(str(self.td / "missing-router"))
        nonexec = self.td / "nonexec2"
        nonexec.write_text("x", encoding="utf-8")
        nonexec.chmod(0o644)
        with self.assertRaises(FileNotFoundError):
            e2e.find_router_bin(str(nonexec))

    def test_resume_deleted_unrouted_file_fails(self):
        hashes = {"boardA": {"unrouted.kicad_pcb": "a" * 64, "unrouted.dsn": "b" * 64}}
        ctx = self._open(hashes=hashes)
        # Deleted file: current file set is a strict subset of the manifest set.
        partial = {"boardA": {"unrouted.kicad_pcb": "a" * 64}}
        with self.assertRaises(ValueError):
            self._open(resume=True, hashes=partial)
        with self.assertRaises(ValueError):  # record_prepared_inputs also exact
            bench_runs.record_prepared_inputs(ctx, partial)
        with self.assertRaises(ValueError):  # all files deleted
            bench_runs.record_prepared_inputs(ctx, {"boardA": {}})
        ctx2 = self._open(resume=True, hashes=hashes)
        self.assertEqual(ctx2.run_id, "run1")

    def test_wave5_refused_before_fetch_and_prepare(self):
        fetch = mock.MagicMock(side_effect=AssertionError("fetch must not run"))
        argv = ["run_external_benchmark.py", "--only", "olimex_esp32_poe_m2",
                "--run-id", "wave5_baseline", "--router-bin", str(self.fake_bin),
                "--skip-freerouting"]
        with mock.patch.object(reb, "fetch_and_prepare", fetch), \
             mock.patch.object(reb, "RUNS_ROOT", self.runs_root), \
             mock.patch.object(sys, "argv", argv):
            with self.assertRaises(ValueError):
                reb.main()
        fetch.assert_not_called()

    def test_invalid_router_bin_refused_before_fetch(self):
        fetch = mock.MagicMock(side_effect=AssertionError("fetch must not run"))
        argv = ["run_external_benchmark.py", "--only", "olimex_esp32_poe_m2",
                "--run-id", "badrun", "--router-bin", str(self.td / "missing"),
                "--skip-freerouting"]
        with mock.patch.object(reb, "fetch_and_prepare", fetch), \
             mock.patch.object(reb, "RUNS_ROOT", self.runs_root), \
             mock.patch.object(sys, "argv", argv):
            with self.assertRaises(ValueError):
                reb.main()
        fetch.assert_not_called()

    def test_multiset_consumption_duplicate_non_mask_errors(self):
        cand_path = self.td / "cand_drc.json"
        cand_path.write_text(json.dumps({"violations": _violations("clearance", "gap", 3)}),
                               encoding="utf-8")
        ev = {"metrics": {"unconnected_count": 0, "drc_errors_total": 3,
                          "geometric_drc_errors": 3, "overlapping_drills": 0}}
        orig_sigs = {("clearance", "gap")}
        orig_viols = _violations("clearance", "gap", 1)

        def fake_score(adj):
            return {"overall_score": 1.0, "grade": "X", "clean_pass": adj.get("clean_pass", False),
                    "pillars": {}}

        with mock.patch.object(reb.rda, "score_ee_metrics", fake_score):
            out = reb.compute_routing_only_eval(
                ev, {"clearance": 3}, orig_sigs, cand_path, orig_violations=orig_viols)
        self.assertEqual(out["excluded_preexisting_count"], 1)
        self.assertEqual(out["excluded_by_type"], {"clearance": 1})

    def test_resume_merges_non_overlapping_board_hashes(self):
        self._open(hashes={"boardA": {"unrouted.dsn": "a" * 64}})
        ctx = self._open(resume=True, hashes={"boardB": {"unrouted.dsn": "b" * 64}})
        manifest = json.loads((ctx.root / "manifest.json").read_text())
        self.assertEqual(set(manifest["prepared_input_sha256"]), {"boardA", "boardB"})

    def test_hash_unrouted_files_is_read_only(self):
        board = self.td / "corpus" / "boardA"
        board.mkdir(parents=True)
        (board / "unrouted.kicad_pcb").write_text("pcb", encoding="utf-8")
        (board / "unrouted.dsn").write_text("dsn", encoding="utf-8")
        (board / "orig.kicad_pcb").write_text("orig", encoding="utf-8")
        before = _snapshot(board)
        hashes = bench_runs.hash_unrouted_files(board)
        self.assertEqual(set(hashes), {"unrouted.kicad_pcb", "unrouted.dsn"})
        self.assertEqual(hashes["unrouted.dsn"], _sha(board / "unrouted.dsn"))
        self.assertEqual(_snapshot(board), before)

    def test_compute_new_error_instances_solder_mask_bridge(self):
        desc = "via under mask circle"
        orig = {"violations": []}
        cand = {"violations": _violations("solder_mask_bridge", desc, 81)}
        self.assertEqual(
            bench_runs.compute_new_error_instances_by_type(cand, orig),
            {"solder_mask_bridge": 81},
        )
        orig3 = {"violations": _violations("solder_mask_bridge", desc, 3)}
        cand5 = {"violations": _violations("solder_mask_bridge", desc, 5)
                 + _violations("solder_mask_bridge", desc, 4, severity="warning")}
        self.assertEqual(
            bench_runs.compute_new_error_instances_by_type(cand5, orig3),
            {"solder_mask_bridge": 2},
        )
        # Dict-of-lists and bare-list forms are handled too.
        self.assertEqual(
            bench_runs.compute_new_error_instances_by_type(
                {"errors": _violations("clearance", "x", 2)}, []
            ),
            {"clearance": 2},
        )
        # Severity filter is strict: only severity == "error" counts.
        no_sev = [{"type": "clearance", "description": "x"}]
        self.assertEqual(
            bench_runs.compute_new_error_instances_by_type({"violations": no_sev}, []), {}
        )

    def test_t35_repeat_interleaving_and_medians(self):
        # Interleaving: r0 a,b ; r1 a,b ; r2 a,b
        sched = bench_runs.interleaved_repeat_schedule(["a", "b"], 3)
        self.assertEqual(
            sched,
            [(0, "a"), (0, "b"), (1, "a"), (1, "b"), (2, "a"), (2, "b")],
        )
        self.assertEqual(bench_runs.repeat_schedule(["x"], 2), [(0, "x"), (1, "x")])
        with self.assertRaises(ValueError):
            bench_runs.interleaved_repeat_schedule(["a"], 0)
        # Odd N median/range exact
        odd = bench_runs.summarize_repeats([30, 10, 20])
        self.assertEqual(odd["median"], 20.0)
        self.assertEqual((odd["min"], odd["max"]), (10, 30))
        self.assertEqual(odd["range"], [10, 30])
        self.assertEqual(odd["values"], [30, 10, 20])
        # Even N median/range exact
        even = bench_runs.summarize_repeats([10.0, 20.0, 30.0, 40.0])
        self.assertEqual(even["median"], 25.0)
        self.assertEqual((even["min"], even["max"]), (10.0, 40.0))
        self.assertEqual(even["range"], [10.0, 40.0])
        self.assertEqual(bench_runs.median_metric([5, 1, 9]), 5.0)
        self.assertEqual(bench_runs.median_metric([1, 2, 3, 4]), 2.5)
        # Dict-of-rows form used by repeat summaries
        rows = [{"opens": 3, "drc": 1.5}, {"opens": 1, "drc": 2.5}, {"opens": 2, "drc": 9.0}]
        summ = bench_runs.summarize_metric_repeats(rows)
        self.assertEqual(summ["opens"]["median"], 2.0)
        self.assertEqual(summ["opens"]["range"], [1, 3])
        self.assertEqual(summ["drc"]["median"], 2.5)
        # External runner summary: per-board + aggregate totals, even N
        def entry(opens, drc):
            return {"metal_pcb_v4": {"status": "ok", "router_wall_s": float(opens),
                                      "eval": {"metrics": {"unconnected_count": opens,
                                                           "drc_errors_total": drc, "total_vias": opens}},
                                      "router_meta": {"open_components_final": opens}}}
        rb = {0: {"b1": entry(10, 1), "b2": entry(100, 2)},
              1: {"b1": entry(20, 3), "b2": entry(200, 4)},
              2: {"b1": entry(30, 5), "b2": entry(300, 6)},
              3: {"b1": entry(40, 7), "b2": entry(400, 8)}}
        rs = reb.build_repeat_summary(rb, 4)
        self.assertEqual(rs["boards"]["b1"]["unconnected_count"]["median"], 25.0)
        self.assertEqual(rs["boards"]["b1"]["unconnected_count"]["range"], [10, 40])
        self.assertEqual(rs["boards"]["b2"]["unconnected_count"]["median"], 250.0)
        # aggregate totals per repeat: 110,220,330,440 -> median 275, range [110,440]
        self.assertEqual(rs["aggregate"]["unconnected_count"]["median"], 275.0)
        self.assertEqual(rs["aggregate"]["unconnected_count"]["range"], [110, 440])
        self.assertIn("boards_by_repeat", rs)
        rb[1]["b2"] = {"metal_pcb_v4": {"status": "timeout", "router_wall_s": 300}}
        del rb[2]["b2"]
        partial = reb.build_repeat_summary(rb, 4)
        for key in ("router_wall_s", "unconnected_count"):
            self.assertEqual(partial["aggregate"][key]["values"], [110, 440])

    def test_repeat_cli_runs_interleaved_repeats(self):
        spec = next(s for s in reb.BOARD_SPECS if s["name"] == "olimex_esp32_poe_m2")
        corpus_board = self.td / "external_corpus" / spec["name"]
        corpus_board.mkdir(parents=True)
        (corpus_board / "orig.kicad_pcb").write_text("orig", encoding="utf-8")
        (corpus_board / "unrouted.kicad_pcb").write_text("unrouted pcb", encoding="utf-8")
        (corpus_board / "unrouted.dsn").write_text("unrouted dsn", encoding="utf-8")
        (corpus_board / "unrouted.kicad_pro").write_text("{}", encoding="utf-8")
        runs_root = self.td / "runs_repeat"
        summary = {"layers": 4, "width_mm": 10.0, "height_mm": 10.0, "pads": 10,
                   "routable_nets": 3, "airwires": 2, "zones": 0, "segs": 1,
                   "vias": 0, "wirelength_mm": 1.0}

        def fake_fetch(spec_arg, reuse_prepared=False):
            return {"spec": spec_arg, "bdir": corpus_board,
                    "orig_pcb": corpus_board / "orig.kicad_pcb",
                    "orig_pro": corpus_board / "unrouted.kicad_pro", "orig_dru": None,
                    "unrouted_pcb": corpus_board / "unrouted.kicad_pcb",
                    "unrouted_pro": corpus_board / "unrouted.kicad_pro", "unrouted_dru": None,
                    "unrouted_dsn": corpus_board / "unrouted.dsn",
                    "dsn_export_s": 0.0, "summary": dict(summary)}

        def fake_drc(pcb_path, out_json):
            Path(out_json).parent.mkdir(parents=True, exist_ok=True)
            Path(out_json).write_text("{}", encoding="utf-8")
            return {"unconnected": 0, "errors_total": 0, "errors_by_type": {},
                    "_sigs": set(), "_violations": []}

        def fake_eval(pcb_path, label=None, **_kw):
            pillars = {p: 0 for p in reb.rda.PILLAR_WEIGHTS}
            return {"metrics": {"unconnected_count": 1, "drc_errors_total": 6,
                                "geometric_drc_errors": 6, "starved_thermal_errors": 0,
                                "overlapping_drills": 0, "via_in_small_smd_pad_count": 0,
                                "acute_angle_count": 0, "inner_plane_foreign_pct": 0.0,
                                "parallel_3w_violation_mm": 0.0, "wall_clock_s": 0.1,
                                "e2e_wall_clock_s": 0.1, "total_vias": 7,
                                "drc_errors_by_type": {}},
                    "scoring": {"overall_score": 50.0, "clean_pass": False,
                                "grade": "C", "pillars": pillars}}

        def fake_score(_adj):
            return {"overall_score": 1.0, "grade": "X", "clean_pass": False,
                    "pillars": {p: 0 for p in reb.rda.PILLAR_WEIGHTS}}

        captured: list[list[str]] = []

        def fake_run(cmd, timeout):
            captured.append(list(cmd))
            out_pcb = Path(cmd[cmd.index("-o") + 1])
            rep = Path(cmd[cmd.index("--report-json") + 1])
            out_pcb.parent.mkdir(parents=True, exist_ok=True)
            out_pcb.write_text("routed", encoding="utf-8")
            rep.write_text(json.dumps({"route_wall_ms": 125.0, "router_metrics": {
                "total_ms": 100.0, "total_tasks": 3, "unrouted_tasks": 1,
                "open_components_final": 4}, "drc": {}}), encoding="utf-8")
            return (0, False, "")

        argv = ["run_external_benchmark.py", "--only", spec["name"], "--repeat", "2",
                "--run-id", "repeatrun", "--router-bin", str(self.fake_bin),
                "--skip-freerouting", "--reuse-prepared"]
        with mock.patch.object(reb, "RUNS_ROOT", runs_root), \
             mock.patch.object(reb, "fetch_and_prepare", fake_fetch), \
             mock.patch.object(reb, "run_kicad_drc_types", fake_drc), \
             mock.patch.object(reb, "_run_with_pgroup_timeout", fake_run), \
             mock.patch.object(reb.rda, "evaluate_board", fake_eval), \
             mock.patch.object(reb.rda, "score_ee_metrics", fake_score), \
             mock.patch.object(reb.rda, "decide_comparison", lambda *a, **k: {}), \
             mock.patch.object(sys, "argv", argv):
            self.assertEqual(reb.main(), 0)
            result_path = runs_root / "repeatrun" / "result.json"
            partial = json.loads(result_path.read_text())
            partial["repeat_summary"]["boards_by_repeat"]["1"].clear()
            result_path.write_text(json.dumps(partial))
            argv.append("--resume")
            self.assertEqual(reb.main(), 0)
        self.assertEqual(len(captured), 3)
        self.assertEqual(captured[1], captured[2])
        outs = [c[c.index("-o") + 1] for c in captured]
        self.assertIn("repeat_0", outs[0])
        self.assertIn("repeat_1", outs[1])
        run_root = runs_root / "repeatrun"
        result = json.loads((run_root / "result.json").read_text())
        self.assertEqual(result["repeat"], 2)
        summ = result["repeat_summary"]["boards"][spec["name"]]["unconnected_count"]
        self.assertEqual(summ["median"], 1.0)
        self.assertEqual(summ["range"], [1, 1])
        self.assertEqual(set(result["repeat_summary"]["boards_by_repeat"]), {"0", "1"})
        # --repeat 0 refused before any fetch
        bad_argv = [argv[0], "--only", spec["name"], "--repeat", "0",
                    "--run-id", "badrepeat", "--router-bin", str(self.fake_bin),
                    "--skip-freerouting"]
        with mock.patch.object(sys, "argv", bad_argv):
            with self.assertRaises(SystemExit):
                reb.main()

    def test_e2e_help_exposes_router_arg_and_parses_repeated(self):
        proc = subprocess.run(
            [sys.executable, str(E2E_SCRIPT), "--help"],
            capture_output=True, text=True, timeout=60,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("--router-arg", proc.stdout)

        proc = subprocess.run(
            [sys.executable, str(E2E_SCRIPT), str(self.td / "missing.kicad_pcb"),
             "--router-arg=--p6-roi-stamp", "--router-arg=--p6-access=assigned"],
            capture_output=True, text=True, timeout=60,
        )
        # Parse succeeded (repeatable flag accepted); failure is the missing input.
        self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
        self.assertIn("not found", proc.stderr.lower())

    def test_python_scripts_sha256_blocks_resume_on_mismatch(self):
        py_hashes = bench_runs.compute_python_scripts_sha256()
        self.assertEqual(set(py_hashes), {"kicad_route_e2e.py", "kicad_board_io.py"})
        self.assertEqual(py_hashes["kicad_board_io.py"], _sha(ROOT / "scripts" / "kicad_board_io.py"))
        self.assertEqual(py_hashes["kicad_route_e2e.py"], _sha(ROOT / "scripts" / "kicad_route_e2e.py"))
        ctx = self._open(python_scripts_sha256=py_hashes)
        manifest = json.loads((ctx.root / "manifest.json").read_text())
        self.assertEqual(manifest["python_scripts_sha256"], py_hashes)
        for name in sorted(py_hashes):
            bad = dict(py_hashes)
            bad[name] = "0" * 64
            with self.subTest(changed=name):
                with self.assertRaises(ValueError):
                    self._open(resume=True, python_scripts_sha256=bad)
        ctx2 = self._open(resume=True, python_scripts_sha256=dict(py_hashes))
        self.assertEqual(ctx2.run_id, "run1")

    def test_decoy_installed_board_io_ignored(self):
        fake_home = self.td / "fake_home"
        decoy_dir = fake_home / ".local" / "lib" / "kicad-router"
        decoy_dir.mkdir(parents=True)
        (decoy_dir / "kicad_board_io.py").write_text(
            "raise RuntimeError('DECOY board_io loaded')\n", encoding="utf-8"
        )
        env = dict(os.environ)
        env["HOME"] = str(fake_home)
        env.pop("PYTHONPATH", None)
        help_proc = subprocess.run(
            [sys.executable, str(E2E_SCRIPT), "--help"],
            capture_output=True, text=True, timeout=60, env=env, cwd=str(self.td),
        )
        self.assertEqual(help_proc.returncode, 0, help_proc.stdout + help_proc.stderr)
        code = (
            "import importlib.util, sys\n"
            "spec = importlib.util.spec_from_file_location('e2e_under_test', sys.argv[1])\n"
            "mod = importlib.util.module_from_spec(spec)\n"
            "spec.loader.exec_module(mod)\n"
            "print(mod.resolve_board_io_path())\n"
        )
        proc = subprocess.run(
            [sys.executable, "-c", code, str(E2E_SCRIPT)],
            capture_output=True, text=True, timeout=60, env=env, cwd=str(self.td),
        )
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        loaded = proc.stdout.strip()
        self.assertEqual(loaded, str((ROOT / "scripts" / "kicad_board_io.py").resolve()))
        self.assertNotEqual(loaded, str(decoy_dir / "kicad_board_io.py"))

    def test_stale_prepared_input_cannot_be_substituted(self):
        argv = ["run_external_benchmark.py", "--only", "olimex_esp32_poe_m2",
                "--run-id", "stale", "--router-bin", str(self.fake_bin), "--reuse-prepared"]
        with mock.patch.object(reb, "RUNS_ROOT", self.td / "runs"), \
             mock.patch.object(reb, "fetch_and_prepare", side_effect=reb.PreparedInputError("stale")), \
             mock.patch.object(sys, "argv", argv):
            with self.assertRaisesRegex(reb.PreparedInputError, "stale"):
                reb.main()

    def test_mock_cli_run_leaves_corpus_untouched(self):
        spec = next(s for s in reb.BOARD_SPECS if s["name"] == "olimex_esp32_poe_m2")
        corpus_board = self.td / "external_corpus" / spec["name"]
        corpus_board.mkdir(parents=True)
        (corpus_board / "orig.kicad_pcb").write_text("orig", encoding="utf-8")
        (corpus_board / "unrouted.kicad_pcb").write_text("unrouted pcb", encoding="utf-8")
        (corpus_board / "unrouted.dsn").write_text("unrouted dsn", encoding="utf-8")
        (corpus_board / "unrouted.kicad_pro").write_text("{}", encoding="utf-8")
        before = _snapshot(corpus_board)
        runs_root = self.td / "runs"

        summary = {"layers": 4, "width_mm": 10.0, "height_mm": 10.0, "pads": 10,
                   "routable_nets": 3, "airwires": 2, "zones": 0, "segs": 1,
                   "vias": 0, "wirelength_mm": 1.0}

        def fake_fetch(spec_arg, reuse_prepared=False):
            return {"spec": spec_arg, "bdir": corpus_board,
                    "orig_pcb": corpus_board / "orig.kicad_pcb",
                    "orig_pro": corpus_board / "unrouted.kicad_pro",
                    "orig_dru": None,
                    "unrouted_pcb": corpus_board / "unrouted.kicad_pcb",
                    "unrouted_pro": corpus_board / "unrouted.kicad_pro",
                    "unrouted_dru": None,
                    "unrouted_dsn": corpus_board / "unrouted.dsn",
                    "dsn_export_s": 0.0, "summary": dict(summary)}

        def fake_drc(pcb_path, out_json):
            out_json = Path(out_json)
            out_json.parent.mkdir(parents=True, exist_ok=True)
            out_json.write_text("{}", encoding="utf-8")
            if "out_metal" in str(pcb_path):
                errs = (_violations("solder_mask_bridge", "mask", 5)
                        + _violations("clearance", "gap", 1)
                        + _violations("solder_mask_bridge", "mask", 2, "warning"))
            else:
                errs = _violations("solder_mask_bridge", "mask", 3)
            errors = [v for v in errs if v.get("severity") != "warning"]
            by_type: dict[str, int] = {}
            for v in errors:
                by_type[v["type"]] = by_type.get(v["type"], 0) + 1
            return {"unconnected": 0, "errors_total": len(errors),
                    "errors_by_type": by_type,
                    "_sigs": {(v["type"], v["description"]) for v in errors},
                    "_violations": errors}

        def fake_eval(pcb_path, label=None, **_kw):
            pillars = {p: 0 for p in reb.rda.PILLAR_WEIGHTS}
            return {
                "metrics": {"unconnected_count": 1, "drc_errors_total": 6,
                            "geometric_drc_errors": 6, "starved_thermal_errors": 0,
                            "overlapping_drills": 0, "via_in_small_smd_pad_count": 0,
                            "acute_angle_count": 0, "inner_plane_foreign_pct": 0.0,
                            "parallel_3w_violation_mm": 0.0, "wall_clock_s": 0.1,
                            "e2e_wall_clock_s": 0.1, "total_vias": 7,
                            "drc_errors_by_type": {}},
                "scoring": {"overall_score": 50.0, "clean_pass": False,
                            "grade": "C", "pillars": pillars},
            }

        def fake_score(_adj):
            return {"overall_score": 1.0, "grade": "X", "clean_pass": False,
                    "pillars": {p: 0 for p in reb.rda.PILLAR_WEIGHTS}}

        captured: list[list[str]] = []

        def fake_run(cmd, timeout):
            captured.append(list(cmd))
            out_pcb = Path(cmd[cmd.index("-o") + 1])
            rep = Path(cmd[cmd.index("--report-json") + 1])
            out_pcb.parent.mkdir(parents=True, exist_ok=True)
            out_pcb.write_text("routed", encoding="utf-8")
            rep.write_text(json.dumps({"route_wall_ms": 125.0, "router_metrics": {
                "total_ms": 100.0, "total_tasks": 3, "unrouted_tasks": 1,
                "window_opt_unique_blocking_vias": 3,
                "window_opt_shove_diagnostics": {"multiple_vias": 1},
                "window_opt_rejects": {"no_path": 2}, "window_opt_attempted": 3,
                "open_components_final": 4, "phase6": {"access_pads": 9},
            }, "drc": {}, "board_io_path": "/repo/scripts/kicad_board_io.py"}), encoding="utf-8")
            return (0, False, "")

        argv = ["run_external_benchmark.py", "--only", spec["name"],
                "--run-id", "mockrun1", "--router-bin", str(self.fake_bin),
                "--router-arg=--p6-roi-stamp", "--skip-freerouting", "--reuse-prepared"]
        with mock.patch.object(reb, "RUNS_ROOT", runs_root), \
             mock.patch.object(reb, "fetch_and_prepare", fake_fetch), \
             mock.patch.object(reb, "run_kicad_drc_types", fake_drc), \
             mock.patch.object(reb, "_run_with_pgroup_timeout", fake_run), \
             mock.patch.object(reb.rda, "evaluate_board", fake_eval), \
             mock.patch.object(reb.rda, "score_ee_metrics", fake_score), \
             mock.patch.object(reb.rda, "decide_comparison", lambda *a, **k: {}), \
             mock.patch.object(sys, "argv", argv):
            self.assertEqual(reb.main(), 0)

        self.assertEqual(_snapshot(corpus_board), before)
        run_root = runs_root / "mockrun1"
        board_out = run_root / "boards" / spec["name"]
        for name in ("out_metal_v4.kicad_pcb", "metal_v4_report.json",
                     "metal_drc_types.json", "orig_drc_types.json"):
            self.assertTrue((board_out / name).exists(), name)
        self.assertTrue((run_root / "manifest.json").exists())
        result = json.loads((run_root / "result.json").read_text())
        metal = result["boards"][spec["name"]]["metal_pcb_v4"]
        self.assertEqual(metal["router_wall_s"], 0.125)
        self.assertEqual(metal["drc_vs_orig"]["new_error_instances_by_type"],
                         {"clearance": 1, "solder_mask_bridge": 2})
        self.assertEqual(metal["drc_vs_orig"]["new_error_instances_total"], 3)
        self.assertEqual(metal["router_meta"]["phase6"], {"access_pads": 9})
        self.assertEqual(metal["router_meta"]["window_opt_attempted"], 3)
        self.assertEqual(metal["router_meta"]["window_opt_rejects"], {"no_path": 2})
        self.assertEqual(metal["router_meta"]["window_opt_unique_blocking_vias"], 3)
        self.assertEqual(metal["router_meta"]["window_opt_shove_diagnostics"], {"multiple_vias": 1})
        self.assertEqual(metal["router_meta"]["open_components_final"], 4)
        self.assertEqual(metal["router_meta"]["board_io_path"], "/repo/scripts/kicad_board_io.py")

        self.assertEqual(len(captured), 1)
        cmd = captured[0]
        self.assertTrue(cmd[0].endswith("kicad_route_e2e.py"), cmd)
        self.assertEqual(cmd[cmd.index("--router-bin") + 1], str(self.fake_bin))
        self.assertIn("--router-arg=--p6-roi-stamp", cmd)
        self.assertNotIn(str(self.fake_bin.parent / "kicad-route-pcb"), cmd)


if __name__ == "__main__":
    unittest.main()
