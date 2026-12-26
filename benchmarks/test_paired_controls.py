import json
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import paired_controls as controls
import run_external_benchmark as bench


class PairedControls(unittest.TestCase):
    def test_order_reverses_for_next_board_and_repeat(self):
        rows = list(controls.schedule(["A", "B"], ["on", "off"], 2))
        self.assertEqual([arm for _, _, arm in rows],
                         ["on", "off", "off", "on", "off", "on", "on", "off"])

    def test_failed_process_cannot_publish_partial_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            entry = dict(bdir=root, unrouted_pcb=root / "input.kicad_pcb",
                         unrouted_dsn=root / "input.dsn", dsn_export_s=0.0)

            def fail(cmd, timeout):
                self.assertEqual(timeout, 12)
                output = cmd[cmd.index("-do" if "-do" in cmd else "-o") + 1]
                Path(output).write_text("partial")
                return 1, False, "error"

            with patch.object(bench, "_run_with_pgroup_timeout", fail):
                fr = bench.run_freerouting(entry, 10, 12)
                rust = bench.run_metal_v4(entry, None, 12, "router")
                self.assertEqual(fr["status"], "failed_process")
                self.assertEqual(rust["status"], "failed_process")

    def test_missing_process_time_is_not_internal_time(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            entry = dict(bdir=root, unrouted_pcb=root / "input.kicad_pcb")

            def run(cmd, timeout):
                Path(cmd[cmd.index("-o") + 1]).write_text("board")
                Path(cmd[cmd.index("--report-json") + 1]).write_text(
                    json.dumps({"router_metrics": {"total_ms": 100}}))
                return 0, False, ""

            with patch.object(bench, "_run_with_pgroup_timeout", run):
                result = bench.run_metal_v4(entry, 42, 12, "router")
                self.assertEqual(result["status"], "invalid_router_time")

    def test_stale_drc_report_cannot_survive_failed_check(self):
        with tempfile.TemporaryDirectory() as tmp:
            report = Path(tmp) / "drc.json"
            report.write_text("{}")
            with patch.object(subprocess, "run", side_effect=subprocess.CalledProcessError(1, "drc")):
                with self.assertRaises(subprocess.CalledProcessError):
                    bench.run_kicad_drc_types(Path("input"), report)
            self.assertFalse(report.exists())

    def test_e2e_needs_its_own_reference(self):
        def fake_run(cmd, **kwargs):
            if "-c" in cmd:
                data = {"power_avg_width_mm": 0, "signal_avg_width_mm": 1, "overlapping_drills": 0}
            else:
                data = {"violations": [], "unconnected_items": []}
            Path(cmd[-1] if "-c" in cmd else cmd[-2]).write_text(json.dumps(data))

        with tempfile.TemporaryDirectory() as tmp, patch.object(subprocess, "run", fake_run):
            board = Path(tmp) / "input.kicad_pcb"
            board.touch()
            times = dict(wall_clock_s=2, freerouting_wall_s=10, e2e_wall_clock_s=4)
            metrics = bench.rda.extract_board_metrics(board, **times)
            self.assertEqual(metrics["speedup_vs_freerouting"], 5)
            self.assertIsNone(metrics["e2e_speedup_vs_freerouting"])
            metrics = bench.rda.extract_board_metrics(board, **times, freerouting_e2e_s=12)
            self.assertEqual(metrics["e2e_speedup_vs_freerouting"], 3)
