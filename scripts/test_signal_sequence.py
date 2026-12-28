import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import kicad_route_e2e as route


class SignalSequence(unittest.TestCase):
    def test_keeps_last_accepted_board_after_rejection(self):
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "base.kicad_pcb"
            source.write_text("original")
            steps = [("A", "B", "0"), ("C", "D", "75")]
            sources = []

            def run(cmd, check):
                sources.append(Path(cmd[2]).read_text())
                candidate = Path(cmd[4])
                candidate.write_text(cmd[6])
                record = dict(accepted=cmd[6] == "A", stats=dict(total_vias=3, total_segs=5, total_wirelength_mm=1),
                              attempts=[{}, dict(unconnected_count=1, error_count=0, overlapping_drills=0, clean_pass=False)], route_wall_ms=1)
                Path(cmd[5]).write_text(json.dumps(record))

            with patch.object(route.subprocess, "run", run):
                records, selected, stats, drc = route._signal_sequence(
                    source, "router", steps, {}, {"unconnected_count": 2})
            self.assertEqual(sources, ["original", "A"])
            self.assertEqual(selected.read_text(), "A")
            self.assertEqual(source.read_text(), "original")
            self.assertEqual(stats["total_vias"], 3)
            self.assertEqual(drc["unconnected_count"], 1)
            self.assertEqual([r["accepted"] for r in records], [True, False])

    def test_no_candidate_on_worker_failure(self):
        with patch.object(route.subprocess, "run", side_effect=OSError("unavailable")):
            source = Path("base.kicad_pcb")
            records, selected, _, _ = route._signal_sequence(
                source, "router", [("A", "B", "0")], {}, {"unconnected_count": 1})
            self.assertEqual(selected, source)
            self.assertFalse(records[0]["accepted"])

    def test_malformed_report_keeps_source(self):
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "base.kicad_pcb"
            source.with_suffix(".kicad_pro").write_text("rules")

            def run(cmd, check):
                candidate = Path(cmd[4])
                candidate.write_text("changed")
                candidate.with_suffix(".kicad_pro").write_text(rules)
                Path(cmd[5]).write_text(json.dumps(payload))

            for rules, payload in [("changed", {"accepted": True}), ("rules", None),
                                   ("rules", dict(accepted=True, stats={}, attempts=[]))]:
                with patch.object(route.subprocess, "run", run):
                    records, selected, _, _ = route._signal_sequence(
                        source, "router", [("A", "B", "0")], {}, {"unconnected_count": 1})
                self.assertEqual(selected, source)
                self.assertFalse(records[0]["accepted"])

    def test_invalid_args(self):
        for args in (["A", "A", "75"], ["A", "B", "invalid"], ["A", "B", "0", "--incremental"],
                     ["A", "B", "0", "--no-drc"], ["A", "B", "0", "--no-refill-zones"],
                     ["A", "B", "0", "--router-arg=--export-trace=out"]):
            with patch("sys.argv", ["route", "input", "--signal-retry", *args]), \
                    patch("sys.stderr"), self.assertRaises(SystemExit):
                route.main()
