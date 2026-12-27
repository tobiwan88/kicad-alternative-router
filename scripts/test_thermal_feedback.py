import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import kicad_route_e2e as e2e
from kicad_route_e2e import _accept_feedback, _focus_from_drc


def thermals(count):
    return [dict(type="starved_thermal", description="Thermal (layer F.Cu; actual 1)",
                 items=[dict(uuid="zone"), dict(uuid=f"pad-{i}")]) for i in range(count)]


class ThermalFeedback(unittest.TestCase):
    def test_zone_label_and_bus_indices(self):
        item = dict(description="Zone 'rail [top]' [/A[1]] on F.Cu", pos=dict(x=1, y=2))
        entry = dict(items=[item])
        drc = dict(_unconnected_items=[entry])
        self.assertEqual(e2e._open_nets(drc), {"/A[1]": 1})
        self.assertEqual(_focus_from_drc(drc)[0]["net_name"], "/A[1]")
        for other in ("Pad 1 [/A[2]]", "Unknown"):
            entry["items"] = [item, dict(description=other)]
            self.assertFalse(e2e._open_nets(drc))

    def test_prefers_pad_to_zone_anchor(self):
        zone = dict(description="Zone [/GND] on F.Cu", pos=dict(x=100.5, y=109.5))
        pad = dict(description="PTH pad 4 [/GND] of J6", pos=dict(x=113.42, y=65.4))
        for items in ([zone, pad], [pad, zone], [zone]):
            windows = _focus_from_drc({"_violations": [dict(type="starved_thermal", items=items)]})
            self.assertEqual(len(windows), 1)
            w = windows[0]
            self.assertEqual(w["net_name"], "/GND")
            pos = pad["pos"] if pad in items else zone["pos"]
            self.assertEqual((w["x_mm"], w["y_mm"]), (pos["x"], pos["y"]))

    def test_thermal_retry_preserves_pad_zone_and_layer(self):
        def result(items):
            return dict(_violations=items, unconnected_count=0, overlapping_drills=0,
                        error_count=len(items), by_type={"starved_thermal": len(items)})

        initial = result(thermals(2))
        remaining = thermals(1)
        remaining[0]["items"].reverse()
        self.assertTrue(_accept_feedback(initial, result(remaining)))
        for key, value in [
            ("description", "Thermal (layer B.Cu; actual 1)"),
            ("description", "unknown"),
            ("items", [dict(uuid="zone"), dict(uuid="pad-2")]),
            ("items", [dict(uuid="other"), dict(uuid="pad-0")]),
            ("items", [dict(uuid="zone"), {}]),
        ]:
            with self.subTest(value=value):
                moved = thermals(1)
                moved[0][key] = value
                self.assertFalse(_accept_feedback(initial, result(moved)))

    def test_retry_must_improve_without_trading_failures(self):
        def result(opens, starved, drills=0, **other):
            types = dict(starved_thermal=starved, **other)
            return dict(_violations=thermals(starved), _unconnected_items=[dict(items=[dict(description="Pad [/A]")])] * opens,
                        unconnected_count=opens, overlapping_drills=drills,
                        error_count=sum(types.values()), by_type=types)

        initial = result(6, 5)
        for label in ("Pad [/B]", "Unlabelled", "Pad [/A[1]]"):
            moved = result(3, 1)
            moved["_unconnected_items"] = [dict(items=[dict(description=label)])] * 3
            self.assertFalse(_accept_feedback(initial, moved))
        for retry in (initial, result(9, 2), result(4, 6), result(4, 1, drills=1),
                      result(4, 1, clearance=1)):
            with self.subTest(retry=retry):
                self.assertFalse(_accept_feedback(initial, retry))
        self.assertFalse(_accept_feedback(result(6, 5, drills=1), result(7, 1)))
        self.assertFalse(_accept_feedback(result(6, 5, short=1), result(6, 1, clearance=1)))
        for retry in (result(6, 1), result(5, 5), result(0, 0)):
            with self.subTest(retry=retry):
                self.assertTrue(_accept_feedback(initial, retry))


class ThermalAccessRetry(unittest.TestCase):
    def exercise(self, errors, expected, missing=None):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            src, pcb, trace, dru, report = [
                root / name for name in ("in.kicad_pcb", "out.kicad_pcb", "trace", "out.kicad_dru", "report")
            ]
            src.write_text("source")
            argv = ["route", str(src), "-o", str(pcb), "--thermal-access-retry",
                    "--allow-drc-fail", "--report-json", str(report),
                    "--export-dru", str(dru), "--export-trace", str(trace)]
            commands = []

            def run(cmd, check):
                if cmd[0] == "router":
                    commands.append(cmd)
                    attempt = str(len(commands))
                    metrics = {"winning_arm": attempt}
                    Path(cmd[cmd.index("--report") + 1]).write_text(json.dumps({"metrics": metrics}))
                    for flag in ("-do", "--export-dru", "--export-trace"):
                        if attempt == "1" or flag != missing:
                            Path(cmd[cmd.index(flag) + 1]).write_text(attempt)
                elif cmd[4] == "import":
                    attempt = Path(cmd[6]).read_text()
                    Path(cmd[7]).write_text(attempt)
                    stats = dict(total_vias=int(attempt), total_wirelength_mm=1)
                    Path(cmd[9]).write_text(json.dumps(stats))
                    Path(cmd[11]).write_text("[]")
                else:
                    self.assertEqual(cmd[4], "prepare")

            def drc(path, *args, **kwargs):
                attempt = path.read_text()
                if attempt == "1" or missing != "--export-dru":
                    self.assertEqual(path.with_suffix(".kicad_dru").read_text(), attempt)
                n = errors[int(attempt) - 1]
                return dict(_violations=thermals(n), _unconnected_items=[dict(items=[dict(description="Pad [/A]")])],
                            unconnected_count=1, overlapping_drills=0, error_count=n,
                            starved_thermal_count=n, by_type={"starved_thermal": n}, clean_pass=False)

            times = [0, 1, 3, 10, 13, 30] if len(errors) == 2 else [0, 1, 3, 30]
            with patch("sys.argv", argv), patch.object(e2e, "find_router_bin", return_value="router"), \
                 patch.object(e2e.subprocess, "run", run), patch.object(e2e, "run_drc", drc), \
                 patch.object(e2e.time, "perf_counter", side_effect=times), patch("builtins.print"):
                self.assertEqual(e2e.main(), 0)
            result = json.loads(report.read_text())
            self.assertEqual(len(commands), len(errors))
            self.assertNotIn("--p6-access=off", commands[0])
            self.assertEqual(result["total_e2e_ms"], 30000)
            self.assertEqual(result["route_wall_ms"], 5000 if len(errors) == 2 else 2000)
            if len(errors) == 2:
                self.assertIn("--p6-access=off", commands[1])
                self.assertEqual(result["retry"]["accepted"], expected == 2)
                self.assertEqual(result["retry"]["route_wall_ms"], 3000)
            else:
                self.assertIsNone(result["retry"])
            for artifact in (pcb, trace, dru):
                self.assertEqual(artifact.read_text(), str(expected), artifact.name)
            self.assertEqual(result["router_metrics"]["winning_arm"], str(expected))
            self.assertEqual(result["stats"]["total_vias"], expected)
            self.assertEqual(result["drc"]["error_count"], errors[expected - 1])

    def test_selects_consistent_artifacts_and_counts_both_router_calls(self):
        for errors, expected in [([5, 1], 2), ([1, 5], 1), ([0], 1)]:
            with self.subTest(errors=errors):
                self.exercise(errors, expected)

    def test_missing_retry_export_preserves_original_attempt(self):
        for missing in ("--export-dru", "--export-trace"):
            with self.subTest(missing=missing):
                self.exercise([5, 1], 1, missing)

    def test_conflicting_options_rejected_before_routing(self):
        for flag in ("--no-drc", "--drc-feedback-pass", "--router-arg=--p6-off",
                     "--router-arg=--p6-access=ports"):
            argv = ["route", "input.kicad_pcb", "--thermal-access-retry", flag]
            with self.subTest(flag=flag), patch("sys.argv", argv), patch("sys.stderr"), \
                 self.assertRaises(SystemExit) as exc:
                e2e.main()
            self.assertEqual(exc.exception.code, 2)
