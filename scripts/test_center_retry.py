import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import kicad_route_e2e as route


def findings(pads, opens=()):
    return dict(unconnected_count=len(opens), error_count=len(pads), overlapping_drills=0, geometric_drc_errors=0,
                by_type={"starved_thermal": len(pads)},
                _violations=[dict(type="starved_thermal", description="Thermal (layer F.Cu; actual 1)",
                                  items=[dict(uuid="zone"), dict(uuid=pad)]) for pad in pads],
                _unconnected_items=[dict(items=[dict(net_name=net)]) for net in opens])


class CenterRetry(unittest.TestCase):
    def test_requires_target_clearance_and_connected_edited_net(self):
        before = findings(["A", "B"], ["GND", "LX"])
        for after in (findings(["A"]), findings(["C"]), findings(["B"], ["GND"]),
                      findings([], ["SCL"])):
            self.assertFalse(route._accept_center(before, after, "A", "GND"))
        self.assertTrue(route._accept_center(before, findings(["B"], ["LX"]), "A", "GND"))

    def test_preexisting_geometry_or_overlap_blocks_local_acceptance(self):
        for key in ("geometric_drc_errors", "overlapping_drills"):
            before, after = findings(["A"]), findings([])
            before[key] = after[key] = 1
            self.assertFalse(route._accept_center(before, after, "A", "GND"))

    def test_candidate_stats_and_rules_follow_selection(self):
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "base.kicad_pcb"
            source.write_text("original")
            source.with_suffix(".kicad_pro").write_text("rules")

            def center(cmd, check):
                candidate = Path(cmd[-3])
                candidate.write_text("candidate")
                candidate.with_suffix(".kicad_pro").write_text("reset")
                Path(cmd[-1]).write_text(json.dumps(dict(uid="A", net="GND", stats={"total_segs": 7},
                                                         overlaps=[])))

            def verify(candidate, report, refill, overlaps):
                self.assertEqual(candidate.with_suffix(".kicad_pro").read_text(), "rules")
                self.assertTrue(refill)
                return after

            for after, accepted in [(findings([]), True), (findings(["A"]), False)]:
                with patch.object(route.subprocess, "run", center), patch.object(route, "run_drc", verify):
                    report, result = route._center_retry(source, "U5.10", findings(["A"]))
                self.assertEqual(report["accepted"], accepted)
                self.assertEqual(source.read_text(), "original")
                if accepted:
                    self.assertEqual(result[0].read_text(), "candidate")
                    self.assertEqual(result[1]["total_segs"], 7)
                    self.assertEqual(result[2], after)
                else:
                    self.assertIsNone(result)

    def test_incompatible_modes_fail_before_routing(self):
        for flag in ("--incremental", "--keep-locked", "--no-refill-zones", "--no-drc",
                     "--thermal-access-retry", "--drc-feedback-pass", "--constraints=c.json",
                     "--export-trace=t.json", "--auto-diff-pairs"):
            args = ["route", "input.kicad_pcb", "--thermal-center-retry=U5.10", flag]
            with self.subTest(flag=flag), patch("sys.argv", args), patch("sys.stderr"), self.assertRaises(SystemExit):
                route.main()
