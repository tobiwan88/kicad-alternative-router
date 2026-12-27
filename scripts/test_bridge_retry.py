import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import kicad_route_e2e as route


def report(*opens):
    return dict(unconnected_count=len(opens), error_count=0, overlapping_drills=0,
                by_type={}, _unconnected_items=[dict(items=[dict(net_name=n)]) for n in opens])


class BridgeRetry(unittest.TestCase):
    data = dict(net="GND", signal_net="DQ2", checked_nets=224, target_joined=True)

    def test_requires_target_improvement_and_no_new_failures(self):
        before = report("GND", "GND", "A")
        after = report("GND", "A")
        self.assertTrue(route._accept_bridge(before, after, self.data))
        for bad in (report("GND", "GND"), report("GND", "DQ2"), report("GND", "B"),
                    dict(after, overlapping_drills=1), dict(after, error_count=1)):
            self.assertFalse(route._accept_bridge(before, bad, self.data))
        self.assertFalse(route._accept_bridge(before, after, dict(self.data, target_joined=False)))

    def test_failed_geometry_does_not_publish_candidate(self):
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "base.kicad_pcb"
            source.write_text("original")

            def reject(cmd, check):
                self.assertEqual(cmd[-3:-1], ["J1.184", "J1.185"])
                Path(cmd[-4]).write_text("rejected")
                Path(cmd[-1]).write_text(json.dumps(dict(reason="Unsupported trace")))

            with patch.object(route.subprocess, "run", reject), patch.object(route, "run_drc") as drc:
                retry, result = route._local_retry(source, "J1.184", report("GND"), "J1.185")
            drc.assert_not_called()
            self.assertIsNone(result)
            self.assertFalse(retry["accepted"])
            self.assertEqual(source.read_text(), "original")

    def test_incompatible_inputs(self):
        for args in (["J1.1", "J1.2", "--router-arg=--export-trace=x"],
                     ["J1.1", "J1.2", "--router-arg=--export-trace"], ["J1.1", "J1.1"], ["J1", "J1.2"], ["J1.1", "J1.2", "--incremental"],
                     ["J1.1", "J1.2", "--no-drc"], ["J1.1", "J1.2", "--thermal-center-retry=X.1"]):
            with patch("sys.argv", ["route", "board", "--bridge-retry", *args]), patch("sys.stderr"), \
                    self.assertRaises(SystemExit):
                route.main()
