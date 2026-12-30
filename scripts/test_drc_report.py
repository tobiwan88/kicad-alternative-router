import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import kicad_route_e2e as route


class DrcReport(unittest.TestCase):
    def read_report(self, data):
        with tempfile.TemporaryDirectory() as tmp, patch.object(route.subprocess, "run"):
            path = Path(tmp) / "drc.json"
            path.write_text(json.dumps(data))
            return route.run_drc(Path("test.kicad_pcb"), path, True, [])

    def test_incomplete_report_is_not_clean(self):
        for data in ({}, {"violations": []}, {"unconnected_items": []},
                     {"violations": {}, "unconnected_items": []},
                     {"violations": [{"severity": "erro", "type": "short"}], "unconnected_items": []},
                     {"violations": [{}], "unconnected_items": []},
                     {"violations": [], "unconnected_items": {}}):
            with self.subTest(data=data), self.assertRaises(ValueError):
                self.read_report(data)

    def test_complete_zero_report_is_clean(self):
        self.assertTrue(self.read_report({"violations": [], "unconnected_items": []})["clean_pass"])

    def test_initial_search_preserves_experiment_flags_without_sidecar_url(self):
        from argparse import Namespace
        args = Namespace(backend="auto", policy="heuristic", portfolio=0, threads=0,
                         max_iter=8, no_window_opt=False, router_arg=[
                             "--p6-window-merge-chains", "--policy-arm", "fixed",
                             "--thermal-dogbone=fixed", "--sidecar-url=https://private"])
        info = route.initial_search_settings(args)
        self.assertEqual(info["max_iter"], 8)
        self.assertEqual(info["search_flags"], ["--p6-window-merge-chains",
                                                "--policy-arm=fixed", "--thermal-dogbone=fixed"])
        self.assertEqual(info["unrecorded_router_tokens"], 1)
        self.assertNotIn("private", json.dumps(info))
