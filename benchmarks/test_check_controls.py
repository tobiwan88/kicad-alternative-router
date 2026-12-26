import unittest

from check_controls import audit


class ControlAudit(unittest.TestCase):
    def setUp(self):
        self.manifest = dict(router_bin_sha256="hash", prepared_input_sha256={
            "board": {"unrouted.dsn": "a", "unrouted.kicad_pcb": "b"}})
        self.doc = dict(mode="defaults", repeats=3, arms={"default": [], "off": ["--p6-off"]}, runs=[])
        for i in range(3):
            for arm in self.doc["arms"]:
                metrics = dict(overlapping_drills=0, drc_errors_total=0, starved_thermal_errors=0,
                               unconnected_count=0, clean_pass=True)
                result = dict(status="ok", returncode=0, router_wall_s=1 if arm == "default" else 2,
                              eval=dict(metrics=metrics))
                self.doc["runs"].append(dict(board="board", iteration=i, arm=arm, result=result))

    def test_complete_pairs_only(self):
        self.assertEqual(audit(self.doc, self.manifest)["board"]["clean_speedup"], 2)
        self.doc["runs"].pop()
        with self.assertRaises(ValueError):
            audit(self.doc, self.manifest)
        self.doc["runs"].append(self.doc["runs"][0])
        with self.assertRaises(ValueError):
            audit(self.doc, self.manifest)

    def test_timeout_and_missing_counts_block(self):
        row = self.doc["runs"][0]["result"]
        row["status"] = "timeout"
        with self.assertRaises(ValueError):
            audit(self.doc, self.manifest)
        row["status"] = "ok"
        del row["eval"]["metrics"]["overlapping_drills"]
        with self.assertRaises(KeyError):
            audit(self.doc, self.manifest)

    def test_open_reduction_cannot_hide_thermal_regression(self):
        new, old = [row["result"]["eval"]["metrics"] for row in self.doc["runs"][:2]]
        new.update(clean_pass=False, drc_errors_total=5, starved_thermal_errors=5, unconnected_count=6)
        old.update(clean_pass=False, drc_errors_total=1, starved_thermal_errors=1, unconnected_count=7)
        summary = audit(self.doc, self.manifest)["board"]
        self.assertIn("starved_thermal_errors", summary["regressions"])
        self.assertIsNone(summary["clean_speedup"])

    def test_inconsistent_pass_and_wrong_flags_block(self):
        self.doc["runs"][0]["result"]["eval"]["metrics"]["overlapping_drills"] = 1
        with self.assertRaises(ValueError):
            audit(self.doc, self.manifest)
        self.doc["arms"]["off"] = []
        with self.assertRaisesRegex(ValueError, "arms"):
            audit(self.doc, self.manifest)
