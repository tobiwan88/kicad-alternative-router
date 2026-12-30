import unittest

from check_controls import audit
from check_pair_pads import losses, verified_sites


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

    def test_swap_is_candidate_and_default_is_reference(self):
        self.doc["arms"] = {"default": [], "swap": ["--p6-layer-swap-2l"]}
        for row in self.doc["runs"]:
            if row["arm"] == "off":
                row["arm"] = "swap"
        for mode in ("swap", "swap-dsn"):
            self.doc["mode"] = mode
            self.assertEqual(audit(self.doc, self.manifest)["board"]["clean_speedup"], 0.5)
        self.doc["runs"][1]["result"]["eval"]["metrics"].update(clean_pass=False, unconnected_count=1)
        self.assertIn("unconnected_count", audit(self.doc, self.manifest)["board"]["regressions"])

    def test_pad_audit_detects_reassignment_despite_constant_open_count(self):
        old = {"N": {frozenset("ab"), frozenset("c")}}
        self.assertEqual(losses(old, {"N": {frozenset("abc")}}), [])
        self.assertEqual(losses(old, {"N": {frozenset("a"), frozenset("bc")}}), ["N"])
        self.assertEqual(losses(old, {"M": old["N"]}), ["M", "N"])

    def test_thermal_requires_single_matching_arm_and_isolated_options(self):
        self.doc.update(mode="thermal", policy_arm="fixed", arms={
            "default": ["--policy-arm=fixed"],
            "dogbone": ["--policy-arm=fixed", "--thermal-dogbone"]})
        for row in self.doc["runs"]:
            if row["arm"] == "off":
                row["arm"] = "dogbone"
            row["result"]["router_meta"] = dict(winning_arm="fixed", portfolio_arms_run=1)
        self.assertEqual(audit(self.doc, self.manifest)["board"]["clean_speedup"], 0.5)
        for variant in ("fixed", "minimum"):
            self.doc["mode"] = f"thermal-{variant}"
            with self.assertRaises(ValueError):
                audit(self.doc, self.manifest)
            self.doc["arms"]["dogbone"][1] = f"--thermal-dogbone={variant}"
            self.assertEqual(audit(self.doc, self.manifest)["board"]["clean_speedup"], 0.5)
        meta = self.doc["runs"][0]["result"]["router_meta"]
        for key, value in (("winning_arm", "other"), ("portfolio_arms_run", 2)):
            old = meta[key]
            meta[key] = value
            with self.assertRaises(ValueError):
                audit(self.doc, self.manifest)
            meta[key] = old
        self.doc["arms"]["dogbone"].append("--thermal-exit-cost=10")
        with self.assertRaises(ValueError):
            audit(self.doc, self.manifest)

    def test_unidentified_or_missing_thermal_sites_block(self):
        item = dict(type="starved_thermal", description="Thermal (layer F.Cu; actual 1)",
                    items=[dict(uuid="zone"), dict(uuid="pad")])
        report = dict(starved_thermal_count=1, _violations=[item])
        self.assertEqual(verified_sites(report, 1)[("F.Cu", "pad", "zone")], 1)
        with self.assertRaises(ValueError):
            verified_sites(report, 2)
        item["items"].pop()
        with self.assertRaises(ValueError):
            verified_sites(report, 1)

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
