import unittest
from pathlib import Path
from thermal_trace import match, validate_report


class ThermalTrace(unittest.TestCase):
    def test_coincident_pads_and_duplicate_zones(self):
        row = dict(reference="J", pad="1", net="GND", layer="F.Cu", priority=3,
                   x_nm=100, y_nm=100, minimum=2,
                   before=dict(available=3, isolated=False), after=dict(available=2, isolated=True))
        key = ("J", "1", "GND", "F.Cu", 3, 100, 100)
        result = match([row, dict(row, pad="2")], key)
        self.assertEqual((result["before"], result["after"]), ("no_predicted_fault", "isolated"))
        self.assertEqual(match([row, row], key)["match"], "ambiguous")
        self.assertEqual(match([dict(row, priority=2)], key)["match"], "missing")
        row["after"] = dict(available=1, isolated=False)
        self.assertEqual(match([row], key)["after"], "insufficient")

    def test_wrong_output_retry_and_missing_trace_are_rejected(self):
        path = Path("out.kicad_pcb")
        report = dict(output_pcb=str(path), router_metrics=dict(phase6=dict(thermal_trace=[{}])))
        for change in (dict(output_pcb="other"), dict(retry=dict(accepted=True)),
                       dict(router_metrics_scope="before_bridge"),
                       dict(router_metrics=dict(phase6=dict(thermal_trace=None)))):
            with self.assertRaises(ValueError):
                validate_report(path, dict(report, **change))
