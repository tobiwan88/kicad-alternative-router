import unittest

from audit_trial import validate


class TrialReplay(unittest.TestCase):
    def setUp(self):
        self.trace = dict(ax_nm=0, ay_nm=0, bx_nm=3000000, by_nm=0, width_nm=200000, layer="F.Cu")
        self.via = dict(x_nm=3000000, y_nm=0, diameter_nm=700000, drill_nm=300000,
                        top_layer=0, bottom_layer=1)
        self.trial = dict(net="/signal", segments=[self.trace], vias=[self.via])
        self.layers = {"F.Cu", "B.Cu"}

    def test_valid_trial(self):
        validate(self.trial, self.layers)

    def test_rejects_unsupported_geometry(self):
        for row, key, invalid in ((self.trace, "width_nm", False), (self.trace, "ay_nm", 2**31),
                                  (self.trace, "bx_nm", 0), (self.trace, "layer", "In2.Cu"),
                                  (self.via, "bottom_layer", 0), (self.via, "drill_nm", 700000)):
            original = row[key]
            row[key] = invalid
            with self.subTest(key=key), self.assertRaises(ValueError):
                validate(self.trial, self.layers)
            row[key] = original
