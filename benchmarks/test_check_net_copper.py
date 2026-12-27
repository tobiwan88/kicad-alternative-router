import unittest

from check_net_copper import compare, inventory


class CopperDiff(unittest.TestCase):
    def test_equal_totals_cannot_hide_a_moved_trace(self):
        track = dict(net_name="CLK", layer="F.Cu", width_nm=150000, locked=False,
                     ax_nm=0, ay_nm=0, bx_nm=1000000, by_nm=0)
        ref = inventory([track], [])
        reverse = inventory([dict(track, ax_nm=1000000, bx_nm=0)], [])
        self.assertFalse(compare(ref, reverse, ["CLK"])["changes"])
        for edit in (dict(ay_nm=1, by_nm=1), dict(locked=True), dict(layer="B.Cu")):
            new = inventory([dict(track, **edit)], [])
            diff = compare(ref, new, ["CLK"])
            self.assertEqual(diff["protected_changes"], ["CLK"])
            self.assertEqual(diff["changes"]["CLK"]["before"], diff["changes"]["CLK"]["after"])

    def test_duplicates_span_and_missing_reference(self):
        via = dict(net_name="DQS", x_nm=0, y_nm=10, diameter_nm=450000, drill_nm=200000,
                   top_layer="F.Cu", bottom_layer="B.Cu", locked=True)
        old = inventory([], [via, via])
        new = inventory([], [dict(via, bottom_layer="In2.Cu")])
        diff = compare(old, new, ["DQS", "absent"])
        self.assertEqual(diff["missing_reference_copper"], ["absent"])
        self.assertEqual(diff["changes"]["DQS"]["removed"], 2)
        self.assertEqual(diff["changes"]["DQS"]["added"], 1)
