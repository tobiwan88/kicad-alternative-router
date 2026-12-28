from collections import Counter
import unittest

from signal_retry import accepted


def state(connected):
    components = {"B": {frozenset("ab")}, "T": {frozenset("cd")} if connected
                  else {frozenset("c"), frozenset("d")}, "P": {frozenset("ef")}}
    drc = dict(unconnected_count=int(not connected), error_count=0, overlapping_drills=0,
               by_type={}, _unconnected_items=[] if connected else [{"items": [{"net_name": "T"}]}])
    return components, {}, drc


class SignalRetry(unittest.TestCase):
    def test_only_target_and_blocker_can_change(self):
        before, after = state(False), state(True)
        trace = ("track", "F.Cu", 100000, False, (0, 0), (1, 1))
        before[1]["B"] = Counter([trace])
        after[1]["T"] = Counter([trace])
        self.assertTrue(accepted(before, after, "B", "T"))
        after[1]["P"] = Counter([trace])
        self.assertFalse(accepted(before, after, "B", "T"))

    def test_existing_copper_and_pad_connections(self):
        for net, locked in [("B", True), ("T", False)]:
            before, after = state(False), state(True)
            before[1][net] = Counter([("via", 1, 2, 3, 4, "F.Cu", "B.Cu", locked)])
            self.assertFalse(accepted(before, after, "B", "T"))
        before, after = state(False), state(True)
        after[0]["B"] = {frozenset("a"), frozenset("b")}
        self.assertFalse(accepted(before, after, "B", "T"))

    def test_no_gain_or_drill_regression(self):
        before, after = state(False), state(True)
        self.assertFalse(accepted(before, before, "B", "T"))
        after[2]["overlapping_drills"] = 1
        self.assertFalse(accepted(before, after, "B", "T"))

    def test_followup_uses_last_accepted_board(self):
        from pathlib import Path
        from unittest.mock import patch
        from signal_retry import sequence

        records = [{"accepted": True}, {"accepted": False}, {"accepted": True}]
        with patch("signal_retry.probe", side_effect=records) as probe:
            actual = sequence(Path("original"), Path("router"), [("B", "T", 75)] * 3)
        self.assertEqual(actual, records)
        first, second, third = probe.call_args_list
        self.assertEqual(first.args[0], Path("original"))
        self.assertEqual(second.args[0], first.args[-1])
        self.assertEqual(third.args[0], first.args[-1])
