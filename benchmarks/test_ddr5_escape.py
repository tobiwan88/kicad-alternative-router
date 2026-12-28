from collections import Counter
import unittest

from ddr5_escape import verify


def state(merged):
    components = {"target": {frozenset("ab")} if merged else {frozenset("a"), frozenset("b")},
                  "blocker": {frozenset("cd")}, "other": {frozenset("ef")}}
    trace = ("track", "F.Cu", 120000, False, (0, 0), (100, 0))
    inventory = {("target" if merged else "blocker"): Counter([trace])}
    opens = ["missing"] if merged else ["missing", "target"]
    drc = dict(unconnected_count=len(opens), error_count=0, overlapping_drills=0,
               _unconnected_items=[{"items": [{"net_name": n}]} for n in opens])
    return components, inventory, drc


class EscapeGuard(unittest.TestCase):
    def check(self, before, after):
        return verify(before, after, {"blocker", "target"}, "target")

    def test_exact_merge_and_open_identity(self):
        before, after = state(False), state(True)
        self.assertEqual(self.check(before, after)["opens"], ["missing"])
        after[2]["_unconnected_items"][0]["items"][0]["net_name"] = "other"
        with self.assertRaises(ValueError):
            self.check(before, after)

    def test_reject_foreign_inventory_or_split(self):
        before, after = state(False), state(True)
        after[1]["other"] = after[1]["target"]
        with self.assertRaises(ValueError):
            self.check(before, after)
        after = state(True)
        after[0]["other"] = {frozenset("e"), frozenset("f")}
        with self.assertRaises(ValueError):
            self.check(before, after)

    def test_reject_lock_loss_and_drill_overlap(self):
        before, after = state(False), state(True)
        before[1]["blocker"] = Counter([("via", 1, 2, 450000, 150000, "F.Cu", "B.Cu", True)])
        with self.assertRaises(ValueError):
            self.check(before, after)
        after[2]["overlapping_drills"] = 1
        with self.assertRaises(ValueError):
            self.check(state(False), after)
