import unittest
from unittest.mock import patch

import kicad_route_e2e as route
from via_shift import corridor


class ViaShift(unittest.TestCase):
    def plan(self, neighbor=(250000, 1600000), anchor=(1767800, 3791200)):
        return corridor((167600, 2191000), (-518200, 1505200), anchor,
                        neighbor, 120000, 450000, 100000)

    def test_octilinear_approach_and_unchanged_anchors(self):
        ground, front, back = self.plan()
        self.assertEqual(ground[-1], (167600, 2191000))
        self.assertEqual(front[-1], back[0])
        self.assertEqual(front[0], (-518200, 1505200))
        self.assertEqual(back[-1], (1767800, 3791200))
        self.assertGreaterEqual(ground[2][0] - front[1][0], 220000)
        for path in (ground, front, back):
            for (x, y), (a, b) in zip(path, path[1:]):
                self.assertNotEqual((x, y), (a, b))
                self.assertTrue(x == a or y == b or abs(x-a) == abs(y-b))

    def test_rejects_reversals(self):
        with self.assertRaises(ValueError):
            self.plan(neighbor=(450000, 1600000))
        with self.assertRaises(ValueError):
            self.plan(anchor=(167600, 2400000))

    def test_rejected_second_step_keeps_first_candidate(self):
        first = ("one", {"total_vias": 283}, {"clean_pass": False})
        calls = [({"accepted": True}, first), ({"accepted": False}, None)]
        with patch.object(route, "_local_retry", side_effect=calls) as retry:
            report, *selected = route._repair_sequence(
                "base", {}, {}, [("J1.195", "J1.196"), ("J1.184", "J1.185")])
        self.assertTrue(report["accepted"])
        self.assertEqual(tuple(selected), first)
        self.assertEqual(retry.call_args.args[0], "one")
        self.assertNotEqual(retry.call_args_list[0].args[-1], retry.call_args_list[1].args[-1])

    def test_alternate_signal_allowed_after_rejection(self):
        requests = [("J1.184", "J1.185"), ("J1.184", "J1.180")]
        argv = ["route", "input.kicad_pcb"]
        for pair in requests:
            argv.extend(["--bridge-retry", *pair])
        with patch("sys.argv", argv), patch.object(route.Path, "exists", return_value=False), \
                patch("sys.stderr"):
            self.assertEqual(route.main(), 1)
        selected = ("candidate", {}, {"clean_pass": False})
        calls = [({"accepted": False}, None), ({"accepted": True}, selected)]
        with patch.object(route, "_local_retry", side_effect=calls) as retry:
            report, *result = route._repair_sequence("base", {}, {"clean_pass": False}, requests)
        self.assertTrue(report["accepted"])
        self.assertEqual(tuple(result), selected)
        self.assertEqual(retry.call_args.args[0], "base")

    def test_unassigned_signal_rejected_before_same_side_dispatch(self):
        from types import SimpleNamespace
        from bridge_escape import apply_bypass
        api = SimpleNamespace(PAD_ATTRIB_SMD=1)
        target = SimpleNamespace(GetAttribute=lambda: 1, GetNetCode=lambda: 1)
        signal = SimpleNamespace(GetAttribute=lambda: 1, GetNetCode=lambda: 0)
        with self.assertRaisesRegex(ValueError, "assigned nets"):
            apply_bypass(api, None, target, signal)
