import unittest
from unittest.mock import patch

from bridge_guard import BridgeState, _protected, verify


def groups(*ids):
    return {frozenset(group) for group in ids}


class BridgeGuard(unittest.TestCase):
    def setUp(self):
        old = {"GND": groups("abc", "d", "e"), "DQ": groups("fg"), "CLK": groups("hi")}
        self.new = dict(old, GND=groups("abcd", "e"))
        self.locked = dict(net_name="GND", locked=True, x_nm=10)
        self.clock = dict(net_name="CLK", locked=False, x_nm=15)
        self.items = [self.locked, self.clock, dict(net_name="DQ", locked=False, x_nm=20)]
        copper = patch("bridge_guard.extract_fixed_copper", return_value=(self.items, []))
        copper.start()
        self.addCleanup(copper.stop)
        self.state = BridgeState("GND", "DQ", "d", old, _protected(None, None, {"GND", "DQ"}))

    def test_roundtrip(self):
        self.items[-1]["x_nm"] = 25
        with patch("bridge_guard._components", return_value=self.new):
            result = verify(None, None, self.state)
        self.assertEqual(result, dict(net="GND", signal_net="DQ", checked_nets=3, target_joined=True))

    def test_locked_or_foreign_edit(self):
        for item in (self.locked, self.clock):
            item["x_nm"] += 1
            with self.assertRaisesRegex(ValueError, "Protected copper"):
                verify(None, None, self.state)
            item["x_nm"] -= 1

    def test_split_or_island_merge(self):
        for new in (dict(self.new, CLK=groups("h", "i")), dict(self.new, GND=groups("abc", "de"))):
            with patch("bridge_guard._components", return_value=new), self.assertRaises(ValueError):
                verify(None, None, self.state)

    def test_incomplete_blocker(self):
        self.state.before["DQ"] = groups("fg", "j")
        self.new["DQ"] = groups("fg", "j")
        with patch("bridge_guard._components", return_value=self.new), self.assertRaisesRegex(ValueError, "signal"):
            verify(None, None, self.state)
