import unittest

from pad_connectivity import preserves_components


def groups(*parts):
    return {frozenset(part) for part in parts}


class PadConnectivity(unittest.TestCase):
    def setUp(self):
        self.base = {"GND": groups("ab", "c", "d"), "DQ2": groups("ef")}

    def test_equal_or_merged_components(self):
        for changed in (self.base, dict(self.base, GND=groups("abc", "d"))):
            self.assertTrue(preserves_components(self.base, changed))

    def test_rejects_split_even_if_total_improves(self):
        for changed in (dict(self.base, GND=groups("ac", "bd")),
                        dict(self.base, GND=groups("abcd"), DQ2=groups("e", "f"))):
            self.assertFalse(preserves_components(self.base, changed))

    def test_fail_closed_on_malformed_or_changed_membership(self):
        self.assertFalse(preserves_components({}, {}))
        for changed in ({"GND": groups("abcd")}, dict(self.base, DQ2=groups("efg")),
                        dict(self.base, GND=groups("abc")), dict(self.base, GND=groups("ab", "bcd")),
                        dict(self.base, GND=groups("", "abcd")), dict(self.base, DQ2=set())):
            self.assertFalse(preserves_components(self.base, changed))
