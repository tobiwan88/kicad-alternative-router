import unittest

from dq4_escape import detours, verify_zones


class Dq4Escape(unittest.TestCase):
    def test_exact_remove_keys_use_canonical_endpoint_order(self):
        for edit in detours().values():
            for row in edit["remove"]:
                if row[0] != "via":
                    self.assertLess(row[1:3], row[3:])

    def test_reject_split_missing_or_reassigned_zone(self):
        key = ("uid", "VDD", 10)
        before = {key: 1}
        verify_zones(before, before)
        for candidate in ({}, {key: 2}, {key: 0}, {("uid", "GND", 10): 1}):
            with self.assertRaises(ValueError):
                verify_zones(before, candidate)
        with self.assertRaises(ValueError):
            verify_zones({}, {})

    def test_existing_back_trace_ends_off_center(self):
        rows = detours()["CA9"]["remove"]
        self.assertIn(["B.Cu", 149912100, 95250700, 149912100, 96736600], rows)
