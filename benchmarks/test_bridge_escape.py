import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from bridge_escape import bypass
from bridge_escape_probe import joined_main


class BridgeEscape(unittest.TestCase):
    def test_reflected_and_rotated_rows(self):
        for sx in (1, -1):
            for sy in (1, -1):
                for swap in (True, False):
                    def transform(x, y):
                        return (sy*y, sx*x) if swap else (sx*x, sy*y)
                    drop, path = bypass(transform(0, 0), transform(-250, 0), transform(0, 1600),
                                        transform(1282, 3448), 400)
                    self.assertEqual(drop, transform(-250, 1600))
                    self.assertEqual(path, [transform(0, 0), transform(0, 1200),
                                            transform(150, 1350), transform(150, 2316),
                                            transform(1282, 3448)])

    def test_island_merge_cannot_substitute_for_main_component(self):
        old = {frozenset("abc"), frozenset("d"), frozenset("e")}
        self.assertFalse(joined_main(old, {frozenset("abc"), frozenset("de")}, "d"))
        self.assertTrue(joined_main(old, {frozenset("abcd"), frozenset("e")}, "d"))
        self.assertFalse(joined_main(old | {frozenset("fgh")}, {frozenset("abcdefgh")}, "d"))

    def test_rejects_bad_geometry(self):
        for target, first, anchor in [
            ((-250, 1), (0, 1600), (1282, 3448)),
            ((-250, 0), (1, 1600), (1282, 3448)),
            ((-250, 0), (0, 1600), (1282, 1800)),
            ((-250, 0), (0, 1600), (-1282, 3448)),
            ((-250, 0), (0, 1600), (1282, 6000000)),
            ((-100, 0), (0, 1600), (1282, 3448)),
            ((-500, 0), (0, 1600), (1282, 3448)),
        ]:
            with self.assertRaises(ValueError):
                bypass((0, 0), target, first, anchor, 400)
