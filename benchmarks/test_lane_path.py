from importlib.util import find_spec
import unittest

from lane_path import Window, route


class WindowTest(unittest.TestCase):
    def test_invalid_window_or_boundary(self):
        for args in ({"pitch": 0}, {"width": 1}, {"height": 100000}, {"wire_gap": float("nan")}):
            with self.assertRaises(ValueError):
                Window(**args)
        with self.assertRaises(ValueError):
            Window().index(Window().origin)


@unittest.skipUnless(find_spec("numpy"), "Sampled escape probe requires NumPy")
class LanePathTest(unittest.TestCase):
    window = Window((0, 0), 9, 7, 0.1, 0.08)

    def path(self, obstacle, layer="F.Cu"):
        return route([obstacle], "A", layer, [0.1, 0.3], [0.7, 0.3], window=self.window)

    def test_tie_break_and_end_first_bends(self):
        via = ["B", "via", [0.4, 0.3], [0.4, 0.3], 0.04]
        self.assertEqual(self.path(via), [[0.7, 0.3], [0.5, 0.5], [0.4, 0.5],
                                          [0.2, 0.3], [0.1, 0.3]])

    def test_layer_and_net_filtering(self):
        direct = [[0.7, 0.3], [0.1, 0.3]]
        for kind in ("B.Cu", "pad[2]", "pad[10]", "pad[0, 2, 10]", "pad[]", "via"):
            wall = ["B", kind, [0.4, 0], [0.4, 0.6], 0]
            if kind == "via":
                wall = ["B", kind, [0.4, 0.3], [0.4, 0.3], 0.15]
            for layer in ("B.Cu", "In4.Cu", "F.Cu"):
                blocked = kind in ("via", "pad[0, 2, 10]", layer)
                blocked |= (kind, layer) in (("pad[2]", "B.Cu"), ("pad[10]", "In4.Cu"))
                self.assertEqual(self.path(wall, layer), [] if blocked else direct)
            wall[0] = "A"
            self.assertEqual(self.path(wall, "B.Cu"), direct)

    def test_blocked_terminal_and_snapped_coincident_points(self):
        for x in (0.1, 0.7):
            self.assertEqual(self.path(["B", "via", [x, 0.3], [x, 0.3], 0.01]), [])
        self.assertEqual(route([], "A", "B.Cu", [0.21, 0.22], [0.23, 0.19],
                               window=self.window), [[0.2, 0.2]])
