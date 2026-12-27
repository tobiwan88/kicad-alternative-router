import unittest
from types import SimpleNamespace

from thermal_escape import centered_path, center_escape


class CenterEscape(unittest.TestCase):
    def test_signed_and_vertical_escapes(self):
        for x in (-1, 1):
            for y in (-1, 1):
                self.assertEqual(centered_path((0, 0), (12*x, 3*y), (5*x, y)),
                                 [(5*x, 0), (9*x, 0)])
                self.assertEqual(centered_path((0, 0), (3*x, 12*y), (x, 5*y)),
                                 [(0, 5*y), (0, 9*y)])

    def test_rejects_reversal_and_zero_length(self):
        for via, first in [((12, 0), (5, 1)), ((12, 3), (-5, 1)),
                           ((12, 3), (9, 1)), ((12, 3), (10, 1)), ((0, 0), (1, 0))]:
            self.assertEqual(centered_path((0, 0), via, first), [])

    def test_locked_pad_never_modified(self):
        with self.assertRaisesRegex(ValueError, "Locked"):
            center_escape(None, None, SimpleNamespace(IsLocked=lambda: True))

    def fixture(self, layer=0):
        def point(x, y):
            return SimpleNamespace(x=x, y=y)

        def item(kind, a, b):
            t = SimpleNamespace(Type=lambda: kind, GetLayer=lambda: layer, GetNetCode=lambda: 1, GetWidth=lambda: 200000,
                                IsLocked=lambda: False, a=a, b=b)
            t.GetStart = lambda: t.a
            t.GetEnd = lambda: t.b
            t.SetStart = lambda pos: setattr(t, "a", pos)
            t.SetEnd = lambda pos: setattr(t, "b", pos)
            return t

        api = SimpleNamespace(PCB_TRACE_T=1, PCB_VIA_T=2, VECTOR2I=point)
        pad = item(0, None, None)
        pad.GetPosition = lambda: point(0, 0)
        pad.GetParentFootprint = lambda: pad
        first = item(1, point(5, 1), point(0, 0))
        second = item(1, point(5, 1), point(12, 3))
        via = item(2, point(12, 3), point(12, 3))
        via.GetPosition = via.GetStart
        via.GetLayer = lambda: 0
        via.IsOnLayer = lambda i: i in (0, 31)
        board = SimpleNamespace(GetTracks=lambda: [first, second, via])
        return api, board, pad

    def test_two_segment_escape_preserves_reversed_track_and_via(self):
        api, board, pad = self.fixture(layer=31)
        first, second, via = board.GetTracks()
        point = api.VECTOR2I
        center_escape(api, board, pad)
        self.assertEqual((first.a, second.a), (point(9, 0), point(9, 0)))
        self.assertEqual((first.b, second.b, via.a), (point(0, 0), point(12, 3), point(12, 3)))

    def test_invalid_escapes_leave_both_tracks_unchanged(self):
        for case in ("locked", "width", "via_layer", "via_missing", "distance", "branch"):
            with self.subTest(case=case):
                api, board, pad = self.fixture()
                first, second, via = board.GetTracks()
                if case == "locked":
                    second.IsLocked = lambda: True
                elif case == "width":
                    second.GetWidth = lambda: 100000
                elif case == "via_layer":
                    via.IsOnLayer = lambda layer: False
                elif case == "via_missing":
                    board.GetTracks = lambda: [first, second]
                elif case == "distance":
                    via.a = via.b = second.b = api.VECTOR2I(2_000_000, 1)
                else:
                    board.GetTracks = lambda: [first, second, via, via]
                before = (first.a, first.b, second.a, second.b)
                with self.assertRaises(ValueError):
                    center_escape(api, board, pad)
                self.assertEqual(before, (first.a, first.b, second.a, second.b))
