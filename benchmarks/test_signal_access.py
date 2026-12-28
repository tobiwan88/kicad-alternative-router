import unittest

from signal_access import Access, candidates


class EscapeTest(unittest.TestCase):
    def blocked(self, *owners):
        access = Access(2)
        access.via[None] = (1 << access.size ** 2) - 1
        for owner in owners:
            access.wire[owner] = access.edge
        return access

    def test_requires_both_exits_and_keeps_only_minimal_sets(self):
        self.assertEqual(candidates([self.blocked("A"), self.blocked("B")]), [("A", "B")])
        self.assertEqual(candidates([self.blocked("A"), self.blocked("A")]), [("A",)])
        self.assertEqual(candidates([self.blocked("A", "B"), self.blocked("C")]), [])

    def test_via_exit_and_fixed_boundary(self):
        end = self.blocked("A")
        end.via[None] ^= end.start
        end.via["B"] = end.start
        self.assertEqual(candidates([end]), [("A",), ("B",)])
        end.wire[None] |= end.start
        self.assertEqual(candidates([end]), [])
        self.assertEqual(candidates([self.blocked()]), [()])

    def test_back_smd_uses_actual_copper_stack(self):
        from unittest.mock import Mock
        from signal_access import smd_layer

        pad = Mock()
        pad.GetLayer.return_value = 0
        pad.GetLayerSet.return_value.CuStack.return_value = [2]
        self.assertEqual(smd_layer(pad), 2)
        pad.GetLayerSet.return_value.CuStack.return_value = [0, 2]
        with self.assertRaises(ValueError):
            smd_layer(pad)

    def test_zero_width_trace_still_uses_segment_distance(self):
        from types import SimpleNamespace
        from unittest.mock import Mock, patch
        from signal_access import raster
        import sys

        board, pad, trace = Mock(), Mock(), Mock()
        pad.GetPosition.return_value = SimpleNamespace(x=0, y=0)
        pad.GetLayerSet.return_value.CuStack.return_value = [2]
        board.GetTracks.return_value = [trace]
        board.GetFootprints.return_value = []
        bounds = board.GetBoardEdgesBoundingBox.return_value
        bounds.GetLeft.return_value = bounds.GetTop.return_value = -5000000
        bounds.GetRight.return_value = bounds.GetBottom.return_value = 5000000
        trace.GetBoundingBox.return_value = bounds
        trace.Type.return_value = 1
        trace.GetWidth.return_value = 0
        trace.GetStart.return_value = SimpleNamespace(x=-500000, y=0)
        trace.GetEnd.return_value = SimpleNamespace(x=500000, y=0)
        api = SimpleNamespace(PCB_TRACE_T=1, PCB_VIA_T=2, PCB_PAD_T=3)
        with patch.dict(sys.modules, pcbnew=api):
            end = raster(board, pad, set(), 250000, 160000, 325000)
        self.assertTrue(end.wire[None] & end.start)
        self.assertFalse(end.wire[None] & (end.start << end.size))
