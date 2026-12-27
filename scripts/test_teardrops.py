import unittest
from unittest.mock import Mock

from kicad_board_io import remove_route_teardrops


def zone(generated=True, locked=False, rule=False):
    item = Mock()
    item.IsTeardropArea.return_value = generated
    item.IsLocked.return_value = locked
    item.GetIsRuleArea.return_value = rule
    return item


class StripTeardrops(unittest.TestCase):
    def test_full_reroute_removes_only_unlocked_generated_copper(self):
        board = Mock()
        keep = [zone(generated=False), zone(locked=True), zone(rule=True)]
        items = [zone(), zone(), *keep]
        board.Zones.return_value = items
        board.Delete.side_effect = items.remove
        self.assertEqual(remove_route_teardrops(board, "all"), 2)
        self.assertEqual(items, keep)
        self.assertEqual(remove_route_teardrops(board, "all"), 0)

    def test_partial_modes_preserve_teardrops(self):
        for mode in ("keep", "unlocked"):
            board = Mock()
            self.assertEqual(remove_route_teardrops(board, mode), 0)
            board.Delete.assert_not_called()
