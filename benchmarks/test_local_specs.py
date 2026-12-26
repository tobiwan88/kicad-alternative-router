import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import run_external_benchmark as benchmark


class LocalInputs(unittest.TestCase):
    def test_local_inputs_never_download_or_drop_rules(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(benchmark, "ROOT", Path(tmp)):
            root = Path(tmp) / "benchmarks/local_boards"
            with self.assertRaises(FileNotFoundError):
                benchmark.local_specs(root)
            for name in ("board_a", "board_b", "board_c"):
                board = root / name
                board.mkdir(parents=True)
                for filename in ("orig.kicad_pcb", "unrouted.kicad_pcb", "unrouted.dsn"):
                    (board / filename).touch()
            (board / "orig.kicad_dru").touch()
            with self.assertRaises(ValueError):
                benchmark.local_specs(root)
            (board / "unrouted.kicad_dru").touch()
            specs = benchmark.local_specs(root)
            self.assertEqual(len(specs), 3)
            with patch.object(benchmark, "download_file") as download, patch.object(benchmark, "run_pcbnew"):
                entry = benchmark.fetch_and_prepare(specs[-1])
                self.assertEqual(entry["unrouted_dru"], board / "unrouted.kicad_dru")
                (board / "unrouted.dsn").unlink()
                with self.assertRaises(FileNotFoundError):
                    benchmark.fetch_and_prepare(specs[-1])
                download.assert_not_called()
