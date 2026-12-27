from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from prepared import PreparedInputError, validate_prepared


class PreparedInputTest(unittest.TestCase):
    @patch("prepared.subprocess.run")
    def test_validate_only_suspect_boards_and_fail_closed(self, run):
        with tempfile.TemporaryDirectory() as td:
            pcb = Path(td) / "in.kicad_pcb"
            pcb.write_text("(kicad_pcb (zone))")
            validate_prepared(pcb, Path("python"))
            run.assert_not_called()
            pcb.write_text("(kicad_pcb (zone (attr (teardrop (type padvia)))))")
            run.return_value = subprocess.CompletedProcess([], 2)
            with self.assertRaisesRegex(PreparedInputError, "Rebuild PCB and DSN"):
                validate_prepared(pcb, Path("python"))
            run.return_value = subprocess.CompletedProcess([], 1)
            with self.assertRaises(PreparedInputError):
                validate_prepared(pcb, Path("python"))
            run.return_value = subprocess.CompletedProcess([], 0)
            validate_prepared(pcb, Path("python"))
