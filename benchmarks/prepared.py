"""Prevent reuse of DSNs containing routing-derived copper from a prior layout."""
from pathlib import Path
import subprocess
import sys


class PreparedInputError(ValueError):
    """A cached comparison would be invalid or could not be verified."""


def validate_prepared(pcb: Path, kicad_python: Path) -> None:
    try:
        _check(pcb, kicad_python)
    except (OSError, subprocess.SubprocessError) as exc:
        raise PreparedInputError(f"Could not validate {pcb}: {exc}") from exc


def _check(pcb: Path, kicad_python: Path) -> None:
    if b"(teardrop" not in pcb.read_bytes():
        return
    proc = subprocess.run([str(kicad_python), str(Path(__file__).resolve()), str(pcb)],
                          capture_output=True, timeout=300, text=True)
    if proc.returncode == 2:
        raise PreparedInputError(f"Stale generated teardrops in {pcb}. Rebuild PCB and DSN together.")
    proc.check_returncode()


if __name__ == "__main__":
    import pcbnew
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
    from kicad_board_io import remove_route_teardrops

    board = pcbnew.LoadBoard(sys.argv[1])
    sys.exit(2 if remove_route_teardrops(board, "all") else 0)
