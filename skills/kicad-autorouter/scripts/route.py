#!/usr/bin/env python3
"""Skill wrapper for kicad-autorouter (`kicad-route-pcb` / `kicad-router`)."""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

KICAD_CLI = Path("/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli")
KICAD_PY = Path(
    "/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3"
)


def find_bin(name: str, env_key: str | None = None) -> Path | None:
    if env_key and os.environ.get(env_key):
        p = Path(os.environ[env_key])
        if p.exists() and os.access(p, os.X_OK):
            return p
    found = shutil.which(name)
    if found:
        return Path(found)
    local = Path.home() / ".local" / "bin" / name
    if local.exists() and os.access(local, os.X_OK):
        return local
    return None


def doctor() -> int:
    checks = {
        "kicad-router": find_bin("kicad-router", "KICAD_ALT_ROUTER_BIN"),
        "kicad-route-pcb": find_bin("kicad-route-pcb"),
        "kicad-cli": KICAD_CLI if KICAD_CLI.exists() else None,
        "kicad-python": KICAD_PY if KICAD_PY.exists() else None,
    }
    ok = True
    for k, v in checks.items():
        status = "OK" if v else "MISSING"
        print(f"{k:18s}: {status:7s} {v or ''}")
        if not v:
            ok = False
    plugin = Path.home() / "Documents/KiCad/10.0/scripting/plugins/kicad_alt_router_plugin.py"
    print(f"{'kicad-plugin':18s}: {'OK' if plugin.exists() else 'OPTIONAL'} {plugin if plugin.exists() else ''}")
    return 0 if ok else 1


def selftest() -> int:
    skill_dir = Path(__file__).resolve().parent.parent
    tmpl = skill_dir / "assets" / "example_constraints.json"
    data = json.loads(tmpl.read_text(encoding="utf-8"))
    rbin = find_bin("kicad-router", "KICAD_ALT_ROUTER_BIN")
    assert rbin is not None, "kicad-router binary not installed"

    out = subprocess.run([str(rbin), "--help"], capture_output=True, text=True, check=True)
    for flag in (
        "--constraints",
        "--validate-constraints",
        "--incremental",
        "--keep-locked",
        "--diff-pair",
        "--length-match",
        "--impedance",
        "--gnd-layer",
        "--allow-via-in-pad",
        "--no-return-vias",
        "--no-crosstalk-halo",
        "--export-dru",
    ):
        assert flag in out.stdout, f"missing flag {flag} in kicad-router --help"

    # Real Rust deserialization check on example_constraints.json.
    ok_proc = subprocess.run(
        [str(rbin), "--validate-constraints", str(tmpl)],
        capture_output=True,
        text=True,
    )
    assert ok_proc.returncode == 0, f"example_constraints.json failed validation: {ok_proc.stderr}"

    # Negative fixture: unknown field MUST be rejected by `deny_unknown_fields`.
    bad_data = dict(data)
    bad_data["bogus_unknown_field"] = True
    with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False, encoding="utf-8") as tf:
        json.dump(bad_data, tf)
        bad_path = Path(tf.name)
    try:
        bad_proc = subprocess.run(
            [str(rbin), "--validate-constraints", str(bad_path)],
            capture_output=True,
            text=True,
        )
        assert bad_proc.returncode != 0, "expected unknown field to fail --validate-constraints"
    finally:
        bad_path.unlink(missing_ok=True)

    print("selftest: PASS")
    return 0


def main() -> int:
    argv = sys.argv[1:]
    if not argv or argv[0] in ("-h", "--help"):
        wrapper = find_bin("kicad-route-pcb")
        print("Usage: route.py [--doctor | --selftest | <board.kicad_pcb> [kicad-route-pcb flags...]]")
        if wrapper:
            subprocess.run([str(wrapper), "--help"])
        return 0
    if argv[0] == "--doctor":
        return doctor()
    if argv[0] == "--selftest":
        return selftest()

    wrapper = find_bin("kicad-route-pcb")
    if wrapper is None:
        print("kicad-route-pcb not found. Run integrations/kicad/install_macos.sh.", file=sys.stderr)
        return 1
    return subprocess.call([str(wrapper), *argv])


if __name__ == "__main__":
    raise SystemExit(main())
