#!/usr/bin/env python3
"""Isolated benchmark run directories (Batch 6A-0).

A run lives under ``benchmarks/runs/<run_id>/`` with all generated outputs
below it.  The frozen ``wave5_baseline`` snapshot and the prepared corpus
inputs are never written to by run code.
"""

from __future__ import annotations

import collections
import hashlib
import json
import os
import statistics
import subprocess
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_RUNS_ROOT = Path(__file__).resolve().parent / "runs"
REFUSED_RUN_ID = "wave5_baseline"


@dataclass(frozen=True)
class RunContext:
    run_id: str
    root: Path
    router_bin: Path
    router_args: tuple[str, ...]

    def board_dir(self, name: str) -> Path:
        return self.root / "boards" / name


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


PYTHON_SCRIPT_NAMES = ("kicad_route_e2e.py", "kicad_board_io.py")


def compute_python_scripts_sha256(scripts_dir: Path | None = None) -> dict[str, str]:
    directory = Path(scripts_dir) if scripts_dir is not None else REPO_ROOT / "scripts"
    out: dict[str, str] = {}
    for name in PYTHON_SCRIPT_NAMES:
        path = directory / name
        out[name] = _sha256_file(path) if path.is_file() else ""
    return out


def _git_state() -> tuple[str, bool]:
    try:
        sha = subprocess.run(
            ["git", "rev-parse", "HEAD"],
            cwd=str(REPO_ROOT),
            capture_output=True,
            text=True,
            timeout=30,
            check=False,
        )
        dirty = subprocess.run(
            ["git", "status", "--porcelain"],
            cwd=str(REPO_ROOT),
            capture_output=True,
            text=True,
            timeout=30,
            check=False,
        )
        return (sha.stdout.strip() if sha.returncode == 0 else ""), bool(
            dirty.stdout.strip()
        )
    except Exception:
        return "", False


def _validate_run_id(run_id: str) -> None:
    if not run_id or not run_id.strip():
        raise ValueError("run_id must not be empty")
    if run_id == REFUSED_RUN_ID:
        raise ValueError(f"run_id {REFUSED_RUN_ID!r} is a frozen snapshot and is refused")
    if (
        run_id in (".", "..")
        or ".." in run_id
        or "/" in run_id
        or "\\" in run_id
        or "\x00" in run_id
    ):
        raise ValueError(f"run_id {run_id!r} contains path traversal or separators")


def hash_unrouted_files(directory: Path) -> dict[str, str]:
    """SHA-256 of every ``unrouted.*`` file in *directory* (read-only)."""
    directory = Path(directory)
    if not directory.is_dir():
        return {}
    return {
        p.name: _sha256_file(p)
        for p in sorted(directory.glob("unrouted.*"))
        if p.is_file()
    }


# Alias with a more explicit name.
def hash_prepared_inputs(directory: Path) -> dict[str, str]:
    return hash_unrouted_files(directory)


def compute_prepared_input_hashes(
    corpus_root: Path, board_names: list[str] | tuple[str, ...] | None = None
) -> dict[str, dict[str, str]]:
    """Hash ``unrouted.*`` for each board under *corpus_root* (read-only)."""
    corpus_root = Path(corpus_root)
    if board_names is None:
        if not corpus_root.is_dir():
            return {}
        board_names = sorted(p.name for p in corpus_root.iterdir() if p.is_dir())
    out: dict[str, dict[str, str]] = {}
    for name in board_names:
        hashes = hash_unrouted_files(corpus_root / name)
        if hashes:
            out[name] = hashes
    return out


def _violations(drc: Any) -> list[dict[str, Any]]:
    if isinstance(drc, list):
        return [v for v in drc if isinstance(v, dict)]
    if not isinstance(drc, dict):
        return []
    if isinstance(drc.get("violations"), list):
        return [v for v in drc["violations"] if isinstance(v, dict)]
    if "type" in drc:
        return [drc]
    # Dict whose items are already violation lists: flatten list values
    # that hold violation dicts (entries carrying a "type" key).
    out: list[dict[str, Any]] = []
    for value in drc.values():
        if isinstance(value, list):
            for item in value:
                if isinstance(item, dict) and "type" in item:
                    out.append(item)
    return out


def _error_counter(drc: Any) -> collections.Counter[tuple[str, str]]:
    counter: collections.Counter[tuple[str, str]] = collections.Counter()
    for v in _violations(drc):
        if v.get("severity") != "error":
            continue
        counter[(str(v.get("type", "")), str(v.get("description", "")))] += 1
    return counter


def compute_new_error_instances_by_type(
    cand_drc: Any, orig_drc: Any
) -> dict[str, int]:
    """Multiset difference of error violations, aggregated by type.

    Counts are per-instance: a ``solder_mask_bridge`` present ``n`` times in
    the original offsets at most ``n`` candidate instances.
    """
    diff = _error_counter(cand_drc) - _error_counter(orig_drc)
    by_type: collections.Counter[str] = collections.Counter()
    for (vtype, _desc), count in diff.items():
        if count > 0:
            by_type[vtype] += count
    return dict(sorted(by_type.items()))


def interleaved_repeat_schedule(
    items: Any, repeats: int
) -> list[tuple[int, Any]]:
    """Round-major schedule: r0 items, r1 items, ... (pure, T35)."""
    if repeats < 1:
        raise ValueError("repeats must be >= 1")
    seq = list(items)
    return [(r, item) for r in range(repeats) for item in seq]


# Alias: the schedule is the interleaving unit for repeat passes.
def repeat_schedule(items: Any, repeats: int) -> list[tuple[int, Any]]:
    return interleaved_repeat_schedule(items, repeats)


def median_metric(values: Any) -> float:
    vals = list(values)
    if not vals:
        raise ValueError("median of empty values")
    return float(statistics.median(vals))


def summarize_repeats(values: Any) -> dict[str, Any]:
    vals = list(values)
    if not vals:
        raise ValueError("cannot summarize empty repeats")
    lo, hi = min(vals), max(vals)
    return {
        "count": len(vals),
        "values": vals,
        "median": median_metric(vals),
        "min": lo,
        "max": hi,
        "range": [lo, hi],
    }


def summarize_metric_repeats(metrics: Any) -> dict[str, dict[str, Any]]:
    """Summarize repeated numeric metrics.

    Accepts either a list of per-repeat metric dicts or a dict mapping
    metric name -> iterable of values across repeats.
    """
    if isinstance(metrics, dict):
        return {str(k): summarize_repeats(v) for k, v in metrics.items()}
    rows = list(metrics)
    keys: list[str] = []
    for row in rows:
        if isinstance(row, dict):
            for k in row:
                if k not in keys:
                    keys.append(str(k))
    out: dict[str, dict[str, Any]] = {}
    for k in keys:
        vals = [
            row[k]
            for row in rows
            if isinstance(row, dict)
            and isinstance(row.get(k), (int, float))
            and not isinstance(row.get(k), bool)
        ]
        if vals:
            out[k] = summarize_repeats(vals)
    return out


def _manifest_path(root: Path) -> Path:
    return root / "manifest.json"


def _write_manifest(root: Path, manifest: dict[str, Any]) -> None:
    root.mkdir(parents=True, exist_ok=True)
    tmp = root / ".manifest.json.tmp"
    tmp.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    tmp.replace(_manifest_path(root))


def record_prepared_inputs(
    ctx: RunContext, input_hashes: dict[str, dict[str, str]] | None
) -> dict[str, dict[str, str]]:
    """Merge *input_hashes* into the run manifest (refusing conflicts)."""
    if not input_hashes:
        return {}
    path = _manifest_path(ctx.root)
    manifest = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}
    existing: dict[str, dict[str, str]] = dict(manifest.get("prepared_input_sha256") or {})
    for board, hashes in input_hashes.items():
        if board in existing:
            if set(existing[board].keys()) != set(hashes.keys()):
                raise ValueError(
                    f"prepared_input_sha256 file-set mismatch for {board}: "
                    f"manifest {sorted(existing[board])} != new {sorted(hashes)}"
                )
            for fname, digest in hashes.items():
                if existing[board][fname] != digest:
                    raise ValueError(
                        f"prepared_input_sha256 mismatch for {board}/{fname}: "
                        f"manifest {existing[board][fname]} != new {digest}"
                    )
            existing[board] = dict(hashes)
        elif hashes:
            existing[board] = dict(hashes)
    manifest["prepared_input_sha256"] = existing
    manifest.setdefault("run_id", ctx.run_id)
    _write_manifest(ctx.root, manifest)
    return existing


def open_run(
    run_id: str | None,
    router_bin: Path,
    router_args: tuple[str, ...],
    resume: bool,
    runs_root: Path = DEFAULT_RUNS_ROOT,
    input_hashes: dict[str, dict[str, str]] | None = None,
    require_router_bin: bool = False,
    python_scripts_sha256: dict[str, str] | None = None,
) -> RunContext:
    """Open (or, with ``resume``, reopen) an isolated run directory."""
    if run_id is None:
        run_id = datetime.now().strftime("%Y%m%d-%H%M%S")
    _validate_run_id(run_id)

    router_bin = Path(router_bin) if router_bin is not None else Path("")
    if require_router_bin:
        if not (router_bin.is_file() and os.access(router_bin, os.X_OK)):
            raise ValueError(
                f"router_bin {router_bin} is not an existing executable regular file"
            )
        router_bin = router_bin.resolve()
    router_args = tuple(router_args or ())
    runs_root = Path(runs_root)
    root = runs_root / run_id

    git_sha, git_dirty = _git_state()
    bin_sha = _sha256_file(router_bin) if router_bin.is_file() else ""

    new_hashes: dict[str, dict[str, str]] = {
        str(k): dict(v) for k, v in (input_hashes or {}).items()
    }
    py_hashes: dict[str, str] = (
        dict(python_scripts_sha256)
        if python_scripts_sha256 is not None
        else compute_python_scripts_sha256()
    )

    if root.exists():
        if not resume:
            raise ValueError(
                f"run directory {root} already exists; pass --resume to reopen it"
            )
        mpath = _manifest_path(root)
        if not mpath.exists():
            raise ValueError(f"cannot resume run {run_id!r}: no manifest.json in {root}")
        manifest = json.loads(mpath.read_text(encoding="utf-8"))
        mismatches: list[str] = []
        if manifest.get("git_sha", "") != git_sha:
            mismatches.append(
                f"git_sha manifest={manifest.get('git_sha')!r} current={git_sha!r}"
            )
        if bool(manifest.get("git_dirty", False)) != git_dirty:
            mismatches.append(
                f"git_dirty manifest={manifest.get('git_dirty')!r} current={git_dirty!r}"
            )
        if manifest.get("router_bin_sha256", "") != bin_sha:
            mismatches.append("router_bin_sha256 mismatch")
        if manifest.get("python_scripts_sha256") != py_hashes:
            mismatches.append(
                f"python_scripts_sha256 mismatch manifest={manifest.get('python_scripts_sha256')!r} "
                f"current={py_hashes!r}"
            )
        if list(manifest.get("router_args") or []) != list(router_args):
            mismatches.append(
                f"router_args manifest={manifest.get('router_args')!r} "
                f"current={list(router_args)!r}"
            )
        existing_hashes: dict[str, dict[str, str]] = dict(
            manifest.get("prepared_input_sha256") or {}
        )
        for board, hashes in new_hashes.items():
            if board in existing_hashes:
                if set(existing_hashes[board].keys()) != set(hashes.keys()):
                    mismatches.append(
                        f"prepared_input_sha256 file-set mismatch for {board}: "
                        f"manifest {sorted(existing_hashes[board])} != new {sorted(hashes)}"
                    )
                    continue
                for fname, digest in hashes.items():
                    if existing_hashes[board][fname] != digest:
                        mismatches.append(
                            f"prepared_input_sha256 mismatch for {board}/{fname}"
                        )
        if mismatches:
            raise ValueError(
                f"refusing to resume run {run_id!r}: " + "; ".join(mismatches)
            )
        merged = dict(existing_hashes)
        for board, hashes in new_hashes.items():
            merged[board] = {**merged.get(board, {}), **hashes}
        manifest["prepared_input_sha256"] = merged
        _write_manifest(root, manifest)
        return RunContext(
            run_id=run_id, root=root, router_bin=router_bin, router_args=router_args
        )

    manifest = {
        "run_id": run_id,
        "git_sha": git_sha,
        "git_dirty": git_dirty,
        "router_bin": str(router_bin),
        "router_bin_sha256": bin_sha,
        "router_args": list(router_args),
        "prepared_input_sha256": new_hashes,
        "python_scripts_sha256": py_hashes,
    }
    _write_manifest(root, manifest)
    return RunContext(
        run_id=run_id, root=root, router_bin=router_bin, router_args=router_args
    )
