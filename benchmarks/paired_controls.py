"""Balanced comparisons on prepared copies. Each output gets a separate KiCad evaluation."""
import argparse
import json
import subprocess
from pathlib import Path

import bench_runs
import run_external_benchmark as bench


THERMAL_FLAGS = {
    "thermal": "--thermal-dogbone",
    "thermal-fixed": "--thermal-dogbone=fixed",
    "thermal-minimum": "--thermal-dogbone=minimum",
}


def schedule(names, arms, repeats):
    for iteration in range(repeats):
        for index, name in enumerate(names):
            order = arms if (index + iteration) % 2 == 0 else arms[::-1]
            for arm in order:
                yield iteration, name, arm


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--router-bin", type=Path, required=True)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--repeat", type=int, default=3)
    parser.add_argument("--timeout", type=int, default=240)
    parser.add_argument("--mode", choices=("defaults", "dsn", "swap", "swap-dsn", *THERMAL_FLAGS), required=True)
    parser.add_argument("--policy-arm", help="Single strategy for the thermal control")
    parser.add_argument("boards", nargs="+", type=Path)
    args = parser.parse_args()
    thermal = args.mode in THERMAL_FLAGS
    if bool(args.policy_arm) != thermal:
        parser.error("--policy-arm required for thermal mode only")
    sources = {p.name: p.resolve() for p in args.boards}
    if len(sources) != len(args.boards) or min(args.timeout, args.repeat) <= 0:
        parser.error("Use unique board names and positive budgets")
    for folder in sources.values():
        for filename in ("unrouted.kicad_pcb", "unrouted.dsn"):
            if not (folder / filename).is_file():
                parser.error(f"Missing {folder / filename}")
        bench.validate_prepared(folder / "unrouted.kicad_pcb", bench.KICAD_PYTHON)
    hashes = {name: bench_runs.hash_unrouted_files(p) for name, p in sources.items()}
    ctx = bench_runs.open_run(args.run_id, args.router_bin, (), False,
                              input_hashes=hashes, require_router_bin=True)
    if thermal:
        fixed = (f"--policy-arm={args.policy_arm}",)
        flag = THERMAL_FLAGS[args.mode]
        arms = {"default": fixed, "dogbone": (*fixed, flag)}
    elif args.mode in ("swap", "swap-dsn"):
        arms = {"default": (), "swap": ("--p6-layer-swap-2l",)}
    elif args.mode == "defaults":
        arms = {"default": (), "off": ("--p6-off",)}
    else:
        arms = {"default": (), "freerouting_v2_6": ("-mp", "10")}
    doc = dict(mode=args.mode, arms=arms, timeout_s=args.timeout, repeats=args.repeat, runs=[])
    if thermal:
        doc["policy_arm"] = args.policy_arm
    if args.mode == "dsn":
        doc["freerouting_sha256"] = bench_runs._sha256_file(bench.FREEROUTING_BIN)
    failed = False
    for i, name, arm in schedule(list(sources), list(arms), args.repeat):
        folder = sources[name]
        if bench_runs.hash_unrouted_files(folder) != hashes[name]:
            raise RuntimeError(f"Prepared inputs changed for {name}")
        out = ctx.board_dir(name) / str(i) / arm
        entry = dict(bdir=folder, out_bdir=out, dsn_export_s=0.0,
                     unrouted_pcb=folder / "unrouted.kicad_pcb", unrouted_dsn=folder / "unrouted.dsn",
                     unrouted_pro=folder / "unrouted.kicad_pro", unrouted_dru=folder / "unrouted.kicad_dru")
        binary = bench.FREEROUTING_BIN if arm == "freerouting_v2_6" else args.router_bin.resolve()
        try:
            if args.mode in ("dsn", "swap-dsn"):
                result = bench.run_dsn(entry, binary, arms[arm], args.timeout, arm)
            else:
                result = bench.run_metal_v4(entry, None, args.timeout, binary, arms[arm])
        except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as exc:
            result = {"status": "error", "reason": str(exc)[:500]}
        failed |= result["status"] != "ok"
        doc["runs"].append(dict(iteration=i, board=name, arm=arm, result=result))
        tmp = ctx.root / "result.tmp"
        tmp.write_text(json.dumps(doc, indent=2))
        tmp.replace(ctx.root / "result.json")
        m = result.get("eval", {}).get("metrics", {})
        print(i, name, arm, result["status"], m.get("unconnected_count"), m.get("drc_errors_total"),
              result.get("router_wall_s"), flush=True)
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
