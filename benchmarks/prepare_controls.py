"""Prepare pinned evaluation-only hardware designs outside the tracked corpus."""
import json

import bench_runs
import run_external_benchmark as benchmark


BOARDS = (
    ("tanksync_tx", "gargsrishtii/TankSync-tx", "3043a4e48ea93c8225e2f961ca4daa62429c8dca",
     "kicad/TankSync_TX", "LICENSE", False),
    ("tanksync_rx", "gargsrishtii/TankSync-rx", "11ca70b93509c3802f741c999d5f27fcdc40c441",
     "kicad/Project1", "LICENSE", False),
    ("raiden", "RaidenTechnology/raiden-s01", "6e44df155efe889aaafecf49616567ee9039c060",
     "hardware/Raiden%20S0-1", "LICENSE", False),
    ("han_rs485", "yyberi/han-to-RS485", "ad8068a577112fb6657da585e3cfc6cb286e2946",
     "AidonToRS485", "LICENSE", False),
    ("rp_micro", "siderakb/rp-micro", "a7baf36025b974ed55b4676ad1e9f7e79f16bba1",
     "hardware/rp-micro", "LICENSE", True),
    ("openjbod", "openjbod/rp2040", "4d657ca34d95ce67ebfae65a99e9a0d66d440883",
     "OpenJBOD-RP2040", "LICENSE.md", False),
)


def main():
    for name, repo, sha, stem, license_file, dru in BOARDS:
        spec = dict(name=f"{name}_{sha[:10]}", repo=repo, sha=sha,
                    pcb=stem + ".kicad_pcb", pro=stem + ".kicad_pro",
                    dru=stem + ".kicad_dru" if dru else None,
                    license_file=license_file, license="CERN-OHL-P-2.0")
        entry = benchmark.fetch_and_prepare(spec, reuse_prepared=True)
        folder = entry["bdir"]
        for path in (license_file, "orig.kicad_pcb", "orig.kicad_pro", "unrouted.kicad_pro",
                     *(["orig.kicad_dru", "unrouted.kicad_dru"] if dru else [])):
            if not (folder / path).is_file():
                raise FileNotFoundError(folder / path)
        evaluation = benchmark.rda.evaluate_board(entry["orig_pcb"], label="original")
        record = dict(spec=spec, summary=entry["summary"], original=evaluation,
                      hashes=bench_runs.hash_unrouted_files(folder))
        (folder / "qualification.json").write_text(json.dumps(record, indent=2))
        m = evaluation["metrics"]
        print(folder.name, entry["summary"], m["clean_pass"], m["unconnected_count"],
              m["drc_errors_by_type"], m["overlapping_drills"], flush=True)


if __name__ == "__main__":
    main()
