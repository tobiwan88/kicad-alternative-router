---
name: kicad-autorouter
description: Automated and incremental KiCad PCB routing using the clean-room Rust + Apple Silicon Metal autorouter (`kicad-router` / `kicad-route-pcb`) as a 15-37x faster Freerouting alternative. Supports incremental routing around existing/locked copper, strict GND/power plane layer rules, per-signal layer preferences, coupled differential pairs, serpentine length matching, and stackup-grounded impedance solving (microstrip/embedded/stripline). Use whenever the user asks to route, autoroute, continue routing a KiCad board, apply layer/diff-pair/length/impedance constraints, or replace Freerouting. Verify outputs with kicad-cli DRC / kicad-review.
license: MIT OR Apache-2.0
compatibility: KiCad 10 (kicad-cli + pcbnew), Python 3.11+ (stdlib), macOS Apple Silicon (`kicad-router` in ~/.local/bin)
metadata:
  version: "1.1"
---

# KiCad Autorouter (Rust + Metal, Freerouting Alternative)

Fast, deterministic, clean-room (`MIT OR Apache-2.0`) PCB autorouter built for Apple Silicon (M4 Unified Memory). Writes `<stem>_routed.kicad_pcb` by default (alongside its `.kicad_pro`/`.kicad_dru`), refuses `-o input.kicad_pcb` without `--in-place`, creates `.bak` backups before `--in-place`, and runs KiCad 10 DRC + geometric drill-overlap audit **before** publishing.

## Run
Script: `scripts/route.py` (paths relative to this skill directory):
1. `python3 scripts/route.py --doctor` checks `kicad-router`, `kicad-route-pcb`, `kicad-cli`, KiCad Python `pcbnew`, and plugin.
2. `python3 scripts/route.py --selftest` validates `assets/example_constraints.json` via `kicad-router --validate-constraints` **and** confirms an invalid JSON with unknown fields is rejected.
3. **Validate a constraints file:** `kicad-router --validate-constraints constraints.json`
4. **Full clean re-route:** `python3 scripts/route.py board.kicad_pcb [-o out.kicad_pcb]`
5. **Incremental routing (preserve existing or locked copper):**
   - `python3 scripts/route.py board.kicad_pcb --incremental -o out.kicad_pcb`
   - `python3 scripts/route.py board.kicad_pcb --keep-locked -o out.kicad_pcb`
6. **Complex constraints (layer roles, GND planes, diff-pairs, length & impedance matching):**
   - `python3 scripts/route.py board.kicad_pcb --constraints constraints.json -o out.kicad_pcb --report-json report.json`
   - Or CLI shorthands: `--gnd-layer In1.Cu --prefer-layer "tag:clock=F.Cu" --diff-pair "USB_DP,USB_DM:zdiff=90:skew=0.25mm" --length-match "D0,D1,D2,D3:tol=0.25mm" --impedance "CLK:50ohm:layer=F.Cu"`
7. **S+ Tier SI/EMI/DFM defaults (on by default):** zero via-in-SMD-pad by construction (monotone relocate pass; opt out with `--allow-via-in-pad`), 45° acute-angle chamfering, serpentine meander spacing at DesignCon ≥3W pitch preferred (falling back to DRC clearance in tight channels), 3W/5W crosstalk halo + split-plane avoidance on outer layers (disable with `--no-crosstalk-halo`), and automatic 4L+ GND return-path vias near signal vias (disable with `--no-return-vias`). Short-hop via pruning also runs on ≥3L boards.
   - `python3 scripts/route.py board.kicad_pcb --export-dru rules.kicad_dru -o out.kicad_pcb` exports the compiled `constraints.v1` rules as a KiCad 10 `.kicad_dru` file (flags are forwarded verbatim to `kicad-route-pcb` / `kicad-router`).
8. **Exact-Oracle Metal Window Optimization (on by default):** after connectivity rescue and before return-path vias, local hot windows (`open` / `starved_thermal` / `plane_cut`) are retried with Metal local batches (CPU fallback), accepting only strict lexicographic oracle improvements (also attempts foreign-segment rip-and-reroute in starved/plane-cut windows). Disable with `--no-window-opt`. Target windows via `--focus-windows <path>` (JSON array of `{"kind","net_name","x_mm","y_mm","radius_mm"}`); `--drc-feedback-pass` runs one targeted retry from KiCad DRC items, accepted strictly iff `(ovlp_drills, geo_drc, error_count, unconnected_count)` improves lexicographically.

Schema & examples: [references/constraints-schema.md](references/constraints-schema.md) · template: [assets/example_constraints.json](assets/example_constraints.json).

## Exit Codes
- `0`: Clean pass (`unconnected_count == 0`, `error_count == 0`, `overlapping_drills == 0`) — or `--no-drc` / `--allow-drc-fail`.
- `2`: Unconnected items remain (0 DRC errors, 0 overlapping drills).
- `3`: DRC error(s) or overlapping drill holes detected (with `--in-place` and without `--allow-drc-fail`, the original is untouched and the candidate is written to `<stem>_failed_candidate.kicad_pcb`).

## Rules
- **Authoritative verification:** Always run KiCad 10 DRC (`--refill-zones --severity-all`) + drill-overlap check — enabled by default in `route.py`. For production/review boards follow up with sibling `kicad-review`: copy the routed `.kicad_pcb` into a temporary directory alongside the `.kicad_sch`/`.kicad_pro` under the **same stem** before invoking `review.py` so schematic parity checks the routed board instead of the original.
- **Safety:** Never overwrite an original `.kicad_pcb` without explicit `--in-place`. Work on copies or branches.
- **Plane discipline:** Mark solid GND inner layers with `role: "ground_plane", strict: true` so no foreign signals cut the return path; use `require_adjacent_ref_plane: "/GND"` for high-speed/clock/diff signals.
- **Honest reporting:** Report `unconnected_count`, KiCad DRC errors, `hole_warning_count`, `overlapping_drills`, `strict_plane_foreign_segs`, `constraint_violations`, `coupled`, `achieved_skew_mm`, and `verified`/`status`/`clamped` impedance fields verbatim from `report.json` — never hide fallbacks or clamped widths.
- **Metal note:** Constrained runs (including `--incremental`) currently execute deterministically on CPU; `--backend metal` logs an explicit warning when overridden.
- **DSN-only compatibility:** Direct `kicad-router -de board.dsn -do board.ses` drops in for Freerouting CLI (add `--edge-clearance-um` if > 0.3 mm; `--keep-locked` requires `--meta`).
