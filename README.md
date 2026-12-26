<p align="center"><img src="assets/icon.svg" width="88" alt="KiCad Alternative Router icon"></p>

# KiCad Alternative Router

A clean-room PCB autorouter built in Rust for KiCad 10. It combines a portable CPU routing engine with an Apple Silicon Metal pathfinder and optimization backend.

## Architecture

| Crate | Role |
| --- | --- |
| `dsn-ses-io` | Reads Specctra DSN and writes SES routing results; handles KiCad design-rule export. |
| `grid-core` | Board model, routing grid, stackup, impedance, and constraint types. |
| `drc-check` | Incremental design-rule checks for candidate copper. |
| `policy-api` | Routing and optimization policy interfaces. |
| `router-metal` | Apple Metal GPU pathfinder and batched local-window solver. |
| `router-cpu` | Portable routing, incremental repair, diff-pair and length-match orchestration. |
| `router-cli` | Command-line interface and KiCad Action Plugin support. |

## Features

- Rust routing engine with an Apple Silicon Metal pathfinder and exact-oracle Metal window optimizer.
- Incremental routing and `--keep-locked` support for preserving existing copper.
- Coupled differential-pair routing and serpentine length matching.
- Stackup-aware impedance solver, strict plane and layer rules, and `--export-dru` for KiCad design rules.
- KiCad 10 Action Plugin integration and standalone CLI.

## Benchmark snapshot

The published external benchmark v4 report describes four real-world boards measured on an Apple M4 with KiCad 10.0.7. The router completed all four boards in 34–94 seconds; the report also details DRC and completion gaps and the comparison methodology. See the [full benchmark report](benchmarks/reports/external_benchmark_v4.md) for measurements and caveats.

## Install and run

On macOS, install the KiCad Action Plugin with:

```sh
./integrations/kicad/install_macos.sh
```

Route a board from the command line (the CLI accepts a KiCad board file):

```sh
cargo run --release --bin kicad-router -- board.kicad_pcb
```

Run `cargo run --release --bin kicad-router -- --help` to see available options. The `skills/kicad-autorouter/` directory contains the companion workflow skill.

## License

Licensed under either [MIT](LICENSE-MIT) or [Apache License 2.0](LICENSE-APACHE), at your option.
