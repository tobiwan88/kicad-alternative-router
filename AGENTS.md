# AGENTS.md — Rust Quality Rules

Code is the truth. Keep every module KISS, lean, and single-responsibility.

## Choosing the next wave
- Before selecting each wave, consult both a research agent and a PM agent. Have them compare the technical evidence, the user impact across board families and the checks that would justify keeping the change. Record the decision and remaining blockers in the wave report.

## Structure & Naming
- Express architecture through folder and module names (`pipeline/`, `search/`, `tasks/`, `geometry/`, `post/`, `polish/`, `window_opt/`).
- Use clear, self-documenting type, function, and variable names.
- Target **100–200 lines** per `.rs` file. **500 lines hard upper limit** for all new or refactored modules; split into folder submodules before crossing 500 lines.
- Keep functions focused; group parameter bags into cohesive structs instead of suppressing `clippy::too_many_arguments`.
- Never duplicate logic across modules or create mega-files.

## Comments & Docs
- Minimal comments only: document non-obvious physical/EDA invariants or `// SAFETY:` proofs.
- Do not narrate what self-evident code does.
- Do not put markdown prose or design logs inside `crates/`.

## Safety & License
- Clean-room **MIT OR Apache-2.0** only (zero GPL-3.0 code).
- Validate dimensions, overflow (`checked_mul`), and slice lengths before every `unsafe` block, with a one-line `// SAFETY:` comment.
- Avoid `.unwrap()` / `.expect()` on external I/O or untrusted input; propagate errors with `Result`.
- Keep tests alongside each module or in `tests/` submodules; every bug fix gets a regression test.

## Mandatory Quality Gate (before every commit)
```sh
export PATH="$HOME/.cargo/bin:$PATH"
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
```
Optional when installed: `cargo audit`, `cargo deny check`, `cargo machete`.

## Workspace Boundaries
- Never modify `/Users/tobi/Documents/crabby/` or `/Users/tobi/Documents/worskpace/cute_bipedal_robot-rev3/`.
- Never `git commit` or `git push` inside `/Users/tobi/Documents/worskpace/skills/`.
- Keep `target/`, `tools/`, `benchmarks/local_boards/`, `benchmarks/runs/`, `__pycache__/`, and `*.pyc` gitignored.
