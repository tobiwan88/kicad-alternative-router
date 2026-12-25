# KiCad 10 & Freerouting Drop-In Integration (macOS Apple Silicon)

Clean-room (`MIT OR Apache-2.0`) Rust + Metal Compute autorouter usable end-to-end as a direct replacement for Freerouting in KiCad 10.

## Installation

```bash
chmod +x integrations/kicad/install_macos.sh
./integrations/kicad/install_macos.sh
```

To uninstall:

```bash
./integrations/kicad/install_macos.sh --uninstall
```

This installs:
1. `~/.local/bin/kicad-router` — Drop-in Freerouting CLI replacement (`-de`, `-do`, `-dr`, `-mp`, `-mt`, `--router.autorouter.max_passes=...`, `--gui.enabled=false`).
2. `~/.local/bin/kicad-route-pcb` — One-command `.kicad_pcb` → routed `.kicad_pcb` E2E workflow with zone refill and KiCad DRC check.
3. `~/Documents/KiCad/10.0/scripting/plugins/kicad_alt_router_plugin.py` — KiCad 10 PCB Editor Action Plugin (**Tools → External Plugins → KiCad Alternative Router (Rust+Metal)**).

## Usage

### 1. KiCad 10 GUI Plugin
Open any PCB in KiCad 10 PCB Editor → **Tools → External Plugins → Refresh Plugins** → **KiCad Alternative Router (Rust+Metal)**.
- Preserves locked tracks/vias by default.
- Automatically forwards `.kicad_dru` and exact `board_meta.json`.
- Refills copper zones and optionally runs `kicad-cli pcb drc`.

### 2. One-Command `.kicad_pcb` E2E CLI
Never overwrites the input unless `--in-place` is passed (writes `<name>_routed.kicad_pcb` by default):

```bash
kicad-route-pcb path/to/board.kicad_pcb -o /tmp/board_routed.kicad_pcb
```

### 3. Direct Drop-In Freerouting CLI (Standalone DSN → SES)
Works even without `--meta`:

```bash
kicad-router -de board.dsn -do board.ses --gui.enabled=false --router.autorouter.max_passes=16
```

### 4. Optional MLX Local Policy Sidecar (M3)
```bash
# Heuristic test sidecar (zero dependencies)
python3 scripts/mlx_policy_sidecar.py --mode heuristic --port 8787

# MLX local LLM sidecar (requires `pip install mlx-lm`)
python3 scripts/mlx_policy_sidecar.py --mode mlx --model <local-or-hf-model> --port 8787

# Route using sidecar (strictly validated; falls back atomically to HeuristicPolicy on error)
kicad-route-pcb board.kicad_pcb --policy sidecar --sidecar-url http://127.0.0.1:8787/policy --export-trace traces.jsonl

# Build MLX-LoRA fine-tuning dataset from clean-pass traces
python3 scripts/mlx_policy_sidecar.py --prepare-lora-dataset traces.jsonl --out-dir benchmarks/runs/mlx_lora_data
```
