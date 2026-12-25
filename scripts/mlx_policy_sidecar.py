#!/usr/bin/env python3
"""Optional local policy sidecar & MLX-LoRA dataset builder for kicad-alternative-router.

Supports:
  1. Zero-dependency heuristic HTTP sidecar (`--mode heuristic`, default) for CI & E2E testing.
  2. Local Apple Silicon MLX inference sidecar (`--mode mlx --model <model> [--adapter <dir>]`).
  3. Converting exported `--export-trace` JSONL logs into `mlx_lm.lora` chat-format datasets.
"""

from __future__ import annotations

import argparse
import json
import sys
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from typing import Any


def classify_net(name: str) -> tuple[str, int]:
    u = name.upper()
    if u in ("GND", "/GND", "VSS", "/VSS") or u.endswith("GND") or any(
        k in u for k in ("AGND", "DGND", "PGND")
    ):
        return ("ground", 1)
    if any(
        k in u
        for k in (
            "3V3",
            "5V",
            "1V8",
            "2V5",
            "12V",
            "VCC",
            "VDD",
            "VBAT",
            "VSERVO",
            "VBUS",
            "V_EAR",
            "CELL_NEG",
        )
    ):
        return ("power", 2)
    if u.endswith(("_P", "_N", "D+", "D-", "_DP", "_DM")) or "USB_D" in u or "DIFF" in u:
        return ("diff_pair", 0)
    if any(k in u for k in ("CLK", "SCK", "SCLK", "MCLK", "SCL", "XTAL", "SWCLK")):
        return ("clock", 0)
    if any(k in u for k in ("ADC", "AIN", "SENS", "VREF", "ANALOG", "ISNS")):
        return ("analog", 1)
    return ("signal", 2)


def heuristic_policy(req: dict[str, Any], provider: str = "sidecar_heuristic") -> dict[str, Any]:
    s = req["board_summary"]
    nets = [
        {"net_id": n["net_id"], "tag": tag, "priority": prio}
        for n in req.get("nets", [])
        for tag, prio in [classify_net(n["name"])]
    ]
    if s["layers"] <= 2:
        schedule = {
            "present_start": 0.6,
            "present_mult": 1.55,
            "history_step": 40,
            "plane_layer_mult": 1,
            "via_cost": 220,
            "dogbone_penalty": 0,
            "max_ripup_blockers": 10,
        }
        arms = [
            {
                "name": "2l_balanced",
                "plane_layer_mult": 1,
                "via_cost": 220,
                "dogbone_penalty": 0,
                "present_start": 0.6,
                "present_mult": 1.55,
                "max_repair_rounds": 18,
                "net_order_mode": "short_first",
                "prefer_metal_field": False,
            },
            {
                "name": "2l_low_via",
                "plane_layer_mult": 1,
                "via_cost": 280,
                "dogbone_penalty": 0,
                "present_start": 0.6,
                "present_mult": 1.55,
                "max_repair_rounds": 20,
                "net_order_mode": "long_first",
                "prefer_metal_field": False,
            },
            {
                "name": "2l_critical_first",
                "plane_layer_mult": 1,
                "via_cost": 200,
                "dogbone_penalty": 0,
                "present_start": 0.55,
                "present_mult": 1.5,
                "max_repair_rounds": 20,
                "net_order_mode": "critical_first",
                "prefer_metal_field": False,
            },
            {
                "name": "2l_high_repair",
                "plane_layer_mult": 1,
                "via_cost": 240,
                "dogbone_penalty": 0,
                "present_start": 0.7,
                "present_mult": 1.65,
                "max_repair_rounds": 24,
                "net_order_mode": "short_first",
                "prefer_metal_field": False,
            },
        ]
        phases = ["mst_signals", "repair_ripup", "via_elim_2l"]
    elif s.get("split_inner_plane_layers", 0) >= 1:
        schedule = {
            "present_start": 0.6,
            "present_mult": 1.55,
            "history_step": 40,
            "plane_layer_mult": 6,
            "via_cost": 65,
            "dogbone_penalty": 450,
            "max_ripup_blockers": 10,
        }
        arms = [
            {
                "name": "split_m1_fast",
                "plane_layer_mult": 3,
                "via_cost": 65,
                "dogbone_penalty": 450,
                "present_start": 0.6,
                "present_mult": 1.55,
                "max_repair_rounds": 18,
                "net_order_mode": "short_first",
                "prefer_metal_field": False,
            },
            {
                "name": "split_plane_6",
                "plane_layer_mult": 6,
                "via_cost": 65,
                "dogbone_penalty": 450,
                "present_start": 0.6,
                "present_mult": 1.55,
                "max_repair_rounds": 18,
                "net_order_mode": "short_first",
                "prefer_metal_field": False,
            },
            {
                "name": "split_plane_8",
                "plane_layer_mult": 8,
                "via_cost": 65,
                "dogbone_penalty": 450,
                "present_start": 0.6,
                "present_mult": 1.55,
                "max_repair_rounds": 18,
                "net_order_mode": "short_first",
                "prefer_metal_field": False,
            },
            {
                "name": "metal_assisted_dogbone",
                "plane_layer_mult": 8,
                "via_cost": 65,
                "dogbone_penalty": 450,
                "present_start": 0.6,
                "present_mult": 1.55,
                "max_repair_rounds": 18,
                "net_order_mode": "short_first",
                "prefer_metal_field": True,
            },
        ]
        phases = [
            "mst_signals_protect_split_planes",
            "soft_dogbone_plane_drops",
            "repair_ripup",
            "stitch_outer_pours",
        ]
    else:
        schedule = {
            "present_start": 0.6,
            "present_mult": 1.55,
            "history_step": 40,
            "plane_layer_mult": 3,
            "via_cost": 65,
            "dogbone_penalty": 0,
            "max_ripup_blockers": 10,
        }
        arms = [
            {
                "name": "m1_fast_balanced",
                "plane_layer_mult": 3,
                "via_cost": 65,
                "dogbone_penalty": 0,
                "present_start": 0.6,
                "present_mult": 1.55,
                "max_repair_rounds": 18,
                "net_order_mode": "short_first",
                "prefer_metal_field": False,
            },
            {
                "name": "m1_critical_first",
                "plane_layer_mult": 3,
                "via_cost": 60,
                "dogbone_penalty": 0,
                "present_start": 0.6,
                "present_mult": 1.55,
                "max_repair_rounds": 18,
                "net_order_mode": "critical_first",
                "prefer_metal_field": False,
            },
            {
                "name": "m1_low_via",
                "plane_layer_mult": 4,
                "via_cost": 75,
                "dogbone_penalty": 0,
                "present_start": 0.6,
                "present_mult": 1.55,
                "max_repair_rounds": 18,
                "net_order_mode": "short_first",
                "prefer_metal_field": False,
            },
        ]
        phases = ["mst_signals", "plane_drops", "repair_ripup", "stitch_outer_pours"]

    return {
        "schema_version": "1.0",
        "provider": provider,
        "net_classifications": nets,
        "routing_phases": phases,
        "congestion_schedule": schedule,
        "portfolio_arms": arms,
        "stagnation_patch": None,
        "postmortem": None,
    }


WINDOW_KIND_RANK = {
    "open": 0,
    "starved_thermal": 1,
    "plane_cut": 2,
    "crosstalk_3w": 3,
    "smd_vip": 4,
    "acute_angle": 5,
}
WINDOW_KIND_BASE = {
    "open": 1000.0,
    "starved_thermal": 800.0,
    "plane_cut": 600.0,
    "crosstalk_3w": 400.0,
    "smd_vip": 200.0,
    "acute_angle": 0.0,
}


def window_score(w: dict[str, Any]) -> float:
    # Mirrors `window_score` in crates/policy-api/src/lib.rs (kind base dominates).
    return (
        WINDOW_KIND_BASE.get(str(w.get("kind", "")), -100.0)
        + float(w.get("priority_hint", 0.0))
        + min(int(w.get("open_count", 0)), 50) * 0.1
        + min(int(w.get("thermal_risk", 0)), 50) * 0.1
        + min(float(w.get("plane_cut_mm", 0.0)), 50.0) * 0.01
        + min(float(w.get("crosstalk_3w_mm", 0.0)), 50.0) * 0.01
        + min(int(w.get("cell_count", 0)), 1000) * 0.001
    )


def mlx_linear_rank_scores(windows: list[dict[str, Any]]) -> list[float] | None:
    """Optional MLX linear weighting hook: returns per-window scores when `mlx.core`
    is importable, else None (caller falls back to the deterministic heuristic score)."""
    try:
        import mlx.core as mx  # type: ignore
    except Exception:  # noqa: BLE001
        return None
    try:
        feats = mx.array(
            [
                [
                    float(w.get("priority_hint", 0.0)),
                    float(min(int(w.get("open_count", 0)), 50)),
                    float(min(int(w.get("thermal_risk", 0)), 50)),
                    float(min(float(w.get("plane_cut_mm", 0.0)), 50.0)),
                    float(min(float(w.get("crosstalk_3w_mm", 0.0)), 50.0)),
                    float(min(int(w.get("cell_count", 0)), 1000)),
                ]
                for w in windows
            ],
            dtype=mx.float32,
        )
        weights = mx.array([10.0, 0.1, 0.1, 0.01, 0.01, 0.001], dtype=mx.float32)
        linear = (feats * weights).sum(axis=1)
        bases = mx.array(
            [WINDOW_KIND_BASE.get(str(w.get("kind", "")), -100.0) for w in windows],
            dtype=mx.float32,
        )
        return [float(v) for v in (bases + linear).tolist()]
    except Exception:  # noqa: BLE001
        return None


def rank_windows(
    req: dict[str, Any], provider: str = "sidecar_heuristic", use_mlx_hook: bool = False
) -> dict[str, Any]:
    windows = list(req.get("windows", []))
    scores: list[float] | None = None
    if use_mlx_hook and windows:
        scores = mlx_linear_rank_scores(windows)
    if scores is None or len(scores) != len(windows):
        scores = [window_score(w) for w in windows]

    def sort_key(item: tuple[int, dict[str, Any], float]) -> tuple[int, float, int]:
        idx, w, score = item
        return (
            WINDOW_KIND_RANK.get(str(w.get("kind", "")), 6),
            -score,
            int(w.get("window_id", idx)),
        )

    ordered = sorted(enumerate(windows), key=lambda it: sort_key((it[0], it[1], scores[it[0]])))  # type: ignore[arg-type]
    return {
        "provider": provider,
        "ordered_window_ids": [int(w.get("window_id", i)) for i, w in ordered],
        "scores": [float(scores[i]) for i, _w in ordered],
    }


def extract_json_object(text: str) -> dict[str, Any]:
    start = text.find("{")
    end = text.rfind("}")
    if start < 0 or end < start:
        raise ValueError("No JSON object found in model output")
    return json.loads(text[start : end + 1])


def prepare_lora_dataset(traces_path: Path, out_dir: Path) -> int:
    out_dir.mkdir(parents=True, exist_ok=True)
    examples: list[dict[str, Any]] = []
    with traces_path.open("r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            rec = json.loads(line)
            m = rec.get("metrics_json", {})
            # Keep Clean-Pass / zero-unrouted low-DRC traces for SFT / LoRA.
            if m.get("unrouted_tasks", 1) == 0 and m.get("internal_drc_violations", 1) == 0:
                examples.append(
                    {
                        "messages": [
                            {
                                "role": "system",
                                "content": (
                                    "You are a PCB autorouter policy planner. Given board and net "
                                    "features, return ONLY a valid policy.v1 JSON object."
                                ),
                            },
                            {
                                "role": "user",
                                "content": json.dumps(rec["request"], separators=(",", ":")),
                            },
                            {
                                "role": "assistant",
                                "content": json.dumps(rec["policy"], separators=(",", ":")),
                            },
                        ]
                    }
                )
    if not examples:
        print(f"No clean-pass traces found in {traces_path}", file=sys.stderr)
        return 0
    split = max(1, int(len(examples) * 0.8)) if len(examples) > 1 else 1
    train_items = examples[:split]
    valid_items = examples[split:] if len(examples) > 1 else examples
    for name, items in (("train.jsonl", train_items), ("valid.jsonl", valid_items)):
        p = out_dir / name
        with p.open("w", encoding="utf-8") as out:
            for item in items:
                out.write(json.dumps(item) + "\n")
    print(
        f"Wrote {len(train_items)} train and {len(valid_items)} valid examples to {out_dir}\n"
        f"Train on Apple Silicon M4 with:\n"
        f"  python -m mlx_lm.lora --model <mlx-model> --train --data {out_dir} --iters 400"
    )
    return len(examples)


def run_server(host: str, port: int, mode: str, model_id: str | None, adapter: str | None) -> None:
    mlx_state: dict[str, Any] = {}
    if mode == "mlx":
        if not model_id:
            sys.exit("--model is required when --mode mlx")
        try:
            from mlx_lm import generate, load  # type: ignore
        except ImportError:
            sys.exit(
                "mlx-lm is not installed. Install it on Apple Silicon with: pip install mlx-lm\n"
                "Or run this sidecar with --mode heuristic for zero-dependency testing."
            )
        kwargs = {"adapter_path": adapter} if adapter else {}
        model, tokenizer = load(model_id, **kwargs)
        mlx_state = {"model": model, "tokenizer": tokenizer, "generate": generate}

    class Handler(BaseHTTPRequestHandler):
        def _send_json(self, code: int, obj: dict[str, Any]) -> None:
            raw = json.dumps(obj).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self) -> None:  # noqa: N802
            if self.path == "/health":
                self._send_json(200, {"ok": True, "mode": mode, "model": model_id})
            else:
                self._send_json(404, {"error": "not found"})

        def do_POST(self) -> None:  # noqa: N802
            if self.path not in ("/policy", "/rank-windows"):
                self._send_json(404, {"error": "not found"})
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except (TypeError, ValueError):
                self._send_json(400, {"error": "invalid Content-Length"})
                return
            if length < 0:
                self._send_json(400, {"error": "invalid Content-Length"})
                return
            if length > 16 * 1024 * 1024:
                self._send_json(413, {"error": "request body too large"})
                return
            raw = self.rfile.read(length) if length else b""
            try:
                req = json.loads(raw.decode("utf-8"))
                if self.path == "/rank-windows":
                    if mode == "mlx":
                        resp = rank_windows(req, provider=f"mlx:{model_id}", use_mlx_hook=True)
                    else:
                        resp = rank_windows(req)
                    self._send_json(200, resp)
                    return
                if mode == "heuristic":
                    resp = heuristic_policy(req)
                else:
                    tok = mlx_state["tokenizer"]
                    msgs = [
                        {
                            "role": "system",
                            "content": "Return ONLY a valid policy.v1 JSON object.",
                        },
                        {"role": "user", "content": json.dumps(req, separators=(",", ":"))},
                    ]
                    prompt = (
                        tok.apply_chat_template(msgs, tokenize=False, add_generation_prompt=True)
                        if hasattr(tok, "apply_chat_template")
                        else json.dumps(req)
                    )
                    out_text = mlx_state["generate"](
                        mlx_state["model"], tok, prompt=prompt, max_tokens=1024, verbose=False
                    )
                    resp = extract_json_object(out_text)
                    resp["provider"] = f"mlx:{model_id}"
                self._send_json(200, resp)
            except Exception as exc:  # noqa: BLE001
                self._send_json(500, {"error": str(exc)})

        def log_message(self, fmt: str, *args: Any) -> None:
            sys.stderr.write(f"[policy-sidecar] {fmt % args}\n")

    server = HTTPServer((host, port), Handler)
    print(
        f"[policy-sidecar] listening on http://{host}:{port}/policy and "
        f"http://{host}:{port}/rank-windows (mode={mode})",
        flush=True,
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


def main() -> int:
    ap = argparse.ArgumentParser(description="Local MLX / heuristic policy sidecar (policy.v1)")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8787)
    ap.add_argument("--mode", choices=["heuristic", "mlx"], default="heuristic")
    ap.add_argument("--model", default=None, help="HF or local MLX model path (for --mode mlx)")
    ap.add_argument("--adapter", default=None, help="Optional LoRA adapter directory")
    ap.add_argument("--prepare-lora-dataset", type=Path, default=None)
    ap.add_argument("--out-dir", type=Path, default=Path("benchmarks/runs/mlx_lora_data"))
    args = ap.parse_args()

    if args.prepare_lora_dataset is not None:
        count = prepare_lora_dataset(args.prepare_lora_dataset, args.out_dir)
        return 0 if count > 0 else 1

    run_server(args.host, args.port, args.mode, args.model, args.adapter)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
