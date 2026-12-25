# `constraints.v1` Schema Reference

Passed via `--constraints <file.json>` to `kicad-router`, `kicad-route-pcb`, or the KiCad 10 Action Plugin.
Validated strictly with `#[serde(deny_unknown_fields)]` — test any file with `kicad-router --validate-constraints <file.json>`.

```json
{
  "schema_version": "1.0",
  "incremental_mode": "full_reroute",
  "auto_diff_pairs": false,
  "stackup_override": null,
  "layer_rules": [
    {
      "layer": "In1.Cu",
      "role": "ground_plane",
      "strict": true,
      "ref_net": "/GND",
      "foreign_cost_mult": 20,
      "preferred_dir": "any"
    }
  ],
  "signal_rules": [
    {
      "net_match": "/SCL*",
      "allowed_layers": ["F.Cu", "B.Cu"],
      "preferred_layers": ["F.Cu"],
      "non_preferred_penalty": 28,
      "require_adjacent_ref_plane": "/GND",
      "max_vias": 2,
      "width_um": null,
      "clearance_um": null
    }
  ],
  "impedance_rules": [
    {
      "name": "usb_90",
      "kind": "differential",
      "target_ohm": 90.0,
      "nets": ["USB_DP", "USB_DM"],
      "net_match": null,
      "preferred_layers": ["F.Cu"],
      "ref_layer": "In1.Cu",
      "preferred_gap_um": 150.0
    }
  ],
  "diff_pairs": [
    {
      "name": "USB",
      "pos": "USB_DP",
      "neg": "USB_DM",
      "width_um": null,
      "gap_um": null,
      "max_skew_mm": 0.25,
      "allowed_layers": ["F.Cu", "B.Cu"],
      "preferred_layers": ["F.Cu"],
      "target_zdiff_ohm": 90.0
    }
  ],
  "length_match_groups": [
    {
      "name": "data_bus",
      "nets": ["D0", "D1", "D2", "D3"],
      "target_mm": null,
      "max_skew_mm": 0.25
    }
  ]
}
```

## Field Values & Enforcement Semantics
- `incremental_mode`: `"full_reroute"` (default), `"keep_locked"` (requires `--meta`), or `"keep_existing"`.
- `stackup_override`: optional array of `{"name": "F.Cu", "kind": "copper|dielectric|solder_mask", "thickness_nm": 35000, "epsilon_r": 1.0}`.
- `net_match`: exact net name, `*` glob, or `tag:ground|power|clock|diff_pair|analog|signal`. Unmatched patterns emit warnings.
- `role`: `"signal"`, `"ground_plane"`, `"power_plane"`, `"mixed"`.
  - `strict: true` is honored on `ground_plane` and `power_plane` (hard-blocks foreign routing outside bounded pad escapes; ignored on `signal`/`mixed`).
  - `ref_net`: plane net allowed on that layer (auto-inferred from dominant plane net / `/GND` / `GND` on `ground_plane` if omitted).
- `allowed_layers` and `require_adjacent_ref_plane` are **hard constraints** (intersected together; unknown layer names or empty intersections return an error). Only bounded `<= 2 * pitch` pad-escape stubs are permitted when a pad itself has no allowed layer.
- `preferred_layers` and `preferred_dir` (`"any"`, `"horizontal"`, `"vertical"`) are **soft cost biases** intersected with `require_adjacent_ref_plane`.
- `max_vias`: `0` hard-blocks via transitions; `> 0` multiplies via cost and flags any excess in `constraint_violations` and `warnings`.
- `width_um` / `clearance_um`: exact per-net grid profiles and DRC spatial margins are built for every override; `clearance_um` never weakens mandatory project/netclass minimum clearance.
- Impedance solver uses Hammerstad-Jensen (microstrip), IPC-2141A embedded microstrip (inner layer with single ref plane), continuous Wheeler/Wadell finite-thickness stripline, and edge-coupled differential formulas rounded to a 5 µm grid. Each solution carries `verified` and `status` (`"verified"`, `"uncoupled_fallback"`, `"layer_or_width_mismatch"`).
- Length matching deduplicates overlapping collinear segments before measuring, skips segments with interior T-junction branches, checks same-net meander self-clearance, and requires both `skew <= max_skew_mm` and (if specified) every member within `max_skew_mm` of `target_mm`.
