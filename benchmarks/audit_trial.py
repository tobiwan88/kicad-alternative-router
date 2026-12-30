"""Replay a diagnostic two-pad trial on disposable copies with KiCad Python."""
import argparse
import json
from pathlib import Path
import shutil
import sys

from check_pair_pads import losses, verified_sites

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from copper_inventory import inventory
from kicad_board_io import audit_overlapping_drills, extract_fixed_copper
from kicad_route_e2e import run_drc
from pad_connectivity import pad_components
from signal_repair import copy_rules


def nm(row, key, positive=False):
    v = row[key + "_nm"]
    if type(v) is not int or abs(v) >= 2**31 or (positive and v <= 0):
        raise ValueError(f"Invalid KiCad dimension {key}")
    return v


def validate(trial, layers):
    if not trial["net"] or not trial["segments"]:
        raise ValueError("Empty trial")
    for s in trial["segments"]:
        ends = {(nm(s, p + "x"), nm(s, p + "y")) for p in ("a", "b")}
        if len(ends) != 2 or s["layer"] not in layers:
            raise ValueError("Invalid trace")
        nm(s, "width", True)
    for v in trial["vias"]:
        if (v["top_layer"], v["bottom_layer"]) != (0, len(layers)-1):
            raise ValueError("Only through vias can be replayed")
        nm(v, "x")
        nm(v, "y")
        if nm(v, "drill", True) >= nm(v, "diameter", True):
            raise ValueError("Invalid via")


def insert(api, board, trial):
    name = trial["net"]
    layers = {board.GetLayerName(i): i for i in board.GetEnabledLayers().CuStack()}
    validate(trial, layers)
    pads = [p for f in board.GetFootprints() for p in f.Pads() if p.GetNetname() == name]
    if len(pads) != 2 or any(t.GetNetname() == name for t in board.GetTracks()):
        raise ValueError("Expected an unrouted two-pad net")

    def point(row, prefix=""):
        return api.VECTOR2I(nm(row, prefix + "x"), nm(row, prefix + "y"))

    for pad in pads:
        if not any(pad.IsOnLayer(layers[s["layer"]]) and pad.HitTest(point(s, p))
                   for s in trial["segments"] for p in ("a", "b")):
            raise ValueError(f"No route endpoint on {pad.m_Uuid.AsString()}")
    for s in trial["segments"]:
        item = api.PCB_TRACK(board)
        item.SetLayer(layers[s["layer"]])
        item.SetStart(point(s, "a"))
        item.SetEnd(point(s, "b"))
        item.SetWidth(nm(s, "width"))
        item.SetNet(board.FindNet(name))
        board.Add(item)
    for v in trial["vias"]:
        item = api.PCB_VIA(board)
        item.SetPosition(point(v))
        item.SetWidth(nm(v, "diameter"))
        item.SetDrill(nm(v, "drill"))
        item.SetLayerPair(api.F_Cu, api.B_Cu)
        item.SetNet(board.FindNet(name))
        board.Add(item)


def inspect(api, path):
    board = api.LoadBoard(str(path))
    nets = {p.GetNetname() for fp in board.GetFootprints() for p in fp.Pads() if p.GetNetCode() > 0}
    groups = pad_components(board, nets)
    copper = inventory(*extract_fixed_copper(api, board, "keep"))
    drc = run_drc(path, path.with_suffix(".drc.json"), True, audit_overlapping_drills(api, board))
    sites = verified_sites(drc, drc["starved_thermal_count"])
    zones = {}
    for z in board.Zones():
        if not z.GetNetname():
            continue
        for layer in board.GetEnabledLayers().CuStack():
            if z.IsOnLayer(layer):
                count = z.GetFilledPolysList(layer).OutlineCount()
                key = "/".join([z.GetNetname(), board.GetLayerName(layer), z.m_Uuid.AsString()])
                zones[key] = dict(outlines=count, isolated=sum(bool(z.IsIsland(layer, i)) for i in range(count)))
    summary = {k: v for k, v in drc.items() if not k.startswith("_")}
    return groups, copper, sites, zones, summary


def audit(source, report, directory):
    import pcbnew as api

    data = json.loads(report.read_text())
    if source.resolve() != Path(data["input_pcb"]).resolve():
        raise ValueError("Report input mismatch")
    trial = data["router_metrics"]["phase6"]["early_trial"]
    target = trial["net"]
    directory = directory.resolve()
    directory.mkdir()
    base, candidate = [directory / name for name in ("base.kicad_pcb", "trial.kicad_pcb")]
    for path in (base, candidate):
        shutil.copyfile(source, path)
        copy_rules(source, path)
    board = api.LoadBoard(str(candidate))
    insert(api, board, trial)
    if not api.SaveBoard(str(candidate), board):
        raise ValueError("Could not save trial")
    copy_rules(source, candidate)
    old, copper, sites, zones, initial = inspect(api, base)
    new, replay, updated, filled, final = inspect(api, candidate)
    expected = inventory([dict(s, net_name=target, locked=False) for s in trial["segments"]],
                         [dict(v, net_name=target, locked=False, top_layer="F.Cu", bottom_layer="B.Cu")
                          for v in trial["vias"]])
    if replay != {**copper, **expected} or zones.keys() != filled.keys():
        raise ValueError("Serialized copper or zone identity mismatch")
    if len(old[target]) != 2 or len(new[target]) != 1:
        raise ValueError("Replay did not join the target pads")
    result = dict(net=target, before=initial, after=final, lost=losses(old, new), gained=losses(new, old),
                  thermal_added=sorted((updated-sites).elements()), thermal_removed=sorted((sites-updated).elements()),
                  zones_before=zones, zones_after=filled,
                  changed_zones=sorted(k for k in zones if zones[k] != filled[k]))
    (directory / "audit.json").write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("source", "report", "directory"):
        parser.add_argument(name, type=Path)
    result = audit(**vars(parser.parse_args()))
    print(json.dumps({k: v for k, v in result.items() if not k.startswith("zones_")}))
