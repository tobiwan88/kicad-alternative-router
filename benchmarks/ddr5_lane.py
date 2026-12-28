"""Generate a diagnostic DQ5..7 escape assignment from KiCad geometry (NumPy)."""
import json
import sys

from lane_path import route


def proposal(obstacles):
    lanes = {"DQ5", "DQ6", "DQ7"}
    fixed, original = [], []
    for item in obstacles:
        (original if item[0] in lanes and not item[1].startswith("pad") else fixed).append(item)
    if any(item[0] == "DQ7" for item in original):
        raise ValueError("Expected unassigned DQ7")
    result = []
    exits = [("DQ6", 147.673, [148.26, 94.149]), ("DQ5", 148.173, [149.2263, 95.2507]),
             ("DQ7", 148.673, [149.3406, 95.808])]
    for net, _, via in exits:
        result.append([net, "via", via, via, .225])

    def connect(net, layer, start, end):
        points = route(fixed + result, net, layer, start, end)
        if len(points) < 2:
            raise ValueError(f"No sampled escape for {net} on {layer}")
        result.extend([net, layer, a, b, .06] for a, b in zip(points, points[1:]))

    for net, x, via in exits:
        connect(net, "B.Cu", [x, 98.699], via)
    for net, layer, a, b, radius in original:
        if net == "DQ6" and (layer == "In2.Cu" or (layer == "via" and a[1] < 92)):
            owner = "DQ6" if layer == "via" and a[1] < 86 else "DQ7"
            result.append([owner, layer, a, b, radius])
    connect("DQ6", "In4.Cu", exits[0][2], [153.9126, 84.5065])
    connect("DQ5", "F.Cu", exits[1][2], [152.826, 87.648])
    connect("DQ7", "F.Cu", exits[2][2], [152.6553, 89.5357])
    connect("DQ7", "F.Cu", [152.4267, 87.2497], [152.826, 86.85])
    result.extend(item for item in original if item[:2] == ["DQ6", "F.Cu"] and item[2][1] < 86)
    return result


if __name__ == "__main__":
    print(json.dumps(proposal(json.load(sys.stdin))))
