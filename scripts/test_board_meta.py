"""T22: pad shape-offset position, filled mask keepouts, exact graphic overlap.

Pure-Python: runs under standard `python3` with fake pcbnew objects, and also
under KiCad's bundled Python (no pcbnew import required by the module itself).
Clean-room MIT OR Apache-2.0.
"""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent))
import kicad_board_io as bio  # noqa: E402

MM = 1_000_000


def V(x, y):
    return SimpleNamespace(x=x, y=y)


class FixedVia(unittest.TestCase):
    def test_diameter_uses_via_top_layer(self):
        via = SimpleNamespace(
            IsLocked=lambda: True, Type=lambda: 11, GetPosition=lambda: V(0, 0),
            TopLayer=lambda: 4, BottomLayer=lambda: 6, GetNetname=lambda: "VCC",
            GetWidth=lambda layer: {4: 450000}[layer], GetDrillValue=lambda: 200000,
        )
        board = SimpleNamespace(GetTracks=lambda: [via], GetLayerName=str)
        api = SimpleNamespace(PCB_TRACE_T=10, PCB_VIA_T=11)
        _, vias = bio.extract_fixed_copper(api, board, "keep")
        self.assertEqual(vias[0]["diameter_nm"], 450000)


class FakeBBox:
    def __init__(self, x0, y0, x1, y1):
        self._x0, self._y0, self._x1, self._y1 = x0, y0, x1, y1

    def GetLeft(self):
        return self._x0

    def GetTop(self):
        return self._y0

    def GetRight(self):
        return self._x1

    def GetBottom(self):
        return self._y1

    def GetWidth(self):
        return self._x1 - self._x0

    def GetHeight(self):
        return self._y1 - self._y0


class FakeLayerSet:
    def __init__(self, layers):
        self._layers = set(layers)

    def Contains(self, layer):
        return layer in self._layers


def make_pcbnew():
    return SimpleNamespace(
        F_Cu=0, F_Mask=1, B_Cu=2, B_Mask=3,
        PAD_SHAPE_CIRCLE=0, PAD_SHAPE_RECT=1, PAD_SHAPE_OVAL=2, PAD_SHAPE_TRAPEZOID=3,
        PAD_SHAPE_ROUNDRECT=4, PAD_SHAPE_CHAMFERED_RECT=5, PAD_SHAPE_CUSTOM=6,
        PAD_ATTRIB_SMD=0, PAD_ATTRIB_PTH=1, PAD_ATTRIB_NPTH=2,
        PCB_SHAPE_T=5, PCB_TEXT_T=9, PCB_TRACE_T=10, PCB_VIA_T=11, PCB_ARC_T=12,
        SHAPE_T_SEGMENT=0, SHAPE_T_RECT=1, SHAPE_T_ARC=2, SHAPE_T_CIRCLE=3, SHAPE_T_POLY=4,
        SHAPE_POLY_SET=lambda: SimpleNamespace(),  # edge-cutout helper falls back to []
    )


class FakePad:
    def __init__(self, *, pos, shape_pos=None, offset=None, angle=0.0, size=(MM, MM),
                 shape=1, net="SIG", layers=(0,), number="1", drill=(0, 0), bbox=None,
                 shape_pos_noarg=False, attribute=0, zone_connection=None):
        self._zone_connection = zone_connection
        self._attribute = attribute
        self._pos, self._shape_pos, self._offset = V(*pos), shape_pos, offset
        self._angle, self._size, self._shape = angle, size, shape
        self._net, self._layers, self._number = net, layers, number
        self._drill, self._bbox, self._noarg = drill, bbox, shape_pos_noarg
        if shape_pos is None and offset is None:
            # No ShapePos at all (fallback must use GetPosition alone).
            pass

    def GetPosition(self):
        return self._pos

    def GetSize(self):
        return V(*self._size)

    def GetDrillSize(self):
        return V(*self._drill)

    def GetLayerSet(self):
        return FakeLayerSet(self._layers)

    def GetAttribute(self):
        return self._attribute

    def GetShape(self):
        return self._shape

    def GetNumber(self):
        return self._number

    def GetNetname(self):
        return self._net

    def GetNetCode(self):
        return 1 if self._net else 0

    def GetOrientationDegrees(self):
        return self._angle

    def GetBoundingBox(self):
        return self._bbox if self._bbox is not None else FakeBBox(
            self._pos.x - self._size[0] // 2, self._pos.y - self._size[1] // 2,
            self._pos.x + self._size[0] // 2, self._pos.y + self._size[1] // 2)

    # ShapePos present only when requested, mirroring KiCad 10's layer argument.
    def ShapePos(self, *args):
        if self._shape_pos is None:
            raise TypeError("no shape pos in this fake")
        if self._noarg and args:
            raise TypeError("no-arg only")
        return V(*self._shape_pos)

    def GetOffset(self):
        if self._offset is None:
            raise AttributeError("no offset")
        return V(*self._offset)

    def GetZoneConnection(self):
        if self._zone_connection is None:
            raise AttributeError("no zone connection")
        return self._zone_connection


class FakeRing:
    def __init__(self, pts):
        self._pts = pts

    def PointCount(self):
        return len(self._pts)

    def CPoint(self, i):
        return V(*self._pts[i])


class FakePolySet:
    def __init__(self, outlines, holes=None):
        self._outlines, self._holes = outlines, holes or [[] for _ in outlines]

    def OutlineCount(self):
        return len(self._outlines)

    def COutline(self, i):
        return FakeRing(self._outlines[i])

    def HoleCount(self, i):
        return len(self._holes[i])

    def CHole(self, i, j):
        return FakeRing(self._holes[i][j])


class FakeShape:
    def __init__(self, *, layer, shape=4, outlines=None, holes=None, filled=True,
                 center=None, radius=0, width=10_000, bbox=None, uuid=None):
        self._layer, self._shape, self._filled = layer, shape, filled
        self._uuid = uuid
        self.m_Uuid = uuid
        self._poly = FakePolySet(outlines or [], holes) if outlines else FakePolySet([])
        self._center, self._radius, self._width, self._bbox = center, radius, width, bbox

    def Type(self):
        return 5

    def GetLayer(self):
        return self._layer

    def GetUUID(self):
        return self._uuid

    def GetShape(self):
        return self._shape

    def IsSolidFill(self):
        return self._filled

    def GetWidth(self):
        return self._width

    def GetNetCode(self):
        return 0

    def GetNetname(self):
        return ""

    def GetPolyShape(self):
        return self._poly

    def GetCenter(self):
        return V(*self._center) if self._center else V(0, 0)

    def GetStart(self):
        return V(*self._center) if self._center else V(0, 0)

    def GetRadius(self):
        return self._radius

    def GetBoundingBox(self):
        if self._bbox is not None:
            return self._bbox
        if self._center and self._radius:
            r = self._radius + self._width // 2
            return FakeBBox(self._center[0] - r, self._center[1] - r, self._center[0] + r, self._center[1] + r)
        pts = [p for ring in self._poly._outlines for p in ring]
        xs = [p[0] for p in pts] or [0]
        ys = [p[1] for p in pts] or [0]
        return FakeBBox(min(xs), min(ys), max(xs), max(ys))


class FakeFootprint:
    def __init__(self, ref, pads=(), graphics=()):
        self._ref, self._pads, self._graphics = ref, list(pads), list(graphics)

    def GetReference(self):
        return self._ref

    def Pads(self):
        return list(self._pads)

    def GraphicalItems(self):
        return list(self._graphics)

    def IsNetTie(self):
        return False


class FakeZone:
    def __init__(self, *, net="GND", is_rule_area=False, thermal_gap=0, thermal_width=0,
                 min_thickness=0, priority=None, priority_fallback=None, pad_connection=None,
                 outline=((0, 0), (10 * MM, 0), (10 * MM, 10 * MM), (0, 10 * MM)), clearance=200_000):
        self._pad_connection = pad_connection
        self._net, self._ko = net, is_rule_area
        self._gap, self._width, self._min_th = thermal_gap, thermal_width, min_thickness
        self._priority, self._priority_fb = priority, priority_fallback
        self._outline, self._clr = [list(outline)], clearance

    def GetLayerSet(self):
        return FakeLayerSet((0,))

    def GetLayer(self):
        return 0

    def GetIsRuleArea(self):
        return self._ko

    def GetDoNotAllowTracks(self):
        return False

    def GetDoNotAllowVias(self):
        return False

    def GetDoNotAllowPads(self):
        return False

    def GetMinThickness(self):
        return self._min_th

    def GetLocalClearance(self):
        return self._clr

    def GetNetname(self):
        return self._net

    def Outline(self):
        return FakePolySet(self._outline)

    def GetThermalReliefGap(self):
        return self._gap

    def GetThermalReliefWidth(self):
        return self._width

    def GetPriority(self):
        if self._priority_fb is None:
            raise AttributeError("no GetPriority")
        return self._priority_fb

    def GetPadConnection(self):
        if self._pad_connection is None:
            raise AttributeError("no pad connection")
        return self._pad_connection


def _zone_with_assigned_priority(zone, value):
    zone.GetAssignedPriority = lambda: value
    return zone


class FakeBoard:
    def __init__(self, footprints=(), drawings=(), zones=(), file_name=None):
        self._fps, self._drawings = list(footprints), list(drawings)
        self._zones, self._file_name = list(zones), file_name
        self._names = {0: "F.Cu", 1: "F.Mask", 2: "B.Cu", 3: "B.Mask"}

    def GetFileName(self):
        return self._file_name or ""

    def GetDesignSettings(self):
        return SimpleNamespace(
            m_MinClearance=200_000, m_TrackMinWidth=150_000, m_CopperEdgeClearance=500_000,
            m_HoleClearance=250_000, m_HoleToHoleMin=500_000, m_ViasMinSize=500_000,
            m_MinThroughDrill=300_000, m_ViasMinAnnularWidth=100_000)

    def GetEnabledLayers(self):
        return SimpleNamespace(CuStack=lambda: [0, 2])

    def GetFootprints(self):
        return list(self._fps)

    def GetDrawings(self):
        return list(self._drawings)

    def Zones(self):
        return list(self._zones)

    def GetTracks(self):
        return []

    def GetLayerName(self, layer):
        return self._names.get(layer, "undefined")

    def GetBoardEdgesBoundingBox(self):
        return FakeBBox(0, 0, 100 * MM, 100 * MM)


def meta(board, pcb_path=None):
    return bio.extract_board_meta(make_pcbnew(), board, pcb_path, "all")


def keepouts(result, layer=None):
    out = [z for z in result["zones"] if z["is_keepout"] and z["do_not_allow_tracks"] and z["do_not_allow_vias"]]
    return [z for z in out if layer is None or z["layer"] == layer]


class PadPositionTests(unittest.TestCase):
    def test_shapepos_wins_over_raw_position_and_drill_preserved(self):
        pad = FakePad(pos=(10 * MM, 5 * MM), shape_pos=(10 * MM + 200_000, 5 * MM - 100_000))
        board = FakeBoard([FakeFootprint("J1", [pad])])
        (p,) = meta(board)["pads"]
        self.assertEqual((p["x_nm"], p["y_nm"]), (10 * MM + 200_000, 5 * MM - 100_000))
        self.assertEqual((p["drill_x_nm"], p["drill_y_nm"]), (10 * MM, 5 * MM))

    def test_shapepos_noarg_binding(self):
        pad = FakePad(pos=(0, 0), shape_pos=(300_000, 400_000), shape_pos_noarg=True)
        board = FakeBoard([FakeFootprint("J1", [pad])])
        (p,) = meta(board)["pads"]
        self.assertEqual((p["x_nm"], p["y_nm"]), (300_000, 400_000))

    def test_fallback_rotated_offset(self):
        # y-down rotation: offset (200k, 0) at 90deg -> (0, -200k).
        pad = FakePad(pos=(10 * MM, 5 * MM), offset=(200_000, 0), angle=90.0)
        pad.ShapePos = None  # no ShapePos at all
        board = FakeBoard([FakeFootprint("J1", [pad])])
        (p,) = meta(board)["pads"]
        self.assertAlmostEqual(p["x_nm"], 10 * MM, delta=1)
        self.assertAlmostEqual(p["y_nm"], 5 * MM - 200_000, delta=1)
        self.assertEqual((p["drill_x_nm"], p["drill_y_nm"]), (10 * MM, 5 * MM))

        pad45 = FakePad(pos=(10 * MM, 5 * MM), offset=(200_000, 0), angle=45.0)
        pad45.ShapePos = None
        board45 = FakeBoard([FakeFootprint("J1", [pad45])])
        (p45,) = meta(board45)["pads"]
        self.assertAlmostEqual(p45["x_nm"], 10 * MM + 141_421, delta=1)
        self.assertAlmostEqual(p45["y_nm"], 5 * MM - 141_421, delta=1)

    def test_offset_smd_moves_but_offset_pth_keeps_drill_centre(self):
        smd = FakePad(pos=(10 * MM, 5 * MM), shape_pos=(10 * MM + 200_000, 5 * MM - 100_000),
                      drill=(0, 0), number="1")
        pth = FakePad(pos=(20 * MM, 5 * MM), shape_pos=(20 * MM + 200_000, 5 * MM - 100_000),
                      drill=(800_000, 800_000), attribute=1, number="2")
        board = FakeBoard([FakeFootprint("J1", [smd, pth])])
        pads = {p["pad_num"]: p for p in meta(board)["pads"]}
        self.assertEqual((pads["1"]["x_nm"], pads["1"]["y_nm"]),
                         (10 * MM + 200_000, 5 * MM - 100_000))
        self.assertEqual((pads["1"]["drill_x_nm"], pads["1"]["drill_y_nm"]), (10 * MM, 5 * MM))
        self.assertEqual((pads["2"]["x_nm"], pads["2"]["y_nm"]), (20 * MM, 5 * MM))
        self.assertEqual((pads["2"]["drill_x_nm"], pads["2"]["drill_y_nm"]), (20 * MM, 5 * MM))
        self.assertEqual(pads["2"]["drill_nm"], 800_000)

    def test_custom_pad_keeps_bbox_sizing(self):
        bbox = FakeBBox(9 * MM, 4 * MM, 13 * MM, 7 * MM)
        pad = FakePad(pos=(11 * MM, 5 * MM), shape_pos=(11 * MM, 5 * MM), shape=6, bbox=bbox)
        board = FakeBoard([FakeFootprint("U12", [pad])])
        (p,) = meta(board)["pads"]
        self.assertEqual((p["x_nm"], p["y_nm"]), (11 * MM, 5 * MM))
        self.assertGreaterEqual(p["sx_nm"], 4 * MM)
        self.assertEqual(p["shape"], "custom")


class MaskKeepoutTests(unittest.TestCase):
    def test_filled_board_fmask_circle_emits_fcu_keepout(self):
        circle = FakeShape(layer=1, shape=3, center=(50 * MM, 50 * MM), radius=2_700_000, width=150_000)
        board = FakeBoard(drawings=[circle])
        zones = keepouts(meta(board), "F.Cu")
        self.assertEqual(len(zones), 1)
        pts = zones[0]["outline_nm"]
        self.assertGreaterEqual(len(pts), 32)
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        self.assertAlmostEqual(max(xs) - min(xs), 5_550_000, delta=20_000)
        self.assertAlmostEqual(max(ys) - min(ys), 5_550_000, delta=20_000)

    def test_filled_fp_bmask_circle_emits_bcu_keepout(self):
        circle = FakeShape(layer=3, shape=3, center=(20 * MM, 20 * MM), radius=MM, width=100_000)
        board = FakeBoard([FakeFootprint("U1", graphics=[circle])])
        zones = keepouts(meta(board), "B.Cu")
        self.assertEqual(len(zones), 1)
        self.assertTrue(zones[0]["outline_nm"])

    def test_unfilled_mask_circle_emits_nothing(self):
        circle = FakeShape(layer=1, shape=3, center=(50 * MM, 50 * MM), radius=2_700_000, filled=False)
        board = FakeBoard(drawings=[circle])
        self.assertEqual(keepouts(meta(board)), [])


class GraphicDedupTests(unittest.TestCase):
    def test_filled_fmask_circle_over_netless_npth_emits_one_fcu_keepout(self):
        circle = FakeShape(layer=1, shape=3, center=(50 * MM, 50 * MM), radius=2_700_000, width=150_000)
        npth = FakePad(pos=(50 * MM, 50 * MM), shape_pos=(50 * MM, 50 * MM), net="",
                       attribute=2, drill=(MM, MM), layers=(0,), shape=0)
        board = FakeBoard([FakeFootprint("FID1", [npth])], drawings=[circle])
        self.assertEqual(len(keepouts(meta(board), "F.Cu")), 1)

    def test_duplicate_identical_copper_graphics_emit_one_keepout(self):
        outline = [[10 * MM, 10 * MM], [20 * MM, 10 * MM], [20 * MM, 20 * MM], [10 * MM, 20 * MM]]
        hole = [[14 * MM, 14 * MM], [16 * MM, 14 * MM], [16 * MM, 16 * MM], [14 * MM, 16 * MM]]

        def make(uuid=None):
            return FakeShape(layer=0, shape=4, outlines=[outline], holes=[[hole]], uuid=uuid)

        same = make(uuid="uuid-same")
        cases = {
            "same_item_listed_twice": [same, same],
            "identical_distinct_items": [make(), make()],
            "same_uuid_distinct_items": [make(uuid="uuid-dup"), make(uuid="uuid-dup")],
        }
        for label, drawings in cases.items():
            with self.subTest(label=label):
                board = FakeBoard(drawings=drawings)
                zones = keepouts(meta(board), "F.Cu")
                self.assertEqual(len(zones), 1)
                self.assertEqual(zones[0]["outline_nm"], outline)
                self.assertEqual(zones[0]["holes_nm"], [hole])


L_SHAPE = [[0, 0], [10 * MM, 0], [10 * MM, 4 * MM], [4 * MM, 4 * MM], [4 * MM, 10 * MM], [0, 10 * MM]]


def board_with_l_and_pad(pad_xy, pad_size=(MM, MM), layer=0):
    graphic = FakeShape(layer=layer, shape=4, outlines=[L_SHAPE])
    pad = FakePad(pos=pad_xy, shape_pos=pad_xy, size=pad_size, layers=(layer,), shape=1)
    return FakeBoard([FakeFootprint("U1", [pad], [graphic])])


class ExactOverlapTests(unittest.TestCase):
    def test_pad_in_l_notch_aabb_hits_but_shape_misses_emits(self):
        # Pad spans x 6.5-7.5mm, y 6.5-7.5mm: inside L's AABB, in the notch,
        # 2.5mm from either L edge (>> 0.2mm clearance).
        result = meta(board_with_l_and_pad((7 * MM, 7 * MM)))
        zones = keepouts(result, "F.Cu")
        self.assertEqual(len(zones), 1)
        self.assertEqual(zones[0]["outline_nm"], L_SHAPE)

    def test_pad_truly_hitting_l_shape_is_skipped(self):
        result = meta(board_with_l_and_pad((2 * MM, 2 * MM)))
        self.assertEqual(keepouts(result, "F.Cu"), [])

    def test_pad_in_ring_hole_emits(self):
        outline = [[0, 0], [10 * MM, 0], [10 * MM, 10 * MM], [0, 10 * MM]]
        hole = [[4 * MM, 4 * MM], [6 * MM, 4 * MM], [6 * MM, 6 * MM], [4 * MM, 6 * MM]]
        graphic = FakeShape(layer=0, shape=4, outlines=[outline], holes=[[hole]])
        pad = FakePad(pos=(5 * MM, 5 * MM), shape_pos=(5 * MM, 5 * MM), size=(800_000, 800_000), shape=0)
        board = FakeBoard([FakeFootprint("U1", [pad], [graphic])])
        zones = keepouts(meta(board), "F.Cu")
        self.assertEqual(len(zones), 1)
        self.assertEqual(zones[0]["holes_nm"], [hole])

    def test_filled_mask_rect_over_pad_skipped_but_notch_rect_emitted(self):
        over = FakeShape(layer=1, shape=4, outlines=[[[0, 0], [4 * MM, 0], [4 * MM, 4 * MM], [0, 4 * MM]]])
        pad = FakePad(pos=(2 * MM, 2 * MM), shape_pos=(2 * MM, 2 * MM), layers=(0,))
        board = FakeBoard([FakeFootprint("U1", [pad], [over])])
        self.assertEqual(keepouts(meta(board), "F.Cu"), [])

    def test_rotated_rect_uses_poly_shape_not_bbox(self):
        diamond = [[5 * MM, 0], [10 * MM, 5 * MM], [5 * MM, 10 * MM], [0, 5 * MM]]
        item = FakeShape(layer=0, shape=1, outlines=[diamond],
                         bbox=FakeBBox(0, 0, 10 * MM, 10 * MM))
        cands = bio.shape_graphic_candidates(make_pcbnew(), item, 0)
        self.assertEqual(len(cands), 1)
        self.assertEqual(cands[0][0], diamond)

    def test_helpers_directly(self):
        pad = {"x_nm": 7 * MM, "y_nm": 7 * MM, "sx_nm": MM, "sy_nm": MM,
               "shape": "rect", "angle_deg": 0.0, "net_name": "SIG", "layer_names": ["F.Cu"]}
        self.assertFalse(bio.pad_overlaps_graphic_nm(pad, L_SHAPE, [], 200_000))
        pad["x_nm"] = 2 * MM
        pad["y_nm"] = 2 * MM
        self.assertTrue(bio.pad_overlaps_graphic_nm(pad, L_SHAPE, [], 200_000))


class TuningProfileAndThermalTests(unittest.TestCase):
    def _h616_pro(self, directory: Path):
        pro = {
            "tuning_profiles": {
                "tuning_profiles_impedance_geometric": [
                    {
                        "profile_name": "DDR3_SINGLE",
                        "enable_time_domain_tuning": True,
                        "via_prop_delay": 7000000,
                        "layer_entries": [
                            {"signal_layer": "F.Cu", "delay": 6000000, "width": 107200, "diff_pair_gap": 0},
                            {"signal_layer": "In2.Cu", "delay": 7100000, "width": 106400, "diff_pair_gap": 0},
                            {"signal_layer": "B.Cu", "delay": 6000000, "width": 107200, "diff_pair_gap": 0},
                        ],
                    },
                    {
                        "profile_name": "DDR3_DIFF",
                        "enable_time_domain_tuning": True,
                        "via_prop_delay": 7000000,
                        "layer_entries": [
                            {"signal_layer": "F.Cu", "delay": 6000000, "width": 102100, "diff_pair_gap": 329900},
                        ],
                    },
                ]
            },
            "net_settings": {
                "classes": [
                    {"name": "DDR3_ADDR", "tuning_profile": "DDR3_SINGLE"},
                    {"name": "DDR3_DIFF", "tuning_profile": "DDR3_DIFF"},
                    {"name": "Default", "tuning_profile": ""},
                ]
            },
        }
        path = directory / "board.kicad_pro"
        path.write_text(json.dumps(pro), encoding="utf-8")
        return path

    def test_kicad_pro_tuning_profiles_h616_units(self):
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            self._h616_pro(d)
            pcb = d / "board.kicad_pcb"
            pcb.write_text("(kicad_pcb)", encoding="utf-8")
            result = meta(FakeBoard(), pcb_path=pcb)
        profiles = result["tuning_profiles"]
        self.assertEqual(len(profiles), 2)
        p0 = profiles[0]
        self.assertEqual(p0["profile_name"], "DDR3_SINGLE")
        self.assertTrue(p0["enable_time_domain_tuning"])
        self.assertEqual(p0["via_prop_delay_fs_per_mm"], 7000)
        self.assertEqual(p0["layer_entries"][0],
                         {"signal_layer": "F.Cu", "delay_fs_per_mm": 6000,
                          "width_nm": 107200, "diff_pair_gap_nm": 0})
        self.assertEqual(p0["layer_entries"][1]["delay_fs_per_mm"], 7100)
        self.assertEqual(profiles[1]["layer_entries"][0]["diff_pair_gap_nm"], 329900)
        self.assertEqual(result["netclass_tuning_profiles"],
                         {"DDR3_ADDR": "DDR3_SINGLE", "DDR3_DIFF": "DDR3_DIFF"})

    def test_kicad_pro_via_getfilename_and_missing_or_malformed(self):
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            self._h616_pro(d)
            board = FakeBoard(file_name=str(d / "board.kicad_pcb"))
            result = meta(board)
            self.assertEqual(result["tuning_profiles"][0]["profile_name"], "DDR3_SINGLE")
        # Missing -> [] / {}
        missing = meta(FakeBoard(), pcb_path=Path("/nonexistent/board.kicad_pcb"))
        self.assertEqual(missing["tuning_profiles"], [])
        self.assertEqual(missing["netclass_tuning_profiles"], {})
        # Malformed -> [] / {}
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            (d / "bad.kicad_pro").write_text("{not json", encoding="utf-8")
            (d / "bad.kicad_pcb").write_text("(kicad_pcb)", encoding="utf-8")
            bad = meta(FakeBoard(), pcb_path=d / "bad.kicad_pcb")
            self.assertEqual(bad["tuning_profiles"], [])
            self.assertEqual(bad["netclass_tuning_profiles"], {})

    def test_zone_thermal_metadata(self):
        z1 = _zone_with_assigned_priority(
            FakeZone(net="GND", thermal_gap=508_000, thermal_width=254_000,
                     min_thickness=254_000), 3)
        z2 = FakeZone(net="VCC", thermal_gap=100_000, thermal_width=50_000,
                      min_thickness=80_000, priority_fallback=7)
        # z2 has no GetAssignedPriority; GetPriority fallback must be used.
        result = meta(FakeBoard(zones=[z1, z2]))
        zones = {z["net_name"]: z for z in result["zones"] if not z["is_keepout"]}
        self.assertEqual(zones["GND"]["thermal_gap_nm"], 508_000)
        self.assertEqual(zones["GND"]["thermal_bridge_width_nm"], 254_000)
        self.assertEqual(zones["GND"]["min_thickness_nm"], 254_000)
        self.assertEqual(zones["GND"]["priority"], 3)
        self.assertEqual(zones["GND"]["thermal_min_spokes"], 2)
        self.assertEqual(zones["VCC"]["priority"], 7)
        self.assertEqual(zones["VCC"]["thermal_min_spokes"], 2)

    def test_zone_without_thermal_methods_defaults(self):
        class BareZone(FakeZone):
            pass

        z = BareZone(net="GND")
        # Remove thermal getters by shadowing with raising callables is covered
        # by defaults path in zone_thermal_fields via a bare object:
        fields = bio.zone_thermal_fields(object())
        self.assertEqual(fields, {"thermal_gap_nm": 0, "thermal_bridge_width_nm": 0,
                                  "min_thickness_nm": 0, "priority": 0, "thermal_min_spokes": 2,
                                  "pad_connection": "thermal"})
        result = meta(FakeBoard(zones=[z]))
        zone = [zz for zz in result["zones"] if not zz["is_keepout"]][0]
        self.assertEqual(zone["thermal_min_spokes"], 2)
        self.assertEqual(zone["pad_connection"], "thermal")

    def test_zone_pad_connection_mapping(self):
        cases = [(-1, "inherited"), (0, "none"), (1, "thermal"), (2, "solid"),
                 (3, "tht_thermal"), ("solid", "solid"), ("THT_THERMAL", "tht_thermal"),
                 ("bogus", "thermal"), (99, "thermal")]
        zones = [FakeZone(net=f"Z{i}", pad_connection=value)
                 for i, (value, _) in enumerate(cases)]
        result = meta(FakeBoard(zones=zones))
        got = {z["net_name"]: z["pad_connection"] for z in result["zones"] if not z["is_keepout"]}
        for i, (_, want) in enumerate(cases):
            self.assertEqual(got[f"Z{i}"], want)

    def test_footprint_connection_only_overrides_inherited_pads(self):
        fp = FakePad(pos=(0, 0), zone_connection=2)
        for value, expected in [(-1, "solid"), (0, "none"), (1, "thermal")]:
            pad = FakePad(pos=(0, 0), zone_connection=value)
            self.assertEqual(bio.pad_thermal_fields(pad, fp)["zone_connection"], expected)

    def test_pad_zone_connection_mapping(self):
        pads = [FakePad(pos=(MM, MM), zone_connection=v, number=str(i))
                for i, v in enumerate([-1, 0, 2, "thermal", "bogus"])]
        pads.append(FakePad(pos=(2 * MM, MM), number="9"))
        result = meta(FakeBoard([FakeFootprint("J1", pads)]))
        got = [p["zone_connection"] for p in result["pads"]]
        self.assertEqual(got, ["inherited", "none", "solid", "thermal", "inherited", "inherited"])

    def test_kicad10_pad_thermal_overrides(self):
        pad = FakePad(pos=(MM, MM), zone_connection=2, number="4")
        pad.GetLocalZoneConnection = lambda: 1
        pad.GetLocalThermalGapOverride = lambda: 300_000
        pad.GetLocalThermalSpokeWidthOverride = lambda: 400_000
        pad.GetThermalSpokeAngleDegrees = lambda: 0.0
        row = meta(FakeBoard([FakeFootprint("J6", [pad])]))["pads"][0]
        self.assertEqual(row["zone_connection"], "thermal")
        self.assertEqual(row["thermal_gap_nm"], 300_000)
        self.assertEqual(row["thermal_bridge_width_nm"], 400_000)
        self.assertEqual(row["thermal_spoke_angle_deg"], 0.0)

    def test_pad_thermal_fallback_and_inheritance(self):
        inherited = {"zone_connection": "inherited"}
        self.assertEqual(bio.pad_thermal_fields(object()), inherited)
        pad = SimpleNamespace(GetLocalThermalGapOverride=lambda: None,
                              GetLocalThermalSpokeWidthOverride=lambda: 0,
                              GetThermalSpokeAngleDegrees=lambda: float("nan"))
        self.assertEqual(bio.pad_thermal_fields(pad), inherited)
        legacy = SimpleNamespace(GetZoneConnection=lambda: 1, GetThermalGap=lambda: 500_000,
                                 GetLocalSpokeWidthOverride=lambda: MM,
                                 GetThermalSpokeAngle=lambda: SimpleNamespace(AsDegrees=lambda: 45.0))
        self.assertEqual(bio.pad_thermal_fields(legacy), {
            "zone_connection": "thermal", "thermal_gap_nm": 500_000,
            "thermal_bridge_width_nm": MM, "thermal_spoke_angle_deg": 45.0,
        })

    def test_kicad_pro_fallback_after_malformed_first_candidate(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            bad = root / "bad"
            good = root / "good"
            bad.mkdir()
            good.mkdir()
            (bad / "board.kicad_pro").write_text("{not json", encoding="utf-8")
            (bad / "board.kicad_pcb").write_text("(kicad_pcb)", encoding="utf-8")
            (good / "board.kicad_pro").write_text(json.dumps({
                "tuning_profiles": {"tuning_profiles_impedance_geometric": [{
                    "profile_name": "GOOD", "enable_time_domain_tuning": True,
                    "layer_entries": [{"signal_layer": "F.Cu", "delay": 6000}]}]},
            }), encoding="utf-8")
            board = FakeBoard(file_name=str(good / "board.kicad_pcb"))
            profiles, _ = bio.parse_tuning_profiles(board, bad / "board.kicad_pcb")
            self.assertEqual([p["profile_name"] for p in profiles], ["GOOD"])

    def test_emits_explicit_is_npth_flag_for_npth_vs_pth(self):
        api = make_pcbnew()
        pth = FakePad(pos=(0, 0), drill=(MM, MM), layers=(0, 2), attribute=api.PAD_ATTRIB_PTH)
        npth = FakePad(pos=(2 * MM, 0), drill=(MM, MM), size=(2 * MM, 2 * MM), layers=(), attribute=api.PAD_ATTRIB_NPTH)
        fp = SimpleNamespace(GetReference=lambda: "H1", Pads=lambda: [pth, npth], GetLocalClearance=lambda: 0)
        board = FakeBoard(footprints=[fp])
        meta = bio.extract_board_meta(api, board, None, "none")
        self.assertEqual([p["is_npth"] for p in meta["pads"]], [False, True])


if __name__ == "__main__":
    unittest.main(verbosity=2)
