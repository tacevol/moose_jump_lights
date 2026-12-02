"""Generate the v2 board outline and place the mechanically fixed parts.

Run inside KiCad's snap environment (pcbnew Python module):
  snap run --shell kicad.kicad-cli -c 'python3 hw/v2/kicad/scripts/place_fixed_parts.py'

Coordinates follow hw/v2/parts_and_pinmap.md: x = distance from the USB end,
"tab edge" = the long edge with the two tabs. In KiCad the board sits at
(X0, Y0) with the tab edge at the bottom (larger y), viewed from the top face.
Re-running overwrites moose_lights_v2.kicad_pcb, so only use it before routing.
"""
import os, sys
sys.path.insert(0, os.path.join(os.environ.get("SNAP", ""), "usr/lib/python3/dist-packages"))
import pcbnew
from pcbnew import FromMM as mm, VECTOR2I, ToMM

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "moose_lights_v2.kicad_pcb")
FPDIR = os.path.join(os.environ.get("SNAP", "/usr"), "usr/share/kicad/footprints")

# ---- measured dimensions (mm) [cal] = calipers, [~] = from photos ----
L, W = 37.6, 13.25            # body [cal]
TAB_L, TAB_OUT = 3.0, 5.5     # tabs, flush with each end [cal]
X0, Y0 = 100.0, 100.0         # board top-left (USB end, non-tab edge)
TAB_EDGE = Y0 + W             # y of the tab edge

def P(x, from_tab):           # board coords -> KiCad coords
    return X0 + x, TAB_EDGE - from_tab

board = pcbnew.BOARD()
board.SetCopperLayerCount(4)

def seg(a, b, layer=pcbnew.Edge_Cuts, width=0.05):
    s = pcbnew.PCB_SHAPE(board); s.SetShape(pcbnew.SHAPE_T_SEGMENT)
    s.SetStart(VECTOR2I(mm(a[0]), mm(a[1]))); s.SetEnd(VECTOR2I(mm(b[0]), mm(b[1])))
    s.SetLayer(layer); s.SetWidth(mm(width)); board.Add(s)

def rect(x1, y1, x2, y2, layer, label=None, width=0.05):
    pts = [(x1, y1), (x2, y1), (x2, y2), (x1, y2)]
    for i in range(4): seg(pts[i], pts[(i + 1) % 4], layer, width)
    if label:
        t = pcbnew.PCB_TEXT(board); t.SetText(label); t.SetLayer(layer)
        t.SetPosition(VECTOR2I(mm((x1 + x2) / 2), mm((y1 + y2) / 2)))
        t.SetTextSize(VECTOR2I(mm(0.5), mm(0.5))); t.SetTextThickness(mm(0.07)); board.Add(t)

# ---- outline: body + two tabs hanging off the tab edge ----
outline = [
    (X0, Y0), (X0 + L, Y0), (X0 + L, TAB_EDGE + TAB_OUT), (X0 + L - TAB_L, TAB_EDGE + TAB_OUT),
    (X0 + L - TAB_L, TAB_EDGE), (X0 + TAB_L, TAB_EDGE), (X0 + TAB_L, TAB_EDGE + TAB_OUT),
    (X0, TAB_EDGE + TAB_OUT),
]
for i in range(len(outline)): seg(outline[i], outline[(i + 1) % len(outline)])

# ---- footprint helpers ----
def load(lib, name, ref, value):
    fp = pcbnew.FootprintLoad(os.path.join(FPDIR, lib + ".pretty"), name)
    fp.SetFPID(pcbnew.LIB_ID(lib, name)); fp.SetReference(ref); fp.SetValue(value)
    board.Add(fp); return fp

def fab_bbox(fp):
    layer = pcbnew.B_Fab if fp.IsFlipped() else pcbnew.F_Fab
    box = None
    for it in fp.GraphicalItems():
        if it.GetLayer() == layer and it.GetClass() != "PCB_TEXT" and "TEXT" not in it.GetClass():
            b = it.GetBoundingBox()
            if box is None: box = b
            else: box.Merge(b)
    return box

def place(fp, rot, flip, anchor):
    """anchor = dict with any of xmin/xmax/ymin/ymax/xc/yc (KiCad mm) for the Fab body."""
    fp.SetPosition(VECTOR2I(0, 0)); fp.SetOrientationDegrees(rot)
    if flip: fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
    b = fab_bbox(fp)
    x1, x2, y1, y2 = ToMM(b.GetLeft()), ToMM(b.GetRight()), ToMM(b.GetTop()), ToMM(b.GetBottom())
    dx = dy = 0.0
    if "xmin" in anchor: dx = anchor["xmin"] - x1
    if "xmax" in anchor: dx = anchor["xmax"] - x2
    if "xc" in anchor: dx = anchor["xc"] - (x1 + x2) / 2
    if "ymin" in anchor: dy = anchor["ymin"] - y1
    if "ymax" in anchor: dy = anchor["ymax"] - y2
    if "yc" in anchor: dy = anchor["yc"] - (y1 + y2) / 2
    fp.SetPosition(VECTOR2I(mm(dx), mm(dy))); fp.SetLocked(True)
    return fp

def pad_xy(fp, num):
    p = [p for p in fp.Pads() if p.GetNumber() == num][0].GetPosition()
    return ToMM(p.x), ToMM(p.y)

# J1 USB-C, top face: mating face overhangs the USB end by 0.40 [cal]; ~5.1 mm from tab edge [~]
j1 = load("Connector_USB", "USB_C_Receptacle_HRO_TYPE-C-31-M-12", "J1", "USB-C 16P (placeholder: HRO TYPE-C-31-M-12)")
place(j1, -90, False, {"xmin": X0 - 0.40, "yc": P(0, 5.1)[1]})
assert pad_xy(j1, "A1")[0] > X0, "USB-C faces the wrong way"

# S1 side-push button, top face: plunger overhangs the far end by 0.38 [cal]; ~3.7 mm from tab edge [~]
s1 = load("Button_Switch_SMD", "SW_Push_1P1T-MP_NO_Horizontal_Alps_SKRTLAE010", "S1", "Side push (placeholder: Alps SKRTLAE010)")
# Fab envelope of this part includes a margin; anchor on the plunger tip (local y = +2.04)
s1.SetPosition(VECTOR2I(0, 0)); s1.SetOrientationDegrees(90)
tip = s1.GetPosition() + VECTOR2I(mm(2.04), 0)
s1.SetPosition(VECTOR2I(mm(X0 + L + 0.38) - tip.x, mm(P(0, 3.7)[1]))); s1.SetLocked(True)
assert pad_xy(s1, "2")[0] < X0 + L - 1, "Button faces the wrong way"

# LED1 (top) / LED2 (bottom): 4.85 mm body, center 18.80 from USB end, 1.08-5.93 from tab edge [cal]
led_c = P(18.80, 1.08 + 4.85 / 2)
for ref, flip in (("LED1", False), ("LED2", True)):
    fp = load("LED_SMD", "LED_WS2812B_PLCC4_5.0x5.0mm_P3.2mm", ref, "WS2812B")
    fp.SetOrientationDegrees(0)
    if flip: fp.Flip(VECTOR2I(0, 0), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
    fp.SetPosition(VECTOR2I(mm(led_c[0]), mm(led_c[1]))); fp.SetLocked(True)

# J2 battery (bottom): nearest face 4.0 from far end, 1.6 from tab edge [cal]; pin 1 (black) nearest the tab edge [~]
j2 = load("Connector_JST", "JST_ZH_B3B-ZR_1x03_P1.50mm_Vertical", "J2", "JST ZH 3P: 1=GND(blk) 2=NTC(yel) 3=BAT+(red)")
place(j2, 90, True, {"xmax": X0 + L - 4.0, "ymax": TAB_EDGE - 1.6})
if pad_xy(j2, "1")[1] < pad_xy(j2, "3")[1]:
    place(j2, -90, True, {"xmax": X0 + L - 4.0, "ymax": TAB_EDGE - 1.6})
assert pad_xy(j2, "1")[1] > pad_xy(j2, "3")[1]

# ---- reference outlines on User.1 (not fabricated) ----
U = pcbnew.User_1
rect(X0 - 0.40, P(0, 5.1 + 4.42)[1], X0 + 6.36, P(0, 5.1 - 4.42)[1], U, "old USB-C 8.84x6.76")
rect(X0 + L + 0.38 - 4.50, P(0, 3.7 + 2.33)[1], X0 + L + 0.38, P(0, 3.7 - 2.33)[1], U, "old S1 4.66x4.50")
rect(X0 + 21.6, P(0, 12.25)[1], X0 + 29.6, P(0, 4.25)[1], U, "U1 ISP1807 8x8 (proposed)")
rect(X0 + 18.8 - 1.5, P(0, 10.6)[1], X0 + 18.8 + 1.5, P(0, 8.1)[1], U, "U2 IMU")

board.SetFileName(OUT)
pcbnew.SaveBoard(OUT, board)
for fp in board.GetFootprints():
    b = fab_bbox(fp)
    print(f"{fp.GetReference():5s} {'bot' if fp.IsFlipped() else 'top'}  x {ToMM(b.GetLeft())-X0:6.2f}..{ToMM(b.GetRight())-X0:6.2f}"
          f"  from tab edge {TAB_EDGE-ToMM(b.GetBottom()):5.2f}..{TAB_EDGE-ToMM(b.GetTop()):5.2f}")
print("saved", os.path.normpath(OUT))
