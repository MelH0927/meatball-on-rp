"""貢丸 electronics rack — parametric build on top of James Bruton's BallBot_mini.

Coordinate frame (same as BallBot_mini.stp, mm):
  origin = ball centre, +Z up, middle ring top face at z = 160
  +Y = single-wheel motor (singleWheel / motor1);  the paired motors sit at about 237 deg and 303 deg
  uprights: x = +-35.5 .. +-75.5, y = -32.2 .. 31.8 ; top plate underside z = 480

Change the numbers in PARAMETERS after measuring, then run:
  python3 rack.py            (needs: pip install cadquery-ocp)
"""
import math
from OCP.gp import gp_Pnt, gp_Ax2, gp_Dir, gp_Vec, gp_Trsf
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeBox, BRepPrimAPI_MakePrism
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace, BRepBuilderAPI_Transform

# ----------------------------------------------------------------------------- PARAMETERS
R_DECK = 100.0          # deck radius (ring is R95 + lip to R102.8; motor 1 pokes up at r >= 107, z <= 219)
CLR = 1.0               # clearance around the uprights
UPRIGHT_X = (35.5, 75.5)
UPRIGHT_Y = (-32.2, 31.8)
RING_TOP = 160.0
COLUMNS = [(80, 45), (-80, 45), (80, -45), (-80, -45)]   # M3 threaded-rod columns
ROD_HOLE = 3.4
SPACER_OD = 9.0
RING_SCREWS = [(29, 45), (-29, 45), (29, -45), (-29, -45)]  # James's tower holes in the ring (pilot d2.5)
MOTOR_ANGLES = [90.0, 230.0, 310.0]                       # cable notches at the rim

# deck z (bottom face) and thickness
DECKS = {
    "D0_power":  dict(z=RING_TOP, t=5.0),
    "D1_drive":  dict(z=212.0, t=4.0),
    "D2_stm32":  dict(z=275.0, t=4.0),
    "D3_pi":     dict(z=338.0, t=4.0),
    "D4_top":    dict(z=388.0, t=4.0),
}

# component placeholders (measured: see Dimensions.pdf).  (cx, cy) centre, (sx, sy, sz) size
BATTERY   = dict(c=(0, -12), s=(48, 155, 27))     # 3S 5000 mAh — PLACEHOLDER, measure!
POWERBANK = dict(c=(0, -12),   s=(65, 100, 25))     # Pi power bank — PLACEHOLDER (top deck)
PERFBOARD = dict(c=(0, 0),   s=(50, 100, 22))     # motor power distribution board 10 x 5 cm
DRIVER    = dict(s=(48, 43, 22))                  # IBT-4 4.8 x 4.3 cm (PCB + heatsink height)
BREADBOARD = dict(c=(0, 0), s=(55, 165, 10))      # 16.5 x 5.5 cm, 3 x STM32 Blue Pill on it
PI5 = dict(s=(56, 85))                            # 8.5 x 5.5 cm
IMU = dict(c=(0, -40), s=(25, 20, 3))             # PLACEHOLDER — not measured yet

# ----------------------------------------------------------------------------- helpers
def box(x0, y0, z0, x1, y1, z1):
    return BRepPrimAPI_MakeBox(gp_Pnt(min(x0, x1), min(y0, y1), min(z0, z1)),
                               abs(x1 - x0), abs(y1 - y0), abs(z1 - z0)).Shape()

def cbox(cx, cy, z0, sx, sy, sz):
    return box(cx - sx / 2, cy - sy / 2, z0, cx + sx / 2, cy + sy / 2, z0 + sz)

def cyl(x, y, z0, d, h):
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, z0), gp_Dir(0, 0, 1)), d / 2, h).Shape()

def fuse(shapes):
    s = shapes[0]
    for o in shapes[1:]:
        s = BRepAlgoAPI_Fuse(s, o).Shape()
    return s

def cut(s, tools):
    for t in tools:
        s = BRepAlgoAPI_Cut(s, t).Shape()
    return s

def slot(cx, cy, z0, length, width, h, angle_deg=0.0):
    """stadium slot along local x, rotated about Z by angle"""
    a = math.radians(angle_deg)
    dx, dy = math.cos(a) * (length - width) / 2, math.sin(a) * (length - width) / 2
    parts = [cyl(cx + dx, cy + dy, z0, width, h), cyl(cx - dx, cy - dy, z0, width, h)]
    b = cbox(0, 0, z0, length - width, width, h)
    tr = gp_Trsf(); tr.SetRotation(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)).Axis(), a)
    b = BRepBuilderAPI_Transform(b, tr, True).Shape()
    tr2 = gp_Trsf(); tr2.SetTranslation(gp_Vec(cx, cy, 0))
    parts.append(BRepBuilderAPI_Transform(b, tr2, True).Shape())
    return fuse(parts)

def hexprism(x, y, z0, af, h):
    r = af / math.sqrt(3)
    poly = BRepBuilderAPI_MakePolygon()
    for k in range(6):
        a = math.radians(60 * k + 30)
        poly.Add(gp_Pnt(x + r * math.cos(a), y + r * math.sin(a), z0))
    poly.Close()
    f = BRepBuilderAPI_MakeFace(poly.Wire()).Face()
    return BRepPrimAPI_MakePrism(f, gp_Vec(0, 0, h)).Shape()

def _rim_notch_box(angle, z0, h, width, depth):
    a = math.radians(angle)
    b = cbox(0, 0, z0, depth + 10, width, h)            # local x = radial
    tr = gp_Trsf(); tr.SetRotation(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)).Axis(), a)
    b = BRepBuilderAPI_Transform(b, tr, True).Shape()
    r = R_DECK - depth + (depth + 10) / 2
    tr2 = gp_Trsf(); tr2.SetTranslation(gp_Vec(r * math.cos(a), r * math.sin(a), 0))
    b = BRepBuilderAPI_Transform(b, tr2, True).Shape()
    # round inner end
    ci = cyl((R_DECK - depth) * math.cos(a), (R_DECK - depth) * math.sin(a), z0, width, h)
    return fuse([b, ci])

def base_disc(z, t):
    d = cyl(0, 0, z, 2 * R_DECK, t)
    tools = []
    for sx in (1, -1):   # upright notches (closed slots)
        x0, x1 = sorted((sx * (UPRIGHT_X[0] - CLR), sx * (UPRIGHT_X[1] + CLR)))
        tools.append(box(x0, UPRIGHT_Y[0] - CLR, z - 1, x1, UPRIGHT_Y[1] + CLR, z + t + 1))
    for (x, y) in COLUMNS:
        tools.append(cyl(x, y, z - 1, ROD_HOLE, t + 2))
    return cut(d, tools)

# ----------------------------------------------------------------------------- decks
def deck_D0():
    z, t = DECKS["D0_power"]["z"], DECKS["D0_power"]["t"]
    d = base_disc(z, t)
    tools = []
    for (x, y) in RING_SCREWS:                       # No.4 self-tapping into the ring (James's tower holes)
        tools.append(cyl(x, y, z - 1, 3.6, t + 2))
    for (x, y) in COLUMNS:                           # M3 nut trapped underneath (sits on the ring)
        tools.append(hexprism(x, y, z - 0.01, 5.7, 2.8))
    for a in MOTOR_ANGLES:
        tools.append(_rim_notch_box(a, z - 1, t + 2, 18, 8))
    bx, by = BATTERY["c"]
    for yy in (-30, 12):                    # velcro strap slots beside the battery
        for sx in (1, -1):
            tools.append(cbox(sx * 29.5, yy, z - 1, 3.0, 22, t + 2))
    # switch + fuse holder pads: two 12x20 slots for zip ties
    for (x, y) in [(50, 58), (-50, 58)]:
        tools.append(cbox(x, y + 14, z - 1, 14, 3, t + 2))
        tools.append(cbox(x, y - 14, z - 1, 14, 3, t + 2))
    # weight-saving / airflow window under the battery? keep solid (ring hole is below)
    return cut(d, tools)

def driver_wall(cx, cy, angle, z):
    """vertical wall the IBT-4 is screwed to (board on the outer side). local +x = outward"""
    a = math.radians(angle)
    w, hgt, th = 50.0, 46.0, 4.0
    wall = cbox(0, 0, z, th, w, hgt)
    gus = [cbox(-th / 2 - 1.75, sy * (w / 2 - 1.5), z, 3.5, 3, 15) for sy in (1, -1)]
    wall = fuse([wall] + gus)
    # slotted mounting holes, IBT-4 hole pitch is ~40 x 35 (measure!) — slots cover 34..44 x 30..40
    tools = []
    for sy in (1, -1):
        for zz in (z + 8, z + 8 + 35):
            tools.append(slot_x(0, sy * 20.0, zz, 12.0, 3.4))
    wall = cut(wall, tools)
    tr = gp_Trsf(); tr.SetRotation(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)).Axis(), a)
    wall = BRepBuilderAPI_Transform(wall, tr, True).Shape()
    tr2 = gp_Trsf(); tr2.SetTranslation(gp_Vec(cx, cy, 0))
    return BRepBuilderAPI_Transform(wall, tr2, True).Shape()

def slot_x(x, y, zc, length, d):
    """horizontal hole through a wall that faces local x, elongated along local y"""
    s = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x - 5, y - (length - d) / 2, zc), gp_Dir(1, 0, 0)), d / 2, 10).Shape()
    s2 = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x - 5, y + (length - d) / 2, zc), gp_Dir(1, 0, 0)), d / 2, 10).Shape()
    b = box(x - 5, y - (length - d) / 2, zc - d / 2, x + 5, y + (length - d) / 2, zc + d / 2)
    return fuse([s, s2, b])

# where the three IBT-4 stand: (wall centre x, y, outward angle) — each faces its motor
DRIVER_POS = {
    "driver_+Y": (0.0, 56.0, 90.0),
    "driver_-X": (-25.0, -56.0, 270.0),
    "driver_+X": (25.0, -56.0, 270.0),
}

def deck_D1():
    z, t = DECKS["D1_drive"]["z"], DECKS["D1_drive"]["t"]
    d = base_disc(z, t)
    walls = [driver_wall(x, y, a, z + t - 0.01) for (x, y, a) in DRIVER_POS.values()]
    d = fuse([d] + walls)
    tools = []
    for a in MOTOR_ANGLES:
        tools.append(_rim_notch_box(a, z - 1, t + 2, 18, 8))
    for sx in (1, -1):                               # battery cable up from D0 / spare
        tools.append(slot(sx * 46, 47, z - 1, 22, 12, t + 2, 0))
    # perfboard: 4 zip-tie slots around it
    for sy in (1, -1):
        for sx in (1, -1):
            tools.append(cbox(sx * 29.0, sy * 35, z - 1, 3, 14, t + 2))
    return cut(d, tools)

def deck_D2():
    z, t = DECKS["D2_stm32"]["z"], DECKS["D2_stm32"]["t"]
    d = base_disc(z, t)
    tools = []
    for a in MOTOR_ANGLES:
        tools.append(_rim_notch_box(a, z - 1, t + 2, 18, 8))
    for sx in (1, -1):
        for sy in (1, -1):
            tools.append(slot(sx * 46, sy * 60, z - 1, 24, 13, t + 2, 90))
    return cut(d, tools)

def pi_holes_world():
    # Pi 5 lies along Y: non-USB short edge at y = PI_Y1, USB/Ethernet end toward the centre,
    # USB-C side faces -X, GPIO header along +X edge.
    y1 = PI_Y1
    return [(-28 + 3.5 + w, y1 - l) for w in (0, 49) for l in (3.5, 61.5)]

PI_Y1 = 91.0

def deck_D3():
    z, t = DECKS["D3_pi"]["z"], DECKS["D3_pi"]["t"]
    d = base_disc(z, t)
    tools = []
    for (x, y) in pi_holes_world():
        tools.append(cyl(x, y, z - 1, 2.7, t + 2))
    ix, iy = IMU["c"]
    for sx in (1, -1):
        tools.append(cyl(ix + sx * 9, iy, z - 1, 2.7, t + 2))   # IMU — re-drill to the real pattern
    for sx in (1, -1):
        tools.append(slot(sx * 46, 55, z - 1, 26, 12, t + 2, 90))
        tools.append(slot(sx * 46, -55, z - 1, 26, 12, t + 2, 90))
    # fan / airflow window under the Pi is not needed (cooler pulls from top); keep solid
    return cut(d, tools)

def deck_D4():
    z, t = DECKS["D4_top"]["z"], DECKS["D4_top"]["t"]
    d = base_disc(z, t)
    tools = []
    tools.append(slot(-52, 72, z - 1, 24, 14, t + 2, 0))      # USB-C cable down to the Pi
    tools.append(slot(46, 55, z - 1, 26, 12, t + 2, 90))
    bx, by = POWERBANK["c"]; bl = POWERBANK["s"][1]
    for yy in (by - bl / 2 - 4, by + bl / 2 + 4):             # lengthwise velcro strap for the power bank
        tools.append(cbox(0, yy, z - 1, 22, 3, t + 2))
    for sx in (1, -1):                                        # cross strap near the back end
        tools.append(cbox(sx * 38, by - bl / 2 + 14, z - 1, 3, 22, t + 2))
    # Pi cooler air intake
    tools.append(slot(0, 62, z - 1, 40, 26, t + 2, 0))
    return cut(d, tools)

def spacers():
    out = {}
    names = list(DECKS)
    for i in range(len(names) - 1):
        lo, hi = DECKS[names[i]], DECKS[names[i + 1]]
        z0 = lo["z"] + lo["t"]; h = hi["z"] - z0
        for k, (x, y) in enumerate(COLUMNS):
            s = cut(cyl(x, y, z0, SPACER_OD, h), [cyl(x, y, z0 - 1, ROD_HOLE, h + 2)])
            out[f"spacer_{names[i][:2]}-{names[i+1][:2]}_{k}"] = (s, h)
    return out

def rods():
    z0 = RING_TOP + 0.2
    top = DECKS["D4_top"]["z"] + DECKS["D4_top"]["t"] + 4
    return {f"M3_rod_{k}": cyl(x, y, z0, 3.0, top - z0) for k, (x, y) in enumerate(COLUMNS)}

# ----------------------------------------------------------------------------- placeholders
def placeholders():
    P = {}
    z0 = DECKS["D0_power"]["z"] + DECKS["D0_power"]["t"]
    bx, by = BATTERY["c"]; sx, sy, sz = BATTERY["s"]
    P["motor_battery_3S"] = cbox(bx, by, z0, sx, sy, sz)
    P["main_switch"] = cbox(50, 58, z0, 20, 14, 14)
    P["fuse_holder"] = cbox(-50, 58, z0, 14, 22, 12)
    z1 = DECKS["D1_drive"]["z"] + DECKS["D1_drive"]["t"]
    P["power_distribution_board"] = fuse([cbox(0, 0, z1 + 3, 50, 100, 1.6), cbox(0, 0, z1 + 4.6, 44, 94, 16)])
    for name, (x, y, a) in DRIVER_POS.items():
        ar = math.radians(a); ox, oy = math.cos(ar), math.sin(ar)
        # board on the outer face of the wall: 3 mm standoff + PCB, heatsink outwards
        cx, cy = x + ox * (2 + 3 + 0.8), y + oy * (2 + 3 + 0.8)
        pcb = cbox(cx, cy, z1 + 4, 1.6 if abs(ox) > 0.5 else 48, 48 if abs(ox) > 0.5 else 1.6, 43)
        hx, hy = x + ox * (2 + 3 + 1.6 + 10), y + oy * (2 + 3 + 1.6 + 10)
        hs = cbox(hx, hy, z1 + 12, 20 if abs(ox) > 0.5 else 22, 22 if abs(ox) > 0.5 else 20, 22)
        P["IBT-4_" + name.split("_")[1]] = fuse([pcb, hs])
    z2 = DECKS["D2_stm32"]["z"] + DECKS["D2_stm32"]["t"]
    P["breadboard"] = cbox(0, 0, z2, 55, 165, 10)
    for k, yy in enumerate((-55, 0, 55)):
        P[f"STM32_bluepill_{k}"] = cbox(0, yy, z2 + 10, 23, 53, 12)
    z3 = DECKS["D3_pi"]["z"] + DECKS["D3_pi"]["t"]
    y1 = PI_Y1
    P["raspberry_pi_5"] = fuse([cbox(0, y1 - 42.5, z3 + 6, 56, 85, 1.6),
                                cbox(-4, y1 - 32, z3 + 7.6, 40, 50, 21),          # active cooler
                                cbox(0, y1 - 85 + 8, z3 + 7.6, 54, 21, 16),      # USB/Ethernet block
                                cbox(-28 - 10, y1 - 11.2, z3 + 7.6, 20, 12, 7)])  # USB-C plug
    ix, iy = IMU["c"]; sx, sy, sz = IMU["s"]
    P["IMU"] = cbox(ix, iy, z3 + 6, sx, sy, sz)
    z4 = DECKS["D4_top"]["z"] + DECKS["D4_top"]["t"]
    bx, by = POWERBANK["c"]; sx, sy, sz = POWERBANK["s"]
    P["pi_power_bank"] = cbox(bx, by, z4, sx, sy, sz)
    return P

def build():
    decks = {"D0_power": deck_D0(), "D1_drive": deck_D1(), "D2_stm32": deck_D2(),
             "D3_pi": deck_D3(), "D4_top": deck_D4()}
    return decks, spacers(), rods(), placeholders()

if __name__ == "__main__":
    # writes one STL per deck + one per spacer length, and a STEP of the rack (no placeholders)
    import os
    from OCP.StlAPI import StlAPI_Writer
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs
    from OCP.TopoDS import TopoDS_Compound
    from OCP.BRep import BRep_Builder
    d, sp, r, p = build()
    os.makedirs("stl", exist_ok=True)
    wr = StlAPI_Writer(); done = set()
    for k, v in d.items():
        BRepMesh_IncrementalMesh(v, 0.05, False, 0.2, True); wr.Write(v, f"stl/{k}.stl")
    for k, (v, h) in sp.items():
        key = k.split("_")[1]
        if key not in done:
            done.add(key); BRepMesh_IncrementalMesh(v, 0.05, False, 0.2, True)
            wr.Write(v, f"stl/spacer_{key}_L{h:.0f}mm_x4.stl")
    c = TopoDS_Compound(); b = BRep_Builder(); b.MakeCompound(c)
    for v in list(d.values()) + [v for v, h in sp.values()] + list(p.values()):
        b.Add(c, v)
    w = STEPControl_Writer(); w.Transfer(c, STEPControl_AsIs); w.Write("meatball_rack.step")
    print("decks:", list(d), " spacers:", sorted(done))
