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
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeBox, BRepPrimAPI_MakePrism, BRepPrimAPI_MakeCone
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
    "D4_top":    dict(z=389.0, t=4.0),   # v3.1: +1 mm so D3-D4 spacer = 47, same as D0-D1
}

# component placeholders.  (cx, cy) centre, (sx, sy, sz) size
# v3.2 (2026-12-25): D0 countersinks for flat-head screws, D1 wall root fillets.
# v3.1 (2026-12-25): IMU layout and spacer lengths changed — see IMU_BREADBOARD and DECKS.
# v3 (2026-12-25): battery, power bank, IBT-4 and IMU sizes were read from Cal's photos with a ruler.
# The hole pitches are good to about +-0.4 mm, the battery to about +-5 mm.
BATTERY   = dict(c=(0, -1), s=(56, 70, 37))       # 3S 5000 mAh 18650 pack (2 x 3 cells), weighed 284.5 g
POWERBANK = dict(c=(0, -4),   s=(72, 157, 25))      # AUKEY, matches the PB-Y37 (157 x 72 x 25), weighed 368 g
PERFBOARD = dict(c=(0, 0),   s=(50, 100, 22))     # motor power distribution board 10 x 5 cm
DRIVER    = dict(s=(48, 43, 22))                  # IBT-4 4.8 x 4.3 cm (PCB + heatsink height)
BREADBOARD = dict(c=(0, 0), s=(55, 165, 10))      # 16.5 x 5.5 cm, 3 x STM32 Blue Pill on it
PI5 = dict(s=(56, 85))                            # 8.5 x 5.5 cm
# v3.1 (2026-12-25): Melodie's test layout — yellow 170-point breadboard turned sideways (47 along X) just past the
# Pi's USB/Ethernet end, IMU (GY-ICM20948V2) plugged into its row nearest -Y and hanging out past the breadboard.
# IMU: two 3.1 mm holes 20.4 apart on the long edge away from the pins, 11.6 from the pin row.
# The hanging end is held by two M2.5 nylon standoffs (~11 mm: breadboard 8.5 + header spacer ~2.5) so it can't vibrate.
IMU_BREADBOARD = dict(c=(0.0, -37.5), s=(47, 35, 8.5))   # y -20 .. -55: 23.5 mm clear of the Pi's USB ports (y 3.5)
IMU = dict(x=0.0, pin_y=-52.5, pitch=20.4, pins_dx=11.6, s=(25.5, 15.5, 1.6))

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
    for (x, y) in RING_SCREWS:                       # self-tapping into the ring (James's tower holes)
        tools.append(cyl(x, y, z - 1, 3.6, t + 2))
        # v3.2: 90 deg countersink for the M3x12 flat-head self-tapping screws already bought (head ~5.5-6):
        # 6.2 at the top face -> head sits flush or ~0.1 below. Screw bites ~7 mm into the ring's 2.5 pilot hole.
        cs_d, depth = 6.2, (6.2 - 3.6) / 2
        tools.append(BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(x, y, z + t - depth), gp_Dir(0, 0, 1)), 1.8, cs_d / 2, depth).Shape())
        tools.append(cyl(x, y, z + t - 0.01, cs_d, 1))
    for (x, y) in COLUMNS:                           # M3 nut trapped underneath (sits on the ring)
        tools.append(hexprism(x, y, z - 0.01, 5.7, 2.8))
    for a in MOTOR_ANGLES:
        tools.append(_rim_notch_box(a, z - 1, t + 2, 18, 8))
    bx, by = BATTERY["c"]
    for yy in (-14, 12):                    # velcro strap slots beside the battery (both over the ring's 80 mm hole)
        for sx in (1, -1):
            tools.append(cbox(sx * 29.5, yy, z - 1, 3.0, 22, t + 2))
    # switch + fuse holder pads: two 12x20 slots for zip ties
    for (x, y) in [(50, 58), (-50, 58)]:
        tools.append(cbox(x, y + 14, z - 1, 14, 3, t + 2))
        tools.append(cbox(x, y - 14, z - 1, 14, 3, t + 2))
        tools.append(cbox(x, y, z - 1, 6, 28, 3.0))          # 2 mm groove underneath: the zip tie runs above the ring
    # weight-saving / airflow window under the battery? keep solid (ring hole is below)
    return cut(d, tools)

def driver_wall(cx, cy, angle, z):
    """vertical wall the IBT-4 is screwed to (board on the outer side). local +x = outward"""
    a = math.radians(angle)
    w, hgt, th = 50.0, 50.0, 4.0
    wall = cbox(0, 0, z, th, w, hgt)
    gus = [cbox(-th / 2 - 1.75, 0, z, 3.5, 5, 40)]          # one rib in the middle, clear of all four nuts
    # v3.2: 3 x 3 mm fillet along the root on both faces (root is where a knock or a wire pull breaks a wall
    # printed upright: the load there goes across the layers). Stays below the lowest nut/spacer (z + 4.8).
    f = 3.0
    for side in (1, -1):
        x0 = side * th / 2
        poly = BRepBuilderAPI_MakePolygon(gp_Pnt(x0, -w / 2, z - 0.01), gp_Pnt(x0 + side * f, -w / 2, z - 0.01),
                                          gp_Pnt(x0, -w / 2, z + f), True)
        gus.append(BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(poly.Wire()).Face(), gp_Vec(0, w, 0)).Shape())
    wall = fuse([wall] + gus)
    # IBT-4 holes are 40 x 35. 5 mm slots leave 2.5 mm of wall at the side edges (12 mm slots cut through them)
    tools = []
    for sy in (1, -1):
        for zz in (z + 8, z + 8 + 35):
            tools.append(slot_x(0, sy * 20.0, zz, 5.0, 3.4))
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
    hy = IMU["pin_y"] - IMU["pins_dx"]
    for sx in (1, -1):                               # M2.5 standoff holes under the IMU's hanging end
        tools.append(slot(IMU["x"] + sx * IMU["pitch"] / 2, hy, z - 1, 4.0, 2.8, t + 2, 0))   # fits pitch 19.2-21.6
    (bx, by), (bw, bl, _) = IMU_BREADBOARD["c"], IMU_BREADBOARD["s"]
    tools.append(cut(cbox(bx, by, z + t - 0.6, bw + 2.6, bl + 2.6, 1),    # 0.6 mm deep outline: tape the breadboard inside
                     [cbox(bx, by, z + t - 1, bw + 0.6, bl + 0.6, 2)]))
    for sx in (1, -1):
        tools.append(slot(sx * 46, 55, z - 1, 26, 12, t + 2, 90))
        tools.append(slot(sx * 46, -55, z - 1, 26, 12, t + 2, 90))
    # fan / airflow window under the Pi is not needed (cooler pulls from top); keep solid
    return cut(d, tools)

def deck_D4():
    z, t = DECKS["D4_top"]["z"], DECKS["D4_top"]["t"]
    d = base_disc(z, t)
    tools = []
    tools.append(_rim_notch_box(125.8, z - 1, t + 2, 14, 18))  # USB-C cable down to the Pi, open at the rim
    tools.append(slot(52, 55, z - 1, 26, 12, t + 2, 90))
    (bx, by), (_, bl, _) = POWERBANK["c"], POWERBANK["s"]
    for sx in (1, -1):
        for yy in (-48, 48):                                  # two cross straps: any bank up to 76 wide
            tools.append(cbox(sx * 39.5, yy, z - 1, 3, 22, t + 2))
        for sy in (1, -1):                                    # one lengthwise strap past both ends: left or right of the plug
            tools.append(cbox(bx + sx * 19, by + sy * (bl / 2 + 3.5), z - 1, 22, 4, t + 2))
    # Pi cooler air intake (5 mm shorter than v2, makes room for the lengthwise strap)
    tools.append(slot(0, 59.5, z - 1, 40, 21, t + 2, 0))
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
    bx, by = IMU_BREADBOARD["c"]; sx, sy, sz = IMU_BREADBOARD["s"]
    P["imu_breadboard"] = cbox(bx, by, z3, sx, sy, sz)
    ax, ay, az = IMU["s"]
    P["IMU"] = cbox(IMU["x"], IMU["pin_y"] + 1.5 - ay / 2, z3 + sz + 2.5, ax, ay, az)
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
    from collections import Counter
    n = Counter(round(h) for v, h in sp.values())
    for k, (v, h) in sp.items():
        key = round(h)
        if key not in done:
            done.add(key); BRepMesh_IncrementalMesh(v, 0.05, False, 0.2, True)
            wr.Write(v, f"stl/spacer_L{key}mm_x{n[key]}.stl")
    c = TopoDS_Compound(); b = BRep_Builder(); b.MakeCompound(c)
    for v in list(d.values()) + [v for v, h in sp.values()] + list(p.values()):
        b.Add(c, v)
    w = STEPControl_Writer(); w.Transfer(c, STEPControl_AsIs); w.Write("meatball_rack.step")
    print("decks:", list(d), " spacers:", sorted(done))
