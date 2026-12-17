"""
ขยะเดินได้ (Walking Trash) - detailed parametric prototype CAD (CadQuery).

Run:   pip install cadquery trimesh
       python cad/build_cad.py            # build + export + interference check
Out:   cad/out/parts/*.step|*.stl          printable parts (one file per unique part)
       cad/out/walking_trash_<pose>.step   full assembly per pose (with vendor envelopes)
       cad/out/walking_trash_<pose>.glb    same, for web viewers
       cad/out/report.json                 clearances, interference results, part list

Frames: body x forward, y left, z up, z = 0 = hip plane (femur axes), units mm.
Leg frame: origin on coxa axis, x' radial out, y' tangential, z up.
Vendor parts (servo, Pi, battery, ...) are envelopes; dimensions marked VERIFY must be
checked against the real part / official STEP before printing.
"""
import math, json, os, itertools
from functools import reduce
import cadquery as cq

ROOT = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(ROOT, "out")
os.makedirs(os.path.join(OUT, "parts"), exist_ok=True)

# ============================================================ parameters
P = dict(
    Lc=50, Lf=85, Lt=135, H=120, reach=150,
    plate_t=3, plate_gap=40,
    A1=135, A2=125, claw=45, turret_x=40, sh_z=44,
    bin_x0=-127, bin_len=150, bin_w=150, bin_wf=90, bin_taper=75, bin_zb=-90, bin_zt=15, bin_wall=1.8,  # 2 perimeters 0.4 nozzle + 1 = 1.8 mm
    clr=0.3,            # sliding / press fit allowance around vendor parts
)
ZP = P["plate_gap"] / 2                 # inner faces of plates at +-20
ZT = ZP + P["plate_t"]                  # outer faces at +-23
HIPS = {"LF": (80, 72, 40), "LM": (0, 92, 90), "LR": (-80, 72, 140),
        "RF": (80, -72, -40), "RM": (0, -92, -90), "RR": (-80, -72, -140)}
PLATE = [(120, 45), (80, 82), (0, 100), (-80, 82), (-120, 45),
         (-120, -45), (-80, -82), (0, -100), (80, -82), (120, -45)]

# ST3215 / ST3215-HS (same housing). Official: 45.2 x 24.7 x 35 mm, 25T spline.
SV = dict(L=45.2, W=24.7, H=35.0, shaft_off=11.3,      # shaft 11.3 mm from front end: VERIFY
          horn_d=22.0, horn_t=3.0, horn_gap=1.0, horn_pcd=14.0)  # horn: VERIFY
SV_BACK = SV["L"] - SV["shaft_off"]                     # 33.9 behind shaft
COXA_SV_Z = 1.0                                         # coxa servo centre height (gives nut room below)
SV_TOP = COXA_SV_Z + SV["H"] / 2                        # 18.5
HORN_TOP = SV_TOP + SV["horn_gap"] + SV["horn_t"]       # 22.5 (< plate top 23)

# bracket geometry (all mm)
ARM_T = 4.0                    # coxa bracket arms thickness
ARM_Z0 = ZT + 2.0              # 25: top arm underside (2 mm over plate)
WEB_R = (34.0, 38.0)           # coxa bracket web radial span
LINK_Y = (SV["H"] / 2 + SV["horn_gap"] + SV["horn_t"], None)  # link plate inner face 21.5
LINK_T = 3.5
LY0 = LINK_Y[0]; LY1 = LY0 + LINK_T                     # 21.5 .. 25
CR_Z0 = SV["W"] / 2 + 0.5; CR_Z1 = CR_Z0 + 3.0          # cradle plates 12.85 .. 15.85
EAR_T = 3.0
B623 = dict(od=10.0, id=3.0, w=4.0)

DEG = math.pi / 180

# ============================================================ helpers
def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))

def cyl(r, a0, a1, axis="z", c=(0, 0)):
    d = {"x": cq.Vector(1, 0, 0), "y": cq.Vector(0, 1, 0), "z": cq.Vector(0, 0, 1)}[axis]
    if axis == "x": p = cq.Vector(a0, c[0], c[1])
    elif axis == "y": p = cq.Vector(c[0], a0, c[1])
    else: p = cq.Vector(c[0], c[1], a0)
    return cq.Solid.makeCylinder(r, a1 - a0, p, d)

def fz(s, r, sel="|Z"):
    return cq.Workplane().add(s).edges(sel).fillet(r).val()

def U(*s):
    s = [x for x in s if x is not None]
    return reduce(lambda a, b: a.fuse(b), s).clean()

def slot_y(x0, x1, dia, y0, y1):
    """stadium plate in x-z plane (z centred), from y0 to y1."""
    r = dia / 2
    return U(box(x0, x1, y0, y1, -r, r), cyl(r, y0, y1, "y", (x0, 0)), cyl(r, y0, y1, "y", (x1, 0)))

def slot_z(x0, x1, dia, z0, z1):
    r = dia / 2
    return U(box(x0, x1, -r, r, z0, z1), cyl(r, z0, z1, "z", (x0, 0)), cyl(r, z0, z1, "z", (x1, 0)))

def L(x=0, y=0, z=0, rx=0, ry=0, rz=0):
    """translate * Rz * Ry * Rx"""
    loc = cq.Location(cq.Vector(x, y, z))
    if rz: loc = loc * cq.Location(cq.Vector(), cq.Vector(0, 0, 1), rz)
    if ry: loc = loc * cq.Location(cq.Vector(), cq.Vector(0, 1, 0), ry)
    if rx: loc = loc * cq.Location(cq.Vector(), cq.Vector(1, 0, 0), rx)
    return loc

def horn_holes(axis, a0, a1, c=(0, 0), center=True):
    """4x M3 clearance on PCD + centre M3 (horn screw)."""
    out = []
    r = SV["horn_pcd"] / 2
    for k in range(4):
        t = k * 90 * DEG + 45 * DEG
        if axis == "y": out.append(cyl(1.7, a0, a1, "y", (c[0] + r * math.cos(t), c[1] + r * math.sin(t))))
        else: out.append(cyl(1.7, a0, a1, "z", (c[0] + r * math.cos(t), c[1] + r * math.sin(t))))
    if center: out.append(cyl(1.7, a0, a1, axis, c))
    return U(*out)

# ============================================================ vendor envelopes
def servo_st3215():
    """servo frame: shaft = +Z through origin, origin on top face, body in -Z, extends +X (back)."""
    body = box(-SV["shaft_off"], SV_BACK, -SV["W"] / 2, SV["W"] / 2, -SV["H"], 0)
    body = fz(body, 1.5)
    boss = cyl(5.0, 0, SV["horn_gap"])
    horn = cyl(SV["horn_d"] / 2, SV["horn_gap"], SV["horn_gap"] + SV["horn_t"])
    return U(body, boss, horn)

def servo_mg90s():
    """MG90S: body 22.8 x 12.2 x 22.7, ears 32.3 at z=-6 (VERIFY), shaft +Z at 5.9 from front."""
    body = box(-5.9, 16.9, -6.1, 6.1, -22.7, 0)
    ears = box(-10.6, 21.7, -6.1, 6.1, -8.5, -6.0)
    top = cyl(5.9, 0, 4.0) .fuse(cyl(2.4, 4.0, 7.0))
    return U(body, ears, top)

def pi5():
    b = box(-42.5, 42.5, -28, 28, 0, 1.6)
    ports = box(20, 45, -27, 27, 1.6, 17.6)          # USB/ETH stack envelope
    cooler = box(-30, 15, -20, 22, 1.6, 10.6)          # active cooler envelope (VERIFY)
    under = box(-40, 40, -26, 26, -2.5, 0)
    s = U(b, ports, cooler, under)
    for x in (-39, 19):
        for y in (-24.5, 24.5):
            s = s.cut(cyl(1.35, -3, 20, "z", (x, y)))
    return s

def board(lx, ly, t=1.6, comp=4.0, under=2.5):
    return U(box(-lx / 2, lx / 2, -ly / 2, ly / 2, 0, t), box(-lx / 2 + 2, lx / 2 - 2, -ly / 2 + 1, ly / 2 - 1, t, t + comp),
             box(-lx / 2 + 2, lx / 2 - 2, -ly / 2 + 1, ly / 2 - 1, -under, 0))

def lipo():  # 3S 5000 mAh typical 138 x 46 x 30 (VERIFY with the chosen pack)
    s = box(-69, 69, -23, 23, -30, 0)
    return fz(s, 2.0, "|X")

def load_cell():  # 1 kg bar 80 x 12.7 x 12.7, 2x M4 each end at 5 / 20 mm (VERIFY)
    s = box(0, 80, -6.35, 6.35, -12.7, 0)
    s = s.cut(cyl(5.5, -7, 7, "y", (40 - 8, -6.35))).cut(cyl(5.5, -7, 7, "y", (40 + 8, -6.35))).cut(box(32, 48, -7, 7, -8.5, -4.2))
    for x in (5, 20, 60, 75):
        s = s.cut(cyl(2.0, -14, 1, "z", (x, 0)))
    return s

def ai_camera():
    return U(box(-6, 0, -12.5, 12.5, -12, 12), cyl(7, 0, 12, "x", (0, 0)))

# ============================================================ printed parts
def plate(top):
    w = cq.Workplane("XY").polyline(PLATE).close().extrude(P["plate_t"])
    s = w.val().translate(cq.Vector(0, 0, ZP if top else -ZT))
    s = fz(s, 4.0)
    z0, z1 = -30, 30
    holes = []
    for n, (hx, hy, a) in HIPS.items():
        if top: holes.append(cyl(13.0, z0, z1, "z", (hx, hy)))         # horn + bracket boss clearance
        else: holes.append(cyl(1.6, z0, z1, "z", (hx, hy)))            # coxa pivot M3 (insert/nut inside)
        for (x, y) in mount_holes(hx, hy, a):
            holes.append(cyl(1.7, z0, z1, "z", (x, y)))
    for (x, y) in STANDOFFS + CAM_HOLES:
        holes.append(cyl(1.7, z0, z1, "z", (x, y)))
    for (x, y) in mount_holes(P["turret_x"], 0, 0):
        holes.append(cyl(1.7, z0, z1, "z", (x, y)))
    if top:
        holes.append(cyl(13.0, z0, z1, "z", (P["turret_x"], 0)))
        for x, y in ESP_HOLES: holes.append(cyl(1.35, z0, z1, "z", (x, y)))
        for x, y in BUCK_HOLES + IMU_HOLES: holes.append(cyl(1.7, z0, z1, "z", (x, y)))
        holes.append(slot_z(-10, 10, 8, z0, z1).moved(L(-5, 30)))       # cable pass
        holes.append(slot_z(-10, 10, 8, z0, z1).moved(L(-5, -30)))
    else:
        for x, y in PI_HOLES: holes.append(cyl(1.35, z0, z1, "z", (x, y)))
        for x, y in TRAY_HOLES + CELL_HOLES + ADP_HOLES + PWR_HOLES:
            holes.append(cyl(1.7, z0, z1, "z", (x, y)))
        holes.append(slot_z(-12, 12, 10, z0, z1).moved(L(30, 0)))       # battery lead pass-through
    # lightening pockets (not through the hip zones)
    return s.cut(U(*holes))

def mount_holes(hx, hy, a):
    """2 x 2 M3 holes of a servo mount (body inward from hip at mount angle a)."""
    pts = []
    c, s = math.cos(a * DEG), math.sin(a * DEG)
    for r in (-6.0, -29.0):
        for t in (-15.65, 15.65):
            pts.append((hx + r * c - t * s, hy + r * s + t * c))
    return pts

def servo_mount():
    """body-fixed rails clamping a vertical servo (coxa / turret) between plates.
    frame = servo frame placed with shaft at origin, body toward -x (inward)."""
    g = P["clr"]
    rails = []
    for sgn in (-1, 1):
        y0 = sgn * (SV["W"] / 2 + g); y1 = sgn * (SV["W"] / 2 + g + 6.0)
        rails.append(box(-SV_BACK - 1.0, -2.0, min(y0, y1), max(y0, y1), -ZP, ZP))
    s = U(*rails)
    for r in (-6.0, -29.0):
        for t in (-15.65, 15.65):
            s = s.cut(cyl(1.6, -ZP - 1, ZP + 1, "z", (r, t)))            # heat-set insert M3 (4.0 mm bore when used)
    for r in (-12.0, -24.0):                                               # side M2 into servo housing (VERIFY)
        s = s.cut(cyl(1.1, -20, 20, "y", (r, COXA_SV_Z - 8)))
        s = s.cut(cyl(1.1, -20, 20, "y", (r, COXA_SV_Z + 8)))
    return s

def coxa_bracket():
    """leg frame. top arm bolts to coxa horn, bottom arm pivots on 623zz, web outside plate edge,
    cradle holds femur servo (shaft along y' at x'=Lc, body outward), idler ear on -y'."""
    r0, r1 = WEB_R
    topa = U(slot_z(0, r1 - 15, 30, ARM_Z0, ARM_Z0 + ARM_T), box(0, r1, -15, 15, ARM_Z0, ARM_Z0 + ARM_T))
    boss = cyl(11.0, HORN_TOP + 0.1, ARM_Z0)
    bota = U(slot_z(0, r1 - 15, 30, -ARM_Z0 - ARM_T, -ARM_Z0), box(0, r1, -15, 15, -ARM_Z0 - ARM_T, -ARM_Z0))
    web = box(r0, r1, -15, 15, -ARM_Z0 - ARM_T, ARM_Z0 + ARM_T)
    Lc = P["Lc"]
    xa, xb = r0 + 2, Lc + SV_BACK + 2.0
    cr = U(box(xa, xb, -SV["H"] / 2, SV["H"] / 2, CR_Z0, CR_Z1), box(xa, xb, -SV["H"] / 2, SV["H"] / 2, -CR_Z1, -CR_Z0))
    ear = U(box(xa, Lc + 12, -SV["H"] / 2 - EAR_T, -SV["H"] / 2, -CR_Z1, CR_Z1),
            cyl(12, -SV["H"] / 2 - EAR_T, -SV["H"] / 2, "y", (Lc, 0)))
    s = U(topa, boss, bota, web, cr, ear)
    s = s.cut(horn_holes("z", HORN_TOP - 1, ARM_Z0 + ARM_T + 1))
    s = s.cut(cyl(B623["od"] / 2 + 0.05, -ARM_Z0 - ARM_T - 1, -ARM_Z0 + 0.01))   # 623zz pocket
    s = s.cut(cyl(1.25, -SV["H"] / 2 - EAR_T - 1, -SV["H"] / 2 + 0.1, "y", (Lc, 0)))  # M3 tap / insert for idler pin
    for x in (Lc + 4, Lc + 26):
        for y in (-8, 8):
            s = s.cut(cyl(1.1, -20, 20, "z", (x, y)))                     # M2 to servo (VERIFY)
    # clear the femur servo itself (+ clr)
    sv = box(Lc - SV["shaft_off"] - P["clr"], Lc + SV_BACK + P["clr"], -SV["H"] / 2 - P["clr"], SV["H"] / 2 + P["clr"],
             -SV["W"] / 2 - P["clr"], SV["W"] / 2 + P["clr"])
    return s.cut(sv)

def link_cradle(Lk, name):
    """femur / upper arm: two side plates from the driving horn (+y) / idler (-y), joined by a cradle that
    carries the next servo (shaft along y at x=Lk, body toward -x)."""
    sp = slot_y(0, 40, 28, LY0, LY1)
    si = slot_y(0, 40, 28, -LY1, -LY0)
    xa = 47.0; xc = Lk - SV_BACK - 1.0
    xe = Lk + SV["shaft_off"] + 2.0
    cr = []
    for z0, z1 in ((CR_Z0, CR_Z1), (-CR_Z1, -CR_Z0)):
        cr.append(box(xa - 6, xa + 6, -LY1, LY1, z0, z1))
        cr.append(box(xa, xe, -SV["H"] / 2, SV["H"] / 2, z0, z1))
    joint = U(box(xa - 6, xa + 6, LY0 - 0.01, LY1, -CR_Z1, CR_Z1), box(xa - 6, xa + 6, -LY1, -LY0 + 0.01, -CR_Z1, CR_Z1))
    ear = U(box(Lk - 12, xe, -SV["H"] / 2 - EAR_T, -SV["H"] / 2, -CR_Z1, CR_Z1),
            cyl(12, -SV["H"] / 2 - EAR_T, -SV["H"] / 2, "y", (Lk, 0)))
    s = U(sp, si, *cr, joint, ear)
    s = s.cut(horn_holes("y", LY0 - 1, LY1 + 1))
    s = s.cut(cyl(B623["od"] / 2 + 0.05, -LY1 - 0.01, -LY0 + 0.01, "y", (0, 0)))       # 623zz idler bearing
    s = s.cut(cyl(1.25, -SV["H"] / 2 - EAR_T - 1, -SV["H"] / 2 + 0.1, "y", (Lk, 0)))   # next idler pin thread
    for x in (Lk - 26, Lk - 4):
        for y in (-8, 8):
            s = s.cut(cyl(1.1, -20, 20, "z", (x, y)))
    sv = box(Lk - SV_BACK - P["clr"], Lk + SV["shaft_off"] + P["clr"], -SV["H"] / 2 - P["clr"], SV["H"] / 2 + P["clr"],
             -SV["W"] / 2 - P["clr"], SV["W"] / 2 + P["clr"])
    return s.cut(sv)

def link_tip(Lk, end):
    """tibia / forearm: side plates at the joint (horn +y, bearing -y), cross block, hollow beam."""
    Y0, Y1 = LY1 + 0.5, LY1 + 4.0                 # outer plates 25.5..29: pass outside the femur / upper-arm plates
    sp = U(slot_y(0, 40, 28, Y0, Y1), cyl(12, LY0, Y1, "y"))
    si = U(slot_y(0, 40, 28, -Y1, -Y0), cyl(12, -Y1, -LY0, "y"))
    cross = box(40, 54, -Y1, Y1, -12, 12)
    xe = Lk - 12 if end == "foot" else Lk - 22
    beam = box(50, xe, -11.5, 11.5, -10, 10).cut(box(56, xe + 1 if end == "foot" else xe - 6, -9.5, 9.5, -8, 8))
    s = U(sp, si, cross, beam)
    if end == "foot":
        s = s.cut(cyl(1.6, -12, 12, "y", (xe - 8, 0)))                    # M3 cross screw holds the foot spigot
    else:  # wrist fork: two cheeks with 623 bearings
        fork = U(box(xe - 2, Lk + 9, 8, 12, -10, 10), box(xe - 2, Lk + 9, -12, -8, -10, 10),
                 cyl(10, 8, 12, "y", (Lk, 0)), cyl(10, -12, -8, "y", (Lk, 0)))
        s = U(s, fork, box(xe - 4, xe, -11.5, 11.5, -10, 10))
        s = s.cut(cyl(B623["od"] / 2 + 0.05, 7.9, 12.1, "y", (Lk, 0))).cut(cyl(B623["od"] / 2 + 0.05, -12.1, -7.9, "y", (Lk, 0)))
    s = s.cut(horn_holes("y", LY0 - 1, Y1 + 1))
    s = s.cut(cyl(B623["od"] / 2 + 0.05, -LY0 - B623["w"], -LY0 + 0.01, "y", (0, 0))).cut(cyl(1.7, -Y1 - 1, 0, "y", (0, 0)))
    return s

def foot():
    """TPU 95A foot cap, tip at x = Lt."""
    Lt = P["Lt"]
    xe = Lt - 12
    spig = box(xe - 16, xe + 0.5, -9.2, 9.2, -7.7, 7.7)
    dome = cq.Solid.makeSphere(12.0, cq.Vector(xe, 0, 0)).cut(box(xe - 20, xe, -20, 20, -20, 20))
    s = U(spig, U(dome, cyl(12.0, xe - 0.0, xe + 0.01, "x")).translate(cq.Vector(0.5, 0, 0)), cyl(12.0, xe, xe + 0.5, "x"))
    return s.cut(cyl(1.7, -12, 12, "y", (xe - 8, 0)))

def turntable():
    """arm frame (origin = turret axis on hip plane). bolts to turret horn, carries shoulder servo cradle."""
    z0 = ARM_Z0
    disc = cyl(28, z0, z0 + 4)
    boss = cyl(11.0, HORN_TOP + 0.1, z0)
    shz = P["sh_z"]
    # shoulder servo: shaft along y at (0, shz), body toward -x; cradle walls hold it from both z sides
    xa, xb = -SV_BACK - 2, SV["shaft_off"] + 2
    lower = box(xa, xb, -SV["H"] / 2, SV["H"] / 2, z0 + 4, shz - SV["W"] / 2 - 0.5)
    upper = box(xa, xb - 16, -SV["H"] / 2, SV["H"] / 2, shz + SV["W"] / 2 + 0.5, shz + SV["W"] / 2 + 3.5)
    post = box(xa, xa + 5, -SV["H"] / 2, SV["H"] / 2, z0 + 4, shz + SV["W"] / 2 + 3.5)
    ear = U(box(-12, 12, -SV["H"] / 2 - EAR_T, -SV["H"] / 2, z0 + 4, shz),
            cyl(12, -SV["H"] / 2 - EAR_T, -SV["H"] / 2, "y", (0, shz)))
    s = U(disc, boss, lower, upper, post, ear)
    s = s.cut(horn_holes("z", HORN_TOP - 1, z0 + 5))
    s = s.cut(cyl(1.25, -SV["H"] / 2 - EAR_T - 1, -SV["H"] / 2 + 0.1, "y", (0, shz)))
    sv = box(-SV_BACK - P["clr"], SV["shaft_off"] + P["clr"], -SV["H"] / 2 - P["clr"], SV["H"] / 2 + P["clr"],
             shz - SV["W"] / 2 - P["clr"], shz + SV["W"] / 2 + P["clr"])
    return s.cut(sv)

CLAW_SV = (-5.5, 11.35, -26.0)   # MG90S origin in claw frame (shaft along +y)

def claw():
    """passive wrist: hangs on M3 pin (623zz in forearm fork). frame: pin at origin, claw points -z.
    MG90S lies in the housing with its shaft along +y; horn + pushrod drive the moving jaw."""
    hub = U(box(-8, 8, -7.6, 7.6, -17, 6), cyl(8, -7.6, 7.6, "y", (0, 0)))
    house = box(-18, 18, -13.5, 13.5, -35, -17)
    cx, cy, cz = CLAW_SV
    c = P["clr"]
    cav = U(box(cx - 5.9 - c, cx + 16.9 + c, -13.6, cy + c, cz - 6.1 - c, cz + 6.1 + c),
            box(cx - 10.6 - c, cx + 21.7 + c, cy - 8.5 - c, cy - 6.0 + c, cz - 6.1 - c, cz + 6.1 + c),
            cyl(6.2, cy - 0.5, 14, "y", (cx, cz)))
    s = U(hub, house).cut(cav).cut(cyl(1.6, -10, 10, "y", (0, 0)))
    for x in (cx - 8.25, cx + 19.35):
        s = s.cut(cyl(1.0, -14, 14, "y", (x, cz)))
    return s

def scoop_jaw(sgn):
    """scoop jaw hanging under the housing (x side = sgn)."""
    c = P["claw"]
    def bx(a, b, *r): return box(min(a, b), max(a, b), *r)
    back = bx(sgn * 12, sgn * 14.5, -14, 14, -c, -35)
    lip = bx(sgn * 1, sgn * 14.5, -14, 14, -c, -c + 2.5)
    sides = U(bx(sgn * 1, sgn * 14.5, 12, 14, -c, -38), bx(sgn * 1, sgn * 14.5, -14, -12, -c, -38))
    return U(back, lip, sides)

def battery_tray():
    """hangs under the bottom plate on 4 posts; battery sits on floor, held by 2 straps."""
    z_top = -ZT
    zf = z_top - 3 - 30 - P["clr"] - 1.0         # battery top 3 mm under plate
    floor = box(-72, 72, -26, 26, zf - 2.5, zf)
    rails = U(box(-72, 72, 23.5, 26, zf, zf + 8), box(-72, 72, -26, -23.5, zf, zf + 8),
              box(69.5, 72, -26, 26, zf, zf + 8), box(-72, -69.5, -26, 26, zf, zf + 8))
    posts = U(*[cyl(4.0, zf, z_top, "z", (x, y)) for x, y in TRAY_LOCAL])
    s = U(floor, rails, posts)
    for x, y in TRAY_LOCAL:
        s = s.cut(cyl(1.6, zf - 3, z_top + 1, "z", (x, y)))
    for x in (-35, 35):
        s = s.cut(box(x - 10, x + 10, -24, 24, zf - 3, zf + 1))            # strap slots
    return s, zf

def standoff():
    return cyl(3.5, -ZP, ZP).cut(cyl(1.6, -ZP - 1, ZP + 1))

def cell_spacer():
    s = box(-30, 0, -10, 10, -ZT - 13, -ZT)
    for x in (-25, -5):
        s = s.cut(cyl(1.7, -ZT - 14, -ZT + 1, "z", (x, 7))).cut(cyl(1.7, -ZT - 14, -ZT + 1, "z", (x, -7)))
    for x in (-25, -10):
        s = s.cut(cyl(2.1, -ZT - 14, -ZT + 1, "z", (x, 0)))
    return s

def bin_outline():
    x0 = P["bin_x0"]; x1 = x0 - P["bin_len"]; w = P["bin_w"] / 2; wf = P["bin_wf"] / 2; xt = x0 - P["bin_taper"]
    return [(x0, -wf), (x0, wf), (xt, w), (x1, w), (x1, -w), (xt, -w)]

def bin_body():
    """3-compartment rear bin; front corners tapered so the rear legs can swing back (see report)."""
    x0 = P["bin_x0"]; x1 = x0 - P["bin_len"]; w = P["bin_w"] / 2; t = P["bin_wall"]
    zb, zt = P["bin_zb"], P["bin_zt"]
    pts = bin_outline()
    outer = cq.Workplane("XY").polyline(pts).close().extrude(zt - zb).val().translate(cq.Vector(0, 0, zb))
    outer = fz(outer, 6)
    inner = cq.Workplane("XY").polyline(pts).close().offset2D(-t).extrude(zt - zb).val().translate(cq.Vector(0, 0, zb + t))
    s = outer.cut(inner)
    for y in (-w / 3, w / 3):
        s = U(s, box(x1 + 1, x0 - 1, y - 1, y + 1, zb + 1, zt - 15).intersect(outer))
    for y in (-14, 14):
        for z in (-50, -10):
            s = s.cut(cyl(1.7, x0 - t - 1, x0 + 1, "x", (y, z)))
    return s

def bin_volume_l():
    x0 = P["bin_x0"]
    pts = bin_outline()
    t = P["bin_wall"]
    inner = cq.Workplane("XY").polyline(pts).close().offset2D(-t).extrude(P["bin_zt"] - P["bin_zb"] - t).val()
    return inner.Volume() / 1e6

def bin_hanger():
    """bolted under the load-cell free end, flange bolts to the bin front wall."""
    x0 = P["bin_x0"]
    zc = CELL_Z - 12.7
    tab = box(x0, CELL_X0 + 22, -14, 14, zc - 6, zc)
    fl = box(x0, x0 + 4, -20, 20, -56, zc)
    rib = box(x0, CELL_X0 + 20, -2, 2, zc - 6 - 8, zc - 6)
    s = U(tab, fl, rib)
    for x in (CELL_X0 + 5, CELL_X0 + 20):
        s = s.cut(cyl(2.1, zc - 20, zc + 1, "z", (x, 0)))
    for y in (-14, 14):
        for z in (-50, -10):
            s = s.cut(cyl(1.7, x0 - 1, x0 + 5, "x", (y, z)))
    return s

def chute():
    """selector chute: trough tilting about x (pivot z=26), steers trash into left / centre / right bin."""
    s = box(-60, 60, -28, 28, -2, 0)
    s = U(s, box(-60, 60, 26, 28, 0, 14), box(-60, 60, -28, -26, 0, 14), cyl(4, -66, 60, "x", (0, 0)))
    return s.cut(cyl(1.6, -67, 61, "x", (0, 0)))

def chute_post():
    """front pivot post (on the bin front rim)."""
    return U(box(-6, 0, -8, 8, -12, 10), cyl(5, -6, 0, "x", (0, 10))).cut(cyl(1.6, -7, 1, "x", (0, 10)))

CAM_TILT = 35.0
CAM_POS = (134.0, 0.0, 0.0)

def cam_bracket():
    """front block clamped between the plates (4x M3 through both), nose carries the AI camera tilted down."""
    blk = box(104, 120, -18, 18, -ZP, ZP)
    nose = box(118, 128, -16, 16, -14, 14)
    s = U(blk, nose)
    for x, y in CAM_HOLES: s = s.cut(cyl(1.6, -ZP - 1, ZP + 1, "z", (x, y)))
    s = s.cut(box(110, 114, -11, 11, -ZP - 1, ZP + 1))                     # ribbon cable window
    face = cq.Location(cq.Vector(*CAM_POS)) * cq.Location(cq.Vector(), cq.Vector(0, 1, 0), CAM_TILT)
    s = s.cut(box(-14, 1, -12.8, 12.8, -12.8, 12.8).moved(face))
    return s

def mg_servo_mount():
    """holds the chute MG90S on the bin rear wall (outside); local x points away from the bin."""
    pl = box(0, 3, -16, 16, -22, 10)
    arms = U(box(0, 8.5, 7, 10, -22, 10), box(0, 8.5, -10, -7, -22, 10))
    ear = box(5.5, 8.5, -16, 16, -22, 10)
    s = U(pl, arms, ear).cut(cyl(6.3, -1, 4, "x", (0, 0)))
    s = s.cut(box(3, 12, -6.4, 6.4, -17.2, 6.2))
    for z in (8.25, -19.35):
        s = s.cut(cyl(1.0, 4, 12, "x", (0, z)))
    for y in (-12, 12):
        s = s.cut(cyl(1.7, -1, 4, "x", (y, -15)))
    return s

# ============================================================ layout constants
STANDOFFS = [(112, 32), (112, -32), (-112, 32), (-112, -32), (35, 52), (35, -52), (-35, 52), (-35, -52)]
PI_C = (-55, 0); PI_Z = -ZP + 5.0
PI_HOLES = [(PI_C[0] + x, PI_C[1] + y) for x in (-39, 19) for y in (-24.5, 24.5)]
ESP_C = (-55, 0); ESP_HOLES = [(ESP_C[0] + x, ESP_C[1] + y) for x in (-32, 32) for y in (-10.5, 10.5)]   # VERIFY
BAT_X = 50.0
TRAY_LOCAL = [(-60, 30), (60, 30), (-60, -30), (60, -30)]
TRAY_HOLES = [(BAT_X + x, y) for x, y in TRAY_LOCAL]
CELL_X0 = -120.0; CELL_Z = -ZT - 13      # load cell top face, free end at x -120..-100
CELL_HOLES = [(-40 + x, y) for x in (-25, -5) for y in (-7, 7)]
ADP_C = (78, 0); ADP_HOLES = [(ADP_C[0] + x, ADP_C[1] + y) for x in (-18, 18) for y in (-11, 11)]  # VERIFY
BUCK_C = (78, 0); BUCK_HOLES = [(BUCK_C[0] + x, BUCK_C[1] + y) for x in (-19, 19) for y in (-8, 8)]  # VERIFY
IMU_C = (-5, 0); IMU_HOLES = [(IMU_C[0] + x, IMU_C[1] + y) for x in (-6.35, 6.35) for y in (-10.2, 10.2)]  # VERIFY
PWR_C = (-109, 0); PWR_HOLES = [(PWR_C[0], y) for y in (-15, 15)]
CAM_HOLES = [(108, -15), (108, 15), (116, -15), (116, 15)]

# ============================================================ kinematics
def neutral_foot_leg():
    return (P["reach"], 0.0, -P["H"])

def leg_ik_local(fx, fy, fz):
    t1 = math.atan2(fy, fx)
    r = math.hypot(fx, fy)
    Lx = r - P["Lc"]
    Lf, Lt = P["Lf"], P["Lt"]
    D = min(max(math.hypot(Lx, fz), abs(Lf - Lt) + .5), Lf + Lt - .5)
    t2 = math.atan2(fz, Lx) + math.acos((Lf ** 2 + D ** 2 - Lt ** 2) / (2 * Lf * D))
    t3 = math.acos((Lf ** 2 + Lt ** 2 - D ** 2) / (2 * Lf * Lt)) - math.pi
    return t1 / DEG, t2 / DEG, t3 / DEG

def arm_ik(r, z):
    A1, A2 = P["A1"], P["A2"]
    d = min(max(math.hypot(r, z), abs(A1 - A2) + 2), A1 + A2 - 1)
    b = math.atan2(z, r)
    al = math.acos((A1 ** 2 + d ** 2 - A2 ** 2) / (2 * A1 * d))
    qa, qb = b + al, b - al
    q1 = qa if math.sin(qa) >= math.sin(qb) else qb
    el = (A1 * math.cos(q1), A1 * math.sin(q1))
    q12 = math.atan2(z - el[1], r - el[0])
    return q1 / DEG, (q12 - q1) / DEG

BIN_XC = P["bin_x0"] - P["bin_len"] / 2
ARM_POSES = {
    "rest": (0, (95, 75)),
    "reach": (0, (205 - P["turret_x"], 20 + P["claw"] - P["H"] - P["sh_z"])),
    "dump": (180, (P["turret_x"] - BIN_XC, P["bin_zt"] + 40 + P["claw"] - P["sh_z"])),
}

# ============================================================ build parts (once)
print("building parts ...")
PARTS = {}
PARTS["plate_top"] = plate(True)
PARTS["plate_bottom"] = plate(False)
PARTS["servo_mount"] = servo_mount()
PARTS["coxa_bracket"] = coxa_bracket()
PARTS["femur"] = link_cradle(P["Lf"], "femur")
PARTS["tibia"] = link_tip(P["Lt"], "foot")
PARTS["foot_tpu"] = foot()
PARTS["turntable"] = turntable()
PARTS["upper_arm"] = link_cradle(P["A1"], "upper")
PARTS["forearm"] = link_tip(P["A2"], "wrist")
PARTS["claw_body"] = claw()
PARTS["scoop_jaw_L"] = scoop_jaw(1)
PARTS["scoop_jaw_R"] = scoop_jaw(-1)
tray, TRAY_ZF = battery_tray()
PARTS["battery_tray"] = tray
PARTS["standoff_40"] = standoff()
PARTS["cell_spacer"] = cell_spacer()
PARTS["bin"] = bin_body()
PARTS["bin_hanger"] = bin_hanger()
PARTS["chute"] = chute()
PARTS["chute_post"] = chute_post()
PARTS["cam_bracket"] = cam_bracket()
PARTS["chute_servo_mount"] = mg_servo_mount()
PRINTED = dict(PARTS)
MAT = {k: "PETG" for k in PRINTED}
MAT["foot_tpu"] = "TPU 95A"
QTY = dict(plate_top=1, plate_bottom=1, servo_mount=7, coxa_bracket=6, femur=6, tibia=6, foot_tpu=6, turntable=1,
           upper_arm=1, forearm=1, claw_body=1, scoop_jaw_L=1, scoop_jaw_R=1, battery_tray=1, standoff_40=8,
           cell_spacer=1, bin=1, bin_hanger=1, chute=1, chute_post=1, cam_bracket=1, chute_servo_mount=1)
VENDOR = {"st3215": servo_st3215(), "mg90s": servo_mg90s(), "pi5": pi5(), "lipo": lipo(), "load_cell": load_cell(),
          "esp32": board(69, 25.5, comp=3.5), "adapter": board(45, 30, comp=10), "buck": board(45, 23, comp=12),
          "imu": board(17.8, 25.6, comp=2), "pwr": box(-9, 9, -22, 22, 0, 25), "camera": ai_camera(),
          "bearing": cyl(5, -2, 2, "y").cut(cyl(1.5, -3, 3, "y"))}

# ============================================================ assembly per pose
C = dict(plate=(0.20, 0.22, 0.25), print=(0.95, 0.75, 0.15), print2=(0.25, 0.55, 0.85), tpu=(0.1, 0.1, 0.1),
         servo=(0.12, 0.12, 0.14), pcb=(0.1, 0.45, 0.2), bat=(0.25, 0.35, 0.8), bin=(0.18, 0.6, 0.32),
         metal=(0.7, 0.7, 0.72), cam=(0.8, 0.2, 0.2))

def assemble(legs, arm, chute_tilt=0.0):
    """legs: {name: (t1, t2, t3) deg} ; arm: (yaw, q1, q2) deg. returns list of (name, part_key, Location, colour, group)."""
    A = []
    A.append(("plate_top", "plate_top", L(), C["plate"], "body"))
    A.append(("plate_bottom", "plate_bottom", L(), C["plate"], "body"))
    for i, (x, y) in enumerate(STANDOFFS):
        A.append((f"standoff_{i}", "standoff_40", L(x, y), C["metal"], "body"))
    for n, (hx, hy, a) in HIPS.items():
        t1, t2, t3 = legs[n]
        base = L(hx, hy, 0, rz=a)
        A.append((f"{n}_coxa_servo", "V:st3215", base * L(0, 0, SV_TOP, rz=180), C["servo"], f"{n}_fixed"))
        A.append((f"{n}_coxa_mount", "servo_mount", base, C["print2"], f"{n}_fixed"))
        leg = base * L(rz=t1)
        A.append((f"{n}_coxa_bracket", "coxa_bracket", leg, C["print"], f"{n}_coxa"))
        A.append((f"{n}_coxa_bearing", "V:bearing", leg * L(0, 0, -ARM_Z0 - ARM_T / 2, rx=90), C["metal"], f"{n}_coxa"))
        A.append((f"{n}_femur_servo", "V:st3215", leg * L(P["Lc"], SV["H"] / 2, 0, rx=-90), C["servo"], f"{n}_coxa"))
        fem = leg * L(P["Lc"], 0, 0, ry=-t2)
        A.append((f"{n}_femur", "femur", fem, C["print"], f"{n}_femur"))
        A.append((f"{n}_tibia_servo", "V:st3215", fem * L(P["Lf"], SV["H"] / 2, 0, ry=180) * L(rx=-90), C["servo"], f"{n}_femur"))
        tib = fem * L(P["Lf"], 0, 0, ry=-t3)
        A.append((f"{n}_tibia", "tibia", tib, C["print"], f"{n}_tibia"))
        A.append((f"{n}_foot", "foot_tpu", tib, C["tpu"], f"{n}_tibia"))
    # turret + arm
    yaw, q1, q2 = arm
    tb = L(P["turret_x"], 0, 0)
    A.append(("turret_servo", "V:st3215", tb * L(0, 0, SV_TOP, rz=180), C["servo"], "turret_fixed"))
    A.append(("turret_mount", "servo_mount", tb, C["print2"], "turret_fixed"))
    af = tb * L(rz=yaw)
    A.append(("turntable", "turntable", af, C["print"], "arm_base"))
    A.append(("shoulder_servo", "V:st3215", af * L(0, SV["H"] / 2, P["sh_z"], ry=180) * L(rx=-90), C["servo"], "arm_base"))
    ua = af * L(0, 0, P["sh_z"], ry=-q1)
    A.append(("upper_arm", "upper_arm", ua, C["print"], "arm_upper"))
    A.append(("elbow_servo", "V:st3215", ua * L(P["A1"], SV["H"] / 2, 0, ry=180) * L(rx=-90), C["servo"], "arm_upper"))
    fa = ua * L(P["A1"], 0, 0, ry=-q2)
    A.append(("forearm", "forearm", fa, C["print"], "arm_fore"))
    cl = fa * L(P["A2"], 0, 0, ry=q1 + q2)
    A.append(("claw_body", "claw_body", cl, C["print2"], "arm_claw"))
    A.append(("claw_servo", "V:mg90s", cl * L(*CLAW_SV, rx=-90), C["servo"], "arm_claw"))
    A.append(("scoop_jaw_L", "scoop_jaw_L", cl, C["print"], "arm_claw"))
    A.append(("scoop_jaw_R", "scoop_jaw_R", cl, C["print"], "arm_claw"))
    # electronics
    A.append(("pi5", "V:pi5", L(PI_C[0], PI_C[1], PI_Z), C["pcb"], "elec"))
    A.append(("esp32", "V:esp32", L(ESP_C[0], ESP_C[1], ZP - 4.0, rx=180), C["pcb"], "elec_top"))
    A.append(("bus_adapter", "V:adapter", L(ADP_C[0], ADP_C[1], -ZP + 5), C["pcb"], "elec"))
    A.append(("buck_5v", "V:buck", L(BUCK_C[0], BUCK_C[1], ZP - 4.0, rx=180), C["pcb"], "elec_top"))
    A.append(("imu", "V:imu", L(IMU_C[0], IMU_C[1], ZP - 4.0, rx=180), C["pcb"], "elec_top"))
    A.append(("power_block", "V:pwr", L(PWR_C[0], PWR_C[1], -ZP), C["metal"], "elec"))
    A.append(("camera", "V:camera", L(*CAM_POS, ry=CAM_TILT), C["cam"], "head"))
    A.append(("cam_bracket", "cam_bracket", L(), C["print2"], "head"))
    # battery
    A.append(("battery_tray", "battery_tray", L(BAT_X, 0, 0), C["print2"], "battery"))
    A.append(("battery", "V:lipo", L(BAT_X, 0, -ZT - 3), C["bat"], "battery"))
    # bin
    A.append(("cell_spacer", "cell_spacer", L(-40, 0, 0), C["print2"], "cell"))
    A.append(("load_cell", "V:load_cell", L(CELL_X0, 0, CELL_Z), C["metal"], "cell"))
    A.append(("bin_hanger", "bin_hanger", L(), C["print2"], "bin"))
    A.append(("bin", "bin", L(), C["bin"], "bin"))
    x1 = P["bin_x0"] - P["bin_len"]
    A.append(("chute", "chute", L(BIN_XC, 0, P["bin_zt"] + 11, rx=chute_tilt), C["print"], "chute"))
    A.append(("chute_post", "chute_post", L(P["bin_x0"] - P["bin_wall"] + 0.0, 0, P["bin_zt"] + 1), C["print2"], "bin"))
    A.append(("chute_servo_mount", "chute_servo_mount", L(x1, 0, P["bin_zt"] + 11, rz=180), C["print2"], "bin"))
    A.append(("chute_servo", "V:mg90s", L(x1 - 3, 0, P["bin_zt"] + 11, ry=90), C["servo"], "bin"))
    return A

def shape_of(key):
    return VENDOR[key[2:]] if key.startswith("V:") else PARTS[key]

def placed(A):
    return [(n, shape_of(k).moved(loc), col, g, k) for n, k, loc, col, g in A]

# ---------------------------------------------------------------- poses
def stance_legs(H=None, dt1=0.0, dz=None):
    H = P["H"] if H is None else H
    out = {}
    for n in HIPS:
        f = (P["reach"], 0.0, -H)
        t1, t2, t3 = leg_ik_local(*f)
        out[n] = (t1 + dt1, t2, t3)
    return out

def arm_angles(name):
    yaw, (r, z) = ARM_POSES[name]
    q1, q2 = arm_ik(r, z)
    return (yaw, q1, q2)

POSES = {
    "stand_rest": (stance_legs(), arm_angles("rest"), 0),
    "stand_reach": (stance_legs(), arm_angles("reach"), 0),
    "stand_dump": (stance_legs(), arm_angles("dump"), 28),
}

# ============================================================ interference check
ALLOWED = set()          # pairs that touch by design (bolted faces) are ignored by a 0.5 mm3 threshold
def check(Pl, label, vol_tol=0.5):
    hits = []
    bbs = [(n, s, s.BoundingBox(), g, k) for n, s, _, g, k in Pl]
    for (n1, s1, b1, g1, k1), (n2, s2, b2, g2, k2) in itertools.combinations(bbs, 2):
        if b1.xmax < b2.xmin or b2.xmax < b1.xmin or b1.ymax < b2.ymin or b2.ymax < b1.ymin or b1.zmax < b2.zmin or b2.zmax < b1.zmin:
            continue
        try:
            v = s1.intersect(s2).Volume()
        except Exception:
            v = -1
        if v > vol_tol or v < 0:
            hits.append((n1, n2, round(v, 1)))
    return hits

def min_dist(a, b):
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    d.Perform()
    return d.Value()

# ---------------------------------------------------------------- range-of-motion sweeps
SIDE = {"LF": (1, "F"), "LM": (1, "M"), "LR": (1, "R"), "RF": (-1, "F"), "RM": (-1, "M"), "RR": (-1, "R")}

def legs_cfg(toward=None, H=None, reach=None, lift=0.0, d=30.0, fold=None):
    """toward: dict pos-> 'mid'|'away'|'front'|'rear'|None ; coxa offset d deg."""
    out = {}
    for n in HIPS:
        sg, pos = SIDE[n]
        f = ((reach or P["reach"]), 0.0, -(H or P["H"]) + lift)
        t1, t2, t3 = leg_ik_local(*f)
        if fold: t2, t3 = fold
        mode = (toward or {}).get(pos)
        off = 0.0
        if mode == "mid": off = {"F": d, "R": -d}[pos]
        elif mode == "away": off = {"F": -d, "R": d}[pos]
        elif mode == "front": off = -d if pos == "M" else 0
        elif mode == "rear": off = d if pos == "M" else 0
        out[n] = (t1 + sg * off, t2, t3)
    return out

SWEEPS = {
    "coxa_front_mid_converge_20": legs_cfg({"F": "mid", "M": "front"}, d=20),
    "coxa_rear_mid_converge_20": legs_cfg({"R": "mid", "M": "rear"}, d=20),
    "coxa_front_away": legs_cfg({"F": "away"}),
    "coxa_rear_toward_bin_20": legs_cfg({"R": "away"}, d=20),
    "crouch_H90": legs_cfg(H=90),
    "tall_H150": legs_cfg(H=150),
    "swing_lift40_in110": legs_cfg(reach=110, lift=40),
    "swing_lift40_out190": legs_cfg(reach=190, lift=40),
    "converge_lifted_20": legs_cfg({"F": "mid", "M": "front"}, lift=40, d=20),
    "rear_bin_lifted_20": legs_cfg({"R": "away"}, lift=40, d=20),
    "fold_t2+80_t3-135": legs_cfg(fold=(80, -135)),
    "fold_t2-45_t3-40": legs_cfg(fold=(-45, -40)),
}

def check_legs(Pl):
    legs = [x for x in Pl if x[3][:2] in HIPS and not x[3].endswith("fixed")]
    rest = Pl
    hits = []
    for a_ in legs:
        for b_ in rest:
            if a_[0] >= b_[0] and b_[3][:2] in HIPS and not b_[3].endswith("fixed"): continue
            if a_[0] == b_[0] or a_[3] == b_[3]: continue
            b1, b2 = a_[1].BoundingBox(), b_[1].BoundingBox()
            if b1.xmax < b2.xmin or b2.xmax < b1.xmin or b1.ymax < b2.ymin or b2.ymax < b1.ymin or b1.zmax < b2.zmin or b2.zmax < b1.zmin:
                continue
            v = a_[1].intersect(b_[1]).Volume()
            if v > 0.5: hits.append((a_[0], b_[0], round(v, 1)))
    return hits

CLEAR_PAIRS = [("LR_femur_servo", "bin"), ("LR_tibia", "bin"), ("LR_femur", "bin"), ("LF_coxa_bracket", "plate_top"),
               ("LF_coxa_bracket", "plate_bottom"), ("LM_coxa_bracket", "plate_bottom"), ("LF_coxa_bracket", "battery_tray"),
               ("LF_coxa_bracket", "battery"), ("turntable", "plate_top"), ("shoulder_servo", "turntable"),
               ("upper_arm", "camera"), ("forearm", "camera"), ("claw_body", "cam_bracket"), ("pi5", "LR_coxa_mount"),
               ("pi5", "esp32"), ("turret_servo", "imu"), ("load_cell", "plate_bottom"), ("bin", "plate_bottom"),
               ("bin", "plate_top"), ("LF_femur", "LF_coxa_bracket"), ("LF_tibia", "LF_femur"), ("LF_tibia", "LF_tibia_servo"),
               ("LF_femur", "LF_femur_servo"), ("LF_femur_servo", "LF_coxa_servo"), ("battery", "plate_bottom")]

# ---------------------------------------------------------------- mass / CoG from the CAD
RHO = {"PETG": 1.27, "TPU 95A": 1.21}
FILL = 0.70                      # effective density factor for 4 walls + 40 % infill (estimate)
VMASS = {"st3215": 68.0, "mg90s": 13.4, "pi5": 70.0, "lipo": 380.0, "load_cell": 30.0, "esp32": 10.0, "adapter": 16.0,
         "buck": 25.0, "imu": 3.0, "pwr": 30.0, "camera": 23.0, "bearing": 1.7}
EXTRA = [("สกรู M2/M3 + heat-set insert + น็อต", 60.0, (0, 0, 0)), ("สายไฟ bus servo + สายไฟหลัก", 70.0, (0, 0, 0))]

def mass_props(A, payload=0.0):
    rows, M, Mx, My, Mz = [], 0.0, 0.0, 0.0, 0.0
    for n, k, loc, col, g in A:
        sh = shape_of(k).moved(loc)
        if k.startswith("V:"):
            m = VMASS[k[2:]] + (2.0 if n.endswith("femur_servo") else 0.0)
        else:
            m = sh.Volume() / 1000 * RHO[MAT[k]] * (1.0 if k == "foot_tpu" else FILL)
        c = sh.Center() if k.startswith("V:") else cq.Shape.centerOfMass(sh)
        rows.append((n, round(m, 1)))
        M += m; Mx += m * c.x; My += m * c.y; Mz += m * c.z
    for n, m, c in EXTRA:
        M += m; Mx += m * c[0]; My += m * c[1]; Mz += m * c[2]
    if payload:
        bc = (BIN_XC - 8, 0, P["bin_zb"] + 35)
        M += payload; Mx += payload * bc[0]; My += payload * bc[1]; Mz += payload * bc[2]
    return dict(mass_g=round(M), cog=(round(Mx / M, 1), round(My / M, 1), round(Mz / M, 1))), rows

if __name__ == "__main__":
    import sys
    report = {"params": P, "poses": {}, "sweeps": {}, "clearances": {}}
    for pname, (legs, arm, tilt) in POSES.items():
        A = assemble(legs, arm, tilt)
        Pl = placed(A)
        hits = check(Pl, pname)
        report["poses"][pname] = {"legs_deg": {k: [round(x, 1) for x in v] for k, v in legs.items()},
                                  "arm_deg": [round(x, 1) for x in arm], "collisions": hits}
        print(pname, "collisions:", hits)
        if "--noexport" not in sys.argv:
            asm = cq.Assembly(name=f"walking_trash_{pname}")
            for n, k, loc, col, g in A:
                asm.add(shape_of(k), name=n, loc=loc, color=cq.Color(*col))
            asm.save(os.path.join(OUT, f"walking_trash_{pname}.step"))
            import trimesh, numpy as np
            scene = trimesh.Scene()
            for n, s, col, g, k in Pl:
                vs, fs = s.tessellate(0.3, 0.4)
                m = trimesh.Trimesh([(v.x, v.y, v.z) for v in vs], fs, process=False)
                m.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
                    name=n, baseColorFactor=[col[0], col[1], col[2], 1.0], metallicFactor=0.1, roughnessFactor=0.6))
                scene.add_geometry(m, node_name=n, geom_name=n)
            scene.export(os.path.join(OUT, f"walking_trash_{pname}.glb"))
    for sname, legs in SWEEPS.items():
        A = assemble(legs, arm_angles("rest"), 0)
        hits = check_legs(placed(A))
        report["sweeps"][sname] = {"legs_deg": {k: [round(x, 1) for x in v] for k, v in legs.items()}, "collisions": hits}
        print("sweep", sname, hits)
    report["arm_sweeps"] = {}
    for yaw in (45, 90, 135, -45, -90, -135):
        for an in ("rest", "dump"):
            _, q1, q2 = arm_angles(an)
            A = assemble(stance_legs(), (yaw, q1, q2), 0)
            Pl = placed(A)
            armp = [x for x in Pl if x[3].startswith("arm") ]
            hits = []
            for a_ in armp:
                for b_ in Pl:
                    if b_[3].startswith("arm"): continue
                    if a_[1].BoundingBox().intersect if False else True:
                        try: v = a_[1].intersect(b_[1]).Volume()
                        except Exception: v = -1
                        if v > 0.5: hits.append((a_[0], b_[0], round(v, 1)))
            report["arm_sweeps"][f"{an}_yaw{yaw}"] = hits
            print("arm", an, yaw, hits)
    for pname in ("stand_rest", "stand_reach", "stand_dump"):
        legs, arm, tilt = POSES[pname]
        Pl = {n: s_ for n, s_, *_ in placed(assemble(legs, arm, tilt))}
        for a_, b_ in CLEAR_PAIRS:
            report["clearances"].setdefault(f"{a_} | {b_}", {})[pname] = round(min_dist(Pl[a_], Pl[b_]), 2)
    A0 = assemble(*POSES["stand_rest"][:2], 0)
    e, rows = mass_props(A0)
    f, _ = mass_props(A0, 500.0)
    report["mass"] = {"empty": e, "full_500g": f, "bin_volume_l": round(bin_volume_l(), 2),
                      "printed_g": {k: round(PRINTED[k].Volume() / 1000 * RHO[MAT[k]] * (1.0 if k == "foot_tpu" else FILL), 1) for k in PRINTED}}
    print("mass", report["mass"]["empty"], report["mass"]["full_500g"], report["mass"]["bin_volume_l"])
    json.dump(report, open(os.path.join(OUT, "report.json"), "w"), ensure_ascii=False, indent=1)
    if "--noexport" not in sys.argv:
        for k, s in PRINTED.items():
            cq.exporters.export(cq.Workplane().add(s), os.path.join(OUT, "parts", f"{k}.step"))
            cq.exporters.export(cq.Workplane().add(s), os.path.join(OUT, "parts", f"{k}.stl"), tolerance=0.05, angularTolerance=0.2)
    print("done")
