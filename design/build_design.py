"""
ขยะเดินได้ (Walking Trash) – mass budget + rough design drawings generator.

Run:  python design/build_design.py
Out:  design/mass_budget.csv, design/design_data.json,
      docs/design/sheet-1..5.svg  (A3 landscape, units = mm)
      design/print.html           (open in a browser -> print / or headless -> PDF)

All geometry is parametric: change the numbers in PARAMS and re-run.
"""
import math, json, csv, os, html

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT_SVG = os.path.join(ROOT, "docs", "design")
OUT_DIR = os.path.join(ROOT, "design")
os.makedirs(OUT_SVG, exist_ok=True)

# ------------------------------------------------------------------ parameters
P = dict(
    Lc=50, Lf=85, Lt=135,          # leg segments (mm)
    H=120,                          # hip plane height above ground, nominal stance (mm)
    reach=150,                      # neutral foot: horizontal distance from coxa axis (mm)
    plate_t=3, plate_gap=40,        # body sandwich: plate thickness, distance between plates
    A1=135, A2=125, claw=45,        # arm: upper, fore link, claw length below wrist
    turret_x=40,                    # arm turret position on top plate
    bin_x0=-110, bin_x1=-260, bin_w=150, bin_zb=-90, bin_zt=15,   # rear bin, relative to hip plane
    payload_g=500,                  # design trash payload
    stride=80, step_h=40,
)
DEG = math.pi / 180
G = 9.81
KGCM = 0.0980665

# hips (body frame: x forward, y left, z up; z=0 = hip plane) and mount angles (deg)
HIPS = {
    "LF": (80, 72, 40), "LM": (0, 92, 90), "LR": (-80, 72, 140),
    "RF": (80, -72, -40), "RM": (0, -92, -90), "RR": (-80, -72, -140),
}
PLATE = [(120, 45), (80, 82), (0, 100), (-80, 82), (-120, 45),
         (-120, -45), (-80, -82), (0, -100), (80, -82), (120, -45)]

# ------------------------------------------------------------------ kinematics
def leg_ik(name, foot):
    """foot = (x,y,z) body frame. returns joints dict (3D points) + angles."""
    hx, hy, a = HIPS[name]
    a *= DEG
    dx, dy = foot[0] - hx, foot[1] - hy
    lx = dx * math.cos(a) + dy * math.sin(a)
    ly = -dx * math.sin(a) + dy * math.cos(a)
    t1 = math.atan2(ly, lx)
    r = math.hypot(lx, ly)
    L = r - P["Lc"]
    z = foot[2]
    Lf, Lt = P["Lf"], P["Lt"]
    D = min(max(math.hypot(L, z), abs(Lf - Lt) + .5), Lf + Lt - .5)
    t2 = math.atan2(z, L) + math.acos((Lf**2 + D**2 - Lt**2) / (2 * Lf * D))
    gam = math.acos((Lf**2 + Lt**2 - D**2) / (2 * Lf * Lt))
    t3 = gam - math.pi
    d = a + t1
    c, s = math.cos(d), math.sin(d)
    hip = (hx, hy, 0)
    fem = (hx + P["Lc"] * c, hy + P["Lc"] * s, 0)
    kn = (fem[0] + Lf * math.cos(t2) * c, fem[1] + Lf * math.cos(t2) * s, Lf * math.sin(t2))
    ft = (kn[0] + Lt * math.cos(t2 + t3) * c, kn[1] + Lt * math.cos(t2 + t3) * s, kn[2] + Lt * math.sin(t2 + t3))
    return dict(hip=hip, fem=fem, knee=kn, foot=ft, t1=t1, t2=t2, t3=t3, L=L)

def neutral_foot(name, H=None, dx=0.0):
    H = P["H"] if H is None else H
    hx, hy, a = HIPS[name]
    a *= DEG
    return (hx + P["reach"] * math.cos(a) + dx, hy + P["reach"] * math.sin(a), -H)

def arm_ik(r, z):
    A1, A2 = P["A1"], P["A2"]
    d = min(max(math.hypot(r, z), abs(A1 - A2) + 2), A1 + A2 - 1)
    b = math.atan2(z, r)
    al = math.acos((A1**2 + d**2 - A2**2) / (2 * A1 * d))
    qa, qb = b + al, b - al
    q1 = qa if math.sin(qa) >= math.sin(qb) else qb
    el = (A1 * math.cos(q1), A1 * math.sin(q1))
    ang2 = math.atan2(z - el[1], r - el[0])
    wr = (el[0] + A2 * math.cos(ang2), el[1] + A2 * math.sin(ang2))
    return el, wr

SH = (P["turret_x"], P["plate_gap"] / 2 + P["plate_t"] + 15)   # shoulder axis (x, z) rel hip plane
ARM_POSES = {
    "rest": (80, 20),
    "reach": (205 - SH[0], 20 + P["claw"] - P["H"] - SH[1]),            # wrist above an item on the ground at x=205
    "dump": ((P["bin_x0"] + P["bin_x1"]) / 2 - SH[0], P["bin_zt"] + 30 + P["claw"] - SH[1]),
}

# ------------------------------------------------------------------ mass budget
def poly_area(pts):
    return abs(sum(pts[i][0] * pts[(i + 1) % len(pts)][1] - pts[(i + 1) % len(pts)][0] * pts[i][1] for i in range(len(pts)))) / 2

RHO = {"PETG": 1.27, "TPU": 1.21}
def printed(vol_cm3, mat="PETG", fill=0.65):
    return round(vol_cm3 * RHO[mat] * fill, 1)

plate_vol = poly_area(PLATE) * P["plate_t"] / 1000       # cm3
rest_el, rest_wr = arm_ik(*ARM_POSES["rest"])
arm_x_el = SH[0] + rest_el[0]
arm_x_wr = SH[0] + rest_wr[0]
bin_xc = (P["bin_x0"] + P["bin_x1"]) / 2

# (group, item, qty, unit_g, x_mm, source)
ITEMS = [
    ("Servo ขา", "Waveshare ST3215 30 kg·cm @12V (femur)", 6, 70, 0, "ทางการ: Waveshare 0.07 kg"),
    ("Servo ขา", "Waveshare ST3215-HS 20 kg·cm @12V (coxa + tibia)", 12, 68, 0, "ทางการ: Waveshare 0.068 kg"),
    ("แขน + มือคีบ", "ST3215-HS (หมุนฐาน + ไหล่ + ศอก)", 3, 68, (SH[0] * 2 + arm_x_el) / 3, "ทางการ: Waveshare 0.068 kg"),
    ("แขน + มือคีบ", "MG90S (มือคีบ/ตัก)", 1, 13.4, arm_x_wr, "ทางการ: TowerPro 13.4 g"),
    ("แขน + มือคีบ", "ชิ้นพิมพ์แขน + ป้อมหมุน", 1, printed(85), (SH[0] + arm_x_wr) / 2, "ประมาณ: 85 cm³ PETG"),
    ("แขน + มือคีบ", "ปากคีบแบบตัก (scoop jaws)", 1, printed(30), arm_x_wr, "ประมาณ: 30 cm³ PETG"),
    ("ถังท้าย", "โครงถัง 3 ช่อง + ฝาเลือกช่อง", 1, printed(95, fill=0.8), bin_xc, "ประมาณ: 95 cm³ PETG"),
    ("ถังท้าย", "ถุงซับในผ้า/ตาข่าย (ถอดได้)", 1, 15, bin_xc, "ประมาณ"),
    ("ถังท้าย", "MG90S (หมุนรางเลือกช่อง)", 1, 13.4, P["bin_x0"] - 30, "ทางการ: TowerPro 13.4 g"),
    ("ถังท้าย", "Load cell 1 kg + HX711", 1, 30, P["bin_x0"] - 10, "ประมาณ"),
    ("ชิ้นพิมพ์ขา", "Coxa bracket", 6, printed(22), 0, "ประมาณ: 22 cm³ PETG"),
    ("ชิ้นพิมพ์ขา", "Femur (โครงคู่)", 6, printed(29), 0, "ประมาณ: 29 cm³ PETG"),
    ("ชิ้นพิมพ์ขา", "Tibia (กลวง)", 6, printed(32), 0, "ประมาณ: 32 cm³ PETG"),
    ("ชิ้นพิมพ์ขา", "ปลายเท้า TPU 95A", 6, printed(4.5, "TPU", 1.0), 0, "ประมาณ: 4.5 cm³ TPU"),
    ("ลำตัว", f"แผ่นบน + แผ่นล่าง {P['plate_t']} mm", 2, printed(plate_vol, fill=0.7), 0, f"คำนวณ: {plate_vol:.0f} cm³/แผ่น"),
    ("ลำตัว", "เสาค้ำ + ผนังข้าง", 1, 35, 0, "ประมาณ"),
    ("ลำตัว", "หัว + ฐานกล้อง", 1, 20, 150, "ประมาณ"),
    ("ลำตัว", "ฝาครอบอิเล็กทรอนิกส์", 1, 45, 0, "ประมาณ"),
    ("อิเล็กทรอนิกส์", "Raspberry Pi 5 (4GB)", 1, 50, -55, "ร้านค้า 45–62 g"),
    ("อิเล็กทรอนิกส์", "Active Cooler ของ Pi 5", 1, 20, -55, "ประมาณ"),
    ("อิเล็กทรอนิกส์", "Raspberry Pi AI Camera (IMX500) + สาย", 1, 23, 168, "ทางการ: 18 g + สาย"),
    ("อิเล็กทรอนิกส์", "ESP32-S3 DevKitC", 1, 10, -20, "ประมาณ"),
    ("อิเล็กทรอนิกส์", "Waveshare Bus Servo Adapter (A)", 1, 16, -30, "ทางการ: 0.016 kg"),
    ("อิเล็กทรอนิกส์", "IMU BNO085", 1, 3, 0, "ประมาณ"),
    ("อิเล็กทรอนิกส์", "Buck 12V→5V 5A (เลี้ยง Pi)", 1, 25, -45, "ประมาณ"),
    ("อิเล็กทรอนิกส์", "XT60 + สวิตช์ + ฟิวส์ + INA226", 1, 30, -60, "ประมาณ"),
    ("อิเล็กทรอนิกส์", "สายไฟ (bus servo daisy-chain)", 1, 70, 0, "ประมาณ"),
    ("น็อต / ลูกปืน", "ลูกปืน 623zz", 21, 1.7, 0, "ประมาณ"),
    ("น็อต / ลูกปืน", "สกรู M2/M3 + heat-set insert", 1, 60, 0, "ประมาณ"),
]
BATTERY = ("แบตเตอรี่", "LiPo 3S 5000 mAh (11.1 V)", 1, 380, None, "ร้านค้า 332–464 g")

def mass_moment(items):
    m = sum(q * u for _, _, q, u, _, _ in items)
    mx = sum(q * u * x for _, _, q, u, x, _ in items)
    return m, mx

m0, mx0 = mass_moment(ITEMS)
mb = BATTERY[3]
# place the battery so the CoG is centred when the bin is HALF full -> empty = slightly forward, full = slightly back
half = P["payload_g"] / 2
xb = ((-(mx0 + half * bin_xc)) / mb)
xb = max(-60, min(60, xb))      # battery must stay inside the plates (pack ~140 x 45 mm)
ITEMS.append(BATTERY[:4] + (round(xb), BATTERY[5]))
M_EMPTY, MX = mass_moment(ITEMS)

def cog(payload):
    return (MX + payload * bin_xc) / (M_EMPTY + payload)

# ------------------------------------------------------------------ stability, torque, speed
def hull(pts):
    pts = sorted(pts)
    cr = lambda o, a, b: (a[0]-o[0])*(b[1]-o[1]) - (a[1]-o[1])*(b[0]-o[0])
    lo, up = [], []
    for q in pts:
        while len(lo) > 1 and cr(lo[-2], lo[-1], q) <= 0: lo.pop()
        lo.append(q)
    for q in reversed(pts):
        while len(up) > 1 and cr(up[-2], up[-1], q) <= 0: up.pop()
        up.append(q)
    return lo[:-1] + up[:-1]

def ssm(pts, c):
    h = hull(pts)
    return min(((b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])) / math.hypot(b[0]-a[0], b[1]-a[1])
               for a, b in zip(h, h[1:] + h[:1]))

def tripod_ssm(cx, stride, shift=0.0):
    worst = 1e9
    for grp in (("LF", "RM", "LR"), ("RF", "LM", "RR")):
        for sh in (stride / 2, -stride / 2):
            pts = [(neutral_foot(n)[0] + sh - shift, neutral_foot(n)[1]) for n in grp]
            worst = min(worst, ssm(pts, (cx, 0)))
    return worst

neu = leg_ik("LM", neutral_foot("LM"))
lever_f = neu["L"] / 1000
lever_t = abs(neu["foot"][0 if False else 1] - neu["knee"][1]) / 1000  # LM leg points along +y
def tq(mass_g, share, lever):
    return mass_g / 1000 * G * share * lever / KGCM

TORQUE = []
for joint, lever, servo, stall in (("femur", lever_f, "ST3215", 30), ("tibia", lever_t, "ST3215-HS", 20)):
    for lab, mass in (("ว่าง", M_EMPTY), ("เต็ม", M_EMPTY + P["payload_g"])):
        row = dict(joint=joint, state=lab, mass_kg=round(mass/1000, 2),
                   tripod_mean=round(tq(mass, 1/3, lever), 1), tripod_worst=round(tq(mass, 1/2, lever), 1),
                   ripple=round(tq(mass, 1/4, lever), 1), servo=servo, stall=stall)
        row["ratio_worst"] = round(stall / row["tripod_worst"], 2)
        TORQUE.append(row)

# speed upper bound: swing limited by the slower of coxa sweep (HS) and tibia lift (HS)
sweep = 2 * math.degrees(math.atan((P["stride"] / 2) / (P["Lc"] + P["reach"] - P["Lc"] + 0)))
t_swing = max(sweep / 60 * 0.094, 2 * 25 / 60 * 0.094) * 2.0     # x2 for load/acceleration
SPEED = {g: round(P["stride"] / (b * t_swing / (1 - b)) / 1000, 2) for g, b in (("tripod", .5), ("ripple", 2/3), ("wave", 5/6))}

DATA = dict(
    params=P, mass_empty_g=round(M_EMPTY), mass_full_g=round(M_EMPTY + P["payload_g"]),
    battery_x=round(xb), bin_xc=bin_xc,
    cog=dict(empty=round(cog(0), 1), half=round(cog(half), 1), full=round(cog(P["payload_g"]), 1)),
    ssm=dict(empty=round(tripod_ssm(cog(0), P["stride"]), 1), full=round(tripod_ssm(cog(P["payload_g"]), P["stride"]), 1),
             full_balanced=round(tripod_ssm(cog(P["payload_g"]), P["stride"], shift=-cog(P["payload_g"])), 1),
             full_bat_centre=round(tripod_ssm((mx0 + P["payload_g"]*bin_xc) / (m0 + mb + P["payload_g"]), P["stride"]), 1),
             cog_full_bat_centre=round((mx0 + P["payload_g"]*bin_xc) / (m0 + mb + P["payload_g"]), 1)),
    neutral=dict(t2=round(math.degrees(neu["t2"]), 1), t3=round(math.degrees(neu["t3"]), 1),
                 lever_femur=round(lever_f*1000, 1), lever_tibia=round(lever_t*1000, 1)),
    torque=TORQUE, speed_upper=SPEED, t_swing_ms=round(t_swing*1000),
    groups={},
)
for g, it, q, u, x, s in ITEMS:
    DATA["groups"][g] = round(DATA["groups"].get(g, 0) + q * u, 1)

with open(os.path.join(OUT_DIR, "mass_budget.csv"), "w", newline="", encoding="utf-8-sig") as f:
    w = csv.writer(f)
    w.writerow(["กลุ่ม", "ชิ้นส่วน", "จำนวน", "น้ำหนัก/ชิ้น (g)", "รวม (g)", "ตำแหน่ง x (mm)", "ที่มา"])
    for g, it, q, u, x, s in ITEMS:
        w.writerow([g, it, q, u, round(q*u, 1), round(x), s])
    w.writerow(["", "รวมตัวเปล่า", "", "", round(M_EMPTY), round(cog(0), 1), ""])
    w.writerow(["", f"รวมถังเต็ม (+{P['payload_g']} g)", "", "", round(M_EMPTY + P['payload_g']), round(cog(P['payload_g']), 1), ""])
DATA["items"] = [dict(group=g, item=it, qty=q, unit=u, total=round(q*u, 1), x=round(x), src=s) for g, it, q, u, x, s in ITEMS]
with open(os.path.join(OUT_DIR, "design_data.json"), "w", encoding="utf-8") as f:
    json.dump(DATA, f, ensure_ascii=False, indent=1)

# ------------------------------------------------------------------ SVG drawing helpers
E = html.escape
INK, MID, LIGHT, ACC, RED, BLUE, GRN, YEL = "#111", "#555", "#9aa", "#0e4a33", "#d6293e", "#2f6fe0", "#2f9e44", "#e9ad00"
FONT = "Leelawadee UI, Tahoma, 'IBM Plex Sans Thai', sans-serif"

class Sheet:
    def __init__(self, num, title, scale_note):
        self.n, self.title, self.scale = num, title, scale_note
        self.e = []
    def add(self, s): self.e.append(s)
    def line(self, a, b, w=.35, c=INK, dash=None, cap="round"):
        d = f' stroke-dasharray="{dash}"' if dash else ""
        self.add(f'<line x1="{a[0]:.2f}" y1="{a[1]:.2f}" x2="{b[0]:.2f}" y2="{b[1]:.2f}" stroke="{c}" stroke-width="{w}" stroke-linecap="{cap}"{d}/>')
    def pline(self, pts, w=.35, c=INK, fill="none", dash=None, close=False, op=1):
        d = f' stroke-dasharray="{dash}"' if dash else ""
        tag = "polygon" if close else "polyline"
        self.add(f'<{tag} points="{" ".join(f"{x:.2f},{y:.2f}" for x, y in pts)}" stroke="{c}" stroke-width="{w}" fill="{fill}" fill-opacity="{op}" stroke-linejoin="round"{d}/>')
    def circle(self, c, r, w=.35, col=INK, fill="none", dash=None):
        d = f' stroke-dasharray="{dash}"' if dash else ""
        self.add(f'<circle cx="{c[0]:.2f}" cy="{c[1]:.2f}" r="{r:.2f}" stroke="{col}" stroke-width="{w}" fill="{fill}"{d}/>')
    def rect(self, x, y, w, h, sw=.35, c=INK, fill="none", rx=0, dash=None):
        d = f' stroke-dasharray="{dash}"' if dash else ""
        self.add(f'<rect x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}" rx="{rx}" stroke="{c}" stroke-width="{sw}" fill="{fill}"{d}/>')
    def text(self, p, t, size=3.2, anchor="start", weight=400, fill=INK, rot=0, italic=False):
        tr = f' transform="rotate({rot:.1f} {p[0]:.2f} {p[1]:.2f})"' if rot else ""
        st = ' font-style="italic"' if italic else ""
        self.add(f'<text x="{p[0]:.2f}" y="{p[1]:.2f}" font-size="{size}" text-anchor="{anchor}" font-weight="{weight}" fill="{fill}"{st}{tr}>{E(str(t))}</text>')
    def lines(self, p, rows, size=3.2, gap=1.45, **kw):
        for i, r in enumerate(rows):
            self.text((p[0], p[1] + i * size * gap), r, size, **kw)
    def dim(self, a, b, off, label, size=3, col=INK):
        dx, dy = b[0]-a[0], b[1]-a[1]
        L = math.hypot(dx, dy) or 1
        nx, ny = -dy/L, dx/L
        A = (a[0]+nx*off, a[1]+ny*off); B = (b[0]+nx*off, b[1]+ny*off)
        sg = 1 if off >= 0 else -1
        self.line(a, (A[0]+nx*1.5*sg, A[1]+ny*1.5*sg), .18, MID)
        self.line(b, (B[0]+nx*1.5*sg, B[1]+ny*1.5*sg), .18, MID)
        self.add(f'<line x1="{A[0]:.2f}" y1="{A[1]:.2f}" x2="{B[0]:.2f}" y2="{B[1]:.2f}" stroke="{col}" stroke-width=".22" marker-start="url(#ar)" marker-end="url(#ar)"/>')
        ang = math.degrees(math.atan2(dy, dx))
        if ang > 90.5 or ang < -89.5: ang += 180
        mx, my = (A[0]+B[0])/2, (A[1]+B[1])/2
        ra = math.radians(ang)
        lx, ly = mx + math.sin(ra)*1.0, my - math.cos(ra)*1.0
        self.add(f'<text x="{lx:.2f}" y="{ly:.2f}" font-size="{size}" text-anchor="middle" fill="{col}" transform="rotate({ang:.1f} {lx:.2f} {ly:.2f})" paint-order="stroke" stroke="#fff" stroke-width=".8">{E(label)}</text>')
    def note_box(self, x, y, w, h, title, rows, size=3.1):
        if h is None: h = 10 + len(rows) * size * 1.45 + 2
        self.rect(x, y, w, h, .3, MID, "#fff", 1.5)
        self.text((x+3, y+5.8), title, 3.7, weight=700)
        self.lines((x+3, y+11.5), rows, size)
        return y + h
    def table(self, x, y, cols, head, rows, size=3.0, rh=5.0):
        """cols = list of (width, anchor)"""
        def row(vals, yy, weight=400, fill=INK):
            cx = x
            for (w, an), v in zip(cols, vals):
                tx = cx + (w - 1.5 if an == "end" else 1.5)
                self.text((tx, yy), v, size, an, weight, fill)
                cx += w
        row(head, y + 3.6, 700, MID)
        self.line((x, y + 5.2), (x + sum(c[0] for c in cols), y + 5.2), .3, MID)
        for i, r in enumerate(rows):
            row(r, y + 5.2 + (i + 1) * rh - 1.3)
        return y + 5.2 + len(rows) * rh + 1
    def svg(self):
        tb = []
        X0, Y0, W, Hh = 10, 10, 400, 277
        tb.append(f'<rect x="{X0}" y="{Y0}" width="{W}" height="{Hh}" fill="none" stroke="{INK}" stroke-width=".6"/>')
        bx, by = 270, 262
        tb.append(f'<rect x="{bx}" y="{by}" width="140" height="25" fill="#fff" stroke="{INK}" stroke-width=".5"/>')
        tb.append(f'<line x1="{bx}" y1="{by+9}" x2="410" y2="{by+9}" stroke="{INK}" stroke-width=".3"/>')
        tb.append(f'<line x1="{bx+95}" y1="{by+9}" x2="{bx+95}" y2="287" stroke="{INK}" stroke-width=".3"/>')
        tb.append(f'<text x="{bx+3}" y="{by+6.5}" font-size="4.4" font-weight="700" fill="{ACC}">ขยะเดินได้ · Walking Trash Hexapod</text>')
        tb.append(f'<text x="{bx+3}" y="{by+15}" font-size="3.6" font-weight="700">{E(self.title)}</text>')
        tb.append(f'<text x="{bx+3}" y="{by+21.5}" font-size="2.7" fill="{MID}">แบบร่างเบื้องต้นสำหรับให้ทีมออกแบบต่อ · หน่วย mm · {E(self.scale)}</text>')
        tb.append(f'<text x="{bx+117.5}" y="{by+15}" font-size="3" text-anchor="middle" fill="{MID}">แผ่นที่</text>')
        tb.append(f'<text x="{bx+117.5}" y="{by+22}" font-size="5" text-anchor="middle" font-weight="700">{self.n} / 5</text>')
        tb.append(f'<text x="{bx+3}" y="{by+-2}" font-size="2.4" fill="{MID}">ร่าง 14 ธ.ค. 2026 · สร้างจาก design/build_design.py (แก้ค่าแล้วรันใหม่ได้)</text>')
        return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 420 297" width="420mm" height="297mm" font-family="{FONT}">'
                f'<defs><marker id="ar" viewBox="0 0 10 10" refX="10" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse">'
                f'<path d="M0,1.5 L10,5 L0,8.5 z" fill="{INK}"/></marker></defs>'
                f'<rect width="420" height="297" fill="#fff"/>' + "".join(self.e) + "".join(tb) + "</svg>")

class View:
    def __init__(self, ox, oy, k): self.ox, self.oy, self.k = ox, oy, k
    def __call__(self, x, y): return (self.ox + self.k * x, self.oy - self.k * y)

def view_label(s, p, t, sub):
    s.text(p, t, 4.2, weight=700, fill=ACC)
    s.text((p[0], p[1] + 4.6), sub, 2.8, fill=MID)

def legs_neutral():
    return {n: leg_ik(n, neutral_foot(n)) for n in HIPS}

LEGS = legs_neutral()
BINX0, BINX1, BW = P["bin_x0"], P["bin_x1"], P["bin_w"]
H = P["H"]

# ------------------------------------------------------------------ SHEET 1: general arrangement
def ground(s, x0, x1, y):
    s.line((x0, y), (x1, y), .5, INK)
    n = int((x1 - x0) / 4)
    for i in range(n):
        s.line((x0 + 2 + i * 4, y), (x0 - .5 + i * 4, y + 2.5), .2, MID)

def bin_side(s, f, col=GRN):
    s.pline([f(BINX0, P["bin_zt"]), f(BINX1, P["bin_zt"]), f(BINX1 + 10, P["bin_zb"]), f(BINX0, P["bin_zb"])], .45, col, "#2f9e44", close=True, op=.1)

def arm_pts(f, key):
    el, wr = arm_ik(*ARM_POSES[key])
    sx, sz = SH
    return [f(sx, sz), f(sx + el[0], sz + el[1]), f(sx + wr[0], sz + wr[1]), f(sx + wr[0], sz + wr[1] - P["claw"])]

def sheet1():
    s = Sheet(1, "ภาพรวมตัวหุ่น (General arrangement)", "มาตราส่วน 1:3.5 (บน) · 1:4 (ข้าง/หน้า)")
    v = View(120, 128, 1/3.5)
    view_label(s, (18, 22), "มุมบน (TOP)", "ท่ายืนปกติ หัวชี้ไปทางขวา")
    k = v.k
    s.pline([v(BINX0, BW/2), v(BINX1, BW/2), v(BINX1, -BW/2), v(BINX0, -BW/2)], .45, GRN, "#2f9e44", close=True, op=.08)
    for i in (1, 2):
        s.line(v(BINX0, BW/2 - i*BW/3), v(BINX1, BW/2 - i*BW/3), .25, GRN, "1.5,1")
    for i, lab in enumerate(("รีไซเคิล", "ทั่วไป", "อินทรีย์")):
        p = v((BINX0 + BINX1)/2, BW/2 - (i + .5)*BW/3)
        s.text((p[0], p[1] + 1), lab, 2.6, "middle", fill=GRN)
    s.pline([v(*p) for p in PLATE], .5, INK, "#e9eee9", close=True)
    hc = v(150, 0)
    s.add(f'<ellipse cx="{hc[0]:.2f}" cy="{hc[1]:.2f}" rx="{30*k:.2f}" ry="{45*k:.2f}" fill="#e9eee9" stroke="{INK}" stroke-width=".45"/>')
    s.rect(*v(165, 12), 12*k, 24*k, .3, INK, "#333")
    bx = DATA["battery_x"]
    s.rect(*v(bx - 70, 23), 140*k, 46*k, .3, RED, "#d6293e18", dash="1.2,.8")
    s.text(v(bx + 30, 30), "แบต 3S (ระหว่างแผ่น)", 2.4, "middle", fill=RED)
    s.rect(*v(-55 - 42.5, 28), 85*k, 56*k, .3, BLUE, "#2f6fe018", dash="1.2,.8")
    s.text(v(-55, -36), "Pi 5", 2.4, "middle", fill=BLUE)
    _, wr = arm_ik(*ARM_POSES["rest"])
    s.line(v(P["turret_x"], 0), v(SH[0] + wr[0], 0), 2.0, "#c99a00")
    s.circle(v(P["turret_x"], 0), 24*k, .4, INK, "#ffc61a")
    for n, L in LEGS.items():
        pts = [v(L[q][0], L[q][1]) for q in ("hip", "fem", "knee", "foot")]
        s.pline(pts, 2.1, "#2a3a32"); s.pline(pts, .3, "#fff")
        for q in ("hip", "fem", "knee"):
            s.circle(v(L[q][0], L[q][1]), 1.2, .3, INK, "#111")
        fp = v(L["foot"][0], L["foot"][1])
        s.circle(fp, 1.5, .3, INK, YEL)
        s.text((fp[0], fp[1] + (5 if L["foot"][1] < 0 else -3)), n, 2.8, "middle", 700)
    tri = [v(LEGS[n]["foot"][0], LEGS[n]["foot"][1]) for n in ("LF", "RM", "LR")]
    s.pline(tri, .3, "#c99a00", dash="2,1", close=True)
    for key, col in (("empty", GRN), ("full", RED)):
        c = v(DATA["cog"][key], 0)
        s.circle(c, 1.5, .45, col, "#fff")
        s.line((c[0]-2.4, c[1]), (c[0]+2.4, c[1]), .35, col); s.line((c[0], c[1]-2.4), (c[0], c[1]+2.4), .35, col)
    LF, LR, LM, RM = (LEGS[q]["foot"] for q in ("LF", "LR", "LM", "RM"))
    s.dim(v(LR[0], LR[1]), v(LF[0], LF[1]), -5, f"{LF[0]-LR[0]:.0f}")
    s.dim(v(225, RM[1]), v(225, LM[1]), 0, f"{LM[1]-RM[1]:.0f}")
    s.line(v(LM[0], LM[1]), v(228, LM[1]), .15, MID, "1,1"); s.line(v(RM[0], RM[1]), v(228, RM[1]), .15, MID, "1,1")
    s.dim(v(BINX1, -BW/2), v(BINX0, -BW/2), 5, f"{BINX0-BINX1:.0f}")
    s.dim(v(BINX1, -BW/2), v(BINX1, BW/2), -5, f"{BW:.0f}")
    s.dim(v(BINX1, -262), v(178, -262), 4, f"ยาวรวม {178-BINX1:.0f} (ถังถึงหัว)")
    s.lines((18, 214), [
        "• ขาซ้าย-ขวาสมมาตร: หน้า ±40°, กลาง ±90°, หลัง ±140°",
        f"• ปลายเท้าปกติห่างแกน coxa {P['reach']} mm ในแนวนอน",
        "• เส้นประเหลือง = สามเหลี่ยมรองรับ tripod (LF-RM-LR)",
        f"• ⊕ เขียว = CoG ถังว่าง (x {DATA['cog']['empty']:+.0f}) · ⊕ แดง = CoG ถังเต็ม (x {DATA['cog']['full']:+.0f})",
        f"• แบต 3S วางที่ x = {bx:+d} mm ถ่วงถังท้าย · Pi 5 อยู่บนแผ่นบนช่วงหลัง",
        "• แขนพับอยู่บนป้อมหมุนด้านหน้า ช่วยถ่วงน้ำหนักกับถัง",
    ], 2.9)
    # side view (1:4)
    w = View(300, 98, 1/4)
    view_label(s, (215, 22), "มุมข้าง (SIDE, มองจากขวา)", f"หัวชี้ไปทางขวา · ระนาบสะโพกสูง {H} mm")
    gy = w(0, -H)[1]
    ground(s, 225, 405, gy)
    bin_side(s, w)
    zt = P["plate_gap"]/2 + P["plate_t"]
    s.rect(*w(-120, zt), 240/4, 2*zt/4, .45, INK, "#e9eee9")
    hc = w(148, 0)
    s.add(f'<ellipse cx="{hc[0]:.2f}" cy="{hc[1]:.2f}" rx="8" ry="6.5" fill="#e9eee9" stroke="{INK}" stroke-width=".45"/>')
    s.rect(*w(170, 8), 2.5, 4, .3, INK, "#333")
    for n in ("RF", "RM", "RR"):
        L = LEGS[n]
        pts = [w(L[q][0], L[q][2]) for q in ("hip", "fem", "knee", "foot")]
        s.pline(pts, 1.5, "#2a3a32"); s.pline(pts, .25, "#fff")
        s.circle(w(L["foot"][0], L["foot"][2]), 1.1, .3, INK, YEL)
    for key, dash, col, wd in (("reach", "1.5,1", MID, .45), ("dump", "1.5,1", MID, .45), ("rest", None, "#c99a00", 1.1)):
        s.pline(arm_pts(w, key), wd, col, dash=dash)
    rp = arm_pts(w, "reach")[-1]
    s.text((rp[0] + 2, rp[1] - 1), "คีบที่พื้น", 2.5, fill=MID)
    dp = arm_pts(w, "dump")[2]
    s.text((dp[0] - 2, dp[1] - 2), "เทลงถัง", 2.5, "end", fill=MID)
    s.dim(w(-290, -H), w(-290, 0), 0, f"H {H}")
    s.line(w(-290, 0), w(-120, 0), .15, MID, "1,1")
    s.dim(w(BINX1 + 5, -H), w(BINX1 + 5, P["bin_zb"]), 0, f"{H + P['bin_zb']:.0f}")
    s.dim(w(100, -H), w(100, -zt), 0, f"{H - zt:.0f}")
    s.text((225, gy + 9), f"ระยะใต้ท้อง: ลำตัว {H - zt:.0f} mm · ถัง {H + P['bin_zb']:.0f} mm (ปรับ H ได้ 90–150)", 2.7, fill=MID)
    # front view (1:4)
    f = View(285, 190, 1/4)
    view_label(s, (215, 150), "มุมหน้า (FRONT)", "มองจากด้านหน้า (ขากลาง + ขาหน้า)")
    ground(s, 220, 350, f(0, -H)[1])
    s.rect(*f(-BW/2, P["bin_zt"]), BW/4, (P["bin_zt"] - P["bin_zb"])/4, .3, GRN, dash="1.2,.8")
    s.rect(*f(-100, zt), 200/4, 2*zt/4, .45, INK, "#e9eee9")
    for n in ("LF", "RF", "LM", "RM"):
        L = LEGS[n]
        pts = [f(L[q][1], L[q][2]) for q in ("hip", "fem", "knee", "foot")]
        s.pline(pts, 1.5 if n[1] == "M" else .8, "#2a3a32" if n[1] == "M" else LIGHT)
    s.circle(f(0, 8), 2.2, .35, INK, "#333")
    s.dim(f(-LM[1], -H), f(LM[1], -H), 7, f"กว้างปลายเท้า {2*LM[1]:.0f}")
    s.note_box(355, 165, 52, None, "สีในแบบ", ["เขียว = ถังท้าย", "เหลือง = เท้า / แขน", "แดง = แบต", "น้ำเงิน = Pi 5", "เทา = ซ่อน/อีกท่า"], 2.6)
    return s

# ------------------------------------------------------------------ SHEET 2: leg detail
def sheet2():
    s = Sheet(2, "รายละเอียดขา 3 DOF (Leg detail)", "มาตราส่วน 1:1 (ขา) · 1:3 (workspace)")
    v = View(85, 62, 1.0)
    view_label(s, (18, 22), "ขาในระนาบขา (ท่ายืนปกติ)", f"สะโพกสูง H = {H} mm · ปลายเท้า r = {P['reach']} mm · มาตราส่วน 1:1")
    L = leg_ik("LM", neutral_foot("LM"))
    pts = {q: (L[q][1] - L["hip"][1], L[q][2]) for q in ("hip", "fem", "knee", "foot")}
    ground(s, 20, 250, v(0, -H)[1])
    s.rect(*v(-60, 23), 60, 46, .3, MID, "#e9eee9", dash="2,1")
    s.text(v(-57, 17), "ลำตัว", 2.7, fill=MID)
    s.rect(*v(-12.35, 22.6), 24.7, 45.2, .4, INK, "#20262a", 1)
    s.text(v(0, 25.5), "ST3215-HS (coxa)", 2.4, "middle")
    s.rect(*v(0, 9), P["Lc"], 18, .4, INK, "#cfd8d2", 2)
    fe, kn, ft = pts["fem"], pts["knee"], pts["foot"]
    s.rect(*v(fe[0] - 17.5, fe[1] + 12.35), 35, 24.7, .4, INK, "#20262a", 1)
    s.text(v(fe[0], fe[1] - 17), "ST3215 (femur)", 2.4, "middle")
    def link(a, b, wa, wb, fill):
        ang = math.atan2(b[1]-a[1], b[0]-a[0]); nx, ny = -math.sin(ang), math.cos(ang)
        q = [(a[0]+nx*wa/2, a[1]+ny*wa/2), (b[0]+nx*wb/2, b[1]+ny*wb/2), (b[0]-nx*wb/2, b[1]-ny*wb/2), (a[0]-nx*wa/2, a[1]-ny*wa/2)]
        s.pline([v(*p) for p in q], .4, INK, fill, close=True)
    link(fe, kn, 26, 24, "#cfd8d2")
    s.circle(v(*kn), 14, .4, INK, "#20262a")
    s.text(v(kn[0], kn[1] + 17), "ST3215-HS (tibia)", 2.4, "middle")
    link(kn, ft, 22, 10, "#cfd8d2")
    s.circle(v(*ft), 6, .4, INK, YEL)
    s.text(v(ft[0] + 9, ft[1] + 6), "เท้า TPU", 2.6)
    for q in (fe, kn):
        s.circle(v(*q), 1.7, .3, INK, "#fff")
        s.circle(v(*q), 5, .3, RED, dash="1,.7")
    s.text(v(fe[0] - 15, fe[1] - 23), "วงแดง = ลูกปืน 623zz ฝั่งตรงข้าม horn", 2.5, fill=RED)
    s.dim(v(0, -H), v(P["reach"], -H), 8, f"r = {P['reach']}")
    s.dim(v(-25, -H), v(-25, 0), 0, f"H = {H}")
    s.line(v(-28, 0), v(-12, 0), .15, MID, "1,1")
    s.dim(v(0, 30), v(P["Lc"], 30), -2, f"Lc = {P['Lc']}")
    s.dim(v(*fe), v(*kn), 15, f"Lf = {P['Lf']}")
    s.dim(v(*kn), v(*ft), 17, f"Lt = {P['Lt']}")
    # workspace (1:3)
    w = View(262, 122, 1/3)
    view_label(s, (255, 22), "พื้นที่เอื้อมถึงของปลายเท้า", "θ2 −60…+90°, θ3 −150…0° · มาตราส่วน 1:3")
    for i in range(37):
        for j in range(31):
            t2 = (-60 + i * 150/36) * DEG; t3 = (-150 + j * 150/30) * DEG
            rr = P["Lc"] + P["Lf"]*math.cos(t2) + P["Lt"]*math.cos(t2+t3)
            zz = P["Lf"]*math.sin(t2) + P["Lt"]*math.sin(t2+t3)
            if rr < 20: continue
            s.circle(w(rr, zz), .33, 0, INK, "#0e4a3360")
    s.line(w(0, -240), w(0, 240), .25, MID, "2,1")
    for hh, col in ((90, MID), (120, ACC), (150, MID)):
        s.line(w(0, -hh), w(275, -hh), .6 if hh == 120 else .3, col, None if hh == 120 else "2,1.2")
        s.text((w(277, -hh)[0], w(277, -hh)[1] + 1), f"H={hh}", 2.5, fill=col)
    s.rect(*w(P["reach"] - P["stride"]/2, -H + P["step_h"]), P["stride"] * w.k, P["step_h"] * w.k, .45, RED, dash="1.2,.8")
    s.text(w(P["reach"] - P["stride"]/2, -H + P["step_h"] + 6), f"ก้าว {P['stride']} × ยก {P['step_h']}", 2.4, fill=RED)
    s.circle(w(0, 0), 1.1, .3, INK, INK); s.text(w(6, 4), "แกน coxa", 2.4)
    s.table(18, 206, [(22, "start"), (50, "start"), (78, "start"), (36, "start"), (59, "start")],
            ["ข้อต่อ", "servo", "สเปก (stall · ไม่มีโหลด @12V)", "ช่วงมุม", "เหตุผล"],
            [["coxa", "ST3215-HS ×6", "20 kg·cm · 0.094 s/60°", "±45°", "กวาดขาเร็ว"],
             ["femur", "ST3215 ×6", "30 kg·cm · 0.222 s/60°", "−60…+90°", "รับแรงบิดมากสุด"],
             ["tibia", "ST3215-HS ×6", "20 kg·cm · 0.094 s/60°", "−150…0°", "ยกเท้าเร็ว แรงบิดต่ำ"]], 2.9, 5.4)
    s.lines((19, 240), ["ทุกตัวเป็น bus servo 12 V มี encoder 360° อ่านมุม/โหลด/อุณหภูมิได้ → ใช้เป็น observation ของ DRL",
                        "ขนาดตัว servo 45.2 × 24.7 × 35 mm · น้ำหนัก 68–70 g (Waveshare)"], 2.7, fill=MID)
    s.lines((272, 207), [f"θ2 (femur) = {DATA['neutral']['t2']:+.1f}° จากแนวนอน",
                         f"θ3 (tibia) = {DATA['neutral']['t3']:+.1f}° เทียบกับ femur",
                         f"แขนโมเมนต์: femur {DATA['neutral']['lever_femur']:.0f} mm · tibia {DATA['neutral']['lever_tibia']:.0f} mm",
                         "tibia เกือบตั้งดิ่ง → ใช้ HS (เร็ว) ยกขา"], 2.8)
    s.note_box(272, 228, 133, None, "พิมพ์ 3D", ["PETG ผนัง 4 ชั้น · infill 30–40% gyroid · เท้า TPU 95A",
                                                "วางชิ้นให้แรงดัดอยู่ในแนว XY (แกน Z อ่อนกว่า)"], 2.7)
    return s

# ------------------------------------------------------------------ SHEET 3: arm, scoop claw, bin
def sheet3():
    s = Sheet(3, "แขนคีบ/ตัก + ถังท้าย 3 ช่อง", "มาตราส่วน 1:3 (แขน) · 1:2 (มือคีบ, ถัง)")
    v = View(140, 92, 1/3)
    view_label(s, (18, 22), "แขน 3 ข้อบนป้อมหมุน: 3 ท่าหลัก", "เหลือง = พับเก็บ · เขียวเข้ม = คีบที่พื้น · แดง = ยกข้ามหลังเทลงถัง")
    gy = v(0, -H)[1]
    ground(s, 30, 235, gy)
    zt = P["plate_gap"]/2 + P["plate_t"]
    bin_side(s, v)
    s.rect(*v(-120, zt), 240/3, 2*zt/3, .45, INK, "#e9eee9")
    s.circle(v(205, -H + 15), 5, .4, BLUE, "#2f6fe033")
    s.text((v(205, 0)[0], gy + 5), "ขยะ", 2.6, "middle", fill=BLUE)
    for key, col, wd in (("reach", ACC, 1.1), ("dump", RED, 1.1), ("rest", "#c99a00", 1.5)):
        pts = arm_pts(v, key)
        s.pline(pts[:3], wd, col)
        s.line(pts[2], pts[3], wd * .8, col)
        for p in pts[:3]: s.circle(p, 1.1, .3, INK, "#fff")
    s.circle(v(*SH), 2.0, .35, INK, YEL)
    s.lines((22, 141), [
        "ข้อ 1 หมุนฐาน (yaw) · ข้อ 2 ไหล่ · ข้อ 3 ศอก = ST3215-HS ×3",
        f"A1 = {P['A1']} mm, A2 = {P['A2']} mm, ปากคีบยาว {P['claw']} mm",
        f"คีบที่พื้นระยะ 205 mm หน้าศูนย์กลางตัว · เทลงถังที่ x = {bin_xc:.0f}",
        "ใช้ IK 2 ข้อแบบเดียวกับขา (เลือกข้อศอกด้านบนเสมอ)",
        "แรงบิดไหล่ตอนถือขยะ 150 g ≈ 6.6 kg·cm → HS 20 kg·cm เผื่อ 3 เท่า"], 2.8)
    # claw 1:2
    c = View(320, 72, .5)
    view_label(s, (255, 22), "มือคีบแบบตัก (scoop claw)", "ปากโค้ง 2 ข้าง หนีบขวด/กระป๋อง และตักเศษเล็กได้ · 1:2")
    s.rect(*c(-30, 40), 30, 15, .4, INK, "#20262a", 1)
    s.text(c(0, 46), "MG90S + เฟืองคู่", 2.4, "middle")
    for sg in (1, -1):
        jaw = [(sg*8, 10), (sg*40, -10), (sg*46, -45), (sg*34, -78), (sg*6, -92), (sg*2, -86), (sg*26, -70), (sg*34, -46), (sg*28, -18), (sg*4, 4)]
        s.pline([c(*p) for p in jaw], .45, INK, "#ffc61a", close=True, op=.55)
        s.circle(c(sg*10, 8), 1.5, .3, INK, "#fff")
    s.dim(c(-34, -78), c(34, -78), 9, "อ้า 70")
    s.dim(c(52, 10), c(52, -92), 0, "102")
    s.lines((262, 132), ["• ปลายปากเป็นช้อน ตักใบไม้/เศษอาหารได้", "• ขอบในบุแผ่น TPU กันลื่น", "• พิมพ์ PETG ผนังหนา 2 mm"], 2.8)
    # bin top 1:2
    b = View(40, 216, .5)
    view_label(s, (22, 166), "ถังท้าย: มุมบน · 1:2", "3 ช่อง + รางหมุนเลือกช่อง")
    s.rect(*b(0, BW/2), (BINX0 - BINX1)*.5, BW*.5, .45, GRN, "#2f9e4415")
    for i in (1, 2):
        s.line(b(0, BW/2 - i*BW/3), b(BINX0 - BINX1, BW/2 - i*BW/3), .3, GRN)
    for i, lab in enumerate(("รีไซเคิล", "ทั่วไป", "อินทรีย์")):
        p = b((BINX0 - BINX1)/2 + 20, BW/2 - (i + .5)*BW/3)
        s.text((p[0], p[1] + 1), lab, 2.6, "middle", fill=GRN)
    s.circle(b(20, 0), 4, .35, INK, YEL); s.line(b(20, 0), b(55, 32), .9, "#c99a00")
    s.text(b(4, -64), "รางหมุน (MG90S)", 2.4)
    s.dim(b(0, -BW/2), b(BINX0 - BINX1, -BW/2), 5, f"{BINX0 - BINX1:.0f}")
    s.dim(b(BINX0 - BINX1, BW/2), b(BINX0 - BINX1, -BW/2), -5, f"{BW:.0f}")
    # bin section 1:2
    hh = P["bin_zt"] - P["bin_zb"]
    b2 = View(235, 252, .5)
    view_label(s, (150, 166), "ถังท้าย: ภาพตัดด้านข้าง · 1:2", "แขวนกับ load cell เพื่อชั่งขยะ")
    Lb = BINX0 - BINX1
    s.pline([b2(0, hh), b2(-Lb, hh), b2(-Lb + 10, 0), b2(0, 0)], .45, GRN, "#2f9e4415", close=True)
    s.rect(*b2(-2, hh + 14), 20, 6, .4, RED, "#d6293e33")
    s.text(b2(-6, hh + 16), "load cell 1 kg", 2.4, "end", fill=RED)
    s.rect(*b2(2, hh + 34), 20, 10, .4, INK, "#e9eee9")
    s.text(b2(46, hh + 26), "ยึดกับลำตัว", 2.4)
    s.dim(b2(-Lb + 10, 0), b2(-Lb, hh), -5, f"{hh:.0f}")
    s.note_box(272, 172, 133, None, "ถัง (ตามคอนเซปต์ “ก้นเป็นถุงขยะ”)", [
        f"ความจุประมาณ {(BINX0 - BINX1)*BW*hh/1e6:.1f} ลิตร · ขยะออกแบบสูงสุด {P['payload_g']} g",
        "load cell บอกน้ำหนักขยะให้ DRL แบบ real-time",
        "ถุงซับในถอดเทได้ · โครงพิมพ์ PETG",
        "รางหมุนเลือกช่องก่อนแขนปล่อยของ"], 2.8)
    return s

# ------------------------------------------------------------------ SHEET 4: mass budget
def sheet4():
    s = Sheet(4, "งบน้ำหนัก + จุดศูนย์ถ่วง + แรงบิด", "ไม่มีมาตราส่วน")
    view_label(s, (18, 22), f"น้ำหนักรวม: ตัวเปล่า {DATA['mass_empty_g']/1000:.2f} kg · ถังเต็ม {DATA['mass_full_g']/1000:.2f} kg",
               "servo ใช้น้ำหนักจากผู้ผลิต · ชิ้นพิมพ์คิดจากปริมาตร × 1.27 g/cm³ × สัดส่วนเนื้อ · ค่าที่เหลือเป็นค่าประมาณ")
    groups = sorted(DATA["groups"].items(), key=lambda kv: -kv[1])
    mx = max(gv for _, gv in groups)
    y = 37
    for gname, gv in groups:
        s.text((18, y + 3.4), gname, 3.1)
        wbar = 105 * gv / mx
        s.rect(58, y, wbar, 4.6, 0, INK, ACC if gname.startswith("Servo") else "#6b8f7c")
        s.text((60 + wbar, y + 3.6), f"{gv:,.0f} g · {gv/DATA['mass_empty_g']*100:.0f}%", 2.9)
        y += 7.6
    servo_share = (DATA['groups'].get('Servo ขา', 0) + 3*68 + 2*13.4) / DATA['mass_empty_g'] * 100
    s.text((18, y + 3), f"servo ทั้งหมด (ขา + แขน) ≈ {servo_share:.0f}% ของน้ำหนักตัว", 2.9, fill=MID)
    rows = [[it["item"][:44], f'{it["qty"]}', f'{it["total"]:.0f}', it["src"][:24]] for it in DATA["items"]]
    s.text((212, 33), "รายการชิ้นส่วน", 3.5, weight=700)
    s.table(212, 35, [(104, "start"), (10, "end"), (16, "end"), (63, "start")], ["ชิ้นส่วน", "จำนวน", "g", "ที่มาของน้ำหนัก"], rows, 2.45, 3.62)
    c, sm = DATA["cog"], DATA["ssm"]
    yb = s.note_box(18, 112, 188, None, "จุดศูนย์ถ่วง (CoG) และระยะเสถียร tripod (SSM ที่ก้าว 80 mm)", [
        f"CoG แกน x: ถังว่าง {c['empty']:+.0f} · ถังครึ่ง {c['half']:+.0f} · ถังเต็ม {c['full']:+.0f} mm  (+ = ไปทางหัว)",
        f"แบตวางที่ x = {DATA['battery_x']:+d} mm (หน้าสุดที่ใส่ได้) เพื่อถ่วงถังท้าย",
        f"SSM: ถังว่าง {sm['empty']:.0f} mm → ถังเต็ม {sm['full']:.0f} mm",
        f"ถ้าวางแบตกลางตัว: ถังเต็ม CoG {sm['cog_full_bat_centre']:+.0f} mm, SSM {sm['full_bat_centre']:.0f} mm",
        f"ปรับสมดุลอัตโนมัติ (เลื่อนลำตัวไปหน้า {abs(c['full']):.0f} mm): SSM กลับเป็น {sm['full_balanced']:.0f} mm",
        "→ DRL รับน้ำหนักจาก load cell แล้วเลื่อนลำตัว + เปลี่ยน gait เอง",
    ], 2.9)
    s.text((18, yb + 8), "แรงบิดที่ต้องการ (kg·cm) เทียบกับ servo", 3.6, weight=700)
    trows = [[r["joint"], r["state"], f'{r["mass_kg"]:.2f}', f'{r["tripod_mean"]:.1f}', f'{r["tripod_worst"]:.1f}', f'{r["ripple"]:.1f}', f'{r["servo"]} {r["stall"]}', f'×{r["ratio_worst"]:.1f}'] for r in DATA["torque"]]
    ye = s.table(18, yb + 10, [(18, "start"), (16, "start"), (16, "end"), (24, "end"), (26, "end"), (20, "end"), (40, "end"), (20, "end")],
                 ["ข้อต่อ", "ถัง", "มวล kg", "tripod เฉลี่ย", "tripod แย่สุด", "ripple", "servo stall", "เผื่อ"], trows, 2.9, 5.2)
    s.lines((18, ye + 4), ["tripod แย่สุด = ขาข้างเดียวรับครึ่งตัว (mg/2) · ripple = 4 ขาแตะพื้น (mg/4)",
                           "ถังเต็ม → ให้ DRL เปลี่ยนเป็น ripple: แรงบิด femur ลดลงครึ่งหนึ่ง"], 2.8, fill=MID)
    s.note_box(18, 222, 92, None, "ความเร็ว (ขอบบนทางทฤษฎี)", [
        f"ก้าว {P['stride']} mm · swing ขั้นต่ำ ≈ {DATA['t_swing_ms']} ms",
        f"tripod ≈ {DATA['speed_upper']['tripod']} · ripple ≈ {DATA['speed_upper']['ripple']} m/s",
        f"wave ≈ {DATA['speed_upper']['wave']} m/s",
        "ของจริงมักได้ 40–60% ของค่านี้"], 2.8)
    s.note_box(114, 222, 92, None, "เทียบหุ่นจริง", [
        "HexArth 2.1 kg (ไม่มีแขน) · JetHexa 2.5 kg", "Freenove ≈ 2.1 kg · Phoenix 1.64 kg*",
        f"ของเรา {DATA['mass_empty_g']/1000:.2f} kg (+แขน +ถัง แบต 5 Ah)", "*ไม่รวมแบต"], 2.8)
    return s

# ------------------------------------------------------------------ SHEET 5: control architecture
def sheet5():
    s = Sheet(5, "ระบบควบคุม CPG + DRL + AI Vision", "แผนภาพ")
    view_label(s, (18, 22), "DRL ปรับ CPG → CPG สร้างจังหวะขา → IK แปลงเป็นมุม servo", "แนวทาง CPG-RL (Bellegarda & Ijspeert 2022) ปรับใช้กับหุ่น 6 ขา")
    def box(x, y, w, title, rows, col=ACC, fill="#eef4f0", size=3.0):
        h = 10 + len(rows) * size * 1.45 + 2
        s.rect(x, y, w, h, .5, col, fill, 2)
        s.text((x + 3, y + 6.2), title, 3.7, weight=700, fill=col)
        s.lines((x + 3, y + 12), rows, size)
        return h
    def arrow(a, b, lab="", col=INK, above=True):
        s.add(f'<line x1="{a[0]}" y1="{a[1]}" x2="{b[0]}" y2="{b[1]}" stroke="{col}" stroke-width=".55" marker-end="url(#ar)"/>')
        if lab:
            s.text(((a[0]+b[0])/2, (a[1]+b[1])/2 - 1.6 if above else (a[1]+b[1])/2 + 4), lab, 2.5, "middle", fill=MID)
    box(18, 36, 76, "กล้อง AI (IMX500)", ["ตรวจจับขยะในตัวกล้อง", "4 คลาส ตามสีถัง", "ส่งกล่อง + ความมั่นใจ", "ไม่กิน CPU ของ Pi"], BLUE, "#eef3fd")
    hp = box(110, 36, 112, "Raspberry Pi 5 (สมองใหญ่)", [
        "• หาตำแหน่งขยะบนพื้น · วางเส้นทาง", "• นโยบาย DRL (MLP 2×128, ONNX) 50 Hz",
        "  อินพุต: IMU, มุม/โหลด servo, สถานะ CPG,", "  น้ำหนักถัง, คำสั่งความเร็ว",
        "  เอาต์พุต: μᵢ, ωᵢ ของ CPG 6 ตัว + Δx, Δh, pitch"])
    box(238, 36, 84, "ESP32-S3 (real-time)", ["• CPG Hopf 6 ตัว 200 Hz", "• เฟส → ตำแหน่งเท้า → IK", "• bus servo 1 Mbps", "• fallback: tripod คงที่", "  ถ้า Pi เงียบ > 100 ms"])
    box(338, 36, 68, "Actuators", ["ST3215 ×6 (femur)", "ST3215-HS ×12", "ST3215-HS ×3 (แขน)", "MG90S ×2 (คีบ, ราง)"], INK, "#f4f4f4")
    arrow((94, 52), (110, 52), "กล่อง")
    arrow((222, 52), (238, 52), "UART")
    arrow((322, 52), (338, 52))
    s.add(f'<path d="M372,66 L372,86 L280,86 L280,70" fill="none" stroke="{MID}" stroke-width=".45" stroke-dasharray="1.5,1" marker-end="url(#ar)"/>')
    s.text((326, 91), "feedback: มุม ความเร็ว โหลด อุณหภูมิ", 2.6, "middle", fill=MID)
    box(110, 36 + hp + 8, 112, "เซนเซอร์", ["IMU BNO085 · load cell ถัง (HX711) · INA226 แบต"], INK, "#f4f4f4")
    arrow((166, 36 + hp + 8), (166, 36 + hp))
    y2 = 104
    s.note_box(18, y2, 190, None, "สมการ CPG (Hopf oscillator ต่อขา i)", [
        "ṙᵢ = α (μᵢ − rᵢ²) rᵢ        → แอมพลิจูดลู่เข้า √μᵢ อย่างนุ่มนวล",
        "θ̇ᵢ = ωᵢ + Σⱼ rⱼ wᵢⱼ sin(θⱼ − θᵢ − φᵢⱼ)   → φ กำหนด gait",
        "x_footᵢ = x₀ − d · rᵢ · cos θᵢ     (d = ครึ่งช่วงก้าว)",
        "z_footᵢ = −H + (sin θᵢ > 0 ? h_swing : h_stance) · sin θᵢ",
        "→ เท้าเคลื่อนเป็นวงรีต่อเนื่อง ไม่กระตุก แม้ DRL เปลี่ยนค่ากะทันหัน",
        "→ เปลี่ยน φᵢⱼ ค่อยๆ: เร็ว = tripod ↔ หนัก = ripple"], 3.0)
    s.note_box(215, y2, 191, None, "เทรน DRL ในซิม แล้วโอนไปตัวจริง (sim-to-real)", [
        "1. ส่งออก CAD → URDF/MJCF (ใส่มวลจากแผ่นที่ 4)",
        "2. เทรน PPO ใน Isaac Lab หรือ MuJoCo (หลายพันตัวพร้อมกันบน GPU)",
        "3. สุ่มค่า: ขยะ 0–0.6 kg ที่ถัง · แรงเสียดทาน 0.4–1.2 · หน่วง servo 10–40 ms",
        "   แรงบิด servo ±20% · ผลักตัว 0–15 N · พื้นขรุขระ 0–30 mm",
        "4. Reward: ตามความเร็ว + ประหยัดพลังงาน + ลำตัวนิ่ง + เท้าไม่ลื่น + SSM บวก",
        "   − โหลด servo เกิน 60% stall − action กระชาก",
        "5. ส่งออก ONNX → รันบน Pi 5 · ทดสอบบนแท่นก่อนวางพื้น"], 3.0)
    y3 = 160
    s.note_box(18, y3, 190, None, "ทำไม CPG + DRL (แทน DRL ล้วน)", [
        "• CPG ให้จังหวะเสถียรตั้งแต่แรก → เทรนเร็วขึ้น ออกแบบ reward ง่ายขึ้น",
        "• DRL ปรับไม่กี่ค่า (15 ค่า) → นโยบายเล็ก รันบน Pi ได้",
        "• ถ้า DRL ผิดพลาด หุ่นยังเดินด้วย CPG ค่าเริ่มต้นได้ (ปลอดภัย)",
        "• งานจริง: CPG-RL บน Unitree A1 · Terrain-adaptive CPG-RL hexapod"], 3.0)
    s.note_box(215, y3, 191, None, "ลำดับการเก็บขยะ (state machine บน Pi)", [
        "สำรวจ (tripod เร็ว) → เจอขยะ → เข้าใกล้ (ช้าลง) → หยุดยืน 6 ขา",
        "→ ยืนยันด้วยกล้อง ≥ 0.6 → แขนคีบ/ตัก → หมุนรางเลือกช่อง → เทลงถัง",
        "→ อ่าน load cell → ส่งน้ำหนักให้ DRL → เดินต่อ (ปรับ gait/ลำตัวเอง)",
        "ถังเต็ม/แบตต่ำ → กลับฐาน · ขยะอันตราย → แจ้งเตือน ไม่หยิบ"], 3.0)
    s.note_box(18, 202, 245, None, "จังหวะเวลา (timing)", [
        "กล้อง 10–30 fps (ในตัวกล้อง) · DRL 50 Hz บน Pi · CPG + IK 200 Hz บน ESP32 · bus servo 1 Mbps (21 ตัว ≈ 3 ms/รอบ)"], 3.0)
    return s

SHEETS = [sheet1(), sheet2(), sheet3(), sheet4(), sheet5()]
for i, sh in enumerate(SHEETS, 1):
    with open(os.path.join(OUT_SVG, f"sheet-{i}.svg"), "w", encoding="utf-8") as f:
        f.write(sh.svg())

with open(os.path.join(OUT_DIR, "print.html"), "w", encoding="utf-8") as f:
    f.write('<!doctype html><html lang="th"><head><meta charset="utf-8"><title>ขยะเดินได้ – แบบร่าง</title>'
            '<style>@page{size:A3 landscape;margin:0}body{margin:0}img{display:block;width:420mm;height:297mm;page-break-after:always}</style></head><body>'
            + "".join(f'<img src="../docs/design/sheet-{i}.svg">' for i in range(1, 6)) + "</body></html>")

print(json.dumps({k: DATA[k] for k in ("mass_empty_g", "mass_full_g", "battery_x", "cog", "ssm", "neutral", "speed_upper", "t_swing_ms")}, ensure_ascii=False, indent=1))
for r in TORQUE: print(r)
print(DATA["groups"])
