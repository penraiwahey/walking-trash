import math
g = 9.81
KGCM = 0.0980665  # 1 kgf.cm in N.m

# ---------- IK / FK (leg frame: x outward, y forward, z up; origin at coxa axis) ----------
def ik(x, y, z, Lc, Lf, Lt):
    t1 = math.atan2(y, x)
    L = math.hypot(x, y) - Lc          # horizontal distance femur-joint -> foot
    D = math.hypot(L, z)               # femur-joint -> foot straight line
    if D > Lf + Lt or D < abs(Lf - Lt):
        raise ValueError("unreachable")
    a1 = math.atan2(z, L)              # angle of D below/above horizontal (z<0 -> negative)
    a2 = math.acos((Lf**2 + D**2 - Lt**2) / (2 * Lf * D))
    t2 = a1 + a2                       # femur angle from horizontal (up = +)
    gam = math.acos((Lf**2 + Lt**2 - D**2) / (2 * Lf * Lt))  # interior knee angle (what Hexapod.txt computes)
    t3 = gam - math.pi                 # tibia angle relative to femur line (0 = straight)
    return t1, t2, t3, gam

def fk(t1, t2, t3, Lc, Lf, Lt):
    r = Lc + Lf * math.cos(t2) + Lt * math.cos(t2 + t3)
    z = Lf * math.sin(t2) + Lt * math.sin(t2 + t3)
    return r * math.cos(t1), r * math.sin(t1), z

print("=== IK round-trip check ===")
Lc, Lf, Lt = 50, 80, 120
for p in [(150, 0, -90), (140, 40, -100), (180, -30, -60), (120, 20, -120)]:
    t1, t2, t3, gam = ik(*p, Lc, Lf, Lt)
    q = fk(t1, t2, t3, Lc, Lf, Lt)
    print(f"target {p} -> th1={math.degrees(t1):6.1f} th2={math.degrees(t2):6.1f} "
          f"th3={math.degrees(t3):7.1f} (interior={math.degrees(gam):5.1f}) -> FK {tuple(round(v,3) for v in q)}")

# ---------- static joint torque ----------
def joint_torques(m, x, z, Lc, Lf, Lt, share):
    """vertical foot force F = share*m*g ; torque about femur & tibia axes (N.m)"""
    F = share * m * g
    t1, t2, t3, _ = ik(x, 0, z, Lc, Lf, Lt)
    knee_r = Lc + Lf * math.cos(t2)          # horizontal position of knee
    foot_r = x
    Tf = F * (foot_r - Lc) / 1000            # femur joint at r = Lc
    Tt = F * abs(foot_r - knee_r) / 1000
    return F, Tf, Tt, math.degrees(t2), math.degrees(t3)

builds = {
    # name: (mass kg, Lc, Lf, Lt, stance x, stance z, servo stall kg.cm, label)
    "Small (MG90S class)":          (0.8, 30, 50, 75, 95, -55, 2.2, "MG90S 2.2 kg.cm@6V"),
    "Medium (MG996R x18)":          (2.0, 50, 80, 120, 150, -90, 11.0, "MG996R 11 kg.cm@6V"),
    "Medium+ (DS3235 / 30kg class)": (2.5, 50, 90, 140, 170, -100, 30.0, "DS3235 30 kg.cm@7.4V"),
    "HexArth-like 2.1kg +1kg load": (3.1, 50, 90, 140, 170, -100, 30.0, "30 kg.cm bus servo"),
}
print("\n=== Static torque per joint (F vertical at foot) ===")
print("cases: tripod even = m*g/3 ; tripod worst = m*g/2 ; x1.5 dynamic ; recommend servo stall >= 2x that")
for name, (m, Lc, Lf, Lt, x, z, stall, lab) in builds.items():
    print(f"\n-- {name}: m={m} kg, coxa/femur/tibia={Lc}/{Lf}/{Lt} mm, foot at r={x} z={z} mm; servo {lab}")
    for case, share in [("tripod even (1/3)", 1/3), ("tripod worst (1/2)", 1/2)]:
        F, Tf, Tt, a2, a3 = joint_torques(m, x, z, Lc, Lf, Lt, share)
        dyn = Tf * 1.5
        print(f"   {case:18s} F={F:5.2f} N  femur={Tf:5.3f} N.m ({Tf/KGCM:5.1f} kg.cm)  "
              f"tibia={Tt:5.3f} N.m ({Tt/KGCM:5.1f} kg.cm)  | femur x1.5 dyn={dyn/KGCM:5.1f} kg.cm "
              f"-> need stall >= {2*dyn/KGCM:5.1f} kg.cm ; servo/need = {stall/(2*dyn/KGCM):4.2f}")
    print(f"   (pose: femur {a2:5.1f} deg from horizontal, tibia {a3:6.1f} deg rel. femur)")
    # worst pose: body lowered, femur horizontal, tibia vertical -> lever = Lf
    F = m * g / 2
    Tw = F * Lf / 1000
    print(f"   worst pose femur horizontal & tibia vertical, 1/2 weight: femur {Tw/KGCM:5.1f} kg.cm")
    # fully stretched horizontal (never do this): lever Lf+Lt
    print(f"   leg stretched flat (avoid!), 1/3 weight: femur {(m*g/3)*(Lf+Lt)/1000/KGCM:5.1f} kg.cm")

# ---------- Static stability margin of tripod ----------
def ssm(points, cog=(0, 0)):
    # min signed distance from CoG to triangle edges (positive inside)
    best = 1e9
    n = len(points)
    # ensure CCW
    area = sum(points[i][0]*points[(i+1)%n][1]-points[(i+1)%n][0]*points[i][1] for i in range(n))
    if area < 0: points = points[::-1]
    for i in range(n):
        (x1, y1), (x2, y2) = points[i], points[(i+1) % n]
        ex, ey = x2-x1, y2-y1
        d = (ex*(cog[1]-y1) - ey*(cog[0]-x1)) / math.hypot(ex, ey)
        best = min(best, d)
    return best

print("\n=== Tripod static stability margin (SSM) vs stride ===")
def layout_hex(Rf):   # radial, legs every 60 deg starting at 30
    return [(Rf*math.cos(math.radians(a)), Rf*math.sin(math.radians(a))) for a in (30, 90, 150, 210, 270, 330)]
def layout_rect(half_len, half_w, Rout):  # legs at front/mid/rear on each side, feet Rout outward
    ys = (half_len, 0, -half_len)
    R = [(half_w+Rout, y) for y in ys]; L = [(-(half_w+Rout), y) for y in ys]
    return R + L
for lname, feet, tri in [
        ("Hexagonal Rf=220mm", layout_hex(220), (0, 2, 4)),
        ("Rectangular 2x90 long, 60 half-width, feet 130 out", layout_rect(90, 60, 130), (0, 2, 4)),
]:
    # tripod: pick alternating legs
    if lname.startswith("Hex"):
        idx = (0, 2, 4)  # 30,150,270
    else:
        idx = (0, 2, 4)  # R-front, R-rear, L-mid
    for S in (0, 40, 60, 80, 100):
        # feet move from +S/2 to -S/2 (y = forward) during stance; check both extremes
        worst = 1e9
        for sh in (S/2, -S/2):
            pts = [(feet[i][0], feet[i][1] + sh) for i in idx]
            worst = min(worst, ssm(pts))
        print(f"  {lname:52s} stride {S:3d} mm -> min SSM = {worst:6.1f} mm")

# ---------- speed limit from servo speed ----------
print("\n=== Theoretical max walking speed (tripod, beta=0.5) limited by coxa servo speed ===")
def vmax(R, S, t60, load_factor=2.0, beta=0.5):
    dth = math.degrees(2*math.atan((S/2)/R))
    t_swing = dth/60*t60*load_factor
    T = t_swing/(1-beta)
    return dth, t_swing, T, S/(beta*T)/1000
for lab, t60 in [("MG996R 0.17s/60@4.8V", .17), ("MG996R 0.14s/60@6V", .14),
                 ("DS3235 0.13s/60@7.4V (video table)", .13), ("DS3225 0.09s/60@7.4V (video table)", .09),
                 ("MG90S 0.10s/60@6V", .10)]:
    dth, ts, T, v = vmax(150, 60, t60)
    print(f"  {lab:36s} R=150 S=60mm: sweep {dth:4.1f} deg, swing {ts*1000:5.0f} ms, cycle {T*1000:5.0f} ms -> v ~ {v:4.2f} m/s (upper bound)")
print("  speed formula: v = S/(beta*T); tripod beta=1/2 -> v=2S/T ; ripple beta=2/3 -> 1.5S/T ; wave beta=5/6 -> 1.2S/T")

# ---------- power / battery ----------
print("\n=== Power budget & runtime ===")
cases = [
    ("MG996R x18 @6V", 18, 6.0, 0.25, 0.6, 2.5, "2S LiPo 5000mAh 7.4V", 7.4*5.0),
    ("DS3235 x18 @7.4V", 18, 7.4, 0.3, 0.8, 2.3, "2S LiPo 5000mAh 7.4V", 7.4*5.0),
    ("30kg bus servo x18 @11.1V (HexArth 3S2P 18650 ~6000mAh)", 18, 11.1, 0.15, 0.4, 2.0, "3S2P 18650 ~6Ah", 11.1*6.0),
    ("MG90S x18 @6V", 18, 6.0, 0.08, 0.2, 0.7, "2S 18650 2500mAh", 7.4*2.5),
]
for lab, n, V, i_stand, i_walk, i_stall, batt, Wh in cases:
    Pw = n*i_walk*V
    peak = n*i_stall
    eff = 0.85
    print(f"  {lab}: stand ~{n*i_stand:4.1f} A, walk avg ~{n*i_walk:4.1f} A ({Pw:4.0f} W), "
          f"theoretical all-stall peak {peak:4.0f} A; {batt} = {Wh:4.1f} Wh -> walk ~{Wh*eff*0.8/Pw*60:4.0f} min (80% DoD)")
