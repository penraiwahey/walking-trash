"""
ขยะเดินได้ – power & battery budget.   Run:  python design/power_budget.py
Out: design/power_data.json

Model (per servo):  I = I_idle + (tau / tau_stall) * (I_stall - I_idle)  + I_motion (when the joint moves)
Loads come from design_data.json (mass, lever arms). Every assumption is a (low, high) pair so the
result is a range. Replace the [ประมาณ] values with measurements from an INA226 once a leg is built.
"""
import json, os
HERE = os.path.dirname(os.path.abspath(__file__))
D = json.load(open(os.path.join(HERE, "design_data.json"), encoding="utf-8"))
G, KGCM = 9.81, 0.0980665

V_NOM = 11.1                       # 3S LiPo nominal (12.6 full, 9.9 V cut-off at 3.3 V/cell)
SERVO = {   # stall torque kg.cm @12V, stall current A, idle current A
    "ST3215":    dict(ts=30, Is=2.7, I0=0.03),   # Is ประมาณ (ไม่พบค่าทางการของรุ่น 12V) · I0 = กระแสวงจรตอนนิ่ง ประมาณ
    "ST3215-HS": dict(ts=20, Is=2.4, I0=0.03),   # Is = 2.4 A ทางการ (Waveshare) · I0 ประมาณ
}
LEV_F = D["neutral"]["lever_femur"] / 1000   # m
LEV_T = D["neutral"]["lever_tibia"] / 1000
R_FOOT = D["params"]["reach"] / 1000
M_EMPTY, M_FULL = D["mass_empty_g"] / 1000, D["mass_full_g"] / 1000

# ranges (low, high)
DYN = (1.2, 1.5)            # dynamic factor on load torque while walking [ประมาณ]
I_MOT = (0.15, 0.35)        # extra current of a moving joint: no-load running + gear friction + accel [ประมาณ]
COXA_FRAC = (0.05, 0.12)    # horizontal foot force / vertical force seen by coxa [ประมาณ]
ELEC_W = {                  # electronics power (W) at the 5 V / 3.3 V side
    "Raspberry Pi 5 (DRL + วางแผน)": (5.0, 9.0),     # วัดจริงโดยหลายแหล่ง: idle 2.6–3.1 W, โหลดเต็ม 8.8–10 W
    "Pi AI Camera (IMX500)": (1.0, 1.5),             # ประมาณ
    "ESP32-S3 (CPG + IK)": (0.4, 0.8),               # ประมาณ
    "Bus adapter + IMU + HX711 + INA226": (0.2, 0.4),  # ประมาณ
    "MG90S ×2 (พัก)": (0.1, 0.3),                    # ประมาณ
}
BUCK_EFF = 0.90

def amp(model, tau_kgcm):
    s = SERVO[model]
    return s["I0"] + min(tau_kgcm / s["ts"], 1.0) * s["Is"]

def tau(mass, share, lever, k=1.0):
    return mass * G * share * lever * k / KGCM

def legs_current(mass, n_stance, duty, moving, i):
    """average leg-servo current (A). duty = fraction of the cycle a leg is in stance."""
    k = DYN[i] if moving else 1.0
    share = 1 / n_stance
    tf, tt = tau(mass, share, LEV_F, k), tau(mass, share, LEV_T, k)
    tc = tau(mass, share, R_FOOT, k) * COXA_FRAC[i] if moving else 0
    st = amp("ST3215", tf) + amp("ST3215-HS", tt) + amp("ST3215-HS", tc)          # one leg in stance
    sw = SERVO["ST3215"]["I0"] + 2 * SERVO["ST3215-HS"]["I0"]                      # one leg in swing (unloaded)
    leg = duty * st + (1 - duty) * sw
    if moving:
        leg += 3 * I_MOT[i]
    return 6 * leg

def arm_current(active, i):
    base = 3 * SERVO["ST3215-HS"]["I0"]
    if not active:
        return base
    shoulder = 6.6 * DYN[i]                       # kg.cm with a 150 g item (sheet 3)
    return base + amp("ST3215-HS", shoulder) + 3 * I_MOT[i]

def elec_w(i):
    return sum(v[i] for v in ELEC_W.values()) / BUCK_EFF

STATES = {
    "ยืนนิ่ง 6 ขา (ถังว่าง)":       dict(mass=M_EMPTY, n=6, duty=1.0, moving=False, arm=False),
    "เดิน tripod (ถังว่าง)":        dict(mass=M_EMPTY, n=3, duty=0.5, moving=True, arm=False),
    "เดิน tripod (ถังเต็ม)":        dict(mass=M_FULL, n=3, duty=0.5, moving=True, arm=False),
    "เดิน ripple (ถังเต็ม)":        dict(mass=M_FULL, n=4, duty=2/3, moving=True, arm=False),
    "หยุดหยิบขยะ (แขนทำงาน)":      dict(mass=M_FULL, n=6, duty=1.0, moving=False, arm=True),
}
res = {}
for name, s in STATES.items():
    lo_hi = []
    for i in (0, 1):
        I_servo = legs_current(s["mass"], s["n"], s["duty"], s["moving"], i) + arm_current(s["arm"], i)
        P = I_servo * V_NOM + elec_w(i)
        lo_hi.append((round(I_servo, 1), round(P)))
    res[name] = dict(I_servo=[lo_hi[0][0], lo_hi[1][0]], P=[lo_hi[0][1], lo_hi[1][1]])

# mission profile: share of time in each state
MISSION = {"เดิน tripod (ถังว่าง)": .35, "เดิน tripod (ถังเต็ม)": .10, "เดิน ripple (ถังเต็ม)": .25,
           "หยุดหยิบขยะ (แขนทำงาน)": .20, "ยืนนิ่ง 6 ขา (ถังว่าง)": .10}
P_avg = [round(sum(res[k]["P"][i] * w for k, w in MISSION.items())) for i in (0, 1)]

# peak current (fuse / battery C-rate / wiring sizing)
peak_trans = 3 * amp("ST3215", tau(M_FULL, 1/2, LEV_F, 1.5)) + 15 * (SERVO["ST3215-HS"]["I0"] + 0.6) + 3 * 0.6
all_stall = 6 * SERVO["ST3215"]["Is"] + 15 * SERVO["ST3215-HS"]["Is"]

BATTS = [   # name, Wh, mass g, max continuous A, source
    ("LiPo 3S 5000 mAh 40C", 3 * 3.7 * 5.0, 380, 200, "แบบร่างปัจจุบัน · น้ำหนัก 332–464 g"),
    ("LiPo 3S 8000 mAh", 3 * 3.7 * 8.0, 600, 200, "ประมาณ"),
    ("Li-ion 18650 3S2P (เซลล์ 3000 mAh 15 A)", 3 * 3.6 * 6.0, 290, 30, "แบบเดียวกับ HexArth (3S2P) · ประมาณ"),
    ("Li-ion 21700 3S2P (เซลล์ 5000 mAh 10 A)", 3 * 3.6 * 10.0, 420, 20, "ประมาณ"),
]
USABLE = 0.80
batt = []
for name, wh, g, imax, src in BATTS:
    t = [round(wh * USABLE / P_avg[1] * 60), round(wh * USABLE / P_avg[0] * 60)]   # min (worst, best)
    batt.append(dict(name=name, wh=round(wh, 1), g=g, imax=imax, minutes=t,
                     peak_ok=imax >= peak_trans * 1.25, wh_per_kg=round(wh / g * 1000), src=src))

OUT = dict(v_nom=V_NOM, states=res, mission=MISSION, p_avg=P_avg, elec_w=[round(elec_w(0), 1), round(elec_w(1), 1)],
           peak_transient_A=round(peak_trans, 1), all_stall_A=round(all_stall, 1), batteries=batt,
           charge_1C_min=75, fuse_A=30, assumptions=dict(DYN=DYN, I_MOT=I_MOT, COXA_FRAC=COXA_FRAC, BUCK_EFF=BUCK_EFF, USABLE=USABLE))
json.dump(OUT, open(os.path.join(HERE, "power_data.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)

if __name__ == "__main__":
    for k, v in res.items():
        print(f"{k:28s} servo {v['I_servo'][0]:>5}–{v['I_servo'][1]:<5} A   total {v['P'][0]:>4}–{v['P'][1]:<4} W")
    print("electronics W (from battery):", OUT["elec_w"])
    print("mission average W:", P_avg, " peak transient A:", OUT["peak_transient_A"], " all-stall A:", OUT["all_stall_A"])
    for b in batt:
        print(f"{b['name']:42s} {b['wh']:>6} Wh {b['g']:>4} g  {b['minutes'][0]}–{b['minutes'][1]} min  peak ok: {b['peak_ok']}  {b['wh_per_kg']} Wh/kg")
