"""
ขยะเดินได้ – cost estimate (THB).  Run:  python design/cost_budget.py
Out: design/cost_budget.csv, design/cost_data.json

Prices are ranges (low, high). USD prices are converted at FX; items bought from overseas get an
import/shipping overhead. Update the numbers when you get real quotes from Thai shops.
"""
import csv, json, os

FX = 33.0                  # THB per USD (Wise/OFX range Oct 2026: 32.4–33.8)
IMPORT = (0.10, 0.20)      # shipping + import VAT 7% on overseas orders (low, high)
OUT = os.path.dirname(os.path.abspath(__file__))

# (group, item, qty, low, high, currency, imported?, source)
ITEMS = [
    ("Servo", "Waveshare ST3215 30 kg·cm 12V (femur)", 6, 20.63, 21.99, "USD", True, "ทางการ: Waveshare $21.99 (ราคาขั้นบันได ~$20.63)"),
    ("Servo", "Waveshare ST3215-HS (coxa + tibia + แขน)", 15, 20.63, 21.99, "USD", True, "ทางการ: Waveshare $21.99"),
    ("Servo", "TowerPro MG90S (มือคีบ, รางเลือกช่อง)", 2, 2.59, 4.5, "USD", False, "Waveshare $2.59 · ร้านไทยประมาณ 90–150 บาท"),
    ("คอมพิวเตอร์ + กล้อง", "Raspberry Pi 5 4GB", 1, 2850, 3700, "THB", False, "RS Thailand 3,381 บาท รวม VAT · ราคาทางการขึ้นเป็น $85–110 ในปี 2026"),
    ("คอมพิวเตอร์ + กล้อง", "Active Cooler ของ Pi 5", 1, 4.49, 11, "USD", False, "Waveshare $4.49 · ร้านค้า $11"),
    ("คอมพิวเตอร์ + กล้อง", "Raspberry Pi AI Camera (IMX500)", 1, 70, 70, "USD", True, "ทางการ: $70"),
    ("คอมพิวเตอร์ + กล้อง", "microSD 64 GB (A2)", 1, 250, 400, "THB", False, "ประมาณ"),
    ("บอร์ด + เซนเซอร์", "ESP32-S3-DevKitC-1 N16R8", 1, 12, 20, "USD", False, "ร้านค้า $12–20"),
    ("บอร์ด + เซนเซอร์", "Waveshare Bus Servo Adapter (A)", 1, 4.99, 8.2, "USD", True, "ทางการ: $4.99"),
    ("บอร์ด + เซนเซอร์", "IMU BNO085", 1, 10, 25, "USD", False, "ประมาณ: โคลน ~$10 · Adafruit ~$25"),
    ("บอร์ด + เซนเซอร์", "Load cell 1 kg + HX711", 1, 80, 200, "THB", False, "ประมาณ"),
    ("บอร์ด + เซนเซอร์", "INA226 วัดแรงดัน/กระแส", 1, 60, 150, "THB", False, "ประมาณ"),
    ("ไฟฟ้า", "LiPo 3S 5000 mAh 40C", 1, 27.99, 50.99, "USD", True, "HobbyKing Turnigy $27.99–50.99"),
    ("ไฟฟ้า", "Buck 12V→5V 5A (เลี้ยง Pi)", 1, 150, 400, "THB", False, "ประมาณ"),
    ("ไฟฟ้า", "XT60 + สวิตช์ + ฟิวส์", 1, 150, 300, "THB", False, "ประมาณ"),
    ("ไฟฟ้า", "สายไฟ + ขั้วต่อ + ท่อหด", 1, 200, 400, "THB", False, "ประมาณ (สาย bus servo มากับ servo)"),
    ("วัสดุพิมพ์ + ฮาร์ดแวร์", "เส้น PETG 1 kg (ใช้ ~1.0 kg + เผื่อ 30%)", 2, 450, 750, "THB", False, "ประมาณ: ยี่ห้อทั่วไป · Verbatim ที่ RS ~1,600 บาท"),
    ("วัสดุพิมพ์ + ฮาร์ดแวร์", "เส้น TPU 95A (ทำเท้า)", 1, 600, 1000, "THB", False, "ประมาณ"),
    ("วัสดุพิมพ์ + ฮาร์ดแวร์", "ลูกปืน 623zz", 21, 8, 20, "THB", False, "ประมาณ"),
    ("วัสดุพิมพ์ + ฮาร์ดแวร์", "ชุดสกรู M2/M3 + heat-set insert", 1, 300, 600, "THB", False, "ประมาณ"),
    ("วัสดุพิมพ์ + ฮาร์ดแวร์", "ถุงซับในผ้า/ตาข่าย", 1, 50, 150, "THB", False, "ประมาณ"),
]
ONE_TIME = [  # tools you may already have
    ("เครื่องมือ (ถ้ายังไม่มี)", "ที่ชาร์จ LiPo แบบ balance", 1, 900, 2000, "THB", False, "ประมาณ"),
    ("เครื่องมือ (ถ้ายังไม่มี)", "ถุงกันไฟสำหรับชาร์จ LiPo", 1, 150, 400, "THB", False, "ประมาณ"),
]
SPARES = [
    ("อะไหล่สำรอง (แนะนำ)", "ST3215-HS สำรอง", 2, 20.63, 21.99, "USD", True, "ทางการ: Waveshare"),
]

def thb(it):
    g, n, q, lo, hi, cur, imp, src = it
    k = FX if cur == "USD" else 1
    lo_t, hi_t = q * lo * k, q * hi * k
    if imp:
        lo_t *= 1 + IMPORT[0]; hi_t *= 1 + IMPORT[1]
    return round(lo_t), round(hi_t)

rows, groups = [], {}
def add(lst, tag):
    tot = [0, 0]
    for it in lst:
        lo, hi = thb(it)
        rows.append(dict(section=tag, group=it[0], item=it[1], qty=it[2], unit=f"{it[3]}–{it[4]} {it[5]}" if it[3] != it[4] else f"{it[3]} {it[5]}",
                         low=lo, high=hi, mid=round((lo + hi) / 2), imported=it[6], src=it[7]))
        groups.setdefault(it[0], [0, 0]); groups[it[0]][0] += lo; groups[it[0]][1] += hi
        tot[0] += lo; tot[1] += hi
    return tot

robot = add(ITEMS, "หุ่น")
tools = add(ONE_TIME, "เครื่องมือ")
spare = add(SPARES, "อะไหล่")
data = dict(fx=FX, import_overhead=IMPORT, robot=robot, tools=tools, spares=spare,
            all=[robot[0] + tools[0] + spare[0], robot[1] + tools[1] + spare[1]],
            groups={k: v for k, v in groups.items()}, rows=rows)
with open(os.path.join(OUT, "cost_budget.csv"), "w", newline="", encoding="utf-8-sig") as f:
    w = csv.writer(f)
    w.writerow(["หมวด", "กลุ่ม", "ชิ้นส่วน", "จำนวน", "ราคาต่อชิ้น", "รวมต่ำสุด (บาท)", "รวมสูงสุด (บาท)", "นำเข้า", "ที่มา"])
    for r in rows:
        w.writerow([r["section"], r["group"], r["item"], r["qty"], r["unit"], r["low"], r["high"], "ใช่" if r["imported"] else "", r["src"]])
    w.writerow([]); w.writerow(["", "", "รวมตัวหุ่น", "", "", robot[0], robot[1]])
    w.writerow(["", "", "รวม + เครื่องมือ + อะไหล่", "", "", data["all"][0], data["all"][1]])
    w.writerow(["", "", f"อัตราแลกเปลี่ยน {FX} บาท/USD · ค่าส่ง+VAT นำเข้า {int(IMPORT[0]*100)}–{int(IMPORT[1]*100)}%"])
with open(os.path.join(OUT, "cost_data.json"), "w", encoding="utf-8") as f:
    json.dump(data, f, ensure_ascii=False, indent=1)

if __name__ == "__main__":
    for g, (lo, hi) in sorted(groups.items(), key=lambda kv: -kv[1][1]):
        print(f"{g:28s} {lo:>8,} – {hi:>8,}")
    print(f"robot {robot}  tools {tools}  spares {spare}  all {data['all']}")
