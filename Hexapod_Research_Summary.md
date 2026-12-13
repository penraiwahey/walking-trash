# สรุปงานวิจัย Hexapod: ตรวจไฟล์ + การคำนวณ + วัสดุที่คนทำจริงใช้

จัดทำ: 14 ธ.ค. 2026 · ไฟล์ที่ตรวจอยู่ในโฟลเดอร์ `Tarsh_Walking`
สคริปต์คำนวณทั้งหมดอยู่ในส่วนที่ 4 (รันซ้ำได้ด้วย Python ล้วน ไม่ต้องลงไลบรารีเพิ่ม)

> **วิธีอ่านตัวเลข**
> - **[ทางการ]** = มาจาก datasheet หรือหน้าสเปกของผู้ผลิต/ตัวแทนจำหน่ายที่ลิงก์ไว้
> - **[ร้านค้า]** = มาจากหน้าร้านค้าปลีก ซึ่งอาจคลาดเคลื่อน
> - **[ประมาณ]** = สมมติฐานหรือค่าประมาณของผมเอง ต้องวัดจริงก่อนใช้

---

## 1. ผลตรวจไฟล์ในโฟลเดอร์

| ไฟล์ | เนื้อหา | หมายเหตุ |
|---|---|---|
| `Hexapod.txt` | ทฤษฎี 4 หัวข้อ: โครงสร้าง/DOF, จลนศาสตร์, Gait และสถาปัตยกรรมการควบคุม | ภาพรวมถูกต้อง แต่ส่วน IK ยังไม่ครบและมีจุดที่ต้องแก้ (ดูข้อ 1.1) |
| `Conception.txt` | **ไฟล์ว่าง (0 byte)** | ยังไม่ได้เขียน |
| `SpiderMotion.pdf` | Barth, F.G. (2021) *A spider in motion: facets of sensory guidance*, J. Comp. Physiol. A 207:239–255, doi:10.1007/s00359-020-01449-z | เป็นบทความ review ด้านชีววิทยา (ดูข้อ 1.2) |
| `How To Build FAST Hexapod Robots!...mp4` | วิดีโอของ **MakeYourPet** (makeyourpet.com) ยาว 4:14 นาที | ดูข้อ 1.3 |
| `Ref.jpg` | Hexapod 3D print สีดำ มีชื่อ "EMRE KALEM" บนตัว ใช้ servo งานอดิเรก 18 ตัว ตัวถังหกเหลี่ยม และมีเสาอากาศ (น่าจะเป็นวิทยุ RC หรือโมดูลไร้สาย) | ค้นหาแล้ว **ไม่พบ BOM ที่เผยแพร่** ของงานชิ้นนี้ |
| `Ref1.jpg` | **Hiwonder SpiderPi Pro**: ตัว 18DOF + แขนกล 5DOF + กล้อง ใช้ bus servo ขนาด "20KG" | มีสเปกในข้อ 5 |
| รูป `.webp/.png` ที่เหลือ | กายวิภาคขาแมงมุม (coxa–trochanter–femur–patella–tibia–metatarsus–tarsus) และ morphometrics ของ *Selenops* | ใช้อ้างอิงรูปทรง |

### 1.1 จุดที่ต้องแก้ใน `Hexapod.txt`

1. **ขาดสูตร θ₂ (มุม femur)** ซึ่งเป็นมุมที่สำคัญที่สุด สูตรที่ถูกต้องคือ
   ```
   θ2 = atan2(z, L) + arccos( (Lf² + D² − Lt²) / (2·Lf·D) )
   ```
   (กำหนดให้ z เป็นบวกเมื่อชี้ขึ้น ปลายเท้าจึงมักมี z ติดลบ)
2. **θ₃ ที่ให้มาคือ "มุมภายในที่หัวเข่า" (γ) ไม่ใช่มุมที่สั่ง servo** ต้องแปลงก่อนใช้
   ```
   γ  = arccos( (Lf² + Lt² − D²) / (2·Lf·Lt) )
   θ3 = γ − 180°        (0° = ขาเหยียดตรงต่อจาก femur, ค่าลบ = งอลง)
   servo_tibia = θ3 + offset ที่ได้จากการ calibrate จุดศูนย์ของ horn
   ```
   ผมทดสอบ IK→FK แบบไปกลับใน 4 ตำแหน่ง ทุกตำแหน่งกลับมาตรงเป้าที่ความคลาดเคลื่อน 0.000 mm (ผลอยู่ในข้อ 4.1)
3. **ยังไม่มีการแปลงพิกัดจากลำตัวไปที่ขา** ก่อนเข้า IK ต้องหมุนและเลื่อนพิกัดเป้าหมายจากเฟรมลำตัวไปเป็นเฟรมของขาแต่ละข้างก่อน
   `p_leg = Rz(−φ_mount) · (p_body − p_hip)`
   โดย φ_mount คือมุมติดตั้งของขา: ทรงหกเหลี่ยมใช้ 30°, 90°, 150°, …; ทรงสี่เหลี่ยมมักใช้ ±45°/±90° หรือมุมเฉพาะตามแบบ
4. **ต้องจำกัดมุมของข้อต่อ (joint limits)** เพราะ servo งานอดิเรกหมุนได้แค่ประมาณ 180° (LX-224 ได้ 240°, AX-12A ได้ 300°) ถ้าเป้าหมายอยู่นอกระยะ คือ D > Lf+Lt หรือ D < |Lf−Lt| ต้อง clamp ค่าไว้ ไม่อย่างนั้น `acos` จะคืนค่า NaN
5. เรื่อง Gait: เนื้อหาถูกต้อง ผมเพิ่มตัวเลข **duty factor β** ให้ในตารางนี้

   | Gait | β | ขาที่แตะพื้น |
   |---|---|---|
   | Tripod | 1/2 | 3 |
   | Ripple/Tetrapod | 2/3 | 4 |
   | Wave | 5/6 | 5 |

   ความเร็วคือ **v = S / (β·T)** โดย S คือ stride และ T คือรอบเวลา 1 cycle ถ้าใช้ S และ T เท่ากัน tripod จะเร็วกว่า wave ประมาณ 1.67 เท่า
6. Loop 20 ms (50 Hz) ที่เขียนไว้เหมาะสมแล้ว เพราะตรงกับความถี่ PWM ของ servo analog (50 Hz)

### 1.2 สิ่งที่ได้จาก `SpiderMotion.pdf` (Barth 2021)

- แมงมุมเดินแบบ **"alternating tetrapods"** คือขยับขาทีละกลุ่ม กลุ่มละ 4 ขา (ขา 8 ขา) ส่วน hexapod เทียบได้กับ tripod
- ข้อต่อ **femur/patella และ tibia/metatarsus ไม่มีกล้ามเนื้อเหยียด** แมงมุมใช้ **แรงดันไฮดรอลิกของ hemolymph** ในการเหยียดขา ส่วนการงอใช้กล้ามเนื้อ
  → ในหุ่นยนต์ เราย่อขา 7 ปล้องของแมงมุมเหลือ 3 DOF (coxa/femur/tibia) และใช้ servo ทั้งงอและเหยียด
- มีตัวรับรู้ (slit sensilla/lyriform organs) อยู่ใกล้ข้อต่อจำนวนมาก ทำหน้าที่วัด strain และมุมข้อต่อ
  → ในหุ่นยนต์เทียบได้กับ **current/position feedback** ของ bus servo หรือ **สวิตช์/เซนเซอร์สัมผัสที่ปลายเท้า**
- ใน Fig. 3 แมงมุม *Cupiennius salei* (ขากาง ≥10 cm) เดินช้าที่ประมาณ **2 cm/s**

### 1.3 สิ่งที่ได้จากวิดีโอ MakeYourPet

- ข้อต่อ femur/tibia ใช้ **DSServo DS3235** ส่วน coxa เปลี่ยนเป็น **DS3225** ซึ่งเร็วกว่าแต่แรงบิดต่ำกว่า วิดีโอเขียนไว้ว่า *"quicker moves by replacing coxa servos with faster (35kg.cm → 25kg.cm)"*
- ตารางสเปกที่โชว์ในวิดีโอ:

  | รุ่น | แรงบิด @5 / 7.4 / 8.4 V (kg·cm) | ความเร็ว @5 / 7.4 / 8.4 V (s/60°) |
  |---|---|---|
  | DS3225 | 21 / 25 / 30 | 0.14 / 0.09 / 0.08 |
  | DS3235 | 23 / 30 / 35 | 0.18 / 0.13 / 0.11 |
  | DS3225 PRO | 26 / 35 / 39 | 0.10 / 0.06 / 0.05 |
  | DS3235 PRO | 31 / 41 / 45 | 0.14 / 0.09 / 0.08 |

  ทุกรุ่นเป็นแบบ coreless และกันน้ำ IP67
- **สมองของหุ่นคือมือถือ Android** ที่รันแอป "Chica Server" และใช้มือถืออีกเครื่องเป็นรีโมต ("Chica Client")
- พารามิเตอร์ของโหมดเดินที่โชว์ (หน่วยเป็น mm/องศา):

  | โหมด | leg radius | corner angle | step lift | speed factor |
  |---|---|---|---|---|
  | STANDARD | 220 | 55 | 40 | 1.0 |
  | RACE | 210 | 55 | 35 | 3.0 |
  | OFFROAD | 230 | 55 | 60 | 0.6 |

  → ได้ข้อสังเกตว่า **ถ้าจะเดินเร็ว ให้ยกขาน้อยลง หุบขาเข้าใกล้ลำตัว และเร่งความเร็วรอบ (speed factor)**
- ช่วงท้ายวิดีโอพูดถึงการใช้ BLDC actuator แบบเดียวกับ Spot ในอนาคต

---

## 2. Inverse Kinematics ฉบับแก้แล้ว (ใช้แทนข้อ 2 ใน Hexapod.txt)

```
อินพุต: (x, y, z) ของปลายเท้าในเฟรมขา  [origin = แกน coxa, x ชี้ออก, y ชี้ไปหน้า, z ชี้ขึ้น]
        Lc, Lf, Lt = ความยาว coxa, femur, tibia

θ1 = atan2(y, x)
L  = sqrt(x² + y²) − Lc
D  = sqrt(L² + z²)                       ; ตรวจ |Lf−Lt| ≤ D ≤ Lf+Lt
θ2 = atan2(z, L) + acos((Lf² + D² − Lt²) / (2·Lf·D))
γ  = acos((Lf² + Lt² − D²) / (2·Lf·Lt))
θ3 = γ − π

FK (ใช้ตรวจสอบ):
r = Lc + Lf·cos θ2 + Lt·cos(θ2+θ3)
x = r·cos θ1 ; y = r·sin θ1 ; z = Lf·sin θ2 + Lt·sin(θ2+θ3)
```

---

## 3. การคำนวณเชิงวิศวกรรม (สูตร + ผล)

### 3.1 แรงบิดที่ข้อต่อ (static)

**สมมติฐาน:** แรงที่ปลายเท้าเป็นแรงแนวดิ่ง F และคิดน้ำหนักขาเป็นศูนย์ ตามวิธีของ RobotShop *Robot Leg Torque Tutorial*

- τ_femur = F × (ระยะแนวนอนจากแกน femur ถึงปลายเท้า)
- τ_tibia = F × (ระยะแนวนอนจากเข่าถึงปลายเท้า)
- กรณี tripod เฉลี่ย: F = mg/3
- กรณีเลวร้าย: F = mg/2 เพราะตอนเปลี่ยนกลุ่มขาหรือตอน CoG เยื้อง ขาหนึ่งข้างอาจรับน้ำหนักถึงครึ่งตัว
- คูณ **dynamic factor 1.5** และเลือก servo ที่ **stall torque ≥ 2 เท่า** ของค่าที่ได้ เพราะ servo ไม่ควรทำงานต่อเนื่องเกิน 30–50% ของ stall ไม่อย่างนั้นจะร้อนและเฟืองพัง

| แบบ (มวล, ขา c/f/t mm, ท่ายืน) | femur @mg/3 | femur @mg/2 | tibia @mg/2 | **stall ที่ควรมี** | servo ที่ใช้ | servo/ที่ต้องการ |
|---|---|---|---|---|---|---|
| เล็ก 0.8 kg, 30/50/75 | 1.7 kg·cm | 2.6 | 0.7 | **7.8 kg·cm** | MG90S 2.2 | 0.28 ❌ |
| กลาง 2.0 kg, 50/80/120 | 6.7 | 10.0 | 2.5 | **30 kg·cm** | MG996R 11 | 0.37 ⚠️ |
| กลาง+ 2.5 kg, 50/90/140 | 10.0 | 15.0 | 4.6 | **45 kg·cm** | DS3235 30–35 | 0.67–0.78 ⚠️ |
| HexArth-like 3.1 kg (รวม payload) | 12.4 | 18.6 | 5.7 | **56 kg·cm** | 30 kg·cm bus | 0.54 ⚠️ |

**วิธีตีความผล**
- **femur คือข้อต่อที่รับภาระหนักที่สุดเสมอ** โดยรับมากกว่า tibia ประมาณ 3–4 เท่าในท่ายืนปกติ ถ้าต้องประหยัด ให้ใช้ servo แรงที่ femur ก่อน
- ค่า 2× ด้านบนเป็นเกณฑ์ที่อนุรักษ์นิยม งานจริงเดินได้ที่อัตราส่วนประมาณ 0.5–0.7 (เช่น HexArth และ MG996R ×18 ที่หนักประมาณ 2 kg) แต่จะได้ผลว่า **servo ร้อน, สั่น (jitter), เฟืองหลุดเมื่อใช้งานนาน** ซึ่งตรงกับที่ builder บน forum RobotShop รายงานว่า servo เสียบ่อย
- **อย่าให้ขาเหยียดแบน** ในท่า femur แนวนอนและ tibia ชี้ออก ภาระจะเพิ่มเป็น F·(Lf+Lt) ตัวอย่างแบบกลาง 2 kg จะต้องใช้ 13.3 kg·cm แม้ที่ mg/3 ส่วนท่า **"tibia ตั้งดิ่ง"** ใช้แรงบิดน้อยที่สุด
- **วิธีลดแรงบิดที่ได้ผลที่สุด** คือทำ femur ให้สั้น, ลดมวล (แรงบิดแปรผันตรงกับ m) และยืนแบบเท้าอยู่ใกล้ใต้ข้อต่อ femur

### 3.2 Static Stability Margin (SSM) ของ tripod

SSM คือระยะที่สั้นที่สุดจาก CoG ถึงขอบสามเหลี่ยมที่เกิดจากขาที่แตะพื้น ถ้า SSM < 0 หุ่นจะล้ม (นิยามตาม Ting, Blickhan & Full 1994 และงานของ McGhee)

| Layout | stride 0 | 40 | 60 | 80 | 100 mm |
|---|---|---|---|---|---|
| หกเหลี่ยม (radial) เท้าอยู่บนวงรัศมี 220 mm | 110 | 90 | 80 | 70 | 60 mm |
| สี่เหลี่ยม (ขาห่างกัน 90 mm, ครึ่งความกว้าง 60, เท้ายื่นออก 130) | 43.8 | 24.3 | 14.6 | 4.9 | **−4.9 (ล้ม)** |

- ทรง radial มีสามเหลี่ยมรองรับเป็นสามเหลี่ยมด้านเท่า ระยะถึงขอบคือ R/2 จึง **มั่นคงกว่ามาก** ซึ่งตรงกับที่ Hexapod.txt เขียนไว้
- ทรงสี่เหลี่ยมต้อง **จำกัด stride** หรือใช้ระยะห่างระหว่างขาหน้าและขาหลังให้มากขึ้น
- ถ้า CoG ไม่อยู่ตรงกลาง (เช่น วางแบตเยื้อง) SSM จะลดลงเท่ากับระยะที่เยื้องโดยตรง

### 3.3 ความเร็วสูงสุดทางทฤษฎี (จำกัดด้วยความเร็วของ servo coxa)

- มุมที่ coxa ต้องกวาด: Δθ = 2·atan((S/2)/R)
- เวลา swing ≥ (Δθ/60°) × t₆₀ × 2 (คูณ 2 เผื่อโหลดและการเร่ง)
- T = t_swing/(1−β) และ v = S/(βT)

ตัวอย่างใช้ R = 150 mm, S = 60 mm (Δθ = 22.6°) และ tripod:

| Servo (t₆₀ ตามสเปก) | swing | cycle | v สูงสุด (ขอบบน) |
|---|---|---|---|
| MG996R 0.17 s @4.8V | 128 ms | 256 ms | 0.47 m/s |
| MG996R 0.14 s @6V | 106 ms | 211 ms | 0.57 m/s |
| DS3235 0.13 s @7.4V | 98 ms | 196 ms | 0.61 m/s |
| DS3225 0.09 s @7.4V | 68 ms | 136 ms | 0.88 m/s |

**ความเร็วจริงต่ำกว่านี้ 2–4 เท่า** เพราะ femur ต้องยกขาในช่วงเวลาเดียวกัน, servo มีการเร่ง/หน่วง และมี deadband ตัวอย่างเช่น Lynxmotion Phoenix ระบุไว้ที่ **10 in/s ≈ 0.25 m/s** [ทางการ]
ตารางนี้อธิบายได้ว่าทำไม MakeYourPet เปลี่ยน coxa เป็น DS3225: ความเร็วสูงสุดเพิ่มประมาณ 44% ในขณะที่แรงบิดของ coxa (ซึ่งรับภาระน้อยกว่า femur) ยังพอ

### 3.4 พลังงาน, กระแส และแบตเตอรี่

สมมติกระแสต่อ servo **[ประมาณ]**: ยืนนิ่ง 0.25 A และเดินเฉลี่ย 0.6 A สำหรับ MG996R (ร้านค้าระบุกระแสวิ่ง 0.5–0.9 A @6V และ stall 2.5 A)

| ระบบ | กระแสเดินเฉลี่ย | กำลัง | Peak หาก stall พร้อมกันทุกตัว | แบต | เวลาเดิน [ประมาณ] |
|---|---|---|---|---|---|
| MG996R ×18 @6V | ~11 A | ~65 W | 45 A | 2S 5000 mAh (37 Wh) | ~23 นาที |
| DS3235 ×18 @7.4V | ~14 A | ~107 W | 41 A | 2S 5000 mAh | ~14 นาที |
| bus servo 30 kg ×18 @11.1V | ~7 A | ~80 W | 36 A | 3S2P 18650 (~67 Wh) | ~34 นาที |
| MG90S ×18 @6V | ~3.6 A | ~22 W | 13 A | 2S 18650 2500 mAh | ~35 นาที |

**ข้อควรระวังด้านไฟที่มีคนเจอมาแล้วจริง**
- **ห้ามจ่ายไฟ servo ผ่านขา 5V ของ Arduino** เพราะ MG996R ดึงกระแสได้มากกว่า 1 A ต่อตัว (DEV Community)
- Sir-Kuhnhero รายงานว่า **buck converter ตัวเดียวไม่พอตอนกระแสกระชาก** และแนะนำให้ใช้ 2 ตัวหรือตัวที่ใหญ่กว่า
- ZeroBug (Pi Zero 2 + PCA9685) เจอปัญหา **Raspberry Pi รีบูตเอง** เพราะแรงดันแบตตกตอน servo ขยับ วิธีแก้คือ **แยกวงจรไฟลอจิกออกจากไฟ servo** แล้วเพิ่มตัวเก็บประจุ low-ESR ขนาด 1000–2200 µF ที่รางไฟ servo
- ใช้ UBEC/SBEC ขนาด **≥15–20 A ต่อเนื่อง** สำหรับ MG996R ×18 (งาน Instructables ใช้ SBEC 20 A) หรือแบ่งเป็น 2–3 ตัว ตัวละ 6 servo
- Servo HV (DS3235, LX-224 และอื่นๆ) ต่อ 2S ตรงได้ ช่วยตัดปัญหา BEC ร้อน แต่ต้องตรวจว่ารุ่นที่ซื้อรองรับ 8.4V (แบต 2S ตอนชาร์จเต็ม)

---

## 4. สคริปต์คำนวณ (ไฟล์ `hexcalc.py`)

สคริปต์อยู่ที่ `C:\Users\Lenovo\Desktop\Tarsh_Walking\hexcalc.py` (รันด้วย `python hexcalc.py`) ใช้คำนวณ IK/FK, แรงบิด, SSM, ความเร็ว และพลังงาน เปลี่ยนค่าใน dict `builds` เป็นขนาดของคุณแล้วรันใหม่ได้เลย

### 4.1 ผล IK round-trip

| เป้า (x,y,z) mm | θ1 | θ2 | θ3 | γ (มุมภายใน) | FK กลับได้ |
|---|---|---|---|---|---|
| (150, 0, −90) | 0.0° | 20.0° | −98.1° | 81.9° | (150, 0, −90) ✓ |
| (140, 40, −100) | 15.9° | 13.5° | −95.0° | 85.0° | ✓ |
| (180, −30, −60) | −9.5° | 31.2° | −89.0° | 91.0° | ✓ |
| (120, 20, −120) | 9.5° | −0.2° | −93.8° | 86.2° | ✓ |

---

## 5. งานจริงที่มีคนลิสต์วัสดุไว้ (BOM)

| โปรเจกต์ | Servo | ตัวควบคุม | ไฟ | โครงสร้าง | ตัวเลขสำคัญ |
|---|---|---|---|---|---|
| **MakeYourPet "Chica/CHIPO"** (วิดีโอในโฟลเดอร์) | MakerWorld ระบุ MG996R ×18; วิดีโออัปเกรดเป็น DS3235 (femur/tibia) + DS3225 (coxa) | **Pimoroni Servo 2040** หรือ **Pololu Maestro** + มือถือ Android | แบต 6V, รีเลย์ 5V, สวิตช์ | 3D print + **microswitch ×6 ที่ปลายเท้า** (ใช้รู้ว่าเท้าแตะพื้น) | open source บน GitHub และมี parts list ที่แฟนทำไว้ใน Google Sheets |
| **Instructables "3D Printed Hexapod Robot"** | MG996R ×18 | Arduino Mega + Mega sensor shield | LiPo 3S + buck DC-DC, 9V สำหรับลอจิก | PLA ทั้งตัว | เป็นแบบอ้างอิงงบต่ำที่นิยม |
| **Instructables "Hexapod Robot" (แนว PhantomX)** | MG996R clone 11 kg·cm ×18 | Mega 2560 clone | **SBEC 20 A** | 3D print | |
| **Sir-Kuhnhero Hexapod** (GitHub/Printables) | servo มาตรฐาน | ไมโครคอนโทรลเลอร์ + buck | buck converter (แนะนำให้ใช้ 2 ตัว) | 3D print + **LED RGB 271 ดวง** | งบประมาณ **~120 €**; มีไฟล์ "Parts (toBuy)" เป็น Excel |
| **ESP32 BOM (MakerWorld "Hexapod under 100 €" และรายการอื่น)** | **MG90S ×18** | **ESP32 DevKit + PCA9685 ×2**, MPU6050 | **step-down 5 A ×2** | 3D print + **ลูกปืน 623zz ×18** (รับแกนฝั่งตรงข้าม horn) | งบประมาณ < 100 € |
| **แผนของนักศึกษา (portfolio BOM)** | servo มาตรฐาน ×18 = **$104.95** | PCA9685 ×2 = $14.69, ESP32 | แบต 18650 | PLA $24.99 | |
| **ZeroBug** (Max Kern/CoretechR) | **EMAX ES08A II** (micro) ×18 | Raspberry Pi Zero + **STM32F103** บน PCB custom (รุ่น 2 ใช้ Pi Zero 2 + PCA9685) | **NiMH 6V 2600 mAh** | 3D print | Pi รีบูตเพราะแรงดันตก (ข้อ 3.4) |
| **Vorpal The Hexapod** | **MG90S ×12** (ขาละ 2 DOF) | **Arduino Nano** + Adafruit 16-ch servo driver (PCA9685) | **18650 ×2 (2S)** ต่อเข้า VIN ของ Nano | 3D print | ใช้ในการสอน STEM และมีรีโมต Nano |
| **Lynxmotion Phoenix 3DOF** | **Hitec HS-645MG ×18** | **BotBoarduino + SSC-32U** | NiMH 6V 1600/2800 mAh | อะลูมิเนียม/พลาสติก (SES) | หนัก **3 lb 10 oz (1.64 kg)** ไม่รวมแบต, ขนาด 14.5×17 in, **10 in/s** [ทางการ] |
| **Interbotix PhantomX Mark III** | **Dynamixel AX-12A หรือ AX-18A ×18** | **ArbotiX Robocontroller** (Arduino-compatible) | LiPo 3S | **โครงอะลูมิเนียม** (Mark III เปลี่ยนจากพลาสติก) | AX-18A: 1.8 N·m, 97 rpm |
| **Freenove Big Hexapod** | servo 18 ตัว (บางรายการเขียน 20) | Raspberry Pi 5/4B/3B+ (ไม่รวมในชุด) | **18650 ×4** (ไม่รวมในชุด) | แผ่นอะคริลิก/โลหะ | กล่อง 2.66 kg; ผู้ใช้ชั่งตัวที่ประกอบแล้วได้ ~2.1 kg; ขนาด 45×38×10 cm |
| **Hiwonder SpiderPi Pro** (`Ref1.jpg`) | bus servo **"20KG"** (สเปกตรงกับ LX-224) | **Raspberry Pi 4B/5** | **LiPo 11.1V 3500 mAh 10C** เดินได้ประมาณ 40 นาที | **แผ่นโลหะและไฟเบอร์กลาส** | ตัว 18DOF + แขน 5DOF ยกของได้ >300 g |
| **Waveshare HexArth** | **bus servo 30 kg·cm ×18** (ตัวละ 69 g, มี feedback ตำแหน่ง/ความเร็ว/แรงดัน) | **ESP32** (ทำ IK + gait) + Pi 4B/5 เป็น host (เลือกได้) | **18650 3S2P** + INA219 วัดแบต | — | **หนัก 2.1 kg, รับ payload 1 kg**, ขนาด 344×429×155 mm, **$439.99** [ทางการ] |

---

## 6. ตัวเลือก Servo พร้อมสเปก (ตัวเลขจาก datasheet)

| Servo | แรงบิด stall | ความเร็ว | กระแส stall | น้ำหนัก | ประเภท | ใช้ในงาน |
|---|---|---|---|---|---|---|
| **TowerPro MG90S** | ~2.2 kg·cm @6V [ร้านค้า] | ~0.10 s/60° | ~0.7 A | 13.4 g | PWM, เฟืองโลหะ | Vorpal, งาน ESP32 <100 € |
| **EMAX ES08A II** | ~1.8 kg·cm | — | — | ~11 g | PWM micro | ZeroBug |
| **TowerPro MG996R** | **9.4 kg·cm @4.8V / 11 kg·cm @6V** [datasheet] | 0.17 / 0.14 s/60° | **2.5 A @6V** (บางแหล่งเขียน 1.4 A) | ~55 g | PWM | Instructables, CHIPO |
| **Hitec HS-645MG** | ~7.7 / 9.6 kg·cm @4.8/6V (ตัวเลขจากความรู้เดิม ควรตรวจ datasheet) | — | — | ~55 g | PWM | Lynxmotion Phoenix |
| **DSServo DS3225** | 21–25 @5V, 25–28 @6.8–7.4V kg·cm (ต่างกันตามล็อต/รุ่นย่อย) | 0.09 s/60° @7.4V (coreless) | 1.9–2.3 A | ~60 g | PWM, IP67 | coxa ของ MakeYourPet |
| **DSServo DS3235** | 29/32/35 kg·cm @5/6/7.4V [datasheet U. Rochester] | 0.11 s/60° @7.4V | 1.9/2.1/2.3 A | ~60–70 g | PWM, IP67 | femur/tibia ของ MakeYourPet |
| **Hiwonder LX-224** | 20 kg·cm @7.4V [ทางการ] (บางร้านเขียน 17) | 0.20 s/60° | 2.4–3 A | 57–63 g | **Serial bus**, หมุนได้ 0–240°, ความละเอียด 0.3° | สเปกตรงกับ SpiderPi (ไม่มีการยืนยันรุ่นอย่างเป็นทางการ) |
| **Feetech STS3215** | **30 kg·cm @12V** (รุ่น C018/C047) / 19 kg·cm @7.4V (รุ่น C001) | — | — | ~55 g | Serial bus, encoder แม่เหล็ก 12-bit, เฟือง 1:345 | งานแนว HexArth/SO-100 |
| **Dynamixel AX-12A** | **1.5 N·m (15.3 kg·cm) @12V, 1.5 A** | 59 rpm | 1.5 A | 54.6 g | Serial bus | PhantomX |
| **Dynamixel AX-18A** | **1.8 N·m (18.4 kg·cm) @12V** | 97 rpm | — | ~55 g | Serial bus | PhantomX (รุ่นเร็ว) |
| **Dynamixel XL430-W250** | **1.5 N·m @12V, 1.4 A** [e-Manual ROBOTIS] | 57 rpm | 1.4 A | 57 g | Serial bus, เฟือง 258.5:1 | งานวิจัย, TurtleBot3 |

**การแปลงหน่วย:** 1 kg·cm = 0.0981 N·m และ 1 N·m = 10.2 kg·cm

**ข้อควรระวังเรื่อง DS3225/DS3235:** ชื่อรุ่นเดียวกันมีหลายเวอร์ชัน เช่น SG, PRO, BLS และ RDS ซึ่งให้แรงบิดต่างกัน และแรงดันสูงสุดก็ต่างกัน (6.8 V หรือ 8.4 V) **ต้องตรวจ datasheet ของล็อตที่ซื้อจริง** STS3215 ก็เช่นกัน รุ่น 7.4V กับ 12V หน้าตาเหมือนกัน

**PWM servo กับ bus servo**
- **PWM** (MG996R, DS3235): ราคาถูก แต่ไม่มี feedback จึงรู้ไม่ได้ว่าเท้าแตะพื้นหรือ servo ร้อน และต้องใช้ตัวขับ PWM
- **Bus servo** (LX-224, STS3215, Dynamixel): เดินสายแบบ daisy-chain ได้ อ่านค่าตำแหน่ง, กระแส/โหลด และอุณหภูมิได้ จึงทำ **การตรวจจับการแตะพื้นจากกระแส** ได้ (เทียบได้กับ lyriform organ ของแมงมุม) แต่ราคาแพงกว่า 2–5 เท่า

---

## 7. ตัวควบคุม (Controller) ที่คนนิยมใช้

| ตัวเลือก | จำนวนช่อง | จุดเด่น | ข้อควรระวัง |
|---|---|---|---|
| **PCA9685** (I²C, 12-bit) | 16 ช่อง/บอร์ด **(18 servo ต้องใช้ 2 บอร์ด)** | ราคาถูก ใช้กับ ESP32/Pi/Arduino ได้ทั้งหมด | ต้องเดินไฟ servo แยกต่างหาก |
| **Pimoroni Servo 2040** (RP2040) | **18 ช่อง** + analog 6 ช่อง | **วัดแรงดัน/กระแสได้**, ขั้วต่อไฟรับได้ 10 A สูงสุด, ใช้ MicroPython/C++, ราคา ~$26–30 | CircuitPython ใช้ได้แค่ 16 servo; 10 A อาจไม่พอสำหรับ MG996R ×18 ตอนโหลดหนัก |
| **Pololu Maestro 18/24** | 18/24 ช่อง | ทำงานแยกได้ และรับคำสั่งผ่าน serial | — |
| **Lynxmotion SSC-32U** | 32 ช่อง | ทำ timing ของ servo ให้เอง (ใช้คู่ BotBoarduino) | รุ่นเก่า |
| **Arduino Mega 2560** | ไลบรารี Servo รองรับได้ถึง 48 servo | ง่ายที่สุด | ไม่มี FPU คำนวณ IK 18 ขาได้ช้า และไม่มีไร้สาย |
| **ESP32 / ESP32-S3** | (ใช้คู่กับ PCA9685) | มี Wi-Fi/BLE คุมด้วยมือถือได้ HexArth ใช้ตัวนี้ทำ IK + gait | — |
| **STM32 + Raspberry Pi** | — | แยก real-time (STM32) ออกจากงานระดับสูง (Pi) แบบ ZeroBug | ต้องทำ PCB เอง |
| **มือถือ Android** | — | มีจอ, IMU, กล้อง และแบตในตัว (แนว MakeYourPet) | ต้องมีบอร์ด servo แยก |

---

## 8. วัสดุโครงสร้าง (ตัวเลขจาก Technical Data Sheet)

| วัสดุ | Tensile XY | Tensile Z (ทิศระหว่างเลเยอร์) | Young's modulus | หมายเหตุ |
|---|---|---|---|---|
| **Bambu PLA Basic** | 39 ± 2 MPa | 35 ± 3 MPa | 2680 MPa (XY) | แข็งแต่เปราะ และ **อ่อนตัวที่ประมาณ 55–60 °C** (servo ร้อนอาจทำให้เสียรูป) |
| **Bambu PLA-CF** | 38 ± 4 MPa | 26 ± 2 MPa | ~2790 MPa | แข็งกว่าและเบากว่า PLA แต่การยึดระหว่างเลเยอร์แย่กว่า |
| **PETG** (ทั่วไป) | ~40–50 MPa (ตัวเลขทั่วไป, ตรวจ TDS ของยี่ห้อที่ใช้) | — | ~2000 MPa | **เหนียวกว่าและทนความร้อนกว่า PLA** เหมาะกับขาและ bracket |
| **Bambu PET-CF** | 74 ± 6 MPa | 35 ± 5 MPa | — | |
| **Bambu PAHT-CF** (ไนลอน + คาร์บอน) | **92 ± 7 MPa** | 47 MPa | **3860 MPa** | แข็งแรงที่สุดในกลุ่มที่พิมพ์เองได้ แต่ต้องอบเส้นให้แห้งและต้องใช้หัวพิมพ์เหล็กกล้าชุบแข็ง |
| **อะลูมิเนียม 5052/6061** แผ่น 1.5–2 mm | — | — | ~69 GPa | Lynxmotion และ PhantomX ใช้ แข็งเกร็งมาก (ค่าจากความรู้ทั่วไป) |
| **แผ่น G10 ไฟเบอร์กลาส / คาร์บอน** | — | — | — | SpiderPi ใช้ (ตัด CNC) |
| **TPU 95A** | — | — | — | ใช้ทำ **ปลายเท้า** เพื่อเพิ่มแรงเสียดทานและดูดซับแรงกระแทก |

**แนวทางที่งานจริงใช้**
1. **ลูกปืน 623zz ฝั่งตรงข้าม horn** ทุกข้อต่อ จะได้ไม่ให้แรงด้านข้างกดลงเพลา servo โดยตรง (BOM ของงาน ESP32)
2. **พิมพ์ให้แนวแรงดัดของ femur และ tibia อยู่ในระนาบ XY** เพราะทิศ Z อ่อนกว่า 10–50% ตามค่า TDS ด้านบน
3. ใช้ servo horn แบบ **อะลูมิเนียม 25T** แทน horn พลาสติกที่ femur ซึ่งเป็นจุดที่แรงบิดสูงสุด
4. Hexapod ระดับ MG996R ทั้งหมด (CHIPO, Instructables) **พิมพ์ด้วย PLA ก็เพียงพอ** แต่ถ้าใช้ servo 30 kg·cm ขึ้นไป หรือใช้งานกลางแจ้ง/ที่อุณหภูมิสูง ควรใช้ **PETG หรือ PA-CF**

---

## 9. ข้อแนะนำ (3 ระดับ)

| ระดับ | Servo | Controller | ไฟ | โครง | ขนาด/มวลเป้าหมาย |
|---|---|---|---|---|---|
| **เริ่มต้น (~3,000–5,000 บาท)** | MG90S ×18 | ESP32 + PCA9685 ×2 | 2S 18650 + buck 5–6V **≥5 A ×2** | PLA + ลูกปืน 623zz | **≤0.6 kg**, femur ≤45 mm |
| **กลาง (แนะนำ)** | femur/tibia DS3235 หรือ 30 kg ×12 + coxa DS3225 ×6 (แนว MakeYourPet) | **Servo 2040** หรือ ESP32-S3 + PCA9685 ×2 | 2S LiPo 5000 mAh ต่อตรง (servo HV) + buck 5V สำหรับลอจิก | PETG + horn อะลูมิเนียม + เท้า TPU | 2–2.5 kg, femur 80–90, tibia 120–140 mm |
| **วิจัย/โปร** | STS3215 12V หรือ Dynamixel XL430 ×18 | ESP32 (gait) + Pi 5 (vision/ROS 2) | 3S LiPo/18650 3S2P + INA219 | PA-CF หรือแผ่น CNC อะลูมิเนียม/G10 | ≤3 kg, ตรวจจับการแตะพื้นจากกระแส |

ราคาที่เขียนไว้เป็นการประมาณคร่าวๆ ควรเช็กราคาตลาดไทยอีกครั้ง

**ขั้นตอนออกแบบที่แนะนำ**
1. กำหนดมวลเป้าหมาย m
2. เลือก Lf/Lt
3. คำนวณ τ_femur ที่ mg/2 × 1.5 (ข้อ 3.1)
4. เลือก servo ที่ stall ≥ 2 เท่าของค่านั้น
5. คำนวณกระแสเพื่อเลือก BEC และแบต (ข้อ 3.4)
6. ตรวจ SSM ด้วย stride ที่ต้องการ (ข้อ 3.2)
7. คำนวณความเร็วจากความเร็ว servo (ข้อ 3.3)

---

## แหล่งอ้างอิง

**ในโฟลเดอร์**
- Barth F.G. (2021) *A spider in motion: facets of sensory guidance*. J Comp Physiol A 207:239–255. https://doi.org/10.1007/s00359-020-01449-z
- วิดีโอ MakeYourPet "How To Build FAST Hexapod Robots!"

**Datasheet / ผู้ผลิต**
- MG996R datasheet (Cornell): https://people.ece.cornell.edu/land/courses/ece4760/FinalProjects/f2017/kmv48_rp625/kmv48_rp625/kmv48_rp625/MG996RTowerPro.pdf
- MG996R (The Pi Hut): https://thepihut.com/collections/new-products-maker/products/servo-motor-mg996r-high-torque-metal-gear
- DS3235 datasheet (U. Rochester): https://hajim.rochester.edu/me/sites/kelley/me240/DS3235-270_datasheet.pdf
- DS3225 datasheet: https://cdn.shopify.com/s/files/1/0331/9994/7908/files/DS3225datasheet.pdf
- ROBOTIS XL430-W250 e-Manual: https://emanual.robotis.com/docs/en/dxl/x/xl430-w250/
- Dynamixel AX-12A: https://core-electronics.com.au/dynamixel-motor-ax-12a.html
- Whole Dynamixel Specification: https://www.generationrobots.com/media/Whole-Dynamixel-Specification.pdf
- Feetech STS3215: https://www.seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html
- Waveshare ST3215: https://docs.waveshare.com/ST3215_Servo
- servodatabase STS3215: https://servodatabase.com/servo/feetech/sts3215
- Hiwonder LX-224: https://www.hiwonder.com/products/lx-224
- Pimoroni Servo 2040: https://shop.pimoroni.com/en-us/products/servo-2040
- Bambu PAHT-CF TDS: https://cdn.shopify.com/s/files/1/0380/5149/files/Bambu_PAHT-CF_Technical_Data_Sheet.pdf
- Bambu PLA-CF TDS: https://cdn.shopify.com/s/files/1/0380/5149/files/Bambu_PLA-CF_Technical_Data_Sheet.pdf
- Bambu PET-CF TDS: https://cdn.shopify.com/s/files/1/0224/5205/files/Bambu_PET-CF_Technical_Data_Sheet.pdf
- Bambu PLA Basic TDS: https://cdn.shopify.com/s/files/1/0380/5149/files/Bambu_PLA_Basic_Technical_Data_Sheet.pdf

**งานจริง / BOM**
- MakeYourPet GitHub: https://github.com/MakeYourPet/hexapod
- MakeYourPet MakerWorld: https://makerworld.com/models/221393
- Instructables 3D Printed Hexapod Robot: https://www.instructables.com/3D-Printed-Hexapod-Robot
- Instructables Hexapod Robot: https://instructables.com/Hexapod-Robot
- Sir-Kuhnhero Hexapod: https://github.com/Sir-Kuhnhero/Hexapod
- Hexapod under 100 €: https://makerworld.com/en/models/3055881-hexapod-under-100eu
- BOM ของนักศึกษา: https://hariselva.github.io/Portfolio/Hexapod/media/Bill%20of%20Materials.pdf
- ZeroBug (Hackaday): https://hackaday.io/project/180534-zerobug-diy-hexapod-robot
- ZeroBug (Tom's Hardware): https://www.tomshardware.com/news/raspberry-pi-hexapod-robot
- Vorpal (Hackaday): https://hackaday.io/project/27260
- Vorpal battery/switch wiki: https://www.vorpalrobotics.com/wiki/index.php/Vorpal_The_Hexapod_Battery/Switch_Construction
- Lynxmotion Phoenix wiki: https://wiki.lynxmotion.com/info/wiki/lynxmotion/view/ses-v1/ses-v1-robots/ses-v1-3-4-dof-hexapods/phoenix/
- Lynxmotion Phoenix datasheet (RB-LYN-727): https://datasheet.sic-components.com/RB-LYN-727-Datasheet.pdf
- PhantomX Mark III (Wevolver): https://www.wevolver.com/specs/phantomx-hexapod-mark-iii-robotic-platform-and-development-kit
- Freenove Big Hexapod (Newegg): https://www.newegg.com/p/3C6-02NP-000D1
- Hiwonder SpiderPi Pro: https://www.hiwonder.com/products/spiderpi-pro
- Hiwonder SpiderPi Pro wiki: https://wiki.hiwonder.com/projects/SpiderPi_Pro/en/latest/docs/1_read_before_studying.html
- Waveshare HexArth: https://www.waveshare.com/hexarth.htm
- Waveshare HexArth docs: https://docs.waveshare.com/HexArth
- DEV Community (MG996R + Mega + PCA9685): https://dev.to/circuitrocks/how-these-diy-robot-legs-walk-on-an-arduino-mega-2560-1kag

**ทฤษฎี**
- RobotShop Robot Leg Torque Tutorial: https://community.robotshop.com/tutorials/show/robot-leg-torque-tutorial
- RobotShop forum, Hexapod servo choice: https://community.robotshop.com/forum/t/hexapod-servo-motor-choice/25939
- Ting, Blickhan & Full (1994) *Dynamic and static stability in hexapedal runners*, J Exp Biol 197:251: https://cob.silverchair.com/jeb/article/197/1/251/33602/Dynamic-and-static-stability-in-hexapedal-runners
- Martone (2019) CMU MSR Thesis, hexapod joint requirements: https://www.ri.cmu.edu/wp-content/uploads/2019/12/Martone_MSR_Thesis.pdf
- Lee, Liao & Chen (1988) tripod gait stability: https://ir.lib.nycu.edu.tw/bitstream/11536/4494/1/A1988N983900009.pdf
