# Mitsubishi Outlander PHEV (Thailand GG3W) — CYD OBD-II 5-Page Dashboard (v4)

เกจวัดข้อมูลรถยนต์ผ่าน **ELM327 Bluetooth** ปรับแต่งเต็มระบบสำหรับ **Mitsubishi Outlander PHEV รุ่นจำหน่ายในประเทศไทย (GG3W 2.4L 4B12 / แบตเตอรี่ 13.8 kWh 46.0 Ah / ถังน้ำมัน 45L)** บนบอร์ดจอสัมผัส **ESP32-2432S028 (CYD / HW-458)**

## หน้าจอครบ 5 หน้า (แตะหน้าจอหรือปุ่ม `P1/5` มุมบนเพื่อวนเปลี่ยนหน้า)

1. **`P1/5 — DRIVE` (หน้าขับขี่หลัก):**
   - แถบปริมาณแบต EV ด้านบน (`EV %` + `kWh` ที่ใช้ได้)
   - **เกจความเร็วแบบวงกลม (0–180 km/h)** เปลี่ยนสีอัตโนมัติตามความเร็ว
   - การ์ด **ระยะทางที่วิ่งได้ (`EV RANGE km` + `TOT km | FUEL %`)** และ **`ICE RPM`** (`EV` เมื่อเครื่องดับ)
   - 3 ช่องล่าง: **`HV TEMP` (°C)** | **`MOT TEMP` (°C)** | **`FUEL` (%)**
2. **`P2/5 — EV BATT` (ภาพรวมแบต & ระยะทาง):**
   - **`EV BATT` (`Display %`, `Real %`, `Usable kWh`)** + **`EV RANGE` (`EV km` + `TOT km`)**
   - **`HV PACK` (300V)** | **`SOH (46Ah)` & `Rem Ah`** | **`HV TEMP` (Max/Min °C)** | **`BAT FAN` (%)**
3. **`P3/5 — BAT DETAIL` (วิเคราะห์แบตเตอรี่เชิงลึก — BMU `0x761` & OBC `0x765`):**
   - **`CELL MAX (#ID)`** + **`AVG V`** | **`CELL MIN (#ID)`**
   - **`CELL RES` (Max/Min mΩ)** | **`MAX POWER` (Charge IN / Discharge OUT kW)**
   - **`CELL DIFF` (mV)** | **`AC CHARGE COUNT` (220V / 100V)**
4. **`P4/5 — 80 CELLS` (กราฟแท่งแรงดันครบทั้ง 80 เซลล์ — BMU `0x761` `2102`):**
   - แบ่ง 2 แถว (`C01-40` และ `C41-80`) พร้อมเส้นค่าเฉลี่ยและไฮไลต์เซลล์สูงสุด (ฟ้า) / ต่ำสุด (ส้ม-แดง)
5. **`P5/5 — S-AWC & CHASSIS` (`0x7E2` / `0x7B6` / `0x6A0`):**
   - เลขไมล์สะสม **`ODO (km)`** และระยะเช็กระยะศูนย์ **`SVC (km / เดือน)`**
   - ตำแหน่งเกียร์ & แถบเบรกชาร์จไฟกลับ **`B0–B5`** + โหมด **`S-AWC 4WD` (`NORMAL/SNOW/LOCK/SPORT`)**
   - **เรดาร์ G-Force 2D** (แรงจีซ้าย-ขวา / หน้า-หลัง)
   - **ความเร็วแยก 4 ล้อ (`FL / FR / RL / RR km/h`)**
   - **องศาพวงมาลัย (`L/R °`)** และ **แรงดันเบรก (`bar`) + สถานะ `BRK / PKB`**

## ไฟล์เฟิร์มแวร์พร้อมแฟลช (`firmware/`)
- **`firmware/obd2_cyd_ili9341_merged.bin`** — ไฟล์หลักสำหรับบอร์ด **ESP32-2432S028 (HW-458 / ILI9341)**
- **`firmware/obd2_cyd2usb_st7789_merged.bin`** — ตัวเลือกสำหรับล็อตจอ ST7789

> แฟลชผ่านแอป **ESPFlash** บน Android โดยตั้งค่า **Flash Address = `0x0`**
