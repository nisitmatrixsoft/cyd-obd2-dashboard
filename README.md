# Mitsubishi Outlander PHEV (Thailand GG3W) — CYD OBD-II 5-Page Dashboard (v4.2.0 Web Setup & Wi-Fi OTA)

เกจวัดข้อมูลรถยนต์ผ่าน **ELM327 Bluetooth** ปรับแต่งเต็มระบบสำหรับ **Mitsubishi Outlander PHEV รุ่นจำหน่ายในประเทศไทย (GG3W 2.4L 4B12 / แบตเตอรี่ 13.8 kWh 46.0 Ah / ถังน้ำมัน 45L)** บนบอร์ดจอสัมผัส **ESP32-2432S028 (CYD / HW-458)** พร้อม **หน้าเว็บตั้งค่าครบวงจรบนมือถือ + อัปเดตเฟิร์มแวร์ผ่าน Wi-Fi OTA**

## หน้าจอครบ 5 หน้า (แตะหน้าจอหรือปุ่ม `P1/5` มุมบนเพื่อวนเปลี่ยนหน้า)

1. **`P1/5 — DRIVE` (หน้าขับขี่หลัก):** แถบ EV %, เกจความเร็ววงกลม 0–180 km/h, `EV RANGE` + `TOT km | FUEL %`, `ICE RPM`, และ 3 ช่องล่าง `HV TEMP` / `MOT TEMP` / `FUEL`
2. **`P2/5 — EV BATT`:** `EV BATT (Display/Real/kWh)`, `EV RANGE`, `HV PACK (300V)`, `SOH & Rem Ah`, `HV TEMP (Max/Min)`, `BAT FAN %`
3. **`P3/5 — BAT DETAIL` (`0x761` & `0x765`):** `CELL MAX/MIN (#ID) & AVG`, `CELL RES (mΩ)`, `MAX POWER (IN/OUT kW)`, `CELL DIFF (mV)`, `AC CHARGE COUNT (220V/100V)`
4. **`P4/5 — 80 CELLS` (`0x761` `2102`):** กราฟแท่งแรงดันครบทั้ง 80 เซลล์ (`C01-40` / `C41-80`)
5. **`P5/5 — S-AWC & CHASSIS` (`0x7E2` / `0x7B6` / `0x6A0`):** `ODO & SVC`, เกียร์ + `B0–B5`, `S-AWC 4WD`, เรดาร์ `G-Force 2D`, ความเร็ว 4 ล้อ, องศาพวงมาลัย, แรงดันเบรก `bar` + `BRK/PKB`

## ตั้งค่าทุกอย่างผ่าน Web Browser บนมือถือ (`http://192.168.4.1`)

เข้าผ่านเมนูบนจอ **`CFG` → `WEB CONFIG / WIFI OTA`** (หรือกดปุ่ม `BOOT` ค้างตอนเปิดเครื่อง) แล้วต่อ Wi-Fi **`OUTLANDER-OTA`** (รหัส `12345678`) เปิดเบราว์เซอร์ไปที่ **`http://192.168.4.1`** (หรือ IP วงบ้านที่ขึ้นบนจอ):

- **แท็บ `Settings` (ตั้งค่าบอร์ด & รถยนต์):**
  - **Display & Startup:** ปรับความสว่างหน้าจอแบบ PWM (`10%–100%`), หมุนจอ `Normal / Flip 180°`, กลับสีจอ, เลือกหน้าเริ่มต้น `P1–P5`, และโหมดเริ่มต้น `LIVE / DEMO` (กด Save เห็นผลบนจอทันที!)
  - **ELM327 Bluetooth & CAN:** ระบุชื่อหรือ MAC เป้าหมาย ELM327 (เว้นว่าง = สแกนอัตโนมัติ), ตั้งรหัส PIN (`1234`), โหมด CAN Flow Control (`Auto Fallback` / `ATFCSM1` / `ATFCSM0`), และปุ่มล้าง MAC ที่จำไว้
  - **Outlander PHEV Calibration:** ปรับความจุแบตมาตรฐาน (`46.0 Ah`), SOC ขั้นต่ำ (`26.0%`), อัตราสิ้นเปลืองไฟฟ้า (`5.2 km/kWh`), ขนาดถังน้ำมัน (`45.0 L`), และอัตราสิ้นเปลืองน้ำมัน (`13.5 km/L`)
  - **Warnings & Alert LED:** ตั้งจุดเตือนอุณหภูมิแบต HV (`43°C`), มอเตอร์ (`82°C`), รอบเครื่อง (`5000 RPM`), ความเร็วเกิน (`135 km/h` หรือ `0` เพื่อปิด) และเปิด/ปิดไฟ LED แดงแจ้งเตือนด้านหลังบอร์ด
- **แท็บ `Wi-Fi OTA` (อัปเดตเฟิร์มแวร์ไร้สาย):**
  - **GitHub Auto-Update:** ตั้งค่า Wi-Fi บ้าน/Hotspot 2.4 GHz + GitHub Read-Only Token (กรณี Repo เป็น Private) เพื่อเช็กและอัปเดตอัตโนมัติ
  - **Manual Wi-Fi Upload:** อัปโหลดไฟล์ **`obd2_cyd_ili9341_ota.bin`** จากมือถือโดยตรง

## ไฟล์เฟิร์มแวร์ (`firmware/`)

| ไฟล์ | ใช้สำหรับ |
|---|---|
| **`firmware/obd2_cyd_ili9341_merged.bin`** | **แฟลชครั้งแรกผ่านสาย USB-C (ESPFlash ที่ `0x0`)** สำหรับบอร์ดหลัก **HW-458 / ILI9341** |
| **`firmware/obd2_cyd_ili9341_ota.bin`** | **อัปเดตผ่าน Wi-Fi OTA** (GitHub Auto-Update หรืออัปโหลดผ่านเว็บ) |
| `firmware/obd2_cyd2usb_st7789_merged.bin` | แฟลชครั้งแรกผ่าน USB-C สำหรับล็อตจอ ST7789 |
| `firmware/obd2_cyd2usb_st7789_ota.bin` | อัปเดตผ่าน Wi-Fi OTA สำหรับล็อตจอ ST7789 |
| `firmware/version.json` | ไฟล์เช็กเวอร์ชันอัตโนมัติสำหรับ GitHub OTA |
