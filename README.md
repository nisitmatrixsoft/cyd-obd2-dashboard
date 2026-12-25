# Mitsubishi Outlander PHEV (Thailand GG3W) — CYD OBD-II 5-Page Dashboard (v4.1.0 Wi-Fi OTA)

เกจวัดข้อมูลรถยนต์ผ่าน **ELM327 Bluetooth** ปรับแต่งเต็มระบบสำหรับ **Mitsubishi Outlander PHEV รุ่นจำหน่ายในประเทศไทย (GG3W 2.4L 4B12 / แบตเตอรี่ 13.8 kWh 46.0 Ah / ถังน้ำมัน 45L)** บนบอร์ดจอสัมผัส **ESP32-2432S028 (CYD / HW-458)** พร้อมระบบ **อัปเดตเฟิร์มแวร์ผ่าน Wi-Fi (GitHub Auto-OTA + Mobile Web Upload)**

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

## ไฟล์เฟิร์มแวร์ (`firmware/`)

| ไฟล์ | ใช้สำหรับ |
|---|---|
| **`firmware/obd2_cyd_ili9341_merged.bin`** | **แฟลชครั้งแรกผ่านสาย USB-C (ESPFlash ที่ `0x0`)** เพื่อแบ่ง Dual-Slot OTA Partition สำหรับบอร์ดหลัก **HW-458 / ILI9341** |
| **`firmware/obd2_cyd_ili9341_ota.bin`** | **อัปเดตผ่าน Wi-Fi OTA** (ดึงอัตโนมัติจาก GitHub หรืออัปโหลดผ่านหน้าเว็บมือถือ) |
| `firmware/obd2_cyd2usb_st7789_merged.bin` | แฟลชครั้งแรกผ่านสาย USB-C สำหรับล็อตจอ ST7789 |
| `firmware/obd2_cyd2usb_st7789_ota.bin` | อัปเดตผ่าน Wi-Fi OTA สำหรับล็อตจอ ST7789 |
| `firmware/version.json` | ไฟล์เช็กเวอร์ชันอัตโนมัติสำหรับ GitHub OTA |

## วิธีใช้งาน Wi-Fi OTA (ไม่ต้องต่อสาย USB-C อีกต่อไป)

1. **แฟลชผ่าน USB-C ครั้งสุดท้าย (1 ครั้งเท่านั้น):** แฟลช `firmware/obd2_cyd_ili9341_merged.bin` ที่ `0x0` ผ่านแอป **ESPFlash** บน Android เพื่อสร้างพาร์ติชัน OTA 2 ช่อง (`partitions_ota.csv`)
2. **เข้าโหมดอัปเดต:** แตะปุ่ม **`CFG`** มุมบนขวา → กด **`WIFI UPDATE / OTA`** (หรือกดปุ่ม `BOOT` ค้างตอนเสียบไฟ) บอร์ดจะรีบูตเข้าโหมด OTA (ปิด Bluetooth ชั่วคราวเพื่อให้ Wi-Fi + HTTPS มี RAM เต็ม 100%)
3. **ตั้งค่าผ่านมือถือ:**
   - เชื่อมต่อ Wi-Fi ชื่อ **`OUTLANDER-OTA`** รหัสผ่าน **`12345678`**
   - เปิดเบราว์เซอร์ไปที่ **`http://192.168.4.1`**
   - **วิธี A (GitHub Auto-Update):** กรอกชื่อ Wi-Fi บ้าน / Hotspot มือถือ (2.4 GHz) + รหัสผ่าน และใส่ **GitHub Read-Only Token** (กรณี Repo เป็น Private) แล้วกด **Save & Check GitHub Update** — ครั้งถัดไปแค่กด `CFG → WIFI UPDATE` บอร์ดจะต่อ Wi-Fi และเช็กอัปเดตเองอัตโนมัติ!
   - **วิธี B (อัปโหลดไฟล์จากมือถือผ่าน Wi-Fi):** โหลดไฟล์ `obd2_cyd_ili9341_ota.bin` ลงมือถือแล้วเลือกอัปโหลดในหัวข้อ **2. Manual Wi-Fi Upload (.bin)** (ห้ามเลือกไฟล์ `*_merged.bin` ระบบมีตัวเช็ก Magic Byte ป้องกันให้)
