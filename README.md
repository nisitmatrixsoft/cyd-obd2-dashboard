# CYD OBD-II Car Dashboard (ESP32-2432S028 / ELM327 Bluetooth)

เกจวัดข้อมูลรถยนต์ผ่าน **ELM327 Bluetooth** สำหรับบอร์ดจอสัมผัส **ESP32-2432S028 (CYD / HW-458 2-USB)** ขนาด 2.8 นิ้ว (320×240)

## ค่าที่แสดงผล (6 ค่าหลัก + แถบไฟ Shift Bar)
1. **SPEED** (`km/h`) — PID `01 0D`
2. **RPM** (`r/min`) + แถบไฟ Shift Bar 32 ช่อง — PID `01 0C`
3. **COOLANT** อุณหภูมิน้ำหล่อเย็น (`°C`) — PID `01 05`
4. **BATTERY** แรงดันแบตเตอรี่ (`V`) — `ATRV` (สำรอง PID `01 42`)
5. **INTAKE** อุณหภูมิไอดี (`°C`) — PID `01 0F`
6. **ENG LOAD** โหลดเครื่องยนต์ (`%`) — PID `01 04`

## ไฟล์เฟิร์มแวร์พร้อมแฟลช (Android / ESPFlash)
อยู่ในโฟลเดอร์ [`firmware/`](firmware/):
- **`firmware/obd2_cyd2usb_st7789_merged.bin`** — ไฟล์หลักสำหรับบอร์ด **2 พอร์ต USB (USB-C + Micro-USB / HW-458 / ST7789)**
- **`firmware/obd2_cyd_ili9341_merged.bin`** — ไฟล์สำรองสำหรับบอร์ดจอ **ILI9341**

### วิธีแฟลชจากมือถือ Android ด้วยแอป ESPFlash
1. ดาวน์โหลดไฟล์ `obd2_cyd2usb_st7789_merged.bin` ลงมือถือ
2. เสียบสาย USB-C OTG ระหว่างมือถือ Android กับบอร์ด ESP32
3. เปิดแอป **ESPFlash** → เลือกไฟล์ `.bin` ที่โหลดมา
4. ตั้งค่า **Flash Address = `0x0`** (ไฟล์เป็นแบบ Merged รวม bootloader + partition แล้ว)
5. กด **Flash** และรอจนเสร็จ 100%

## การใช้งานหน้าจอ
- เปิดครั้งแรกจะเริ่มใน **DEMO Mode** เพื่อทดสอบหน้าจอได้ทันทีบนโต๊ะ
- แตะปุ่ม **`DEMO/LIVE`** มุมขวาบน (หรือกดปุ่ม **`BOOT`** ด้านหลังบอร์ด) เพื่อสลับไปเชื่อมต่อ **ELM327 Bluetooth** จริง
- แตะปุ่ม **`CFG`** มุมขวาบน เพื่อ:
  - หมุนจอ 180° (`ROTATE 180 DEG`)
  - กลับสีจอ (`INVERT COLORS`) — หรือกดปุ่ม **`BOOT`** ค้าง 1.5 วินาที
  - สแกนเชื่อมต่อ ELM327 ใหม่ (`RESCAN / RECONNECT`)
