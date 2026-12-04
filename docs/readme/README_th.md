<p align="center"><a href="../../README.md">English</a> · <b>ไทย</b></p>

# humanoi-ar4-arm

แขนหุ่นยนต์ AR4 (โคลนของ Annin Robotics AR4 — Teensy 4.1 + Arduino Nano) สำหรับหุ่น Humanoi — ROS 2 Jazzy

Humanoi มีแขน AR4 สองแขนติดบนเสาเดียวกัน ปลายแขนแต่ละข้างเป็นมือ AmazingHand — repo นี้เก็บทุกอย่างของแขน:
โมเดลสองแขน + มือ, ros2_control ที่ขับสองบอร์ดพร้อมกัน, MoveIt, ตัวเล่นโปรแกรมท่าทาง และเฟิร์มแวร์ Teensy ที่เราแก้เอง
(calibrate ทีละข้อ · เก็บชื่อแขน ค่าชดเชยศูนย์ของข้อ และอัตราทดเกียร์ J1 ไว้บนบอร์ด ตัวเลขในโปรแกรมจึงเป็นมุมจริง)
**ภาพรวมทั้งโปรเจกต์:** [README ของ humanoi](https://github.com/Thenine2077/humanoi/blob/main/docs/readme/README_th.md)

ใช้คู่กับ repo **[humanoi](https://github.com/Thenine2077/humanoi)** (ฐาน/Pi/Docker/คู่มือ) — clone ทั้งสองไว้ข้างกัน และตั้งชื่อโฟลเดอร์ของ repo นี้ว่า `ar4`:

```
Desktop/
├── Humanoi/   ← repo humanoi   (scripts/sync_to_pi.sh ก๊อปแพ็กเกจจาก ../ar4 ไปที่ Pi)
└── ar4/       ← repo นี้
```

**คู่มือใช้งานแขน:** `Humanoi/docs/AR4_ARM_MANUAL.pdf` (คำสั่ง `arm`, MoveIt, รีโมท, calibrate, แก้ปัญหา)

## โครงสร้าง repo

```
ar4/
├── ar4_ws/src/
│   ├── ar_description/         ┐
│   ├── ar_hardware_interface/  ├ จากผู้ขาย = ar4_ros_driver (โอเพนซอร์ส, MIT) — อย่าแก้ไฟล์เหล่านี้
│   ├── ar_moveit_config/       ┘   ให้แก้ในแพ็กเกจของเราแทน
│   ├── ar_gz_bringup/          ของเรา: sim ใน Gazebo Harmonic + MoveIt สำหรับ Jazzy (ar_moveit_jazzy.launch.py)
│   ├── ar_mirror/              ของเรา: sim + แขนจริงทำงานคู่กัน (dual_real_sim) + joint_mirror
│   ├── ar_dual/                ของเรา: สองแขนบนเสา — โมเดลท่อนบน (เสา หัว กล้อง สองแขน AmazingHand) ใช้ร่วมกันทั้ง
│   │                               แขนจริง/MoveIt/Gazebo, ros2_control สองบอร์ด, MoveIt เช็กการชน,
│   │                               config/zero_trims.yaml (ค่าชดเชยศูนย์ของข้อ + ท่าหลัง calibrate),
│   │                               ar_ports.py (หาพอร์ต/ตั้งชื่อบอร์ด/ระบุแขน/jog), ar_calibrate.py, ar_zero.py, flash_teensy.sh
│   └── ar_program/             ของเรา: เล่นท่าที่สอนไว้ (arm_program) + สอน / ไปท่า / ลบท่า
│       └── config/programs.yaml    ท่าและโปรแกรมที่สอนไว้
├── firmware/
│   ├── AR4_ROS2_seq/           ของเรา (v4): AR4_ROS2 + calibrate ทีละข้อ, เก็บชื่อแขน/ทิศมอเตอร์/ค่าชดเชยศูนย์/
│   │                               อัตราทดเกียร์ J1 ใน EEPROM (ใช้อยู่ทั้งสองแขน)
│   ├── motor_jog/              ของเรา: ทดสอบ jog / ความเร็วของสเต็ปเปอร์ติดเกียร์ 1 ตัวบนไดรเวอร์ STEP/DIR (SERVO42C, DM542…)
│   │                               — ใช้กับ Arduino/Teensy/ESP32 ตัวไหนก็ได้ สั่งผ่าน Serial Monitor; ห้าม flash ลง Teensy ของแขน
│   ├── AR4_ROS2/               เฟิร์มแวร์ Teensy สำหรับ ROS ต้นฉบับของผู้ขาย (อย่าแก้)
│   ├── AR4_teensy41_v43_HMI/   เฟิร์มแวร์ Teensy สำหรับโปรแกรม HMI (AR4.py) — จากผู้ขาย
│   ├── AR4_nano_sketch/        เฟิร์มแวร์ Nano ต้นฉบับของผู้ขาย
│   └── AR4_nano_inputs/        ของเรา: Nano v2 — รีเลย์ active-LOW ดับตอนบูต + อินพุต D3–D7
├── tools/                      สะพาน serial↔TCP (Windows ↔ WSL), ทดสอบพอร์ต COM / บอร์ด HMI
├── run_ar4_sim.bat             ดับเบิลคลิกเพื่อเปิด sim Gazebo + MoveIt บน PC (WSL) (แขนเดียว)
└── run_dual_sim.bat            เปิดสองแขนจำลอง (mock) + MoveIt + ตัวเล่นโปรแกรมบน PC — สอนท่า/ลองโปรแกรมได้โดยไม่ต้องมี Pi
```

## การใช้งาน

| ที่ไหน | ทำอะไร | ดู |
|---|---|---|
| Raspberry Pi หรือโน้ตบุ๊ก Ubuntu (แขนจริง) | `arm start` / `arm player` / `arm run <โปรแกรม>` / `arm moveit` / `arm remote 1` | คู่มือ PDF ใน repo humanoi |
| PC (WSL) sim | ดับเบิลคลิก `run_ar4_sim.bat` หรือ `ros2 launch ar_gz_bringup ar_gz.launch.py` | ไฟล์ .bat |
| PC (WSL) sim สองแขน | ดับเบิลคลิก `run_dual_sim.bat` แล้วใน RViz: File > Open Config > `dual_moveit.rviz` | ไฟล์ .bat |
| PC (WSL) แขนจริง | `arm start` / `arm calibrate` / `arm moveit` / `arm teach` โดย `arm` = `Humanoi/scripts/arm_pc.sh` (ส่งพอร์ต COM เข้า WSL ให้เอง) | หัวไฟล์ `arm_pc.sh` |
| Windows ไม่ใช้ ROS | `python ar_dual/scripts/ar_ports.py --list` / `--jog` · `ar_calibrate.py COMx --arm left --step 2 6 5 4 3 1` · ท่าและโปรแกรม: `Humanoi/tools/pc_demo/pc_demo.py` | หัวไฟล์สคริปต์ |

Build บน PC (WSL Ubuntu-24.04):

```bash
cd /mnt/c/Users/User/Desktop/ar4/ar4_ws
colcon build --symlink-install && source install/setup.bash
```

## เฟิร์มแวร์

- Teensy ทั้งสองแขนใช้ **AR4_ROS2_seq v4** (`JV` ตอบ `JVseq4`): แขนซ้าย flash 16 พ.ย. 2026 (J1 10:1), แขนขวา 12 พ.ย. 2026
  (มอเตอร์ J1 ตัวใหม่ 139:1 — build ตัวนั้นยังไม่มีการค้นหา J6 ที่ไกลขึ้นข้างล่าง)
- คำสั่งที่เพิ่มจากของผู้ขาย: `JN` / `JN=left` ชื่อแขน · `JD` ทิศมอเตอร์ · `JZ` / `JZ=a,b,c,d,e,f` ค่าชดเชยศูนย์ของข้อ
  (องศา — มุมที่รายงาน = มุมที่นับได้ + ค่าชดเชย ค่าที่ใช้จริงอยู่ใน `ar_dual/config/zero_trims.yaml` เขียนลงบอร์ดด้วย
  `arm zero <แขน>` และ `arm start` เช็กว่าตรงกัน) · `JG` / `JG=139` อัตราทดเกียร์ J1 (v4, 1–500, ค่าเริ่มต้น 10 —
  เปลี่ยนแล้วต้อง calibrate J1 ใหม่; `ar_ports.py --gear <พอร์ต> [อัตราทด]`) · `JC<ข้อ>` calibrate เฉพาะข้อที่ระบุ
- การหาลิมิตสวิตช์: แต่ละข้อหมุนหาได้ไม่เกิน ช่วงข้อ × `CAL_TRAVEL_MULT` (J6 1.6 ≈ 500°, ข้ออื่น 1.15) ก่อนยอมแพ้
- Flash จาก PC ด้วย Teensyduino หรือจาก Pi/โน้ตบุ๊กโดยไม่ต้องย้ายสาย:
  `ar_dual/scripts/flash_teensy.sh <พอร์ต by-path> <hex>` (ทีละบอร์ด; รายละเอียดใน `Humanoi/docs/PI_DOCKER.md`)
- หลัง flash ให้เช็กชื่อบอร์ด ทิศมอเตอร์ และค่าชดเชยด้วย `ar_ports.py --list` และ `JZ`: วันที่ 16 พ.ย. 2026 ค่าเหล่านี้
  ยังอยู่ครบ (บอร์ดแขนซ้าย) แต่ถ้าอ่านได้ว่าว่าง ให้ตั้งใหม่ — `ar_ports.py --name <พอร์ต> left|right` แล้ว `arm zero <แขน>`
- Teensy สองตัวรายงานหมายเลข USB เดียวกัน — แยกแขนด้วยชื่อใน EEPROM: `arm identify` (หมุนข้อ 6 ทีละบอร์ด)
- ห้ามถอด/เสียบ USB ของแขนขณะไฟแขนเปิด — Pi 5 เคยเสียหลังถอดสาย Teensy ตอนไฟแขนเปิด (สงสัยไฟไหลย้อน/กราวด์กระชาก)
- Arduino IDE เปิดโฟลเดอร์ที่ชื่อมีตัวอักษรจีนไม่ได้ — ใช้โฟลเดอร์ `firmware/` นี้ (ชุดเดียวกับ `C:\ar4_fw`)

## ควรรู้

- ความเร็วตัวเล่นโปรแกรม 0.19 rad/s (เพดาน 0.22) — เร็วกว่านี้เฟิร์มแวร์ตามไม่ทัน ตัวคุมจะยกเลิกการเคลื่อนที่
  และสายพาน J1 เคยรูดตอนแขนเหยียดออกไปไกล
- calibrate ใช้เวลาราว 2 นาทีและ log เงียบ — อย่ากด Ctrl+C จนกว่าแขนจะกลับถึงท่าพัก
- เฟิร์มแวร์รายงานตำแหน่งคูณ 1.024 แต่สั่งมอเตอร์ไม่ได้คูณ คำสั่ง `MT` ครั้งเดียวจึงทำให้มุมที่รายงานเลยเป้าไป 2.4%
  ของระยะ — ต้องส่งเป้าซ้ำจนนิ่ง (ROS, `ar_calibrate.py` และ `ar_ports.py` ทำแบบนี้อยู่แล้ว)
- ไฟล์ดาวน์โหลดของผู้ขาย (`sendgb-*`) ไม่อยู่ใน repo (ใหญ่ ~8 GB และไม่ใช่โค้ดของเรา)
