#!/usr/bin/env python3
"""หาว่า Teensy ของแขนไหนเสียบอยู่พอร์ตไหน โดยถามชื่อแขนจากบอร์ด — ย้ายสาย USB ไปพอร์ตไหนก็หาเจอ

  ar_ports.py                      # พิมพ์ left=/dev/serial/by-path/... right=... (arm.sh ใช้บรรทัดนี้)
  ar_ports.py --list               # ดูทุกบอร์ด: พอร์ต, เฟิร์มแวร์, ชื่อ, ข้อที่ตั้งกลับทิศ
  ar_ports.py --name <พอร์ต> left  # ตั้งชื่อแขนให้บอร์ดที่พอร์ตนั้น (ทำครั้งเดียว เก็บใน EEPROM ของบอร์ด)
  ar_ports.py --dir <พอร์ต> 000010 # ตั้งข้อที่มอเตอร์หมุนกลับด้าน J1..J6 (1 = กลับ) — แขนที่ประกอบข้อนั้นกลับด้าน
  ar_ports.py --gear <พอร์ต> [อัตราทด]  # อัตราทดกล่องเกียร์ของมอเตอร์ J1 (ไม่ใส่ = ดูค่า) — เปลี่ยนมอเตอร์ J1 ที่เกียร์ไม่ใช่ 10:1
                                   # (เฟิร์มแวร์ v4 เก็บใน EEPROM · ตั้งแล้วต้อง calibrate J1 ใหม่)
  ar_ports.py --identify           # ไล่ทีละบอร์ด: ข้อ 6 หมุนไป-กลับ 10° ให้ดูว่าแขนไหนขยับ แล้วตอบ l/r ตั้งชื่อให้เลย
  ar_ports.py --wiggle <พอร์ต|left|right>  # หมุนข้อ 6 ไป-กลับ ของบอร์ดเดียว (เช็กว่าชื่อนั้นคือแขนไหนจริง)
  ar_ports.py --jog <พอร์ต|left|right> <ข้อ 1-6> <องศา> [รอบ]  # หมุนข้อนั้นไปทางสวิตช์ -> กลับ -> อีกทาง -> กลับ
                                   # เช็กทิศมอเตอร์ก่อน calibrate + ทดสอบมอเตอร์/สายพาน (arm jog · บน PC ใช้ COMx ได้)

ทำไมต้องถามบอร์ด: Teensy สองแขนรายงานหมายเลข USB เดียวกัน (13173040) /dev/serial/by-id จึงแยกไม่ได้
และ /dev/serial/by-path ผูกกับพอร์ต — ย้ายสายแล้วหาไม่เจอ · เฟิร์มแวร์ AR4_ROS2_seq v2 ตอบชื่อแขน (JN) ได้
บอร์ดที่กำลัง calibrate หรือถูกระบบแขนเปิดใช้อยู่จะไม่ตอบ — ให้ปิดระบบแขนก่อน (arm off)

--identify / --wiggle แทนการถอดสายดูว่าบอร์ดไหนหาย (ห้ามถอด/เสียบ USB แขนขณะไฟแขนเปิด — Pi 5 เคยเสีย):
ส่ง MT แบบเดียวกับที่ ROS ส่ง แต่เปลี่ยนแค่ข้อ 6 จากตำแหน่งปัจจุบัน แล้วกลับที่เดิม — ความเร็ว/ความเร่ง
เป็นค่าในเฟิร์มแวร์ (ROS ไม่เคยส่ง SS) · ไม่ต้อง calibrate ก่อน เพราะ MT ขยับตามผลต่างจากตำแหน่งที่บอร์ดนับอยู่
"""
import glob
import math
import os
import re
import sys
import time

import serial

AXES = "ABCDEF"      # ชื่อข้อในข้อความ JP / MT ของเฟิร์มแวร์ (J1..J6)
WIGGLE_JOINT = 5     # ข้อ 6 (ข้อมือหมุน) — หมุนนิดเดียวไม่พาแขนหรือมือไปชนอะไร
WIGGLE_DEG = 10.0
SEQ_FW = ("seq2", "seq3", "seq4")  # เฟิร์มแวร์ที่เก็บชื่อแขน/ทิศมอเตอร์ได้ (v3 = v2 + ค่าชดเชยศูนย์ JZ, v4 = v3 + อัตราทดเกียร์ J1 JG)
J1_PULSES_PER_REV, J1_BELT = 400, 4.0  # ต้องตรงกับเฟิร์มแวร์: step/องศาของ J1 = 400 × เกียร์ × 4 / 360
JOG_MAX_DEG = 90.0
# ทางที่แต่ละข้อวิ่งหาสวิตช์ตอน calibrate (เครื่องหมายของมุมปลาย CAL_END ใน ar_calibrate.py: J1 -170 J2 -42 J3 +52 ...)
CAL_SIGN = [-1, -1, 1, -1, -1, 1]
EXCL = {"exclusive": True} if os.name == "posix" else {}   # Windows เปิดพอร์ตแบบผูกขาดอยู่แล้ว
ARM_ALIASES = {"l": "left", "left": "left", "1": "left", "ซ้าย": "left",
               "r": "right", "right": "right", "2": "right", "ขวา": "right"}


def by_path(dev):
    """ชื่อ /dev/serial/by-path ของ /dev/ttyACMx (คงที่ระหว่างรอบนี้ — ใช้ส่งให้ ros2_control)"""
    for link in sorted(glob.glob("/dev/serial/by-path/*")):
        if "usbv2" not in link and os.path.realpath(link) == os.path.realpath(dev):
            return link
    return dev


def ask(ser, cmd, prefix, wait=1.0):
    ser.reset_input_buffer()
    ser.write(cmd.encode() + b"\n")
    t_end = time.monotonic() + wait
    while time.monotonic() < t_end:
        line = ser.readline().decode(errors="replace").strip()
        if line.startswith(prefix):
            return line[len(prefix):]
    return None


def probe(dev):
    """{port, fw, name, dir, error} ของบอร์ดหนึ่งตัว — อ่านอย่างเดียว ไม่ขยับแขน"""
    info = {"port": by_path(dev), "fw": None, "name": None, "dir": None, "error": None}
    try:
        with serial.Serial(dev, 115200, timeout=0.3) as ser:
            time.sleep(0.2)
            if ask(ser, "JP", "JP") is None:
                info["error"] = "ไม่ตอบ (กำลัง calibrate / ระบบแขนใช้อยู่ / ไม่ใช่เฟิร์มแวร์ ROS)"
                return info
            info["fw"] = ask(ser, "JV", "JV") or "original"
            if info["fw"] in SEQ_FW:
                info["name"] = ask(ser, "JN", "JN")
                info["dir"] = ask(ser, "JD", "JD")
    except (serial.SerialException, OSError) as exc:
        info["error"] = f"เปิดพอร์ตไม่ได้ ({exc.__class__.__name__} — ระบบแขนเปิดใช้อยู่?)"
    return info


def teensy_ports():
    """พอร์ต Teensy ทุกตัว (VID 16c0) — ไม่แตะ CH340 ของ Nano/Mega"""
    if os.name == "nt":  # Windows (PC): พอร์ตเป็น COMx — ถามรายการจาก pyserial แทน /dev + /sys
        from serial.tools import list_ports
        return sorted((p.device for p in list_ports.comports() if p.vid == 0x16C0),
                      key=lambda d: int(re.sub(r"\D", "", d) or 0))
    out = []
    for dev in sorted(glob.glob("/dev/ttyACM*")):
        vid = ""
        sysdev = os.path.realpath(f"/sys/class/tty/{os.path.basename(dev)}/device/..")
        try:
            vid = open(os.path.join(sysdev, "idVendor")).read().strip()
        except OSError:
            pass
        if vid == "16c0":
            out.append(dev)
    return out


def read_joints(ser):
    """มุม J1..J6 (องศา) จาก JP — None ถ้าบอร์ดไม่ตอบ"""
    reply = ask(ser, "JP", "JP")
    vals = dict(re.findall(r"([A-F])(-?[0-9.]+)", reply or ""))
    return [float(vals[a]) for a in AXES] if len(vals) == len(AXES) else None


def move_to(ser, target, joint, timeout=8.0):
    """ส่ง MT (รูปแบบเดียวกับไดรเวอร์ ROS) แล้วรอจนข้อ joint ถึงเป้า — คืน True ถ้าถึงในเวลา"""
    mt = "MT" + "".join(f"{a}{v:.6f}" for a, v in zip(AXES, target))
    ask(ser, mt, "JP")
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        time.sleep(0.1)
        # ส่ง MT ซ้ำแบบที่ ROS ทำ — MT ครั้งเดียวทำให้มุมที่บอร์ดรายงานเลยเป้า 2.4% ของระยะ (รายงาน ×1.024 แต่สั่งมอเตอร์ไม่คูณ)
        # หมุนเกิน ~12° จะเลยเกณฑ์ 0.3° แล้วค้างจนหมดเวลา · คำตอบของ MT คือ JP ตำแหน่งก่อนรับคำสั่ง
        reply = ask(ser, mt, "JP")
        vals = dict(re.findall(r"([A-F])(-?[0-9.]+)", reply or ""))
        now = [float(vals[a]) for a in AXES] if len(vals) == len(AXES) else None
        if now and abs(now[joint] - target[joint]) < 0.3:
            return True
    return False


def wiggle(port, times=2):
    """หมุนข้อ 6 ไป WIGGLE_DEG แล้วกลับที่เดิม times รอบ (หมุนเข้าหา 0° เสมอ ไม่ไปทางสุดระยะ)"""
    with serial.Serial(port, 115200, timeout=0.3, **EXCL) as ser:
        time.sleep(0.2)
        start = read_joints(ser)
        if start is None:
            raise RuntimeError("บอร์ดไม่ตอบ JP (กำลัง calibrate / ระบบแขนใช้อยู่?)")
        out = list(start)
        out[WIGGLE_JOINT] += -WIGGLE_DEG if start[WIGGLE_JOINT] > 0 else WIGGLE_DEG
        try:
            for _ in range(times):
                if not (move_to(ser, out, WIGGLE_JOINT) and move_to(ser, start, WIGGLE_JOINT)):
                    move_to(ser, start, WIGGLE_JOINT)
                    return False
        except KeyboardInterrupt:
            move_to(ser, start, WIGGLE_JOINT)   # Ctrl+C กลางทาง — พาข้อ 6 กลับที่เดิมก่อนออก
            raise
    return True


def jog(port, joint, deg, cycles=1):
    """หมุนข้อ joint (1-6) ไปทางสวิตช์ deg -> กลับ -> อีกทาง deg -> กลับ ทีละรอบ แล้วจบที่ตำแหน่งเดิม

    สั่งด้วย MT แบบเดียวกับไดรเวอร์ ROS · ตั้งเพดานความเร็วจาก config/joint_speed.yaml ก่อน (J1 11.25°/s)
    ไม่ต้อง calibrate ก่อน — ใช้เช็กทิศมอเตอร์หลังเปลี่ยนมอเตอร์/ไดรเวอร์: ขาแรกต้องหมุนเข้าหาสวิตช์
    (JD กลับทิศทั้งตอน calibrate และตอน MT พร้อมกัน — ขาแรกไปทางไหน calibrate ก็วิ่งไปทางนั้น)
    "ถึง" = Teensy ส่งสเต็ปครบแล้ว — มอเตอร์ลื่นสเต็ปหรือไม่ต้องดู/ฟังที่แขนและจอไดรเวอร์เอง
    """
    from ar_zero import set_speed  # ar_zero.py อยู่โฟลเดอร์เดียวกัน
    j = joint - 1
    toward = CAL_SIGN[j]
    timeout = 4.0 + 3.0 * math.sqrt(abs(deg) / 10.0)
    with serial.Serial(port, 115200, timeout=0.3, **EXCL) as ser:
        time.sleep(0.2)
        start = read_joints(ser)
        if start is None:
            raise RuntimeError("บอร์ดไม่ตอบ JP (กำลัง calibrate / ระบบแขนใช้อยู่ / ไม่ใช่เฟิร์มแวร์ ROS?)")
        seq = ask(ser, "JV", "JV") in SEQ_FW
        name = ask(ser, "JN", "JN") if seq else None
        mask = ask(ser, "JD", "JD") if seq else None
        set_speed(ser, f" {name}" if name else "")
        print(f"{port} (แขน {name or 'ไม่มีชื่อ'}): J{joint} อยู่ที่ {start[j]:+.1f}° — หมุน ±{deg:.0f}° {cycles} รอบ")
        print(f"  ขาแรก ({toward * deg:+.0f}°) = ทางที่ calibrate วิ่งหาสวิตช์ข้อ {joint} — ข้อต้องหมุนเข้าหาสวิตช์")
        if mask and len(mask) == 6:
            flip = mask[:j] + ("0" if mask[j] == "1" else "1") + mask[j + 1:]
            print(f"  ถ้าหมุนหนีสวิตช์ = มอเตอร์กลับทิศ → ห้าม calibrate · แก้: arm dir {name or '<แขน>'} {flip}"
                  f"  (ตอนนี้ {mask}) แล้ว jog ซ้ำ")
        try:
            for c in range(1, cycles + 1):
                for off in (toward * deg, 0.0, -toward * deg, 0.0):
                    target = list(start)
                    target[j] += off
                    t0 = time.monotonic()
                    ok = move_to(ser, target, j, timeout)
                    side = " (ทางสวิตช์)" if off * toward > 0 else ""
                    print(f"  รอบ {c}: J{joint} -> {off:+.0f}°{side} "
                          + (f"ถึง ({time.monotonic() - t0:.1f} s)" if ok else "ไม่ถึงในเวลา"), flush=True)
                    if not ok:
                        move_to(ser, start, j, timeout)
                        return False
        except KeyboardInterrupt:
            print("  หยุด — พาข้อกลับที่เดิม")
            move_to(ser, start, j, timeout)
            raise
    return True


def identify():
    """ไล่ทีละบอร์ด: หมุนข้อ 6 ให้ดู แล้วถามว่าแขนไหน -> ตั้งชื่อ (JN) เก็บในบอร์ด"""
    infos = [probe(dev) for dev in teensy_ports()]
    if not infos:
        sys.exit("ไม่เจอ Teensy เลย — เปิดไฟแขนก่อน (สาย USB ไม่ต้องถอด/ย้าย)")
    print(f"เจอบอร์ด {len(infos)} ตัว — จะหมุนข้อ 6 (ข้อมือ) ไป-กลับ {WIGGLE_DEG:.0f}° ทีละบอร์ด ให้ดูว่าแขนไหนขยับ")
    print("ดูให้รอบมือ/ข้อมือทั้งสองแขนว่าง และเปิดไฟแขนไว้ (ไม่ต้อง calibrate ก่อน)")
    input("พร้อมแล้วกด Enter (ยกเลิก Ctrl+C) ")
    for n, info in enumerate(infos, 1):
        head = f"[{n}/{len(infos)}] {info['port']}"
        if info["error"]:
            print(f"{head}: ข้าม — {info['error']}")
            continue
        if info["fw"] not in SEQ_FW:
            print(f"{head}: ข้าม — เฟิร์มแวร์ {info['fw']} เก็บชื่อแขนไม่ได้ (แฟลช AR4_ROS2_seq v2 ก่อน)")
            continue
        print(f"{head}  ชื่อตอนนี้: {info['name'] or '(ยังไม่ตั้ง)'} — ดูข้อ 6 ...")
        while True:
            try:
                if not wiggle(info["port"]):
                    print("  ! ข้อ 6 ไม่ถึงเป้าในเวลา — สั่งให้กลับที่เดิมแล้ว")
            except (RuntimeError, serial.SerialException, OSError) as exc:
                print(f"  ! ข้ามบอร์ดนี้ — {exc}")
                break
            ans = input("  แขนไหนขยับ?  l = ซ้าย · r = ขวา · a = ขยับอีกที (ไม่เห็นขยับ = ไฟแขนปิดอยู่?) · s = ข้าม : ")
            ans = ans.strip().lower()
            if ans in ARM_ALIASES:
                set_value(info["port"], "JN", ARM_ALIASES[ans])
                break
            if ans in ("s", "skip"):
                break
    print()
    print_ports([probe(dev) for dev in teensy_ports()])


def print_ports(infos):
    """บรรทัด left=... right=... (arm.sh อ่าน) + เตือนบอร์ดที่ยังใช้ไม่ได้ทาง stderr"""
    found = {}
    for i in infos:
        if i["name"]:
            if i["name"] in found:
                sys.exit(f"มีบอร์ดชื่อ '{i['name']}' สองตัว ({found[i['name']]}, {i['port']}) — ตั้งชื่อใหม่ (arm identify หรือ --name)")
            found[i["name"]] = i["port"]
    print(" ".join(f"{k}={v}" for k, v in sorted(found.items())))
    problems = [i for i in infos if not i["name"]]
    for i in problems:
        print(f"! {i['port']}: " + (i["error"] or "ยังไม่ได้ตั้งชื่อแขน (arm identify หรือ ar_ports.py --identify)"),
              file=sys.stderr)


def set_value(port, cmd, value):
    with serial.Serial(port, 115200, timeout=0.3) as ser:
        time.sleep(0.2)
        if ask(ser, "JV", "JV") not in SEQ_FW:
            sys.exit("บอร์ดนี้ไม่ใช่เฟิร์มแวร์ AR4_ROS2_seq v2 — แฟลชก่อน")
        reply = ask(ser, f"{cmd}={value}", cmd)
        print(f"{port}: {cmd} = {reply}")


def gear(port, value):
    """ดู/ตั้งอัตราทดกล่องเกียร์ของมอเตอร์ J1 (JG) — เฟิร์มแวร์คำนวณ step/องศาของ J1 จากค่านี้"""
    if value is not None:
        try:
            ratio = float(value)
        except ValueError:
            sys.exit("ใส่อัตราทดเป็นตัวเลข เช่น --gear COM9 139 (ดูจากป้ายมอเตอร์ ถ้ามีทศนิยมให้ใส่ด้วย เช่น 139.14)")
        if not 1 <= ratio <= 500:
            sys.exit("อัตราทด 1-500")
        steps = J1_PULSES_PER_REV * ratio * J1_BELT / 360
        print(f"J1: {J1_PULSES_PER_REV} พัลส์/รอบ × เกียร์ {ratio:g} × สายพาน {J1_BELT:g} / 360 = {steps:.4f} step/องศา "
              f"(10:1 เดิม = {J1_PULSES_PER_REV * 10 * J1_BELT / 360:.4f})")
    with serial.Serial(port, 115200, timeout=0.3) as ser:
        time.sleep(0.2)
        fw = ask(ser, "JV", "JV")
        if fw != "seq4":
            sys.exit(f"บอร์ดนี้เป็นเฟิร์มแวร์ {fw or 'ที่ไม่ตอบ JV'} — ต้องแฟลช AR4_ROS2_seq v4 ก่อนจึงตั้งอัตราทด J1 ได้")
        reply = ask(ser, "JG" if value is None else f"JG={value}", "JG", wait=2.0)
    if not reply:
        sys.exit(f"{port}: บอร์ดไม่ตอบ JG")
    ratio_s, steps_s = reply.split(",")
    print(f"{port}: เกียร์ J1 {float(ratio_s):g}:1 = {float(steps_s):.4f} step/องศา")
    if value is not None:
        print("ต่อไป: calibrate J1 ใหม่ แล้วเช็กว่าหมุนได้องศาจริง (เช่น arm jog right 1 แล้ววัดมุมจริงเทียบ)")


def main():
    args = sys.argv[1:]
    if args[:1] == ["--name"] and len(args) == 3:
        return set_value(args[1], "JN", args[2])
    if args[:1] == ["--dir"] and len(args) == 3:
        if len(args[2]) != 6 or set(args[2]) - {"0", "1"}:
            sys.exit("ใส่ 6 หลัก 0/1 ของ J1..J6 เช่น 000010 = J5 กลับทิศ")
        return set_value(args[1], "JD", args[2])
    if args[:1] == ["--gear"] and len(args) in (2, 3):
        return gear(args[1], args[2] if len(args) == 3 else None)
    if args == ["--identify"]:
        return identify()
    if args[:1] == ["--wiggle"] and len(args) == 2:
        port = args[1]
        is_com = os.name == "nt" and re.fullmatch(r"(?i)COM\d+", port)  # Windows: COMx ไม่ใช่ไฟล์
        if not is_com and not os.path.exists(port):
            name = ARM_ALIASES.get(port.lower(), port)
            port = next((i["port"] for i in map(probe, teensy_ports()) if i["name"] == name), None)
            if port is None:
                sys.exit(f"ไม่เจอบอร์ดชื่อ '{name}' — ดู: ar_ports.py --list")
        print(f"{port}: หมุนข้อ 6 ไป-กลับ {WIGGLE_DEG:.0f}° ...")
        try:
            if not wiggle(port):
                sys.exit("ข้อ 6 ไม่ถึงเป้าในเวลา — สั่งให้กลับที่เดิมแล้ว")
        except (RuntimeError, serial.SerialException, OSError) as exc:
            sys.exit(f"{port}: {exc}")
        print("เสร็จ — ไม่เห็นข้อ 6 ขยับ = ไฟแขนปิดอยู่ หรือเป็นบอร์ดของอีกแขน")
        return
    if args[:1] == ["--jog"] and len(args) in (4, 5):
        port = args[1]
        if not (os.path.exists(port) or port.upper().startswith("COM")):
            name = ARM_ALIASES.get(port.lower(), port)
            port = next((i["port"] for i in map(probe, teensy_ports()) if i["name"] == name), None)
            if port is None:
                sys.exit(f"ไม่เจอบอร์ดชื่อ '{name}' — ดู: ar_ports.py --list")
        try:
            joint, deg = int(args[2]), float(args[3])
            cycles = int(args[4]) if len(args) == 5 else 1
        except ValueError:
            sys.exit("ใช้: --jog <พอร์ต|left|right> <ข้อ 1-6> <องศา> [รอบ]   เช่น --jog COM9 4 30 2")
        if not 1 <= joint <= 6 or not 0 < deg <= JOG_MAX_DEG or not 1 <= cycles <= 20:
            sys.exit(f"ข้อ 1-6 · องศา 1-{JOG_MAX_DEG:.0f} · รอบ 1-20")
        input(f"ข้อ {joint} จะหมุน ±{deg:.0f}° — ดูรอบแขน/มือให้ว่าง มือพร้อมปิดไฟแขน แล้วกด Enter (ยกเลิก Ctrl+C) ")
        try:
            ok = jog(port, joint, deg, cycles)
        except (RuntimeError, serial.SerialException, OSError) as exc:
            sys.exit(f"{port}: {exc}")
        print("เสร็จ — กลับที่เดิมแล้ว" if ok else "ข้อนั้นไม่ถึงเป้าในเวลา — สั่งให้กลับที่เดิมแล้ว ดูจอไดรเวอร์ว่าขึ้น error ไหม")
        return
    infos = [probe(dev) for dev in teensy_ports()]
    if args[:1] == ["--list"]:
        if not infos:
            print("ไม่เจอ Teensy เลย — เสียบ USB และเปิดไฟแขน")
        for i in infos:
            print(f"{i['port']}: " + (i["error"] or
                  f"เฟิร์มแวร์ {i['fw']} · ชื่อ {i['name'] or '(ยังไม่ตั้ง)'} · ข้อกลับทิศ {i['dir'] or '-'}"))
        return
    print_ports(infos)


if __name__ == "__main__":
    main()
