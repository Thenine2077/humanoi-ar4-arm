#!/usr/bin/env python3
"""Joint speed test — raise one joint's speed cap step by step, moving it back and forth at each speed — arm speed-test

  ar_speedtest.py <port> <joint 1-6> [deg] [speeds] [accel=A]
      deg     how far to move each way (default 10°)
      speeds  joint speeds to try, comma-separated °/s (default 5,10,15,20,25,30)
      accel=A that joint's acceleration °/s² during the test (default: config/joint_speed.yaml)

Why: the right arm's J1 has a 139:1 gearbox (board JG 139). The same joint speed needs ~14x the motor speed of the
left arm's 10:1 J1 — 11.25°/s is ~1040 rpm at the motor. This finds the fastest speed the motor and driver really follow.

Each speed: that joint's speed cap is set on the board (SS — the other joints keep config/joint_speed.yaml), the joint
moves +deg -> back -> -deg -> back, each move is timed against its planned time, and pulses/s (+ motor rpm for J1) are
printed. The board counts its own steps: a motor that skips or stalls still "arrives" — watch the joint and the driver
screen (SERVO42C: error count, buzzing) and answer after each speed whether it followed smoothly.
First a short slow direction check: you confirm the joint really turned back (a driver that doesn't get DIR turns the
same way every move). Ctrl+C / error: the board is stopped where it is at once, the normal speed caps are set again, and the
joint only goes back to the start if you say so. Nothing is saved — to keep a speed, change config/joint_speed.yaml (it applies to both arms).
"""
import math
import os
import re
import sys
import time

import serial
import yaml

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from ar_ports import AXES, CAL_SIGN, EXCL, ask, by_path, move_to, read_joints  # noqa: E402
from ar_zero import config_file  # noqa: E402

J1_PULSES_PER_REV = 400.0   # firmware: the J1 SERVO42C runs MStep 2 = 400 pulses per motor turn
DEFAULT_SPEEDS = [5.0, 10.0, 15.0, 20.0, 25.0, 30.0]
MAX_SPEED = 90.0            # °/s — refuse anything above (typo guard)
MAX_DEG = 45.0
MOTOR_RPM_WARN = 1500.0     # a NEMA17 has little torque left above this
PULSES_WARN = 20000.0       # pulses/s — the board's step timing gets unreliable around here


def yaml_caps():
    with open(config_file("joint_speed.yaml"), encoding="utf-8") as f:
        cfg = yaml.safe_load(f) or {}
    speed = [float(v) for v in cfg.get("speed", [])]
    accel = [float(v) for v in cfg.get("accel", [])]
    if len(speed) != 6 or len(accel) != 6:
        sys.exit("config/joint_speed.yaml: speed / accel need 6 values (J1..J6)")
    return speed, accel


def ss_command(speed, accel):
    """SS command as the firmware reads it: J1 speed A accel B, J2 C/D ... J6 K/L (plain decimals)"""
    return "SS" + "".join(f"{'ABCDEFGHIJKL'[2 * i]}{s:.3f}{'ABCDEFGHIJKL'[2 * i + 1]}{a:.3f}"
                          for i, (s, a) in enumerate(zip(speed, accel)))


def planned_time(dist, v, a):
    """Seconds for a trapezoid move of dist degrees at top speed v and acceleration a (triangle when too short)"""
    dist = abs(dist)
    if dist <= v * v / a:
        return 2.0 * math.sqrt(dist / a)
    return dist / v + v / a


def mt(target):
    return "MT" + "".join(f"{a}{v:.6f}" for a, v in zip(AXES, target))


def halt(ser):
    """Stop the board where it is now: target = its current count (it keeps stepping toward the last target otherwise)"""
    for _ in range(3):
        now = read_joints(ser)
        if now is not None:
            ask(ser, mt(now), "JP")
            return now
    return None


def j1_gear(ser):
    """(gearbox ratio, steps/deg) from the board's JG reply — None on old firmware"""
    m = re.match(r"\s*([0-9.]+)\s*,\s*([0-9.]+)", ask(ser, "JG", "JG", wait=2.0) or "")
    return (float(m.group(1)), float(m.group(2))) if m else None


def parse_args(argv):
    if len(argv) < 2 or not re.fullmatch(r"[1-6]", argv[1]):
        sys.exit("Usage: ar_speedtest.py <port> <joint 1-6> [deg] [speeds e.g. 5,10,15] [accel=20]")
    port, joint = argv[0], int(argv[1])
    deg, speeds, accel = 10.0, list(DEFAULT_SPEEDS), None
    for a in argv[2:]:
        try:
            if a.startswith("accel="):
                accel = float(a[6:])
            elif "," in a:
                speeds = [float(x) for x in a.split(",") if x.strip()]
            else:
                deg = float(a)
        except ValueError:
            sys.exit(f"✗ '{a}' — deg is a number, speeds a comma list (5,10,15), accel=20")
    if not 0 < deg <= MAX_DEG:
        sys.exit(f"✗ deg {deg:g} — 1..{MAX_DEG:g}°")
    if not speeds or min(speeds) <= 0 or max(speeds) > MAX_SPEED:
        sys.exit(f"✗ speeds must be 0..{MAX_SPEED:g}°/s")
    if accel is not None and not 0 < accel <= 200:
        sys.exit("✗ accel=1..200 °/s²")
    return port, joint, deg, sorted(speeds), accel


def main(argv=None):
    port, joint, deg, speeds, accel_set = parse_args(sys.argv[1:] if argv is None else argv)
    j = joint - 1
    base_speed, base_accel = yaml_caps()
    accel = accel_set or base_accel[j]
    toward = CAL_SIGN[j]
    with serial.Serial(port, 115200, timeout=0.3, **EXCL) as ser:
        time.sleep(0.2)
        start = read_joints(ser)
        if start is None:
            sys.exit("✗ board doesn't answer JP (arm system using it / calibrating / not the ROS firmware?)")
        name = ask(ser, "JN", "JN") or "?"
        gear = j1_gear(ser) if joint == 1 else None
        spd = gear[1] if gear else None
        print(f"{by_path(port)} (arm {name}): J{joint} at {start[j]:+.1f}° · ±{deg:g}° at {', '.join(f'{v:g}' for v in speeds)} °/s"
              f" · accel {accel:g}°/s²")
        if gear:
            print(f"  J1 gearbox {gear[0]:g}:1 → {spd:.1f} pulses per joint degree · motor rpm = °/s × {spd * 60 / J1_PULSES_PER_REV:.1f}"
                  f" (driver MStep 2 = {J1_PULSES_PER_REV:.0f} pulses/turn)")
        print("  the board counts its own steps: watch the joint + driver screen — a skipping motor still 'arrives'")
        try:
            input("  Arm clear around this joint, hand on the arm power switch? Enter = start (Ctrl+C = cancel) ")
        except EOFError:
            sys.exit(1)
        rows = []
        interrupted = False
        try:
            # direction check first, slowly and short: a driver that doesn't see DIR turns the same way every move
            check = min(2.0, deg)
            for off in (toward * check, 0.0):
                target = list(start)
                target[j] += off
                if not move_to(ser, target, j, timeout=planned_time(check, base_speed[j], base_accel[j]) * 2.0 + 3.0):
                    raise RuntimeError("direction check move didn't finish")
            ans = input(f"  Direction check: J{joint} went {check:g}° one way and back. Did it really turn BACK the other way? "
                        "Enter = yes · n = no (DIR not reaching the driver — fix that first): ").strip().lower()
            if ans in ("n", "no", "q", "ไม่"):
                raise RuntimeError("the joint didn't reverse — check the DIR wire/input of the driver before testing speed")
            for v in speeds:
                caps, accs = list(base_speed), list(base_accel)
                caps[j], accs[j] = v, accel
                if ask(ser, ss_command(caps, accs), "JP") is None:
                    print(f"✗ the board didn't take the speed command at {v:g}°/s — stopping")
                    break
                plan = planned_time(deg, v, accel)
                peak = min(v, math.sqrt(deg * accel))  # a short move at low accel never reaches the top speed
                pps = v * spd if spd else None
                rpm = pps / J1_PULSES_PER_REV * 60.0 if pps else None
                warn = []
                if rpm and rpm > MOTOR_RPM_WARN:
                    warn.append(f"motor {rpm:.0f} rpm — NEMA17 torque is low up here")
                if pps and pps > PULSES_WARN:
                    warn.append(f"{pps:.0f} pulses/s — near the board's limit")
                print(f"\n── {v:g}°/s" + (f" = {pps:.0f} pulses/s = {rpm:.0f} motor rpm" if pps else "")
                      + f" · planned {plan:.1f} s per move" + ("".join(f"\n   ! {w}" for w in warn)))
                if peak < v - 0.05:
                    print(f"   ! a {deg:g}° move at {accel:g}°/s² only reaches {peak:.1f}°/s — this speed isn't really tested "
                          f"(more degrees, or accel={math.ceil(v * v / deg)})")
                times = []
                for off in (toward * deg, 0.0, -toward * deg, 0.0):
                    target = list(start)
                    target[j] += off
                    t0 = time.monotonic()
                    ok = move_to(ser, target, j, timeout=plan * 2.0 + 3.0)
                    times.append(time.monotonic() - t0)
                    if not ok:
                        raise RuntimeError(f"J{joint} didn't reach {start[j] + off:+.1f}° in time at {v:g}°/s")
                worst = max(times)
                late = worst > plan * 1.3 + 0.6  # polling adds ~0.1-0.3 s
                print("   moves " + " ".join(f"{t:.1f}s" for t in times)
                      + (" — slower than planned: the board can't step this fast" if late else " ✓ on time"))
                try:
                    ans = input("   Did the joint follow smoothly (no buzz, no skipping, driver no error)? "
                                "Enter = yes, next speed · n = no, stop: ").strip().lower()
                except EOFError:
                    ans = "n"
                good = ans not in ("n", "no", "q", "ไม่")
                rows.append((v, pps, rpm, plan, worst, late, good, peak))
                if not good:
                    break
        except KeyboardInterrupt:
            interrupted = True
            print("\n  Ctrl+C — stopping the joint where it is")
        except RuntimeError as exc:
            interrupted = True
            print(f"\n✗ {exc} — stopping the joint where it is")
        finally:
            # 1. stop the board's stepping right here (it would carry on to the last target by itself)
            now = halt(ser) if interrupted else None
            # 2. normal speed caps back
            caps_ok = ask(ser, ss_command(base_speed, base_accel), "JP") is not None
            print(("  speed caps back to config/joint_speed.yaml ✓" if caps_ok
                   else "  ⚠ the board didn't take the normal speed caps — restart the arm system before using it"))
            # 3. after a stop: going back to the start only if the user says so (a broken DIR would turn it further away)
            if interrupted and now is not None and abs(now[j] - start[j]) > 0.3:
                try:
                    back = input(f"  J{joint} stopped at {now[j]:+.1f}° (start {start[j]:+.1f}°). Move it back to the start? "
                                 "y = yes · Enter = leave it here: ").strip().lower() in ("y", "yes", "ใช่")
                except (EOFError, KeyboardInterrupt):
                    back = False
                if back:
                    home_t = planned_time(abs(now[j] - start[j]), base_speed[j], base_accel[j]) * 2.0 + 5.0
                    print(f"  J{joint} back to {start[j]:+.1f}°: "
                          + ("✓" if move_to(ser, start, j, timeout=home_t) else "✗ didn't get there"))
                else:
                    print(f"  left at {now[j]:+.1f}° — the board's count may not match the real joint now: calibrate before use")
    if rows:
        print("\n  speed °/s   reached   pulses/s   motor rpm   planned   slowest move   on time   you said")
        for v, pps, rpm, plan, worst, late, good, peak in rows:
            print(f"  {v:9g}   {peak:7.1f}   {pps if pps else 0:8.0f}   {rpm if rpm else 0:9.0f}   {plan:6.1f}s   {worst:11.1f}s   "
                  f"{'no' if late else 'yes':>7}   {'ok' if good else 'NOT ok'}")
        ok = [r for r in rows if r[6] and not r[5]]
        if ok:
            best = min(ok[-1][0], ok[-1][7])  # only what the moves really reached counts
            print(f"\n  fastest that followed: {best:.1f}°/s — to use it: ar_dual/config/joint_speed.yaml speed J{joint} = {best:.1f}"
                  f" (one list for both arms!) and joint_limits.yaml {name}_joint_{joint} max_velocity ≤ "
                  f"{math.radians(best) * 0.97:.3f} rad/s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
