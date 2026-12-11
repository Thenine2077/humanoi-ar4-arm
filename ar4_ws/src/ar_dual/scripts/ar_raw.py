#!/usr/bin/env python3
"""Raw arm program: move only some joints straight on the Teensy (MT), no ROS arm system, no MoveIt — arm raw

  ar_raw.py right teach                      teach poses: jog J2/J3 from the keyboard, hand gestures, save by name
  ar_raw.py right program <name> <pose|wait=s|hand=g> ...   build a program from saved poses
  ar_raw.py right list                       saved poses + programs (config/raw_programs.yaml)
  ar_raw.py right <program> [rounds]         play it (rounds: how many times, default 1)
  ar_raw.py right j2=20 j3=-30 hand=paper    one step by hand (degrees from where the arm is now)
  ar_raw.py right limit [<joint> <min> <max>]   show / set one joint's allowed range in board numbers (uncalibrated arm:
                                             the vendor range is in real angles, so it can stop a joint well before its real end)
                                             ar_raw.py right limit 3 reset = back to the vendor range
  options: --joints 23 (which joints may move, default 23) · --max 45 (largest offset, degrees) · --yes (don't ask)
           --abs = j2/j3 numbers are REAL angles (board numbers) instead of offsets from the start position

For an arm whose other joints are broken (right arm 18 Nov: J1 + J5 don't work) — the joints not listed are never sent a new
angle, they stay exactly where the board has them.
Saved poses (teach) are board numbers = real angles only after those joints are calibrated (arm calibrate right — it skips the
broken joints, see arm calibrate-skip). Calibrate first, every time after arm power was off, or the poses land elsewhere.
Plain j2/j3 steps without --abs are RELATIVE to where the arm is when the program starts.
The arm goes back to where it was when the program started — at the end, after Ctrl+C and after any error.
Limits: limit switches aren't checked while moving — poses / --abs are checked against each joint's range (vendor + zero
trim), relative steps against --max.
Hand: hand=<gesture> publishes /<arm>_hand/gesture (right) or /hand/gesture (left) — the hand controller must be running
(arm player). No ROS / no hand controller = the arm still moves, the hand steps are skipped with a warning.
The arm's Teensy must be free: arm system off, or started with only the other arm (arm start left → right is simulated).
"""
import os
import re
import sys
import time

import serial
import yaml

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from ar_ports import AXES, EXCL, ask, by_path, probe, read_joints, teensy_ports  # noqa: E402

ARMS = {"l": "left", "left": "left", "ซ้าย": "left", "r": "right", "right": "right", "ขวา": "right"}
SETTLE_DEG = 0.3
JOG_MAX = 30.0  # teach: largest single jog
# vendor joint limits (degrees, before the zero trim) — same numbers as urdf/ar_arm.xacro
VENDOR_LIMITS = [(-170.0, 170.0), (-42.0, 90.0), (-89.0, 52.0), (-165.0, 165.0), (-105.0, 105.0), (-155.0, 155.0)]
POSES = "poses"  # reserved key in raw_programs.yaml: {poses: {right: {name: {j2: .., j3: .., hand: ..}}}}
LIMITS = "limits"  # reserved key: {limits: {right: {j3: [min, max]}}} — board-number range overriding the vendor one (limit command)
LIMIT_SPAN = 250.0  # a set range may be at most this wide / this far from 0 (catches typos)


def programs_file():
    try:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory("ar_dual")
        src = os.path.realpath(os.path.join(share, "config", "raw_programs.yaml"))
        if os.path.exists(src):
            return src
    except Exception:
        pass
    return os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "config", "raw_programs.yaml")


def abs_limits(arm, data=None):
    """Allowed range of each joint (board numbers): vendor limits shifted by the arm's zero trim (config/zero_trims.yaml),
    replaced by a range set with the limit command (raw_programs.yaml 'limits') for that joint"""
    path = os.path.join(os.path.dirname(programs_file()), "zero_trims.yaml")
    try:
        trims = [float(v) for v in (yaml.safe_load(open(path)) or {}).get(arm, [0] * 6)]
    except FileNotFoundError:
        trims = [0.0] * 6
    out = [(lo + t, hi + t) for (lo, hi), t in zip(VENDOR_LIMITS, trims)]
    if data is None:
        data = load_programs()[1]
    for k, v in arm_limits(data, arm).items():
        m = re.fullmatch(r"j([1-6])", str(k))
        if m and isinstance(v, (list, tuple)) and len(v) == 2:
            out[int(m.group(1)) - 1] = (float(v[0]), float(v[1]))
    return out


def arm_limits(data, arm):
    return ((data.get(LIMITS) or {}).get(arm) or {})


def apply_limit(data, arm, args):
    """limit <j> <min> <max> / limit <j> reset -> changes data (not saved) and returns the message · bad input = ValueError"""
    if not args or not re.fullmatch(r"[1-6]", args[0]) or not (len(args) == 3 or (len(args) == 2 and args[1] == "reset")):
        raise ValueError(f"usage: limit <joint 1-6> <min> <max>  ·  limit <joint> reset   (e.g. limit 3 -60 110)")
    key = f"j{args[0]}"
    if args[1] == "reset":
        own = arm_limits(data, arm)
        own.pop(key, None)
        msg = f"J{args[0]} back to the vendor range"
    else:
        try:
            lo, hi = float(args[1]), float(args[2])
        except ValueError:
            raise ValueError("min and max must be numbers (board numbers, degrees)") from None
        if not lo < hi or max(abs(lo), abs(hi)) > LIMIT_SPAN:
            raise ValueError(f"{lo:g}..{hi:g}: min must be below max, both within ±{LIMIT_SPAN:g}")
        own = data.setdefault(LIMITS, {}).setdefault(arm, {})
        own[key] = [round(lo, 2), round(hi, 2)]
        msg = f"J{args[0]} range set to {lo:+g}..{hi:+g}"
    lim = data.get(LIMITS) or {}
    if arm in lim and not lim[arm]:
        lim.pop(arm)
    if LIMITS in data and not lim:
        data.pop(LIMITS)
    return msg


def print_limits(data, arm):
    own = arm_limits(data, arm)
    print(f"  {arm} arm — allowed range (board numbers; poses / jogs stop 1° inside it):")
    for j, (lo, hi) in enumerate(abs_limits(arm, data)):
        print(f"    J{j + 1}  {lo:+7.1f} .. {hi:+7.1f}" + ("   (set with limit)" if f"j{j + 1}" in own else "   (vendor + zero trim)"))
    print("  ! no limit switches while moving — near a new end jog in small steps (step 2) and watch the joint")


def limit_cmd(arm, args):
    """limit = show every joint's range · limit <j> <min> <max> = set · limit <j> reset = vendor range again"""
    path, data = load_programs()
    if args:
        try:
            msg = apply_limit(data, arm, args)
        except ValueError as exc:
            print(f"✗ {exc}")
            return 1
        save_programs(path, data)
        print(f"✓ {msg}")
    print_limits(data, arm)
    return 0


def load_programs():
    path = programs_file()
    try:
        data = yaml.safe_load(open(path, encoding="utf-8")) or {}
    except FileNotFoundError:
        data = {}
    return path, data


def save_programs(path, data):
    """Rewrite the file — keeps the comment header at the top (everything before the first non-comment line)"""
    header = []
    if os.path.exists(path):
        for line in open(path, encoding="utf-8"):
            if line.startswith("#") or not line.strip():
                header.append(line.rstrip("\n"))
            else:
                break
    body = yaml.safe_dump(data, sort_keys=False, allow_unicode=True, default_flow_style=None, width=120)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        fh.write("\n".join(header).rstrip() + "\n\n" + body)
    os.replace(tmp, path)


def arm_poses(data, arm):
    return ((data.get(POSES) or {}).get(arm) or {})


def programs_of(data):
    return {k: v for k, v in data.items() if k not in (POSES, LIMITS)}


def parse_step(step, allowed, max_deg, where, limits, poses, absolute=False):
    """A program step -> ({joint index: (value, is_real_angle)}, hand gesture or None, wait s)

    {pose: up}                  saved pose (real angles + its hand gesture) · may also carry wait / hand
    {j2: 20, j3: -30}           offsets from the start position (or real angles with --abs)
    {hand: paper} · {wait: 1}"""
    if not isinstance(step, dict):
        raise ValueError(f"{where}: a step is {{pose: name}}, {{j2: 20, j3: -30, hand: paper}} or {{wait: 1.0}}")
    joints, hand, wait = {}, None, 0.0
    if "pose" in step:
        name = str(step["pose"])
        if name not in poses:
            raise ValueError(f"{where}: no saved pose '{name}' (teach it: arm raw <arm> teach) — have: {', '.join(poses) or 'none'}")
        saved = poses[name]
        for k, v in saved.items():
            m = re.fullmatch(r"j([1-6])", str(k))
            if m:
                joints[int(m.group(1)) - 1] = (float(v), True)
        hand = saved.get("hand")
    for k, v in step.items():
        m = re.fullmatch(r"j([1-6])", str(k))
        if m:
            j = int(m.group(1))
            if not isinstance(v, (int, float)):
                raise ValueError(f"{where}: j{j}: {v} — needs a number")
            joints[j - 1] = (float(v), absolute)
        elif k == "hand":
            hand = str(v)
        elif k == "wait":
            if not isinstance(v, (int, float)) or not 0 <= v <= 60:
                raise ValueError(f"{where}: wait: seconds 0-60")
            wait = float(v)
        elif k != "pose":
            raise ValueError(f"{where}: unknown key '{k}' (pose, j1-j6, hand, wait)")
    for j, (v, real) in joints.items():
        if j + 1 not in allowed:
            raise ValueError(f"{where}: J{j + 1} isn't allowed to move (--joints {''.join(map(str, sorted(allowed)))})")
        if real:
            lo, hi = limits[j]
            if not lo + 1 <= v <= hi - 1:
                raise ValueError(f"{where}: J{j + 1} {v:+.1f}° — must be within {lo + 1:+.0f}..{hi - 1:+.0f}° "
                                 f"(uncalibrated and the joint can really go further: arm raw <arm> limit {j + 1} <min> <max>)")
        elif abs(v) > max_deg:
            raise ValueError(f"{where}: j{j + 1}: {v:+g} — an offset within ±{max_deg:g}° of the start position")
    return joints, hand, wait


def joints_needed(steps, poses):
    """Joint numbers (1-6) a program's steps move — from its saved poses and its own j1..j6 keys"""
    need = set()
    for st in steps if isinstance(steps, list) else []:
        if not isinstance(st, dict):
            continue
        keys = list(st) + list((poses.get(str(st.get("pose"))) or {}) if "pose" in st else [])
        need |= {int(k[1]) for k in keys if re.fullmatch(r"j[1-6]", str(k))}
    return need


def find_board(arm):
    for dev in teensy_ports():
        info = probe(dev)
        if info["name"] == arm:
            return dev
    errs = [f"{by_path(d)}: {probe(d)['error']}" for d in teensy_ports()]
    raise RuntimeError(f"no free Teensy named '{arm}'" + (" — " + " · ".join(e for e in errs if not e.endswith("None")) if errs else
                       " (no Teensy plugged in)") + " · arm system using it? arm off, or arm start with only the other arm")


class HandPub:
    """Publishes hand gestures on ROS if rclpy and a hand controller are there — otherwise prints a warning per gesture"""

    def __init__(self, arm):
        self.topic = "/hand/gesture" if arm == "left" else f"/{arm}_hand/gesture"
        self.pub = None
        try:
            import rclpy
            from std_msgs.msg import String
            rclpy.init()
            self.node = rclpy.create_node(f"ar_raw_{arm}")
            self.String = String
            self.pub = self.node.create_publisher(String, self.topic, 10)
            t_end = time.monotonic() + 2.0
            while self.pub.get_subscription_count() == 0 and time.monotonic() < t_end:
                time.sleep(0.1)
            if self.pub.get_subscription_count() == 0:
                print(f"⚠ no hand controller listening on {self.topic} (arm player not running?) — hand steps only print")
        except Exception as exc:
            print(f"⚠ ROS not available ({exc.__class__.__name__}) — hand steps only print")

    def send(self, gesture):
        if self.pub is not None and self.pub.get_subscription_count():
            self.pub.publish(self.String(data=gesture))
            print(f"    hand → {gesture}", flush=True)
        else:
            print(f"    hand → {gesture} (not sent — no hand controller)", flush=True)

    def close(self):
        if self.pub is not None:
            import rclpy
            self.node.destroy_node()
            rclpy.try_shutdown()


def move(ser, target, moving, timeout):
    """MT to target, resend until every moving joint is within SETTLE_DEG (as ROS / ar_ports do) — True if it got there"""
    mt = "MT" + "".join(f"{a}{v:.6f}" for a, v in zip(AXES, target))
    ask(ser, mt, "JP")
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        time.sleep(0.1)
        reply = ask(ser, mt, "JP")
        vals = dict(re.findall(r"([A-F])(-?[0-9.]+)", reply or ""))
        now = [float(vals[a]) for a in AXES] if len(vals) == len(AXES) else None
        if now and all(abs(now[j] - target[j]) < SETTLE_DEG for j in moving):
            return True
    return False


def open_board(arm):
    """(serial, start joints) with the speed caps set — or raises RuntimeError"""
    port = find_board(arm)
    ser = serial.Serial(port, 115200, timeout=0.3, **EXCL)
    time.sleep(0.2)
    start = read_joints(ser)
    if start is None:
        ser.close()
        raise RuntimeError("board doesn't answer JP (calibrating / arm system using it?)")
    from ar_zero import set_speed
    set_speed(ser, f" {arm}")
    return port, ser, start


TEACH_HELP = """  2+ 2- 3+ 3-    jog J2 / J3 by the step size (2++ = two steps)      step 5    set the step size (1-30°)
  2 +10 · 3 -4   jog by that many degrees                            2=30      J2 to real angle 30
  h paper        hand gesture (rock paper scissors like hello_L ...)  where     current angles
  save <name>    save this pose (J2 J3 + last hand gesture)          go <name> go to a saved pose
  poses          list saved poses · del <name> delete one             home      back to where teach started
  limit          allowed ranges · limit 3 -60 110 = widen J3 (uncalibrated: the vendor range can stop a joint too early)
  ?              this help                                           q         quit (the arm stays where it is)"""


def teach(arm, allowed, yes):
    """Jog the allowed joints from the keyboard and save poses (real board numbers) into raw_programs.yaml"""
    path, data = load_programs()
    limits = abs_limits(arm)
    try:
        port, ser, start = open_board(arm)
    except RuntimeError as exc:
        print(f"✗ {exc}")
        return 1
    hands = HandPub(arm)
    joints = sorted(j - 1 for j in allowed)
    cur, step, last_hand = list(start), 5.0, None
    print(f"TEACH {arm} arm @ {by_path(port)} · moves only {', '.join(f'J{j + 1}' for j in joints)} · poses saved to {path}")
    print("  ! saved poses are board numbers — real angles only if these joints were calibrated since arm power on "
          f"(arm calibrate {arm})")
    print("  now: " + " ".join(f"J{j + 1} {cur[j]:+.1f}°" for j in joints))
    print(TEACH_HELP)
    if not yes and input("  Arm clear, other joints held/safe? Enter = start · anything else = cancel: ").strip():
        ser.close()
        print("cancelled")
        return 0

    def go(target_vals, label):
        for j, v in target_vals.items():
            lo, hi = limits[j]
            if not lo + 1 <= v <= hi - 1:
                print(f"  ✗ J{j + 1} {v:+.1f}° is outside its range {lo + 1:+.0f}..{hi - 1:+.0f}° — not moved"
                      f" · the joint can really go further? widen it: limit {j + 1} <min> <max>")
                return False
        target = list(cur)
        for j, v in target_vals.items():
            target[j] = v
        dist = max(abs(target[j] - cur[j]) for j in target_vals) if target_vals else 0
        if move(ser, target, list(target_vals), 5.0 + dist / 5.0):
            cur[:] = target
            print(f"  ✓ {label} → " + " ".join(f"J{j + 1} {cur[j]:+.1f}°" for j in joints), flush=True)
            return True
        print(f"  ✗ {label}: didn't get there in time — check the arm (stuck / driver alarm?)")
        return False

    try:
        while True:
            try:
                line = input("teach> ").strip()
            except EOFError:
                break
            if not line:
                continue
            if line in ("q", "quit", "exit"):
                break
            if line in ("?", "help"):
                print(TEACH_HELP)
                continue
            if line == "where":
                print("  " + " ".join(f"J{j + 1} {cur[j]:+.1f}°" for j in joints) + (f" · hand {last_hand}" if last_hand else ""))
                continue
            if line == "home":
                go({j: start[j] for j in joints}, "home")
                continue
            if line == "poses":
                ps = arm_poses(data, arm)
                print("\n".join(f"  {n:<14} " + " ".join(f"{k.upper()} {v:+.1f}°" if k.startswith("j") else f"hand {v}"
                                                         for k, v in p.items()) for n, p in ps.items()) or "  (none yet)")
                continue
            m = re.fullmatch(r"step\s+([0-9.]+)", line)
            if m:
                step = max(1.0, min(JOG_MAX, float(m.group(1))))
                print(f"  step {step:g}°")
                continue
            m = re.fullmatch(r"h(?:and)?\s+(\S+)", line)
            if m:
                last_hand = m.group(1)
                hands.send(last_hand)
                continue
            m = re.fullmatch(r"([1-6])\s*([+-]+)", line)  # 2+ / 3-- (n steps)
            if m or re.fullmatch(r"([1-6])\s+([+-][0-9.]+)", line) or re.fullmatch(r"([1-6])\s*=\s*(-?[0-9.]+)", line):
                j = int(line.strip()[0]) - 1
                if j not in joints:
                    print(f"  ✗ J{j + 1} isn't allowed to move here (--joints)")
                    continue
                if m:
                    delta = step * (len(m.group(2)) if m.group(2)[0] == "+" else -len(m.group(2)))
                    if set(m.group(2)) == {"+", "-"}:
                        print("  ✗ use only + or only -")
                        continue
                    new = cur[j] + delta
                elif "=" in line:
                    new = float(line.split("=", 1)[1])
                else:
                    delta = float(line.split()[1])
                    new = cur[j] + delta
                if abs(new - cur[j]) > JOG_MAX and "=" not in line:
                    print(f"  ✗ one jog at most {JOG_MAX:g}° — do it in smaller steps")
                    continue
                go({j: new}, f"J{j + 1} {new - cur[j]:+.1f}°")
                continue
            m = re.fullmatch(r"save\s+([A-Za-z0-9_\-]+)", line)
            if m:
                pose = {f"j{j + 1}": round(cur[j], 2) for j in joints}
                if last_hand:
                    pose["hand"] = last_hand
                data.setdefault(POSES, {}).setdefault(arm, {})[m.group(1)] = pose
                save_programs(path, data)
                print(f"  ✓ saved '{m.group(1)}': " + " ".join(f"{k.upper()} {v:+.1f}°" if k.startswith("j") else f"hand {v}"
                                                           for k, v in pose.items()))
                continue
            m = re.fullmatch(r"go\s+(\S+)", line)
            if m:
                p = arm_poses(data, arm).get(m.group(1))
                if p is None:
                    print(f"  ✗ no pose '{m.group(1)}' — poses: {', '.join(arm_poses(data, arm)) or 'none'}")
                    continue
                vals = {int(k[1]) - 1: float(v) for k, v in p.items() if re.fullmatch(r"j[1-6]", k)}
                if any(j not in joints for j in vals):
                    print("  ✗ that pose moves a joint that isn't allowed here (--joints)")
                    continue
                if go(vals, m.group(1)) and p.get("hand"):
                    last_hand = p["hand"]
                    hands.send(last_hand)
                continue
            m = re.fullmatch(r"limits?(?:\s+(.*))?", line)
            if m:
                if m.group(1):
                    try:
                        msg = apply_limit(data, arm, m.group(1).split())
                    except ValueError as exc:
                        print(f"  ✗ {exc}")
                        continue
                    save_programs(path, data)
                    limits[:] = abs_limits(arm, data)
                    print(f"  ✓ {msg}")
                print_limits(data, arm)
                continue
            m = re.fullmatch(r"del\s+(\S+)", line)
            if m:
                if arm_poses(data, arm).pop(m.group(1), None) is None:
                    print(f"  ✗ no pose '{m.group(1)}'")
                else:
                    save_programs(path, data)
                    print(f"  ✓ deleted '{m.group(1)}'")
                continue
            print("  ? unknown — type ? for help")
    except KeyboardInterrupt:
        print("\n  Ctrl+C")
    print("  quit — the arm stays where it is · build a program: arm raw " + arm + " program <name> <pose> wait=1 <pose> ...")
    ser.close()
    hands.close()
    return 0


def build_program(arm, name, items, allowed, max_deg):
    """program <name> <pose|wait=s|hand=g> ... -> raw_programs.yaml, checked before saving"""
    path, data = load_programs()
    if name in (POSES, LIMITS) or not re.fullmatch(r"[A-Za-z0-9_\-]+", name):
        print(f"✗ program name '{name}': letters, digits, _ and - (not '{POSES}' or '{LIMITS}')")
        return 1
    steps = []
    for it in items:
        if it.startswith("wait="):
            steps.append({"wait": float(it[5:])})
        elif it.startswith("hand="):
            steps.append({"hand": it[5:]})
        else:
            steps.append({"pose": it})
    try:
        for n, s in enumerate(steps, 1):
            parse_step(s, allowed, max_deg, f"{name} step {n}", abs_limits(arm), arm_poses(data, arm))
    except ValueError as exc:
        print(f"✗ {exc}")
        return 1
    if not any("pose" in s for s in steps):
        print("✗ a program needs at least one pose")
        return 1
    existed = name in data
    data[name] = steps
    save_programs(path, data)
    print(f"✓ {'replaced' if existed else 'saved'} program '{name}' ({len(steps)} steps) · play: arm raw {arm} {name} [rounds]")
    return 0


def main():
    argv = sys.argv[1:]
    allowed, max_deg, yes, absolute = {2, 3}, 45.0, False, False
    rest = []
    i = 0
    while i < len(argv):
        a = argv[i]
        if a in ("--joints", "--joint", "-j") and i + 1 < len(argv):
            allowed = {int(c) for c in argv[i + 1] if c in "123456"}
            i += 2
            continue
        if a == "--max" and i + 1 < len(argv):
            max_deg = float(argv[i + 1])
            i += 2
            continue
        if a == "--yes":
            yes = True
        elif a == "--abs":
            absolute = True
        elif a.startswith("--"):  # a typo must not be ignored silently (it used to end up as an extra word)
            print(f"✗ unknown option '{a}' — options: --joints 2346 · --max 45 · --yes · --abs")
            return 1
        else:
            rest.append(a)
        i += 1
    if not rest or rest[0] not in ARMS:
        print(__doc__)
        return 1
    arm = ARMS[rest[0]]
    path, data = load_programs()
    poses = arm_poses(data, arm)
    progs = programs_of(data)
    if len(rest) == 1 or rest[1] == "list":
        print(f"{path}\n  poses ({arm} arm, board numbers):" + ("" if poses else " none yet — arm raw " + arm + " teach"))
        for name, p in poses.items():
            print(f"    {name:<14} " + " ".join(f"{k.upper()} {float(v):+.1f}" if re.fullmatch(r"j[1-6]", str(k)) else f"hand {v}"
                                             for k, v in p.items()))
        for name, steps in progs.items():
            print(f"  program {name:<16} {len(steps or [])} steps")
        own = arm_limits(data, arm)
        if own:
            print("  ranges set with limit: " + "  ".join(f"{k.upper()} {v[0]:+g}..{v[1]:+g}" for k, v in own.items()))
        return 0
    if rest[1] == "teach":
        return teach(arm, allowed, yes)
    if rest[1] in ("limit", "limits"):
        return limit_cmd(arm, rest[2:])
    if rest[1] == "program":
        if len(rest) < 4:
            print(f"Usage: arm raw {arm} program <name> <pose> [wait=1] [hand=paper] <pose> ...")
            return 1
        return build_program(arm, rest[2], rest[3:], allowed, max_deg)
    # one step typed in, or a program name [+ rounds]
    if "=" in rest[1]:
        step = {}
        for kv in rest[1:]:
            k, _, v = kv.partition("=")
            step[k] = v if k in ("hand", "pose") else float(v)
        steps, name, rounds = [step], "(typed step)", 1
    else:
        name = rest[1]
        if name not in progs:
            print(f"✗ no raw program '{name}' in {path} — have: {', '.join(progs) or 'none'}")
            return 1
        steps = progs[name] or []
        rounds = int(rest[2]) if len(rest) > 2 and rest[2].isdigit() else 1
    try:
        limits = abs_limits(arm)
        plan = [parse_step(s, allowed, max_deg, f"{name} step {n}", limits, poses, absolute) for n, s in enumerate(steps, 1)]
    except ValueError as exc:
        print(f"✗ {exc}")
        need = joints_needed(steps, poses)
        if need - allowed:
            extra = " ".join(rest[2:])
            print(f"  this program moves {' '.join(f'J{j}' for j in sorted(need))} — run: arm raw {arm} {name}"
                  f"{' ' + extra if extra else ''} --joints {''.join(map(str, sorted(need | allowed)))}")
        return 1
    moving = sorted({j for joints, _, _ in plan for j in joints})
    uses_real = any(real for joints, _, _ in plan for _, real in joints.values())

    try:
        port, ser, start = open_board(arm)
    except RuntimeError as exc:
        print(f"✗ {exc}")
        return 1
    hands = HandPub(arm) if any(h for _, h, _ in plan) else None
    print(f"{arm} arm @ {by_path(port)} · {name} · {rounds} round(s) · moves only "
          f"{', '.join(f'J{j + 1}' for j in moving) or 'nothing (hand only)'}"
          + (" · uses real angles — those joints must be calibrated" if uses_real else f" · max ±{max_deg:g}° from the start"))
    print("  start position (board numbers): " + " ".join(f"J{k + 1} {v:+.1f}" for k, v in enumerate(start)))
    with ser:
        if not yes:
            ans = input("  Arm clear, other joints held/safe? Enter = go · anything else = cancel: ").strip()
            if ans:
                print("cancelled")
                return 0
        ok = True
        held = list(start)  # joints not in a step stay where the previous step left them
        try:
            for r in range(1, rounds + 1):
                if rounds > 1:
                    print(f"── round {r}/{rounds}", flush=True)
                for n, (joints, hand, wait) in enumerate(plan, 1):
                    if hand and hands:
                        hands.send(hand)
                    if joints:
                        before = list(held)
                        for j, (v, real) in joints.items():
                            held[j] = v if real else start[j] + v
                        target = list(held)
                        dist = max(abs(target[j] - before[j]) for j in joints)
                        t0 = time.monotonic()
                        got = move(ser, target, list(joints), 5.0 + dist / 5.0)
                        label = steps[n - 1].get("pose") if isinstance(steps[n - 1], dict) else None
                        print(f"  step {n}: " + (f"{label} — " if label else "")
                              + " ".join(f"J{j + 1} {target[j]:+.1f}°" for j in joints)
                              + (f" ✓ {time.monotonic() - t0:.1f} s" if got else " ✗ didn't get there in time"), flush=True)
                        if not got:
                            ok = False
                            break
                    if wait:
                        time.sleep(wait)
                if not ok:
                    break
        except KeyboardInterrupt:
            ok = False
            print("\n  Ctrl+C — back to the start position")
        finally:
            far = max([abs(held[j] - start[j]) for j in moving] or [0])
            back = move(ser, start, moving, 5.0 + far / 5.0) if moving else True
            print("  back at the start position ✓" if back else "  ✗ didn't get back to the start position — check the arm")
    if hands:
        hands.close()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
