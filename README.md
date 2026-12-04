<p align="center"><b>English</b> · <a href="docs/readme/README_th.md">ไทย</a></p>

# humanoi-ar4-arm

AR4 robot arms (a clone of the Annin Robotics AR4 — Teensy 4.1 + Arduino Nano) for the Humanoi robot — ROS 2 Jazzy

Humanoi has two AR4 arms mounted on the same column, each ending in an AmazingHand — this repo holds everything for the arms:
the two-arm + hand model, ros2_control driving both boards at once, MoveIt, the pose program player, and our own Teensy firmware
(joint-by-joint calibration · arm name, joint zero trims and the J1 gearbox ratio stored on the board, so the numbers in
programs are true angles)
**Full project overview:** [humanoi README](https://github.com/Thenine2077/humanoi#readme)

Used together with the **[humanoi](https://github.com/Thenine2077/humanoi)** repo (base/Pi/Docker/manuals) — clone both side by side and name this repo's folder `ar4`:

```
Desktop/
├── Humanoi/   ← humanoi repo   (scripts/sync_to_pi.sh copies the packages from ../ar4 to the Pi)
└── ar4/       ← this repo
```

**Arm user manual:** `Humanoi/docs/AR4_ARM_MANUAL.pdf` (`arm` commands, MoveIt, remote control, calibration, troubleshooting)

## Repository layout

```
ar4/
├── ar4_ws/src/
│   ├── ar_description/         ┐
│   ├── ar_hardware_interface/  ├ from the vendor = ar4_ros_driver (open source, MIT) — do not edit these files;
│   ├── ar_moveit_config/       ┘   put fixes in our own packages instead
│   ├── ar_gz_bringup/          ours: Gazebo Harmonic sim + MoveIt for Jazzy (ar_moveit_jazzy.launch.py)
│   ├── ar_mirror/              ours: sim + real arm running together (dual_real_sim) + joint_mirror
│   ├── ar_dual/                ours: two arms on the column — upper-body model (column, head, camera, two arms, AmazingHand) shared by
│   │                               the real arms/MoveIt/Gazebo, ros2_control for 2 boards, MoveIt collision checking,
│   │                               config/zero_trims.yaml (joint zero trims + after-calibration pose),
│   │                               ar_ports.py (find ports/name boards/identify/jog), ar_calibrate.py, ar_zero.py, flash_teensy.sh
│   └── ar_program/             ours: plays pre-taught poses (arm_program) + teach / goto / delete pose
│       └── config/programs.yaml    taught poses and programs (the live copy is on the Pi)
├── firmware/
│   ├── AR4_ROS2_seq/           ours (v4): AR4_ROS2 + joint-by-joint calibration, arm name/motor directions/zero trims/
│   │                               J1 gearbox ratio in EEPROM (on both arms)
│   ├── motor_jog/              ours: bench jog / speed test for one geared stepper on a STEP/DIR driver (SERVO42C, DM542…)
│   │                               — any Arduino/Teensy/ESP32, Serial Monitor commands; not for the arm Teensys
│   ├── AR4_ROS2/               the vendor's original Teensy firmware for ROS (do not edit)
│   ├── AR4_teensy41_v43_HMI/   Teensy firmware for the HMI program (AR4.py) — from the vendor
│   ├── AR4_nano_sketch/        the vendor's original Nano firmware
│   └── AR4_nano_inputs/        ours: Nano v2 — active-LOW relays stay off at boot + inputs D3–D7
├── tools/                      serial↔TCP bridge (Windows ↔ WSL), COM / HMI board tests
├── run_ar4_sim.bat             double-click to open the Gazebo + MoveIt sim on a PC (WSL) (single arm)
└── run_dual_sim.bat            opens two simulated (mock) arms + MoveIt + program player on a PC — teach poses/try programs without the Pi
```

## Usage

| Where | What | See |
|---|---|---|
| Raspberry Pi (real arms) | `arm start` / `arm player` / `arm run <program>` / `arm moveit` / `arm remote 1` | PDF manual in the humanoi repo |
| PC (WSL) sim | double-click `run_ar4_sim.bat` or `ros2 launch ar_gz_bringup ar_gz.launch.py` | the .bat file |
| PC (WSL) two-arm sim | double-click `run_dual_sim.bat`, then in RViz: File > Open Config > `dual_moveit.rviz` | the .bat file |
| PC (WSL) real arms | `arm start` / `arm calibrate` / `arm moveit` / `arm teach` with `arm` = `Humanoi/scripts/arm_pc.sh` (COM ports bridged into WSL for you) | header of `arm_pc.sh` |
| Windows, no ROS | `python ar_dual/scripts/ar_ports.py --list` / `--jog` · `ar_calibrate.py COMx --arm left --step 2 6 5 4 3 1` · poses and programs: `Humanoi/tools/pc_demo/pc_demo.py` | script headers |

Build on a PC (WSL Ubuntu-24.04):

```bash
cd /mnt/c/Users/User/Desktop/ar4/ar4_ws
colcon build --symlink-install && source install/setup.bash
```

## Firmware

- Both arms' Teensys run **AR4_ROS2_seq v4** (`JV` replies `JVseq4`): left flashed 16 Nov 2026 (J1 10:1), right 12 Nov 2026
  (new J1 motor, 139:1 — that build predates the longer J6 search below)
- Commands on top of the vendor's: `JN` / `JN=left` arm name · `JD` motor directions · `JZ` / `JZ=a,b,c,d,e,f` joint zero
  trims (degrees — reported angle = counted angle + trim; the values in use live in `ar_dual/config/zero_trims.yaml`, written
  with `arm zero <arm>`, and `arm start` checks they match) · `JG` / `JG=139` J1 gearbox ratio (v4, 1–500, default 10 —
  calibrate J1 again after changing it; `ar_ports.py --gear <port> [ratio]`) · `JC<joints>` calibrate only those joints
- Limit-switch search: each joint may travel its range × `CAL_TRAVEL_MULT` (J6 1.6 ≈ 500°, the others 1.15) before giving up
- Flash from a PC with Teensyduino, or from the Pi/notebook without moving cables:
  `ar_dual/scripts/flash_teensy.sh <by-path port> <hex>` (one board at a time; details in `Humanoi/docs/PI_DOCKER.md`)
- After flashing, check the board's name, directions and trims with `ar_ports.py --list` and `JZ`: on 16 Nov 2026 they
  survived (left board), but set them again if they read empty — `ar_ports.py --name <port> left|right`, then `arm zero <arm>`
- The two Teensys report the same USB serial number — the arms are told apart by the name in EEPROM: `arm identify` (turns joint 6 on one board at a time)
- Never unplug/plug an arm's USB while arm power is on — a Pi 5 once failed after a Teensy cable was unplugged with arm power on (suspected back-feed/ground surge)
- Arduino IDE can't open folders with Chinese characters in their names — use this `firmware/` folder (same copy as `C:\ar4_fw`)

## Good to know

- Program player speed is 0.19 rad/s (cap 0.22) — any faster and the firmware can't keep up, the controller aborts,
  and the J1 belt has slipped with the arm stretched far out
- Calibration takes ~2 minutes with a quiet log — don't press Ctrl+C until the arm is back in its rest pose
- The firmware reports positions ×1.024 but drives the motors unscaled, so one `MT` command leaves the reported angle 2.4 %
  of the travel past the target — send the target repeatedly until it settles (ROS, `ar_calibrate.py` and `ar_ports.py` do)
- The vendor download files (`sendgb-*`) are not in the repo (large, ~8 GB, and not our code)
