# Bobik – Mid-level Plan

> **Status: DRAFT, agreed direction 2026-10-25.**
> Inputs: [hardware/](hardware/mechanical.md), [software-legacy.md](software-legacy.md) and [project-goals.md](project-goals.md).
> Prices are rough estimates (CZK, late 2026) and must be checked before buying.

## 0. Current state and next steps – start here (2026-12-06)

Sections 1–5 are the long-term target. The work in progress is getting the **legacy stack** driving well; this section is the handover for it. Details and measurements are in [phase0-log.md](phase0-log.md), the follow-ups in section 6.

### 0.1 Where things stand

- The robot drives through the full path workstation -> UDP -> `bobik_driver` -> Arduino: forward, sideways and rotation in place, in the air and on the floor (2026-12-05). Stream-cut stop and stall fault verified through the driver.
- Floor results: rotation 0.3 rad/s about 50 deg (ticks 48 deg); sideways 0.1 m/s 6 s: 49.5 cm and 46 cm in two runs (ticks 46 / 45 cm), straight, no rotation.
- Caster steering hold (no humming after a stop) in firmware, verified on the floor.
- Speed still waves on the floor (all wheels together, period about 1.8-2 s). With `DRIVE_KB` 0.15 + coefs 1.03 it does not decay at all (2026-12-06); with KB 0.05 + old coefs it decayed after ~4.5 s. Not yet separated which change matters. Honza: acceptable for now; step 4 deferred.
- **Wheel coefficients (2026-12-06):** on the floor the wheels are coupled through the chassis, the unloaded per-wheel coefs made them fight (FR dragged with its debt clamped, rear overdriving -> yaw). Now 1.03 for all three in firmware and `bobik_bridge`; sideways runs give 1.03-1.06, one forward run 1.14 (42 cm vs 38 by ticks): forward vs sideways still open.
- **Power (2026-12-07, open):** the robot switched off hard at rest on battery (15.43 V at the BMS output, Jetson log shows power removed from outside); starting needed a ~3 s button hold. Battery does not charge: XL4016 CC/CV charger LED blue instead of red. Next: measure across the charge switch (off/on) and at the T-Dean while charging (phase0-log 2026-12-07). Until solved prefer the adapter.
- **Corridor runs (2026-12-07):** forward 4.43 m and back to within 0 cm / 1.2 cm, forward coef ~1.01 (sideways 1.03-1.06 from short runs, to be re-measured in the corridor, yaw and lateral by lidar wall fit - script not written yet). FL travels ~0.5 % more than FR per tick (3 deg yaw over 4.4 m, reverses on the way back).
- **Lidar guard without ROS:** `scripts/drive_guard.py dist_m dir_deg [speed] [stop_m] [csv]` drives straight and stops before obstacles (tested: stopped 33 cm before a bin); `scripts/lidar_watch.py` shows sectors. Lidar index 0 = forward, counter-clockwise.

| Repository | State |
|---|---|
| `bobik_arduino` | branch `floor-coefs` `8aabe73` (main `f6d08f6` + drive_coef 1.03 x3, KB 0.15) = **flashed** (`firmware-floorcoefs-2026-12-06.hex`); committed, not merged or pushed |
| `bobik_robot` | branch `floor-calibration` (`989bee5` Docker/URDF, `66125a8` log) + uncommitted: `scripts/lidar_watch.py`, `scripts/drive_guard.py`, today's log/plan edits; not merged or pushed |
| `bobik_driver` | `main` = `origin/main` `844438e`, the same commit as the source on the Jetson (`/home/ubuntu/bobik_driver`), Arduino at 19200 baud. Old local changes (chrony notes in README) discarded, copy in `~/backups/bobik/bobik_driver-discarded-2026-12-05/` |
| `bobik_bridge` | branch `lyrical-port`: `1e25fd2` port to ROS 2 Lyrical, `5e529bc` odometry coefs 1.03 x3; builds (`ros.sh build --packages-select bobik_bridge`), not run yet; not merged or pushed |

- **Jetson:** `ssh ubuntu@192.168.1.21` (key, passwordless sudo), WiFi only. Upstart job `bobik` (`sudo stop|start bobik`). `/etc/sysctl.d/60-bobik-console.conf` sets `kernel.printk = 3 4 1 7` (added 2026-12-05, persists). Test scripts are copied to its home directory.
- **Jetson WiFi:** locked to AP BSSID `40:B0:76:34:7C:BC` (profiles `119051` and `119051 1`) to stop background scans that stalled the command stream for ~3 s (2026-12-05). AP 5 GHz fixed on channel 36 (no DFS). Backup `/root/nm-backup-2026-12-05/`; for risky network changes use `scripts/jetson/nm_revert_guard.sh`. `power_save off` is set only until reboot.
- **Arduino mode:** `development` (lidar stopped, stored in EEPROM). Before mapping or navigation run `python set_mode.py ops` on the Jetson.
- **Workstation:** 192.168.1.2. **ROS 2 Lyrical runs only in Docker containers** (added 2026-12-05): `bobik_robot/docker/ros.sh`, workspace `~/projects/bobik/ros_ws`. See [workstation-ros.md](workstation-ros.md); uncommitted URDF mesh-path fix in `bobik_robot`.

### 0.2 Next steps, in the order agreed with Honza

1. ~~Commit~~ done.
2. ~~Drive from the workstation through `bobik_driver`~~ done 2026-12-05 (`scripts/motor_test.py [x] [s] [host] [y] [rot] [nozero]`, record with `scripts/caster_watch.py [s] [csv]`).
3. ~~Rotation in place and sideways on the floor~~ done 2026-12-05.
4. **Smooth the speed regulator** - deferred by Honza. `DRIVE_KB` is not the cause (A/B on the floor). `scripts/sim/regulator_sim2.py` reproduces the in-air stick-slip but not the floor wave. Next candidates: `DRIVE_KI`, mechanics. Worth making the gains settable at run time through the driver first (each firmware try needs the bench).
5. **Current: wheel coefficient calibration.** Done: coefs 1.03 x3 (sideways runs). Next on the larger ground floor with `drive_guard.py` (planks 180 x 15 cm as the scale): Honza marks the start (front edge and rear wheel), long runs forward/back and sideways, measure distance and lateral offset at front and rear. Decide forward vs sideways coef; then maybe KB 0.05 vs 0.15 with the new coefs for the wave. Turning in place with the guard is not implemented. Lidar needs `set_mode.py ops` (robot left in `dev`, Jetson shut down 2026-12-06).

Prepared 2026-12-05 without the robot: containerized ROS 2 Lyrical, `bobik_bridge` ported and built ([workstation-ros.md](workstation-ros.md)); first test with the robot: `ros.sh up bridge`.

Later: `bobik_bridge` / teleop / Nav2 path (the bridge sends one command per `Twist`, so the publisher must repeat faster than every 125 ms), section 6.

### 0.3 Rules for working with the robot

- Honza writes Czech; answer in Czech. Docs in `docs-ai/` stay in English; record every answer, measurement and estimate.
- **Ask before the motors run.** Tell Honza whether the wheels must be in the air or on the floor, wait until they say the motors are on; for floor drives they stand at the red switch and say "jed". Only `drive_guard.py` watches the lidar (plane ~23 cm above the floor: low objects are invisible).
- Tell Honza to switch the motors off before connecting or flashing the Arduino by USB.
- **Command stream rule (must not change):** the robot drives only while commands keep coming and stops after 2 missed ones (125 ms).
- Read-only first; ask before changing anything on the Jetson. Shell work on the robot visible in tmux session `bobik` where practical (`TERM=xterm ssh ...`).
- **`/dev/ttyUSB0` on the workstation is the Home Assistant SkyConnect stick: never touch it.** The Arduino is `/dev/serial/by-id/usb-1a86_USB2.0-Serial-if00-port0` when plugged in.
- Commit or push only when asked.
- Requirements for the base: it must fulfil the velocity command itself (not leave errors to Nav2); catch up missed distance up to 3 cm; a slow wheel slows the others; a wheel without ticks stops the drive and reports a fault. Precision matters more than speed.

### 0.4 Build, flash, test

- PlatformIO: the system `pio` is broken. Make a venv (`python3 -m venv ~/.venvs/pio && ~/.venvs/pio/bin/pip install platformio`). In `bobik_arduino` **always `pio run -t clean` before `pio run`** (incremental builds hung).
- Flash (Mega on workstation USB, motor power off): `A=~/.platformio/packages/tool-avrdude; $A/avrdude -C $A/avrdude.conf -p atmega2560 -c wiring -P <port> -b 115200 -D -U flash:w:.pio/build/megaatmega2560/firmware.hex:i`, then `python3 scripts/arduino_boot_check.py` (expects `Enabling DMP...`).
- Firmware backups: `~/backups/bobik/arduino/` (`firmware-steerhold-kb005-2026-12-05.hex` = flashed now: uncommitted steering hold + `DRIVE_KB` 0.05 on top of `e72505c`; `firmware-steerhold-2026-12-05.hex` = steering hold only, KB 0.15; `firmware-regulator-2026-12-05.hex` = previous; `firmware-98086de-original.hex` = original). Test logs: `~/backups/bobik/tests/`.
- Scripts on the Jetson, with `bobik` stopped: `tick_test.py [speed] [seconds] [period] [nozero] [trace]` (use period 0.05), `floor_test.sh`, `lidar_check.py` (not run in its current form). `set_mode.py ops|dev` stops and starts `bobik` itself.

### 0.5 Known issues and traps

| Issue | Note |
|---|---|
| Jetson once became unreachable | Flood of `serial-tegra` errors from the Arduino UART printed to the 115200 console. Console printing is now off for them; the trigger is unknown and single errors still appear when the port is opened |
| `bobik_driver` does not know `ERROR_MSG` (type 6) | It logs "Unknown message type" and may misread the rest of that buffer. Also does not send `MODE_CMD` |
| FL and FR gearing catches once per revolution | Mechanical, visible in the air, cannot be lubricated better; on the floor much less visible. Casters may be redesigned only if they turn out to limit precision |
| Low speed (≤ 0.05 m/s) is jerky | In the air; not tuned |
| Hard power-off of the Jetson | Zeroed the tail of recently written files; check md5 after copying, `sync` before switching off |
| Reading the lidar port by hand | Open the port first, then set 115200, otherwise garbage (CH340, old kernel) |
| `bobik_arduino/test/*DISABLED` | Use the old API |
| Jetson clock and logs | Boot entries show 1 January until NTP syncs; use `grep -a` on `/var/log/syslog` |

## 1. Target architecture

```
                        Workstation (latest Ubuntu + latest ROS 2 LTS)
  ┌──────────────────────────────────────────────────────────────────────────┐
  │ bobik_base (C++ ROS 2 node)  kinematics, odometry, /cmd_vel, /odom, TF,  │
  │                              /joint_states, /imu, /scan, camera topics   │
  │ robot_localization EKF · slam_toolbox · navigation · places · voice/LLM  │
  │ rosbridge + bobik_web (phone UI)                                         │
  └───────────────▲──────────────────────────────────────────────────────────┘
                  │ Ethernet when tethered (default) / WiFi when on battery
                  │ ZeroMQ, versioned message schema
  ┌───────────────┴──────────────────────────────────────────────────────────┐
  │ Jetson TK1: Debian armhf + mainline kernel, no ROS                       │
  │ bobik_driver v2 (C++17): Arduino link, XV-11, Kinect (libfreenect),      │
  │ image compression, link watchdog, health/telemetry, systemd service      │
  └───────────────▲──────────────────────────────────────────────────────────┘
                  │ USB serial (Mega's native USB, ≥ 115200 baud), COBS + CRC frames
  ┌───────────────┴──────────────────────────────────────────────────────────┐
  │ Arduino Mega 2560 (C): per-caster loops only                             │
  │ steering angle setpoint → position loop; wheel speed setpoint → speed    │
  │ loop; encoder/IMU readout; command timeout → motors off                  │
  └──────────────────────────────────────────────────────────────────────────┘
```

### Key design decisions (proposed)

1. **Move base kinematics off the Arduino.**
   - Today the Arduino turns a `Twist` into caster angles and speeds.
   - In the new design it only gets per-caster setpoints (angle, wheel speed) and reports raw joint states.
   - Kinematics, the steering limit / flip logic and odometry live in `bobik_base` on the workstation. There they can be unit-tested, simulated and changed without reflashing.
2. **Thin, ROS-free Jetson.**
   - ROS 2 has no binaries for 32-bit ARM, and building it from source on 2 GB RAM is fragile.
   - The TK1 does only I/O and the CPU-heavy streaming jobs (Kinect frame handling and compression).
3. **Mainline Linux on the TK1.**
   - Use a current Debian armhf with a mainline kernel instead of L4T 21.x / Ubuntu 14.04.
   - Mainline kernels are boot-tested on the TK1 by KernelCI, and Debian supports the board.
   - We lose CUDA 6.5, which is not useful for us anyway.
   - Install to an SD card first, and keep the original eMMC system as a fallback.
4. **Arduino over its native USB** instead of the 1.8 V UART + level shifter.
   - Removes the 19200 baud bottleneck and a fragile part.
   - Needs a powered USB hub on the TK1. The schema already lists one.
5. **Proper framing and one shared protocol definition.**
   - COBS-framed packets with CRC and a protocol version byte.
   - A single header shared by firmware, driver and bridge, instead of hand-copied constants.
6. **Safety in depth.**
   - Arduino stops the motors after about 200 ms without a command.
   - The driver stops them when the workstation link drops.
   - The panic switch stays as the hardware override.
7. **Ethernet by default.**
   - Long sessions are on mains power, so the robot is tethered anyway, and this sidesteps the WiFi latency problem.
   - WiFi is used only for untethered demos.

## 2. Phases

Each phase ends with something visible.

### Phase 0 – Bring-up and baseline (no purchases)

- Check the battery and BMS, power up, and boot the existing TK1 system.
- **Back up the TK1 eMMC** image to the workstation before changing anything.
- Flash the current firmware and run the old stack once.
- Record a baseline: does it drive, how good or bad is the odometry (square test), and does each sensor work (casters, AS5048A, IR ticks, IMU, XV-11, Kinect).
- Fix any discrepancies in the hardware docs. Separate thread: take the drive mechanics apart and measure them, with photos.

**Done when:** the baseline test results are written into `docs/` and the HW doc has no unknowns that block Phase 1.

### Phase 1 – Platform refresh

- **Workstation:** latest Ubuntu LTS + latest ROS 2 LTS. Workspace layout, build script.
- **Test and simulation environment, layers 1–3** (see section 3). It is set up early, so all later phases can be developed and checked without the robot.
- **TK1:** Debian armhf + mainline kernel on an SD card. Verify:
  - Ethernet
  - WiFi (Intel 7260 / iwlwifi)
  - USB 3 + hub
  - Kinect via libfreenect
  - XV-11 via USB-serial
  - Arduino via USB
  - free CPU and RAM headroom
- **Toolchain:** cross-compile or build natively, an install script, and a systemd unit. Remote flashing of the Arduino from the TK1 (PlatformIO or avrdude).

**Done when:** the TK1 boots the new OS, all devices enumerate, and the Arduino can be flashed remotely.

### Phase 2 – New driver stack (software only)

- `bobik_arduino` v2 (C):
  - per-caster steering position loop and wheel speed loop
  - new protocol
  - command timeout
  - firmware version reporting
- `bobik_driver` v2 (C++17):
  - protocol endpoint
  - XV-11 reader
  - Kinect: RGB as JPEG, depth compressed losslessly
  - watchdog
  - health topic
- `bobik_base` (C++ ROS 2 node, replacing `bobik_bridge`):
  - swerve kinematics with the software steering limit
  - odometry
  - standard topics and TF
  - parameters in YAML instead of `#define`s
- Updated URDF consistent with the hardware docs (steering limits, caster positions).

**Done when:** teleop from the keyboard or phone drives the robot, and RViz shows the robot model, the lidar scan and the Kinect point cloud.

### Phase 3 – Drive hardware upgrades (budget ≤ 10,000 CZK)

These are the biggest sources of the old tuning pain. The final choice depends on the mechanics thread.

| Item | Why | Rough cost |
|---|---|---|
| Replace 3× L298N with modern MOSFET drivers (e.g. Cytron MDD10A dual 10 A, or BTS7960 modules) | Removes the ~2 V drop and heat. Gives linear low-speed control and better braking | 1,000–1,800 |
| Wheel encoders with direction | Gets rid of the guessed direction and missed edges. Options: a second IR sensor at a quarter-slot offset on the existing code wheel (cheapest, 3D-printed holder), a magnetic encoder on the wheel axle (AS5600, MT6701), or gear-motors with built-in Hall encoders | 150–2,000 |
| Fused-orientation IMU (BNO085 / BNO055) | Gives a reliable yaw for the EKF. The MPU-9150 DMP output was unusable | 400–900 |
| Powered USB 3 hub | Arduino, lidar and Kinect on the TK1's single USB port | 300–600 |
| *Optional:* modern 2D lidar (LDROBOT LD19 / RPLIDAR C1) | 10 Hz, longer range and more points than the XV-11. Makes SLAM and localization much more robust | 1,500–2,500 |

Expected total: about 3,500–7,500 CZK including the optional lidar.

**Done when:** square-test odometry error is under 5% of distance, the robot drives smoothly at low speed, and the steering settles without oscillation.

### Phase 4 – M1: Reliable base motion

- Calibrate the wheel diameters and steering zeros using a repeatable procedure (a script, not hand-edited constants).
- EKF fusing wheel odometry and IMU yaw.
- Phone UI updated for teleop and a status view (battery, link, motor state).

**Done when:** Bobik can be driven around the flat predictably for 10 minutes, and odometry plus IMU stay consistent with reality.

### Phase 5 – M2: Go to a named place

- Map the home once with lidar SLAM (slam_toolbox). Localize on the saved map, so drift is corrected by the lidar instead of relying on dead-reckoning.
- **Places:** named poses stored in a YAML file and set from the phone UI ("this is the kitchen").
- Navigation: start with the simplest thing that works, a global path on the map plus a simple local controller for a holonomic base. Use full Nav2 only if needed.
- *Optional VLM layer:* the Kinect RGB image is sent to a vision-language model to label places, confirm arrival ("am I in the kitchen?") and describe obstacles.

**Done when:** "go to kitchen" from the phone succeeds 9 times out of 10 from anywhere in the mapped area.

### Phase 6 – M3: Voice commands and text-to-action

- Speech-to-text in Czech:
  - Whisper-class model locally on the workstation
  - or the browser STT already used in `bobik_web`
- An LLM with tool calling turns text into robot actions (`go_to(place)`, `say(text)`, `turn(angle)`, `status()`). These are exposed as ROS 2 actions and services in `bobik_interfaces`.
- Czech TTS, for example Piper, for replies.
- Later: evaluate end-to-end text2action / VLA models once the action layer exists.

**Done when:** "Bobiku, dojeď do kuchyně" works end-to-end.

### Later

- Torso lift: wire the NEMA 17 (TMC2130 or similar) to the Arduino, add a homing end-stop, and expose it as a ROS joint.
- Head pan/tilt with the Kinect.
- Arm and gripper (separate project).
- Docking station with automatic charging.

## 3. Test and simulation environment

Physical testing is slow, so every software change should first pass on the workstation without the robot. There are several layers, from fast and cheap to slow and realistic. All layers use the same interfaces as the real robot, so the code under test is the production code.

| Layer | What runs | What it is good for |
|---|---|---|
| **1. Unit tests** (C++ GoogleTest, pytest) | Kinematics, steering limit/flip, odometry, protocol encode/decode, run on the host and in GitHub Actions on every push | Logic bugs. Runs in seconds |
| **2. Firmware on the host** (PlatformIO `native` env) | The real Arduino control code, compiled for the PC against a fake HAL with a simple plant model: DC motor + gearbox inertia, deadband, belt backlash, AS5048A noise, missed IR edges | Tuning the steering and wheel loops without reflashing |
| **3. Fake robot** (`bobik_fake_hw`) | A drop-in replacement for `bobik_driver` that speaks the same ZeroMQ protocol and simulates casters, IMU, lidar scans and Kinect frames. Everything above it (`bobik_base`, navigation, web, voice) runs unchanged | End-to-end tests of the whole workstation stack. Also lets the TK1 ↔ workstation link be tested with injected latency and packet loss |
| **4. Gazebo simulation** (gz + ros_gz) | The URDF from the CAD dimensions with 3 swerve casters, a lidar with XV-11 characteristics (5 Hz, 360 pts, noise), and a depth camera with Kinect characteristics, in a world built from the saved home map (`maps/place.pgm`) | Developing mapping, navigation to named places, VLM and voice commands |
| **5. Record and replay** | Raw logs or rosbags recorded on the real robot, replayed into layers 1–4 | Regression tests with real data, and calibrating the simulation against reality |

Principles:
- The simulation is deliberately *not ideal*. It uses the measured errors (rear caster slip, missed ticks, steering lag), so code that works in simulation has a good chance on the robot.
- A switch selects real or simulated hardware. The rest of the stack does not know the difference.
- Scenario tests (for example "go to kitchen" in Gazebo, run headless) are added to CI once Phase 5 starts.

Order: layers 1 and 3 in Phase 1–2, layer 4 by Phase 4, layer 2 together with the firmware rewrite, and layer 5 from the first real test drives.

## 4. Risks and mitigations

| Risk | Mitigation |
|---|---|
| Mainline kernel on the TK1 misses something we need (UART, USB quirks) | SD card install, eMMC fallback. The USB-only design avoids board-specific UART pins |
| TK1 CPU too weak for Kinect streaming plus compression | Lower the frame rate or resolution, or send depth only. Measure in Phase 1 |
| Drive mechanics need deeper rework than new drivers and encoders | Decide in the mechanics thread before buying Phase 3 parts |
| Budget overrun | Phase 3 parts are bought in priority order: drivers, encoders, IMU, hub, then lidar |
| Battery health after 3 years of storage | Check the cell voltages and the BMS in Phase 0, and run on mains power by default |

## 5. Open decisions

- Transport between TK1 and workstation: keep ZeroMQ (simple, proven here) or move to Zenoh, which ROS 2 supports natively through `rmw_zenoh`.
- Exact motor driver and encoder parts, after the mechanics thread.
- Keep the XV-11 or buy a new lidar.
- Navigation stack for M2: a simple custom planner or Nav2.

## 6. Follow-ups from the 2026-12 bring-up

### 6.1 Fault reporting by voice (end-to-end path still to be built)

The robot shall say out loud when something is wrong. Voice output is connected to ROS at the high level.

| Step | Where | State |
|---|---|---|
| 1. Detect the fault and send it in the sensor stream: `ERROR_MSG` (type 6), `{code, detail, seq, 0}`, sent in 3 consecutive frames. Code 1 = drive stall, detail = wheel mask (bit 0 FL, 1 FR, 2 R) | Arduino | flashed 2026-12-05; motors-off test passed (`ERROR_MSG` received on the Jetson) |
| 2. Decode it, write it to the driver log, forward it over ZeroMQ (new group, e.g. `error`) | `bobik_driver` | to do |
| 3. Publish it in ROS 2 (topic and central log `/rosout`, or `/diagnostics`); remove duplicates by `seq` | `bobik_bridge` / `bobik_base` | to do |
| 4. Turn it into a Czech sentence and speak it (TTS, see Phase 6) | ROS high level | to do |
| 5. Play it on the robot's speaker | Jetson audio | to do |

Until step 2 is done the current driver only logs "Unknown message type 6" and may misread the rest of that serial buffer.

### 6.2 Operating mode: operations / development

- Operations (default): the lidar spins whenever the robot is powered, also when standing still.
- Development: the lidar is stopped to keep the bench quiet.
- Today the mode is stored in the Arduino EEPROM and switched with `scripts/jetson/set_mode.py ops|dev` (`MODE_CMD`, type 2).
- To do: report the current mode in the sensor stream and show/announce it at the high level, so that a forgotten development mode is noticed (no scans for navigation); allow switching from ROS without stopping the driver.
