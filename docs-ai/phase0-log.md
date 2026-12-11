# Phase 0 Log (bring-up and baseline)

Chronological record of what was done and measured during M0. Facts about the hardware belong in [hardware/](hardware/); this file is the history. Plan: [plan.md](plan.md#phase-0--bring-up-and-baseline-no-purchases).

## 2026-11-23

**Battery**
- Pack voltage 13.6 V (about 3.4 V per cell) after 2–3 years of storage. Looks like new, no swelling. See [hardware/electrical.md](hardware/electrical.md#battery-state-2026-11-23).
- First charge through the robot's own charge path (adapter → manual switch → Arduino relay → battery), supervised by hand. After about 30 min: 15.8 V unloaded. Real capacity and BMS behaviour at full are still to be determined.

**Jetson first boot**
- Powered from the 230 V adapter, WiFi only, at 192.168.1.21. SSH with key works as user `ubuntu` (host `tegra-ubuntu`).
- System: Ubuntu 14.04.6, kernel 3.10.40-grinch-21.3.4, L4T R21.3, 1.9 GB RAM (350 MB used), eMMC 14.7 GB (root 14 GB, 39 % used), temperatures 25–29 °C. `bobik_driver` starts on boot (upstart job `bobik`).

**Backup of the eMMC**
- Full image of `/dev/mmcblk0`, taken over WiFi with `dd | gzip -1`, with `bobik_driver` stopped during the backup and started again afterwards.
- File: `~/backups/bobik/tegra-emmc-2026-11-23.img.gz` on the workstation (3.4 GB compressed, 15,758,000,128 bytes uncompressed, `gzip -t` OK). SHA-256 in `tegra-emmc-2026-11-23.img.gz.sha256`: `3dedb668dc528535130c4ce60d90c1961f11268939b5a8f9ac29aaf0098b3369`.
- Taken from the running system, so the root file system may be slightly inconsistent. Restore with `zcat … | sudo dd of=/dev/mmcblk0` from a recovery boot. Not yet tested.

**Findings on the compute platform (2026-11-23)**
- Jetson TK1 right now: **no CUDA toolkit and no OpenCV installed**. `libfreenect` is built (`~/libfreenect/build/bin`: freenect-camtest, freenect-regtest, freenect-glview, fakenect-record, …). USB: a QinHeng HL-340 USB-serial adapter (XV-11 lidar); the Kinect is not connected yet. `nproc` shows 1 (the TK1 keeps cores off when idle), CPU at 1.8 GHz.
- Workstation `ha`: ASUS MINIPC PN50, AMD Ryzen 5 4500U (6 cores, Zen 2, 15 W class), 30 GB RAM, Radeon Vega (Renoir) iGPU, no NVIDIA GPU, Realtek gigabit Ethernet, no WiFi card listed by `lspci`. 78 % / and 89 % /home full. Not an option for the robot itself (it is the workstation), but the PN50 class is a candidate type for an onboard computer: x86, runs ROS 2 and libfreenect, no CUDA, needs 19 V (battery is 13–16.8 V, so a boost converter).
- Jetson Orin Nano Super dev kit: NVIDIA list price went $249 → $399 in July 2026 (DRAM costs), backorder. Honza sees $560 at retail. That is above the whole 10,000 CZK budget. Sources: cnx-software 2026-07-22, notebookcheck.
- Decision tendency (Honza): stay on the old L4T system for now, connect Kinect (or any camera) as soon as possible and explore on-board feature extraction. Idea: run visual orientation (keypoints) on the robot and send only detected features to navigation, to cut WiFi traffic. Keep the CUDA option open: CUDA is not installed, so save the CUDA 6.5 and OpenCV4Tegra packages for L4T R21 before the archive disappears.

**Decisions and preferences (Honza, 2026-11-23)**
- No powered USB hub. Earlier, connecting the Kinect straight to the Jetson's USB port filled the USB bus and caused transfer errors. To be investigated when the Kinect is connected (controller, isochronous bandwidth, depth-only or lower RGB, other port).
- Security is not a concern (robot only on the local network).
- Time limit for fighting old tools is counted in problems, not days: no pushing through at any cost.
- A different workstation would be bought separately, so the PN50 stays as the workstation.
- Wanted: CUDA to take load off the CPU (feature extraction). Possible later replacement of the Arduino Mega by something faster but still real-time (Teensy 4.1 class, or the Circle bare-metal library on a Raspberry Pi).
- Price check 2026-11: NVIDIA raised Jetson prices in July 2026 (Orin Nano Super kit $249 → $399, Jetson Nano module $99 → $199 and the 4 GB Nano kit is being discontinued). Raspberry Pi 5 prices went up three times since December 2025, Orange Pi 5 (RK3588S) is about $200–270 with volatile prices. Teensy 4.1 is about $32–36.

**Kinect v1 first test (2026-11-23, old L4T system, `freenect-camtest`, 40 s)**
- Detected: Xbox NUI Camera (045e:02ae, 480M), Audio (02ad, 480M), Motor (02b0, full speed). The Kinect hangs on the Jetson's full-size USB-A port, which is behind an NEC 3-port high-speed hub on controller `tegra-ehci` (bus 2). **All three USB controllers in this kernel are `tegra-ehci` (USB 2.0, 480 Mbit/s); there is no xHCI/USB 3.** The blue port is therefore USB 2 here. The XV-11 USB-serial (CH340) is on bus 3, a separate controller.
- Result at 640×480, both streams: **video 1180 frames and depth 1176 frames in 40 s (about 29.5 fps each, timestamps 30 fps)**. Packet loss is low: depth 9 lost packets in 875 frames (0.01 per frame). Bursts of lost packets or "Invalid magic" occurred at stream start, once about 29 s in, and at shutdown. No sustained failure.
- Load: `freenect-camtest` (receive and unpack only, no processing) takes about 55–70 % of one core; total CPU about 60 % user + 19 % system while `bobik_driver` was also running. The TK1 keeps cores offline when idle (`nproc` = 1, `/proc/cpuinfo` lists 4). Little headroom for per-frame processing on one core, so core hotplug/governor has to be checked.
- The kernel module `gspca_kinect` is loaded and binds the camera interface (`/dev/video0`). libfreenect detached it by itself and worked.

**Kinect modes and CPU settings (2026-11-23)**
- libfreenect (v1 driver) offers video only at 640×480 and 1280×1024; **there is no 320×240 mode**, and depth is 640×480 only. Lower resolutions have to be made by downscaling in software. YUV/RGB-converted video modes at 640×480 run at 15 fps in the mode table; Bayer/IR modes run at 30 fps.
- CPU: cpufreq governor `interactive` (available: interactive, conservative, ondemand, powersave, userspace, performance), max 2.32 GHz. cpuquiet governor `runnable` keeps cores 1–3 **offline** when idle (cpu0 online, cpu1–3 offline at the time of the check). Candidate runtime change for tests: governor `performance` and cpuquiet off. Reverts at reboot.

**Packages for the CUDA door (2026-11-23)**
- Both packages are still downloadable from NVIDIA (`developer.download.nvidia.com`, page "Linux For Tegra R21.3" lists them with md5): CUDA 6.5 Toolkit for L4T R21.3 (`cuda-repo-l4t-r21.3-6-5-prod_6.5-42_armhf.deb`, 566 MB, md5 7652f8afcd01e5c82dc5c202a902469a) and OpenCV4Tegra 2.4.10.1 for L4T 21.x (`libopencv4tegra-repo_l4t-r21_2.4.10.1_armhf.deb`, 20.6 MB, md5 830eb30bbf6d5dbaa43358f14fc6139b).
- Saved on the workstation in `~/backups/bobik/packages/` with checksums. Known problem from the NVIDIA forum: apt may reject the local CUDA repo because of a weak SHA1 signature ("Broken CUDA repo for L4T 21.3").

**CUDA 6.5 and OpenCV4Tegra installed on the Jetson (2026-11-23)**
- What was changed on the Jetson: installed `cuda-repo-l4t-r21.3-6-5-prod` and `libopencv4tegra-repo` (NVIDIA local apt repos, their GPG keys added with `apt-key`), then `cuda-toolkit-6-5` (nvcc 6.5.35, samples, docs), `libopencv4tegra` and `libopencv4tegra-dev` 2.4.10.1 (apt also pulled in fakeroot and a few dev libs). User `ubuntu` was added to group `video` (needed for /dev/nvhost-*; without it `deviceQuery` returns error 38 "no CUDA-capable device"). Package files are in `~/packages`, a built `deviceQuery` in `~/cudasamples`. Disk: 7.2 GB used, 5.8 GB free.
- No SHA1 problem with the CUDA repo. The `apt-get update` errors about the deadsnakes PPA (403) are old and unrelated.
- **`deviceQuery` passes: GK20A, compute capability 3.2, 192 CUDA cores, 852 MHz, 1889 MB shared memory, CUDA 6.5.** `nvcc` needs `-ccbin g++-4.8` because the default `gcc` is the self-built gcc 9.4; `nvcc` is not in PATH yet (`/usr/local/cuda-6.5/bin`).
- Runtime CPU changes (lost at reboot): governor `performance`, cpuquiet disabled, cores 1–3 online, all four at 2.32 GHz. Not made persistent yet.

**Kinect test 2 with all cores at 2.32 GHz (`freenect-camtest`)**
- About 29.6 fps for both video and depth (889 video, 890 depth frames in about 30 s), **0 lost packets**.
- `freenect-camtest` now takes only **about 20 % of one core**, and total CPU is about 5 %. The 55–70 % of the first test was caused by the `interactive` governor and the idle cores, not by the Kinect. `bobik_driver` idles at about 1 %.

## Leap Motion vs Kinect (2026-11-23, answer from knowledge, not measured)

- Honza has an old Leap Motion Controller (v1) that gets warm when on. Question: could it replace the Kinect as a 3D sensor?
- **No, not as a Kinect replacement.** It has two IR cameras (stereo, baseline about 40 mm) and three IR LEDs, but it is built for hand tracking at roughly 2.5-60 cm (up to about 80 cm), with a wide ~150 deg field of view. Stereo depth from such a short baseline is useless beyond about 1 m. Kinect v1 gives a real structured-light depth map at 0.5-4.5 m (640x480, 30 fps), which is what navigation and obstacle detection need.
- The heat is normal (LEDs plus the onboard processor); it is not a sign of a better sensor.
- The software side is worse too: the official SDK gives hand/finger tracking and raw IR images, not a depth map or point cloud. Linux support of the SDK is limited (estimate, not verified) and would be hard on the ARM Jetson TK1.
- Possible niche use: close-range hand gestures at the robot (mounted on the head or body, facing the person). This is an optional idea, not part of the plan.
- Better depth upgrade candidates, if the Kinect v1 is ever replaced: Intel RealSense D4xx or an OAK-D (both USB 3; the TK1 has only USB 2, see the USB note above).

**Kinect recording and feature detection benchmark (2026-11-23)**
- Recording `table-static-1`: Kinect lying on the table, static scene, 10 s with `fakenect-record` into `/dev/shm` (RAM disk). 289 RGB frames (PPM, 640×480×3, 921,615 B each), 286 depth frames (PGM, 16-bit, 614,417 B), audio chunks, `INDEX.txt` and `device.json` (calibration). About **46 MB/s** of raw data (1.5 MB per frame pair at 30 fps), more than the USB rate I first estimated. Saved on the workstation as `~/backups/bobik/kinect/table-static-1.tar.gz` (210 MB, `gzip -t` OK). The copy in `/dev/shm` on the Jetson disappears at reboot.
- Benchmark `scripts/jetson/feat_bench.cpp` (OpenCV4Tegra 2.4.10.1, `cv::FAST`, `cv::ORB` 500 features, `cv::gpu::FAST_GPU`, `cv::gpu::ORB_GPU`), 200 frames from that recording, performance mode, single thread, GPU numbers include upload and download. Build: `g++-4.8 -O2 feat_bench.cpp -o feat_bench $(pkg-config --cflags --libs opencv) -L/usr/local/cuda-6.5/lib`, run with `LD_LIBRARY_PATH=/usr/local/cuda-6.5/lib`.

| Test | Mean per frame | Rate | Keypoints |
|---|---|---|---|
| FAST, CPU, 640×480 | 0.98 ms | ~1020 fps | 364 |
| ORB 500, CPU, 640×480 | 27.2 ms | 36.7 fps | 500 |
| ORB 500, CPU, 320×240 | 9.1 ms | 110 fps | 410 |
| FAST, GPU, 640×480 | 2.4 ms | 417 fps | 364 |
| ORB 500, GPU, 640×480 | 55.2 ms | 18.1 fps | 500 |

- **The GPU was slower than one CPU core for FAST and ORB.** Caveats: the GPU clock was not locked (it may scale down), the CUDA 6.5 / OpenCV 2.4 `gpu` ORB is old, transfers are included (the TK1 has unified memory and zero-copy could be used), and only one static scene was tested. The test is therefore not final for the CUDA question. Heavier jobs (descriptor matching, optical flow, dense processing) are not measured yet.
- **Correction (same day):** during that first run the GPU was at its **minimum clock of 72 MHz** (`/sys/kernel/debug/clock/gbus/rate`), so the GPU numbers above are not valid. See the second benchmark below.
- `scripts/jetson/perf-mode.sh on|off` switches CPU performance mode and now also locks the GPU clock at 852 MHz (runtime only; `override.gbus` in debugfs).

**Benchmark 2: CPU time and concurrency, GPU clock locked at 852 MHz (2026-11-23)**
`scripts/jetson/feat_bench2.cpp`, 60 frames of `table-static-1`. "CPU" = CPU time of the process while the call runs. GPU numbers include upload and download. The CUDA wait mode (default or blocking sync) made no difference.

| Operation | CPU only: wall / CPU | With GPU: wall / CPU | CPU time saved |
|---|---|---|---|
| ORB 500 (640×480) | 26.2 / 26.2 ms | 40.6 / 33.3 ms | none (worse) |
| FAST | 1.0 / 1.0 ms | 1.6 / 1.0 ms | none |
| Match 500×500 Hamming | 4.5 / 4.5 ms | 2.0 / 0.36 ms | **92 %**, 2.3× faster |
| LK optical flow, 400 points | 10.0 / 10.0 ms | 7.5 / 3.3 ms | **67 %**, 1.3× faster |

Concurrency (10 s each, 4 cores): one CPU ORB thread 38.6 fps; GPU ORB thread alone 25.2 fps using 81 % of a core; CPU thread and GPU thread together 37.4 + 23.5 fps (**CPU and GPU do run in parallel**, the CPU thread loses only 3 %); two CPU threads 37.9 fps each.
- OpenCV 2.4 `ORB_GPU` still burns about 80 % of a core, so it does not free the CPU. Descriptor matching and sparse optical flow do offload most of their CPU time.
- Example at 30 fps with 500 features (ORB + match + LK): CPU only about 40.5 ms per frame (about 1.2 cores); ORB on CPU with match and LK on GPU about 29.6 ms (about 0.9 core). A saving of about a quarter to a third of a core. The CPU-only variant already fits in the four cores. Matching cost grows with the square of the feature count, so the GPU gains more with more features.

## Leap Motion as end-effector camera and gestures (2026-11-23, answer from knowledge, not measured)

- Honza: the human-robot communication still has to be solved; finger gestures should not be ruled out, but a simpler solution may come first. When the arm is finished, a camera on the end-effector will be needed. Is Leap suitable?
- **Range fits, everything else is weak.** Its working range (about 2.5-60 cm) is the range a gripper camera cares about, and a 40 mm stereo baseline gives usable depth at roughly 10-40 cm. Against it: IR-only grayscale (no colour, so no object recognition by colour or VLM), strong pulsed IR LEDs that can saturate on shiny close objects, a heavily distorted wide-angle image that needs its own calibration, a vendor service that is hard to run on the ARM TK1, and raw images are not a depth map (stereo would have to be computed by us). Size is about 80x30x11 mm, so it is not tiny on a small gripper.
- **Verdict:** not recommended as the end-effector camera. It would only make sense as an experiment, because Honza already owns it and it costs nothing.
- Better candidates for a wrist camera (not verified, prices not checked): Intel RealSense D405 (made for 7-50 cm, RGB + depth, USB 3), a small OAK-D Lite / OAK-D SR, or a plain small USB RGB camera (endoscope or ArduCam style, USB 2 friendly) plus a ToF distance sensor such as VL53L5CX. The plain RGB camera is the cheapest and works with the TK1's USB 2.
- Simpler communication ideas to compare with gestures (not decided): phone/web UI (already planned), voice commands (planned), a few coarse gestures from the Kinect body skeleton or the RGB image (raised hand, pointing), ArUco/QR cards shown to the camera, physical buttons on the robot. Leap finger gestures stay as an optional later experiment.

## Power consumption check (2026-11-23)

- Question: can the Jetson report its own power draw? Checked read-only over SSH (run in the tmux session `bobik`).
- **No onboard power sensor.** The `ina3221x` driver is registered in the L4T kernel, but no device is bound to it. I2C address 4-0040 on bus 4 is the AS3722 PMIC, not an INA3221. `hwmon` only has thermal sensors (MEM-therm, PLL-therm, Tboard_tegra, Tdiode_tegra).
- `~/tegrastats` works but on TK1 it only shows RAM, CPU load, VDE and EDP limit, with no power figures.
- So the current draw has to be measured outside the Jetson: a USB/DC inline power meter on the 230 V adapter output (or a smart plug), or a shunt/INA219 on the battery line. Until then only estimates are possible. Not decided.

## 2026-12-04

**Arduino checked over USB (robot powered off, Mega on USB only)**
- Background (2026-11-23): `motor_test.py` reached `bobik_driver`, which wrote the command to `/dev/ttyTHS1`, but the wheels did not move and no data from the Arduino was seen (checked with `strace`).
- The Mega is a CH340 clone: `/dev/serial/by-id/usb-1a86_USB2.0-Serial-if00-port0` on the workstation. Signature 0x1e9801 (ATmega2560).
- Backup of flash and EEPROM: `~/backups/bobik/arduino/mega-*-2026-12-04.hex`.
- **The flash already holds the current firmware:** the first 25,010 bytes are identical to the build of `bobik_arduino` 98086de. Nothing was flashed. The missing/old firmware hypothesis is rejected.
- USB debug output (9600 baud, 20 s) shows `Enabling DMP...`, so `setup()` runs and the IMU initialises. Whether `loop()` keeps running is not verified (it only writes to Serial3).
- Next suspect: the Serial3 - level shifter - Jetson UART path. Test: power the robot (motor switch off), stop `bobik_driver`, read `/dev/ttyTHS1` directly at 19200 baud.

**UART test with a temporary diagnostic sketch (robot powered, motor switch off)**
- With the original firmware, a direct 10 s read of `/dev/ttyTHS1` (driver stopped) gave 0 bytes.
- Diagnostic sketch (sends a line on Serial3 every second, reports received bytes on USB): the Mega loop ran and `JETSON\n` from the Jetson arrived intact (7/7 bytes). The Jetson received 0 bytes.
- **Jetson -> Mega works, Mega -> Jetson is broken** (Mega pin 14 TX3 - level shifter - J3A2 pin 65).
- Since commands can reach the Mega, the broken return path does not by itself explain why the wheels did not move on 2026-11-23. Check motor power (relay, red switch) separately.
- Original firmware flashed back afterwards.

**Motor power (red switch on)**
- `motor_test.py` 0.1 m/s: wheels did not move, LEDs on the H-bridges blinked, so control signals reach them.
- L298N VM to GND measured 0.26 V: no motor supply. No software control of the motor relay found in firmware or driver (`motor_relay` is a stub). Next: trace VM back through the 11 V step-down and the relay.

- Later the same day: `MOTOR 16V` rail on the power distribution board measured 0.26 V, so the supply is already missing at the board (relay, its control or its feed). The LEDs of the three step-downs are dark (not known whether they have LEDs). Board photo: [hardware/electrical.md](hardware/electrical.md#power-distribution-board).

**Motor power fixed, wheels drive**
- Cause: bad contact on the connector from the motor (red) switch to the power distribution board. The relay between `ALL TIME 16V` and `MOTOR 16V` has `+`, `-`, `S` signal pins; `S` gets 5 V from the Arduino bus.
- `motor_test.py` 0.1 m/s: only FR turned, slowly (likely too low PWM, about 55/255, by reading the firmware; not measured).
- `motor_test.py` 0.25 m/s, 2 s: **all three wheels turned forward** (wheels in the air). Steering did not move.
- Still open: Arduino -> Jetson UART (Mega pin 14), steering test, driver service was once found stopped for unknown reason.

**Steering test and UART recheck**
- `scripts/steer_test.py 0.1 3` (left 90, straight, right 90, straight): casters steered as expected; FR wheel turned a bit more than the others.
- `/dev/ttyTHS1` read again with the original firmware: still 0 bytes. Honza confirmed the level shifter is in place (4 wires on the Jetson side).
- Next: temporary sketch toggling TX3 (pin 14) slowly, trace with a multimeter: pin 14, shifter HV, shifter LV, J3A2 pin 65. Motor red switch off during that test. Jetson was shut down with `poweroff`.

**Arduino -> Jetson link fixed**
- Cause: the TX3 (Mega pin 14) wire was loose.
- `/dev/ttyTHS1` with the original firmware: 10,908 bytes in 10 s (about 1.1 kB/s, consistent with 20 frames/s). Frame content and CRC not checked yet. `bobik_driver` restarted.

**Wheel tick sensors**
- One IR slot sensor had fallen off (FR, re-glued by Honza).
- `scripts/jetson/tick_test.py 0.25 4` (run on the Jetson with the driver stopped), wheels in the air. Ticks/s FL / FR / R: before the fix 153 / 13 / 168, after 124 / 111 / 129. Nominal for 0.25 m/s is about 155.
- All wheels were slower in the second run; cause unknown (open-loop speed; battery voltage not checked).
- Arduino frames decode correctly at 20 Hz; steering angles at rest within 0.4 deg of zero.

**Speed sweep and command timing (wheels in the air)**
- Sweep 0.15-0.40 m/s, 2 x 8 s each, commands about every 55-60 ms: large scatter between identical runs, little increase above 0.25 m/s. Log: `~/backups/bobik/tests/tick-sweep-2026-12-04.log`.
- A/B 0.2/0.3/0.4 m/s, command period 50 ms vs 25 ms (`tick-period-ab-2026-12-04.log`). Ticks/s averaged over two runs, FL / FR / R:
  - 0.20: 50 ms 114 / 116 / 126; 25 ms 243 / 242 / 274 (nominal 124)
  - 0.30: 50 ms 181 / 175 / 194; 25 ms 256 / 271 / 307 (nominal 186)
  - 0.40: 50 ms 185 / 175 / 199; 25 ms 235 / 278 / 316 (nominal 248)
- Command timing strongly affects wheel speed. Explanation from the code (`Caster::clean_afer_execute`): the drive target is cleared every 50 ms frame; a frame without a new command brakes and restarts the PWM ramp.
- With regular commands the open-loop drive runs well above the commanded speed at low settings.
- R wheel reads about 10-15 % more than FL/FR. FL lagged FR at 0.4 m/s with 25 ms. Motor vs sensor cause not separated.
- `tick_test.py` now sends every 25 ms by default.

**Command timeout in the firmware (built, not yet flashed)**
- Correction: the earlier statement that the Arduino keeps driving after the stream stops was wrong. The original firmware cleared the drive target every 50 ms frame; only the steering target persists.
- Change agreed with Honza: keep the stream semantics. The drive target is now held between frames and cleared after 2 missed messages (`CMD_PERIOD_MS` 50, timeout 125 ms, stop within about 175 ms; Honza's maximum is 200 ms). Streams slower than about 10 Hz will stutter.
- Rate: nothing in the repos publishes `cmd_vel` periodically; Nav2 is configured with `controller_frequency: 20.0`.
- Original firmware: `~/backups/bobik/arduino/firmware-98086de-original.hex`. The change is not committed.

- Flashed. The first (incremental) build hung at boot (no USB output, no frames); a **clean** build of the same source boots and sends frames. Always run `pio run -t clean` after header changes. Motion test of the new timeout still pending.

**Command timeout verified (wheels in the air, 0.15 m/s, commands about every 55-60 ms)**
- Run with zero stop: ticks/s FL / FR / R 120 / 145 / 175.
- Run with the stream cut and no zero: last tick seen 0.10 s after the observation started. Timeout works.
- **FL gave 0 ticks in the whole second run** (475 in the first). Not yet known whether the wheel or only the sensor stopped.

**FL dropouts: low-power start**
- 5 x 3 s at 0.15 m/s: FL gave 0 ticks in 2 runs (whole run), 133-159 ticks/s in the other 3.
- 5 x 3 s at 0.20 m/s: FL ran in all 5, ticks/s FL 203-210, FR 210-214, R 232-242.
- Honza's explanation: FL was binding and did not start at low power. Consistent with the data. Keep the minimum test speed at 0.20 m/s until there is closed-loop speed control.

## 2026-12-05

**Wheels lubricated; drive mechanics assessment (Honza)**
- Silicone spray did not help much: the 90-degree gear stage and the bearings are not the problem.
- The main problem is backlash, in the 90-degree gear and especially in the gearbox inside the motor.
- Decision: no mechanical rework for now. If backlash or unreliable wheel control (including PID) turns out to be the weakest point, the casters may be redesigned from scratch, including buying better motors.

**Tick verification against video (wheels in the air, 0.20 m/s, 12 s, commands every 50 ms)**
- Ticks (drive + after stop) FL / FR / R: 3008 / 2585 / 3017.
- FR revolutions counted by Honza from video: 11.6. That gives 223 ticks/rev against 240 nominal (CAD `PolarPattern002`: 120 slots), 7 % low. One measurement only.
- Possible causes, not separated: missed edges; coast ticks after zero are multiplied by 0 in the firmware (`last_frame_ticks_dir`); counting error.
- The first attempt did not move: motors off, and the rear caster had been turned 83 degrees by hand.

- FL and R filmed the same way (separate runs). Coast after stop about 0.1 rev on each wheel, included below.

| Wheel | Ticks | Revolutions (video) | Ticks per rev | vs 240 |
|---|---|---|---|---|
| FL | 3089 | 13.35 | 231 | 96 % |
| FR | 2585 | 11.7 | 221 | 92 % |
| R | 3059 | 12.9 | 237 | 99 % |

- Conclusion: ticks are good enough for slow speed correction. Use per-wheel ticks/rev (one measurement each). At a 0.20 m/s command the wheels really run at roughly 0.4 m/s in the air.

## Next session (agreed 2026-12-04)

1. Honza lubricates the wheels with silicone spray (keep it off belts, slotted discs and IR sensors).
2. Verify ticks independently: tape mark on each wheel, run one direction about 12 s, count revolutions (video) and compare with `ticks / 240`.
3. Closed-loop wheel speed in the firmware: calibrated feed-forward PWM, slow and limited tick correction over several frames, short kick on start, disable correction for a wheel that gives no ticks; keep the command-stream behaviour.
4. First floor drive; check the Nav2 `/cmd_vel` -> `bobik_bridge` -> driver path.
- Uncommitted: firmware change in `bobik_arduino`, new scripts and docs in `bobik_robot`.

## Next

- Test Kinect (libfreenect, already on the Jetson) on the old system.
- Verify sensor data from the Arduino (casters, ticks, IMU), add a command watchdog, run the old stack once.
- Baseline per subsystem, then the square test.

### 2026-12-05 – Existing correction coefficients (checked before writing the regulator)

- `bobik_arduino`: **no** drive correction coefficients, neither in the code nor found in the history search. Nominal 240 edges/rev, diameter 0.123 m. (Steering `zero_position` per caster is a calibration, not touched.) Raw ticks in today's test are therefore unaffected by earlier calibration.
- `bobik_bridge/src/bobik_bridge.cpp`: `REAL_WORLD_COEF_A/B/C` = 1.028 / 1.028 / 1.15 (FL / FR / R), "adjusting for real world measurements", used **only in odometry**. Introduced in 00d61a3 (2022-07-08); before that a single 1.077.
- **Correction of the tick table:** firmware drops coast ticks (direction 0 after zero command), so ticks must be compared with revolutions *without* the ~0.1 rev coast. I had added it. Assumes the video counts (13.25 / 11.6 / 12.8) exclude coast.

| Wheel | Ticks | Revs | Ticks/rev | Implied coef (240 / t) | Bridge coef |
|---|---|---|---|---|---|
| FL | 3089 | 13.25 | 233 | 1.03 | 1.028 |
| FR | 2585 | 11.6 | 223 | 1.08 | 1.028 |
| R | 3059 | 12.8 | 239 | 1.00 | 1.15 |

- Single in-air measurement per wheel; the 2022 coefficients may also include floor effects (unknown how they were measured). R disagrees clearly. A measured straight floor drive should decide.

### 2026-12-05 – Honza's clarifications on coefficients (supersedes the table above)

- Bridge `REAL_WORLD_COEF_*` were measured by Honza: real 5 m forward drive on the floor, coefficients derived from ticks (so they include floor effects).
- Today's video revolution counts **included** the ~0.1 rev coast, so it must be subtracted:

| Wheel | Ticks | Revs without coast | Ticks/rev | Coef (240 / t) |
|---|---|---|---|---|
| FL | 3089 | 13.15 | 234.9 | 1.022 |
| FR | 2585 | 11.5 | 224.8 | 1.068 |
| R | 3059 | 12.7 | 240.9 | 0.996 |

- Decision (Honza's proposal): motor control uses these new no-load values as the best estimate, hoping extra load distributes over the wheels (influence of the other wheels can't be excluded in a floor measurement). Bridge odometry coefficients unchanged for now.

### 2026-12-05 – Requirement for wheel control (agreed with Honza)

- Setpoint is velocity; the base must do all it can to fulfil the command from above, using its fast inner loop, rather than leaving errors for Nav2 to correct through odometry.
- PI on ticks is therefore important, including catching up the missed distance, but only up to a safe limit.
- Proposed, awaiting confirmation: max debt 3 cm per wheel; limited extra catch-up speed; debt cleared on command stream stop, direction change and caster-rotation hold; slow all wheels together if one cannot keep up; stop all drive if a wheel gives no ticks for 0.5 s.

### 2026-12-05 – Wheel speed regulator written (compiles, NOT flashed yet)

Honza's decisions: (1) if a wheel can't keep up, all wheels slow down together; (2) a wheel without ticks stops the whole drive and reports an error, later spoken by the robot's speaker (prepare it in Arduino); (3) 3 cm max debt is a good first estimate. Floor slip is not a concern (good grip); caster angle sensors are absolute and reliable. Lidar is loud: stop it when not needed.

Implemented in `bobik_arduino` (uncommitted; previous uncommitted state saved in `~/backups/bobik/arduino/pre-regulator-uncommitted.diff`):
- Per-wheel regulator on float ticks/frame: feed forward + PI on missed distance (clamped to 3 cm) + slow load bias + overspeed guard; per-wheel `drive_coef` 1.022 / 1.068 / 0.996. Never drives in reverse to brake.
- Common `drive_scale`: start ramp, and slow down of all wheels when one can't keep up.
- Stall (0.5 s no ticks, >=5 expected): drive stops, latched until commands stop or ask for zero. Message `ERROR_MSG` = 6: {code 1, wheel mask, seq, 0}, 3 frames. **Driver does not decode it yet** (logs "Unknown message type"); speech is to be done above.
- Fixed `speed_cap` (took max instead of min of the ratios).
- Lidar: off after boot, on with any non-zero drive command, off after 5 min idle; new `LIDAR_CMD` = 2 (`FA 02 on 0`). **Driver/bridge don't send it yet**, needed before Nav2/SLAM can get scans without driving first.
- Constants moved to `lib/robot/robot_defines.h`; gains and `ff_pwm0` / `ff_pwm_per_tick` are ESTIMATES. Host simulation (simple motor model, not the robot): stable, lag about 1 mm.
- Open: `bobik_driver` source says 115200 baud while the Arduino uses 19200; check what runs on the Jetson before changing the driver.
- Next: PWM sweep with the currently flashed (open-loop) firmware to calibrate feed forward, then flash.

### 2026-12-05 – Error channel and operating mode (supersedes the lidar rule above)

- Honza: voice output will be connected to ROS at the high level; the firmware only reports faults over the sensor channel. Logging on the Arduino itself is useless (debug print removed). Voice path described in plan.md 6.1.
- Honza: the lidar must not depend on movement; a standing robot in use may need it. Distinguish development vs operations.
- Implemented: mode in EEPROM address 0 (0xD5 = development, anything else = operations), `MODE_CMD` (`FA 02 <0 ops|1 dev> 00`), new `scripts/jetson/set_mode.py` (not yet on the Jetson). Idle timeout removed. Compiles, not flashed.

### 2026-12-05 – Feed-forward sweep (wheels in air, old open-loop firmware, 4 s per step, 50 ms commands)

Mean ticks per 50 ms frame after 1 s. PWM derived from the old code (int ticks mapped 0..14 -> 0..255, 25 % ramp ends 1 below target).
Raw log: `~/backups/bobik/tests/sweep-ff-2026-12-05.log`.

| Command m/s | PWM | FL | FR | R |
|---|---|---|---|---|
| 0.07 | 35 | 0 | 0 | 0 |
| 0.10 | 53 | 0 | 4.82 | 0 |
| 0.14 | 71 | 0 | 8.13 | 9.58 |
| 0.17 | 90 | 10.44 | 9.77 | 11.66 |
| 0.20 | 108 | 13.15 | 11.42 | 13.27 |
| 0.26 | 144 | 14.87 | 12.35 | 14.67 |
| 0.33 | 181 | 14.63 | 13.48 | 15.43 |

- Break-loose PWM differs: FL 72..90, FR <= 53, R 54..71. Speed saturates around 15 ticks/frame (about 0.48 m/s unloaded); 0.4 m/s (12.4) leaves little reserve for FR, floor load not measured yet.
- Config (estimates fitted to few points): ff FL 25 + 6.3*t, FR 21 + 7.1*t, R 20 + 5.8*t; start_pwm 95 / 70 / 80.
- Added start kick (2+ frames without tick and >= 5 ticks behind). Stall is counted only while behind. Simulated with these curves: mean speed within 2 % for 0.03..0.3 m/s, no false stall, blocked wheel detected; with +30 PWM load, 0.03 m/s is jerky (stick-slip).
- Build copied to `~/backups/bobik/arduino/firmware-regulator-2026-12-05.hex`. Not flashed yet.

### 2026-12-05 – Regulator firmware flashed

Flashed and verified over USB (27342 bytes), healthy boot message. Previous firmware saved as `~/backups/bobik/arduino/flash-before-regulator-2026-12-05.hex`. Not yet tested with motors. `tick_test.py` now prints expected ticks and fault messages.

### 2026-12-05 – Test 1 with regulator firmware: motors off (PASS)

`tick_test.py 0.2 3 0.05` with motor power off: no ticks, `FAULT code 1 wheel mask 7 seq 1` received on the Jetson serial link. Lidar spins after power-up (operations mode). `tick_test.py`, `set_mode.py` copied to `~` on the Jetson. Log: `~/backups/bobik/tests/stall-motors-off-2026-12-05.log`.

### 2026-12-05 – Test 2 (motors on, wheels in air): interrupted, Jetson went unreachable

`~/backups/bobik/tests/regulator-1-2026-12-05.log`. At 0.03 m/s all wheels moved, no fault, coast after stop 0..1 tick.

| Wheel | Mean ticks/frame after 1 s | Expected | Per frame min..max | First tick |
|---|---|---|---|---|
| FL | 0.85 | 0.91 | 0..6 | 0.59 s |
| FR | 0.85 | 0.87 | 0..2 | 0.48 s |
| R | 0.81 | 0.94 | 0..9 | 0.59 s |

FL and R are jerky at 0.03 (max 6 and 9 ticks in a frame). During the 0.05 run the SSH output stopped and the Jetson no longer answers ARP/ping (workstation network OK). Cause unknown (power, hang, cable).

### 2026-12-05 – Cause of the Jetson dropout: kernel log flood from the Arduino UART

Read-only analysis after the power cycle. Saved: `~/backups/bobik/tests/console-ramoops-2026-12-05-hang.log` (from `/sys/fs/pstore/console-ramoops`).

Measured:
- The previous kernel was still running until about 10:25:27 UTC (last ramoops time 5882.97 s), i.e. until the power cycle. It did not panic.
- The last ~109 s of its console hold 17 547 lines, only `serial-tegra serial-tegra.1: Got overrun errors` (11 217) and `Got Break` (6 324), one per ~6 ms. `serial-tegra.1` = `ttyTHS1` = Arduino link.
- `syslog` ends at 10:17:05 followed by NUL bytes (unflushed data lost); the test run at ~10:19 is not in it.
- Boot cmdline has `console=ttyS0,115200n8`, `kernel.printk` = `4 4 1 7`, so these error messages go to the serial console.
- After reboot: 0 such errors, `ttyTHS1` at 19200.

Inferred: synchronous printing to a 115200 serial console takes ~5 ms per line, so the error flood sustained itself (late interrupt handling -> more overruns -> more messages) and starved WiFi and user space. What started the flood is unknown (candidates: port reopened between test runs with data queued; disturbance on the RX line / level shifter when motors started).

Proposed, not yet applied: `kernel.printk` console level 3 (runtime + `/etc/sysctl.d/`), so the messages stay in the ring buffer but are not printed on the console.

### 2026-12-05 – Test 2 repeated: regulator with wheels in air (completed)

Applied on the Jetson before the test (approved): `/etc/sysctl.d/60-bobik-console.conf` with `kernel.printk = 3 4 1 7` (persistence across reboot not yet verified). The Jetson copy of `tick_test.py` had 260 NUL bytes at the end from the power cut; re-uploaded.

5 s per speed, command period 50 ms, test runs detached on the Jetson. No firmware fault, no Jetson dropout, 0 serial errors during the steps (1 after `bobik` was started again). Log: `~/backups/bobik/tests/regulator-2-2026-12-05.log`.

Mean ticks/frame after 1 s (measured / expected), then per-frame min..max:

| m/s | FL | FR | R |
|---|---|---|---|
| 0.05 | 1.76 / 1.52 (0..12) | 1.35 / 1.45 (0..7) | 1.74 / 1.56 (0..9) |
| 0.10 | 3.00 / 3.04 (0..5) | 2.85 / 2.91 (0..6) | 3.17 / 3.12 (0..8) |
| 0.20 | 5.85 / 6.08 (0..11) | 5.70 / 5.82 (2..10) | 6.29 / 6.24 (3..8) |
| 0.30 | 9.07 / 9.12 (0..13) | 8.57 / 8.72 (2..12) | 9.26 / 9.35 (6..12) |

- 0.10..0.30 m/s: mean within 4 % of the target on all wheels.
- 0.05 m/s: -7..+16 % and jerky.
- Open: FL has at least one frame with 0 ticks at 0.20 and 0.30 m/s. Real hesitation or counting dropout is not known; needs a per-frame trace.

### 2026-12-05 – set_mode.py test (motors off)

`set_mode.py dev` / `ops` works: lidar serial output 1792 bytes/2 s before, 0 in `dev`, 1685 after `ops`. `bobik` is restarted by the script. Robot left in `dev`; persistence of the mode (EEPROM) and of `kernel.printk` across a power cycle not yet verified. Log: `~/backups/bobik/tests/set-mode-2026-12-05.log`.

### 2026-12-05 – XV-11 data check: lidar is fine (earlier "corrupted data" finding was a measurement error)

The first captures used `stty -F /dev/ttyUSB0 115200 ...; cat /dev/ttyUSB0`. With the CH340 and its driver on the Jetson's 3.10 kernel, a rate set before a re-open is not in effect on the adapter: this gave about 830 bytes/s of garbage (as at 9600). Setting the rate while the port is held open gives 9194 bytes/s and 417 valid packets/s (nominal about 9900 and 450). **To read this port by hand: open it first, then set the rate.**

End to end, received on the workstation (UDP :7655) from the running `bobik_driver`: `lidar_ranges` 5.0 msg/s, 258/360 values between 60 and 6000 mm (338..2978, median 752); `caster_raw` 21 msg/s, `imu` 20.8 msg/s. The remaining 102 lidar values were not examined.

Also verified after a power cycle: `dev` mode persisted (0 bytes from the lidar) and `kernel.printk` = `3 4 1 7`. Honza confirms the lidar is quiet in `dev` (only the Jetson fan is audible, accepted) and that lidar, RViz and mapping worked before (map errors from inaccurate odometry). Robot left in `dev`.

### 2026-12-05 – Per-frame tick trace, wheels in air (FL stutter)

`tick_test.py <v> 8 0.05 trace` (new `trace` option). Log: `~/backups/bobik/tests/trace-fl-2026-12-05.log`. No fault, means within 4 % of target.

Measured:
- The wheel speed dips periodically. FL at 0.20 m/s: 0 ticks for 5 consecutive frames (250 ms), twice; FL decline and recovery are gradual (e.g. 6 5 3 0 0 0 0 0 7 11 14), followed by overshoot.
- Autocorrelation period for FL and FR is one wheel revolution at both speeds (FL 0.95 / 0.96 rev, FR 1.00 / 0.95 rev; time period 1.85-1.95 s at 0.20, 1.25 s at 0.30), so it depends on wheel angle, not on time.
- FR has single zero frames about once per revolution. R: no zero frames; smooth at 0.30 (sd 0.93 tick), weaker ripple at 0.20.

Inferred, not verified: a tight spot in the FL/FR drive train (gradual slowdown), or the IR sensor losing slots in one part of the disc (FR sensor was re-glued; video counts gave FR 224.8 ticks/rev vs 240 nominal). To tell apart: watch a tape mark on the wheel at 0.20 m/s - a visible pause means mechanics.

### 2026-12-05 – Stutter confirmed as mechanical (baseline before lubrication)

Honza watched a 15 s run at 0.20 m/s (`~/backups/bobik/tests/watch-fl-2026-12-05.log`): the visible motion matched the data, the wheel always caught the same way. Cause per Honza: imperfectly machined gearing (casters were built without good tools or material, before 3D printing). The IR sensors are not the cause.

Wheel position ripple against ideal constant speed (linear drift removed, wheels in air): FL 5.9 cm peak-to-peak in the worst 2 s (rms 1.9 cm), FR 4.8 cm (1.1), R 2.5 cm (0.5). Zero/one-tick dips in 15 s: FL 12, FR 8, R 0. Effect under floor load not measured yet.

Honza's decision (2026-12-05): the gearing cannot be lubricated any better, so the test is not repeated. Expectation (estimate, to be checked on the floor): with the robot's mass loading the motors the stutter will matter less. Next: first floor drive in a small room.

### 2026-12-05 – Stream-cut stop with regulator firmware, wheels in air (PASS)

`tick_test.py <v> 2 0.05 nozero`, two runs each at 0.10 and 0.20 m/s: last tick 0.10, 0.13, 0.13, 0.11 s after the commands were cut. Log: `~/backups/bobik/tests/stream-cut-2026-12-05.log`.

### 2026-12-05 – First floor drive with regulator firmware: 0.10 m/s, 3 s, straight

Log: `~/backups/bobik/tests/floor-1-2026-12-05.log` (first attempt aborted by a bug in the angle check, robot did not move). No fault, casters stayed within 0.4 deg.

Measured ticks (drive + after stop): FL 184, FR 180, R 183, i.e. about 30 cm each with the current coefficients. First tick 0.32-0.38 s.

Speed was not constant: all three wheels together rose to 5-6 ticks/frame, fell to 1-2 for about 0.7 s and rose again (target about 3). Because it is common to all wheels it is probably not the gearing; inferred cause: the regulator oscillates with the robot's mass (it integrates the distance debt twice: `DRIVE_KI` on debt plus `DRIVE_KB` bias). Not verified.

Distance, sideways drift and rotation by tape measure: to be filled in.

Honza's observation of that drive: travelled 31 cm (tape measure; commanded 30 cm), straight; calm motion, speed not completely uniform; overall satisfied.

### 2026-12-05 – Repositories tidied, handover written

At Honza's request: bring-up work merged into `main` of `bobik_arduino` and `bobik_robot`; `bobik_driver` reset to `origin/main` (`844438e`, 19200 baud, same commit as on the Jetson, so the earlier "115200 in code" note came from a stale local copy), discarded changes saved in `~/backups/bobik/bobik_driver-discarded-2026-12-05/`. Nothing pushed. Tools kept: `scripts/sim/regulator_sim.py`, `scripts/arduino_boot_check.py`, `scripts/jetson/floor_test.sh`, `scripts/jetson/lidar_check.py`. Handover: [plan.md](plan.md) section 0.

### 2026-12-05 – Drive from the workstation through `bobik_driver`, wheels in air: 0.10 m/s, 3 s (PASS)

First drive with the regulator firmware through the full path workstation -> UDP :7654 -> `bobik_driver` -> Arduino (`scripts/motor_test.py 0.1 3`, 20 Hz). Recorded from `caster_raw` on the workstation with the new read-only `scripts/caster_watch.py`. Log: `~/backups/bobik/tests/driver-air-0.1-1230.csv`.

- `caster_raw` frames: max gap 72 ms, no dropouts.
- First tick about 0.1 s after the first command; wheels at 0 in the first frame after the explicit zero (stop works).
- Tick sums FL 178 / FR 165 / R 174 over about 2.85 s of driving = 3.1 / 2.9 / 3.05 ticks/frame against a target of about 3 (floor drive with `tick_test.py`: 184 / 180 / 183).
- Speed pulses, **all three wheels together, in the air**: start kick to 7-10 ticks/frame, gradual fall to 0 for 0.2-0.3 s, again; period about 0.8 s, damping over the 3 s. The same pattern as on the floor, so the robot's mass is **not** needed to cause it; this points at the regulator itself (distance debt overshoot after the kick). Inference, not verified.
- Not yet tested through the driver: stream cut without zeros, higher speed, sideways, rotation.

`motor_test.py` extended: `motor_test.py [x] [s] [host] [y] [rot] [nozero]`; `nozero` stops sending without zeros (Ctrl+C still sends zeros).

### 2026-12-05 – Through `bobik_driver`, wheels in air: 0.2 m/s, stream cut, sideways, rotation

`motor_test.py`, 3 s each, 20 Hz; `caster_watch.py` on the workstation; command arrival times taken from `/var/log/upstart/bobik.log` on the Jetson ("ZMQ Received"). Logs: `~/backups/bobik/tests/driver-air-*-1238.csv`. Steering angle units in `caster_raw`: sideways = about -4115 (90 deg, inferred).

| Test | Tick sums FL / FR / R | Result |
|---|---|---|
| x 0.2 m/s | 364 / 344 / 369 (target about 6/frame = 348) | PASS. Start kick 9-12 ticks/frame, one dip to 0-3 at 0.7 s, then steady 5-7. Stopped in the frame after the zero |
| x 0.1 m/s, `nozero` | 103 / 104 / 102 | Stop PASS: last tick 0.13 s after the stream ended. **Start delayed by 1.6 s**: 4 gaps of 268-287 ms in command arrival at the Jetson (WiFi), each longer than the 125 ms timeout, so the firmware stopped. `caster_raw` toward the workstation came in 0.25 s bursts in the same window |
| y 0.1 m/s | 107 / 102 / 108 | Casters steered 0 -> -4115 in about 1.7 s, wheels started at about 85 % of the swing. Speed pulsing 1..8 |
| rot 0.3 rad/s | -64 / +74 / -79 | Casters FL +1360, FR -1395, R -4114 (R stays sideways, plausible for rotation). Swing from sideways took about 1.8 s, so only about 1.2 s of driving. **FL stopped after 0.5 s** (0 ticks for the last 0.7 s) while FR and R paused and continued. No WiFi gaps in this run. Cause unknown |

Jetson WiFi: `Power Management: on`, signal -36 dBm, link 70/70. Inferred, not verified: power save causes the 270 ms stalls. This matters for Nav2 too (stream must not stall > 125 ms).

### 2026-12-05 – Command stalls traced to WiFi background scans on the Jetson

Command arrival at `bobik_driver` measured with `scripts/jetson/cmd_gaps.py` (from the upstart log), 30 s zero-velocity streams from the workstation (wired, `enp2s0f0`):

| Run | Gaps > 125 ms | Max gap |
|---|---|---|
| Power save on | 1 | 142 ms |
| Power save off (`sudo iw dev wlan0 set power_save off`, temporary, approved), run 1 | 14 | 303 ms |
| Power save off, run 2 | 0 | 68 ms |

Ping workstation -> Jetson at 20 Hz, 60 s and 125 s: no loss, but episodes of about 3.3 s where replies come in batches every 0.3 s (RTT up to 243 ms). `iw event -t` on the Jetson during the 125 s ping: `scan started` 13:04:42.7, `scan finished` 13:04:46.4 (13 × 2.4 GHz + 19 × 5 GHz channels); the only ping episode began 13:04:43 and lasted 3.3 s. **Cause: background WiFi scan** (NetworkManager / wpa_supplicant), not power save. The Jetson runs NetworkManager with wpa_supplicant; `nmcli` 0.9.8.8 does not talk to the daemon (version mismatch). Scan interval not measured (only one scan in 125 s). Power save left off until reboot.

### 2026-12-05 – Rotation 0.3 rad/s, 6 s, wheels in air (through driver)

Casters already at the rotation angles from the previous run, so the drive started 0.4 s after the first command. No command gaps. Tick sums FL -282 / FR +274 / R -292 (about 2.5 ticks/frame each, within 6 % of each other). After the start kick FL had 0 ticks for 0.5 s, FR 0.4 s, then all three ran with the usual pulsing; FL did not stop again. The earlier "FL stopped" (3 s run) was this post-kick dip inside a short drive window. Log: `~/backups/bobik/tests/driver-air-rot0.3-6s-*.csv`.

### 2026-12-05 – WiFi locked to the AP BSSID: background scans gone

Approved by Honza (no monitor/keyboard for the Jetson, so done with a safety net):
- Backup of `/etc/NetworkManager/system-connections/*` in `/root/nm-backup-2026-12-05/` on the Jetson.
- `scripts/jetson/nm_revert_guard.sh <backup> 300` armed first (restores the files and restarts NetworkManager after 5 min unless `/tmp/nm_ok` exists; reboots if the gateway is still unreachable 90 s later). Log `/var/log/nm_revert_guard.log`; it was cancelled after the check.
- Added `bssid=40:B0:76:34:7C:BC` after `ssid=119051` in both `119051` and the duplicate `119051 1` (so NetworkManager cannot fall back to an unlocked profile), then `sudo restart network-manager`. Jetson reachable again within 5 s, `bobik` kept running.
- Supplicant config (syslog) has no `bgscan` before or after, so the scans were NetworkManager's own periodic scans.

Result: 8 min of `iw event -t` and 20 Hz ping (9400/9400, max RTT 38 ms): **no scan, no stall**. Before: one 3.7 s scan in 125 s, stalls in 2 of 4 test windows.

Still temporary: `power_save off` (back to on after a reboot). Not yet checked whether power save alone causes stalls (the 142 ms gap with power save on may have been either). The AP runs on 5500 MHz (channel 100), a DFS channel: radar detection can make the AP leave the channel, which the BSSID lock does not prevent.

### 2026-12-05 – AP moved off the DFS channel

Honza changed the ASUS RT-AC66U B1, 5 GHz (SSID `119051`): Control Channel Auto with "include DFS channels" -> fixed **36**, bandwidth 20/40/80 MHz unchanged. Revert guard armed (900 s) during the change, cancelled afterwards. The Jetson reconnected by itself (BSSID unchanged, lock still valid) after a 14.6 s outage; now 5180 MHz, -38 dBm. 60 s ping at 20 Hz: 1200/1200, avg 2.8 ms, max 67 ms.

### 2026-12-05 – Floor rotation attempt 1: motors were off (stall fault works)

`motor_test.py 0 3 ... 0 0.3` on the floor. Motor power was off (Honza). Commands reached the driver; 0.5 s after the first command the firmware sent `ERROR_MSG` 3× (code 1 stall, wheel mask 7), driver logged them as "Unknown message type 6". No ticks. Confirms the stall detection end to end. Log: `~/backups/bobik/tests/driver-floor-rot0.3-*.csv`.

### 2026-12-05 – Floor rotation 0.3 rad/s, 3 s (through driver)

Motors on, casters already at rotation angles. No fault. Log: `~/backups/bobik/tests/driver-floor-rot0.3-1356-b.csv`.
- First tick about 0.3 s after the first command, last tick in the frame before the zero; driven about 2.7 s.
- Tick sums FL -137 / FR +136 / R -138 (all within 1 %). Per frame 1..5, target about 2.5; slower pulsing than in the air (dips to 1, never 0).
- Expected from geometry (equilateral base, side 0.457 m, wheel radius from centre 0.264 m; 621 ticks/m nominal): 137 ticks = 0.221 m = **0.84 rad = 48 deg**; command integral over the 2.7 s driven = 0.81 rad (46 deg), over the full 3 s = 0.90 rad (52 deg).
- Honza by eye: turned **left (CCW, correct sign)** by **about 50 deg** (front edge was aligned with a floor joint; afterwards the left edge was about 10 deg short of aligned, which would be 60 deg). Centre stayed roughly in place (not measured). Agrees with the tick estimate of 48 deg within the eye-estimate accuracy.

### 2026-12-05 – Floor sideways 0.1 m/s left, 3 s (through driver)

Started from the rotation angles. No fault. Log: `~/backups/bobik/tests/driver-floor-side0.1-1401.csv`.
- Steering FL +1338 -> +4073, FR -1386 -> -4055, R stayed -4112, in about 1.1 s. FL took the shorter swing to +90 deg and drives with negative ticks (equivalent to -90 deg forward); in the air run from 0 it went to -4115.
- Wheels started at about 95 % of the swing; driven about 2.0 s (of the 3 s command).
- Tick sums FL -123 / FR +129 / R +130 = 0.20-0.21 m (621 ticks/m nominal). The time spent steering is not caught up (consistent with the 3 cm catch-up limit). Per frame 1..6, target about 3.
- Honza: moved **left only, about 24 cm**, no rotation of the robot, no forward/backward component. Ticks gave 20.5 cm (+17 % real vs ticks; forward floor drive was +5 %, rotation about +4 %). Inferred, not verified: part of the extra distance may come from the caster swing itself moving the base (caster trail), or from the nominal 621 ticks/m.
- After the stop the motors kept humming as if trying to move a little more without enough power. Honza: the problem is more in the caster steering than in the wheels. Data: steering angles after the stop FL 4075, FR -4080, R -4110; a few minutes later FL 4090, FR -4088 (they crept). Firmware (`caster.cpp` `Caster::execute`): steering PWM is 0 only within |error| < 20 units (about 0.45 deg if 90 deg = about 4100 units, inferred); outside it the PWM is at least 60/255 and an integral term grows while the caster does not move. So a caster standing 20-50 units off target under floor friction gets a PWM that cannot move it: humming, then a creep step when the integral is large enough. Honza: the hum was most likely the FL caster steering (it stopped when he nudged FL by hand). Honza on the distance: his measurement was about ±3 cm, so 24 vs 20.5 cm is most likely measurement error; no conclusion about coefficients from this run.
- Agreed fix (Honza, 2026-12-05): if a caster has not moved for several frames and is within about 1-2 deg of the target, cut the steering PWM until a new target arrives. Done together with step 4 (one firmware change and flash).

### 2026-12-05 – Step 4 started: regulator simulation v2, steering hold in firmware (not flashed)

**Simulation** `scripts/sim/regulator_sim2.py` (new): all three wheels with the common `drive_scale`, integer ticks, motor model with separate time constants for driving / coasting / braking (TAU_UP 0.06 s, TAU_COAST 0.30 s, TAU_BRAKE 0.05 s, **fitted by eye** to the in-air trace, not measured). Unlike `regulator_sim.py` it reproduces the in-air pulsing at 0.10 m/s for FL and R (sim: sd 4.1 / 3.8 ticks, 64 / 59 zero frames in 100; real in air: sd 2.4 / 2.8, 11 / 14 zeros in about 50; FR smooth in the sim but not on the robot).

Mechanism in the sim (inferred for the robot, not verified): unloaded FL/R need PWM 85/65 to break loose but keep running down to about 30; the start kick therefore gives about 10 ticks/frame, the wheel coasts for about 0.3 s after the PWM drops (the firmware never reverses), the distance debt goes far negative, the PWM drops to 0 (= brake), the wheel stops and needs a new kick. In the air it is a stick-slip limit cycle; with a constant extra load of 30 PWM it disappears in the sim.

Variants tried in the sim (wheels in the air and with a constant load; no robot mass in the model):
- asymmetric debt (ahead clamped at -2 ticks) + PWM floor: smooth but runs ahead without limit (+3..5 cm in 6 s unloaded) and is too slow under 50 PWM load. Rejected.
- symmetric debt, bias frozen while the wheel is stuck, PWM floor `ff0 + bias` while driving: 0.10 m/s unloaded sd 4.1 -> 0.7 with no distance error, but at 0.05 m/s worse (+8..12 cm). With the floor only while not far ahead, the cycle returns. Not adopted.
- Conclusion: the in-air pulsing is dominated by unloaded static friction and is not the case that matters. The floor wave (all wheels together, no zero frames) needs a model with robot mass, which needs a longer floor trace first (as planned).

**Firmware (bobik_arduino, uncommitted, built OK, not flashed):** caster steering hold as agreed. `ROTATION_HOLD_ERR` 70 units (about 1.5 deg), `ROTATION_HOLD_FRAMES` 4, `ROTATION_RELEASE_ERR` 140 (about 3 deg). A caster standing still within 1.5 deg of its target for 200 ms gets PWM 0 until the target changes by more than 5 units or the error exceeds 3 deg. Drive regulator unchanged, so the next floor trace is a baseline for it.

PlatformIO venv created at `~/.venvs/pio` (PlatformIO Core 6.2.0).

Flashed 2026-12-05 (motors off, Arduino on workstation USB `ttyUSB1` via by-id): 27540 bytes written and verified, boot check `Enabling DMP...`, `caster_raw` through the driver 20.7 msg/s afterwards. Hex: `~/backups/bobik/arduino/firmware-steerhold-2026-12-05.hex` (md5 62e20761...). Robot on the bench for USB.

### 2026-12-05 – Floor sideways 0.1 m/s left, 6 s, steering-hold firmware (long floor trace)

Casters started straight (reset by the flash). Log: `~/backups/bobik/tests/driver-floor-side0.1-6s-1426.csv` (14 s, incl. 7 s after the stop). No fault.
- Steering 0 -> 90 deg in 1.5 s; driving 4.5 s. Tick sums FL 286 / FR 285 / R 289 = 0.46 m (621 ticks/m). Mean 3.19 ticks/frame (target 3.11).
- **Floor wave** (mean of the three wheels, 0.5 s window every 0.25 s): 3.7 5.1 4.5 3.5 2.3 1.5 2.1 3.5 4.1 3.6 2.7 2.2 2.4 2.9 3.4 3.6 3.4. All wheels in phase, period about 1.8 s, decaying; no zero frames. Much slower than the in-air cycle (about 0.5-0.8 s), consistent with the slow double integration (DRIVE_KB bias on the debt) rather than stick-slip. Inference, not verified.
- **Steering hold:** angles in the 7 s after the stop stayed within FL -4122..-4119, FR -4071..-4066, R -4114..-4106 (no creep; before the fix FL/FR crept 8-16 units in minutes). FR rests about 45 units (1 deg) from R's angle, i.e. within the 1.5 deg hold band (inferred target about -4115).
- Honza: moved **49-50 cm left**, straight left, no hum from any motor after the stop (steering hold confirmed by ear too).
- Distance vs ticks: firmware `drive_coef` FL 1.022 / FR 1.068 / R 0.996 gives 0.47 / 0.49 / 0.46 m; real 0.495 m. Implied floor coefficients (0.495 m × 621.2 / ticks): FL 1.075, FR 1.079, R 1.064 (±1 % from the tape). The forward floor drive (31 cm, 184/180/183) gives 1.047 / 1.070 / 1.052 (±3 % from that measurement). All wheels about 5-8 % more distance per tick on the floor than nominal; R does not stand out as in the bridge (1.15). Single runs, input for step 5.
- Note: for pure strafe all wheel setpoints are equal in metres, so FR should have got about 4 % fewer ticks than FL (coef 1.068 vs 1.022); it got the same (285 vs 286). Not explained.

### 2026-12-05 – Floor model in the simulation (regulator_sim2.py), inconclusive

`regulator_sim2.py` now takes overrides (`TAU_UP=.. TAU_COAST=.. KB=.. KI=.. KP=.. FREEZE=1`) and prints the same 0.5 s wave as the floor analysis. Floor model tried: equal time constants 0.2-1.3 s with constant load 20-40 PWM, and asymmetric (fast up, slow coast).
- The real floor wave (1.5..5.1 ticks/frame, period about 1.8 s, starting high within 0.5 s) is **not reproduced well**. Closest: TAU 0.8-1.0 s, load 20: period about 2 s but smaller amplitude (2.4..4.6) and a slower start. The model is not good enough to choose gains from.
- On that model: KB 0.15 -> 0.05 reduces the wave a little (peak 4.6 -> 4.4 at load 20, 4.4 -> 3.6 at load 40) at the cost of more lag under heavy load (-15 mm after 8 s at load 40). KB = 0 with lower KI loses a wheel under load 40 (stays at 0.2x). Freezing the bias while the wheel is stuck had no effect.
- No firmware change for the drive regulator made yet.

### 2026-12-05 – A/B test of DRIVE_KB 0.05: flashed

Honza chose the robot A/B test. `DRIVE_KB` 0.15 -> 0.05 in `robot_defines.h` (on top of the steering hold, uncommitted). Flashed: 27540 bytes written and verified, `Enabling DMP...`, `caster_raw` through the driver OK. Hex `~/backups/bobik/arduino/firmware-steerhold-kb005-2026-12-05.hex` (md5 744f5c82...). Previous (KB 0.15) `firmware-steerhold-2026-12-05.hex`.

### 2026-12-05 – A/B result: DRIVE_KB 0.05 does not remove the floor wave

Same test as the 14:26 baseline (sideways left 0.1 m/s, 6 s, casters starting straight). Log: `~/backups/bobik/tests/driver-floor-side0.1-6s-kb005-1437.csv`. No fault.

| | KB 0.15 (14:26) | KB 0.05 (14:37) |
|---|---|---|
| Driven | 4.50 s | 4.65 s |
| Tick sums FL / FR / R | 286 / 285 / 289 | 281 / 280 / 279 |
| Mean ticks/frame (target 3.11) | 3.19 | 3.01 |
| sd of the per-frame wheel mean | 1.11 | 1.32 |
| Wave min / max (0.5 s window) | 1.5 / 5.1 | 1.2 / 4.8 |
| Zero frames | 0 | 3 (start) |
| Steering spread after stop | 3 / 5 / 8 | 4 / 8 / 7 |

Wave KB 0.05: 1.2 3.1 4.8 4.8 3.4 2.1 1.4 2.1 3.7 4.5 3.7 2.5 2.2 2.6 3.0 3.6 3.8 - same period (about 1.8 s) and amplitude. **The double integration through DRIVE_KB is not the cause** (hypothesis from the first floor drive rejected). Steering hold still fine.
- Honza: moved **46 cm** (exact). Ticks 280 avg = 0.451 m nominal. Ratio real/ticks 1.02 here vs 1.076 in the 14:26 run (49.5 cm for 286 ticks): 2 % fewer ticks but 7 % less distance. Either slip on the floor, a different start/stop contribution of the caster swing, or a measurement difference. Two runs disagree; step 5 needs repeated runs.
- Decision (Honza): KB back to 0.15, step 4 deferred, go to step 5. Source reverted; the build is byte-identical to `firmware-steerhold-2026-12-05.hex` (md5 62e20761...). **The Arduino still runs KB 0.05** until the next flash (needs the bench).

### 2026-12-06 Step 5: wheel coefficient calibration (sideways runs, floor)

Firmware on the Arduino still has DRIVE_KB 0.05 (main = 0.15 not flashed yet).
Runs at 0.1 m/s through motor_test.py, ticks from caster_watch.py (raw ticks, 621.2 ticks/m nominal).
Implied coef = measured distance / (ticks / 621.2).

| run | dir | time | steer phase | ticks FL/FR/R | measured | implied coef FL/FR/R | notes |
|---|---|---|---|---|---|---|---|
| r1 | right | 5 s | yes (casters started forward, ~1.5 s) | 213/214/219 | 38 cm (user) | 1.108/1.103/1.078 | no visible rotation, straight right, no hum after stop; end angles FL 88.7 FR 89.3 R 90.1 deg |
| l1 | left | 5 s | no (casters already sideways) | 287/292/296 | 48 cm (38 back + 10 past start, user) | 1.039/1.021/1.007 | no visible rotation, no hum; 4.7 s of wheel motion |

Observation: runs that include the caster steering phase (49.5 cm run of 2026-12-05, r1) imply coef ~1.07-1.10,
runs without it (46 cm run of 2026-12-05 if casters were already sideways, l1) imply ~1.01-1.04. The extra ~3-4 cm
per steering phase is suspicious. User: casters roll on inline-skate wheels (rounded profile), so a sideways shove
during steering is unlikely. Open hypothesis: caster trail (offset between swivel axis and contact point) makes all
three wheels roll while they swivel together, moving the base; ticks counted during steering are ~0.
User can clear 1 m on each side -> next runs longer (~8 s) without steering, repeated left/right.
User: casters have no trail (swivel axis over the contact point), and they did not steer on the l1 run back. Trail hypothesis dropped.

| r2 | right | 8 s | no | 480/480/490 | front edge 80.0 cm, rear wheel 82.5 cm (user) | FL/FR 1.035, R 1.046 | yaw ~ 2.5/39.6 cm -> ~3.6 deg (rear ran further); centroid ~80.8 cm |
| l2 | left | 8 s | no | 475/473/483 | front edge 78 cm, rear 79 cm (user) | 1.020/1.024/1.016 | back at the start within 1-2 cm (front 1 cm right, rear 2 cm right); no hum |

Analysis (r2, l2):
- Firmware commands setpoint = v * 621.2 / drive_coef, so the commanded tick ratio FL:FR:R = 1 : 0.957 : 1.026
  (coefs 1.022/1.068/0.996). Measured on the floor: FR = FL within 0.5 %, R = FL * ~1.02.
- Cumulative FR - 0.957*FL grows steadily to ~19 ticks = DEBT_MAX (3 cm = 18.6 ticks) and then stays clamped:
  FR runs ahead of its setpoint all the time. On the floor the wheels are coupled through the chassis, so FR is
  dragged along by the others; its regulator brakes (fights) and the clamp forgets the excess.
  => On the floor ticks measure the real contact-point travel, not the command. This explains "FR gets the same
  ticks as FL despite its coefficient" (2026-12-05).
- Real distance per tick is the same for all three wheels within ~1 %: r2+l2 averaged FL 1.028, FR 1.030, R 1.031.
  The unloaded coefficients 1.022/1.068/0.996 are not valid on the floor. The R/FL command ratio 1.026 explains the
  yaw: the rear runs ahead (r2 rear +2.5 cm right, l2 rear +1 cm left -> yaw reverses with direction).
- Bridge odometry coefs 1.028/1.028/1.15: R 1.15 is wrong by ~11 %.
- Wheels fighting each other (FR braking while dragged) is a candidate cause of the floor speed wave (step 4).
Proposal: firmware drive_coef = 1.03 for all three (or 1.028/1.030/1.031), bridge odometry coefs the same,
then verify with r/l runs (expect no yaw, distance within ~1 cm) and a forward run.

2026-12-06 flash: bobik_arduino branch floor-coefs (from main f6d08f6, DRIVE_KB 0.15): drive_coef 1.03 for all
three wheels. Hex backup ~/backups/bobik/arduino/firmware-floorcoefs-2026-12-06.hex, 27524 bytes, verified.
bobik_bridge REAL_WORLD_COEF_A/B/C = 1.03 (was 1.028/1.028/1.15), edited in the working tree only, not built or
deployed; the repo already had unrelated uncommitted changes (CMakeLists.txt, package.xml, tf2 .hpp includes).

Verification with drive_coef 1.03 x3 (floor-coefs firmware):

| run | dir | time | steer phase | ticks FL/FR/R | predicted (x1.03) | measured | notes |
|---|---|---|---|---|---|---|---|
| r3 | right | 8 s | yes (~1.5 s, 6.5 s driving) | 389/395/396 | 64.5/65.5/65.7 cm | front 66 cm, rear 65 cm (user, +-1 cm) | yaw within measurement (< ~1.5 deg), no hum |

Speed wave, per-frame tick sums (FL+FR+R, setpoint ~9/frame):
- r2 (KB 0.05, coefs 1.022/1.068/0.996): two big waves after the start (period ~1.8-2 s, 1..17), then decays and
  stays steady at 8-11 from ~4.5 s on. Per-wheel frame sd after frame 30: 0.76-0.80 (l2: 0.64-0.66).
- r3 (KB 0.15, coefs 1.03 x3): sustained wave with the same period, no decay (3..17 through the whole run);
  sd 1.34-1.39, a few zero frames.
Two variables changed at once (KB and coefs). The 2026-12-05 KB A/B compared short runs that never got past the
start transient, so it could not see the decay. Next: same coefs with KB 0.05 to separate the two.
| l3 | left | 8 s | no | 476/477/479 | 78.9/79.1/79.4 cm | user: ended 2.5 cm right of the r3 start (front and rear) -> 63.5 cm?? | sustained speed wave again; CONTRADICTS ticks by ~15 cm, asked the user to re-check the reference |

User 2026-12-06: the speed wave is acceptable for now unless it hurts later precision-dependent work. Proposes
calibration on a larger area (whole ground floor, floating wooden floor, planks 180 x 15 cm, no thresholds) once
the robot respects the lidar so it cannot crash.
l3 correction (user): they misread by one plank; the robot ended 15.5 cm LEFT of the r3 start (18 - 2.5 cm, as they
put it). -> left 66 + 15.5 = 81.5 cm vs ticks 78.9-79.4 (x1.03): implied coef ~1.064. r3 + l3 together: 147.5 cm
measured vs 144 predicted -> coef ~1.055. r2 + l2 gave ~1.028. Spread 2-3 %, measurement-limited in the small room;
next: longer runs on the whole ground floor with a lidar guard (no ROS).

### 2026-12-06 Lidar guard preparation (no ROS)
User agreed: next calibration runs on the whole ground floor, without ROS, with a lidar guard; if the robot is about
to crash they cut the motors and tell me.
- `set_mode.py ops` on the Jetson (Arduino EEPROM mode -> ops, bobik restarted): lidar spins.
- New `scripts/lidar_watch.py` (read-only, UDP :7655, LaserScan_t = int32 sec, uint32 nsec, uint32 time_increment,
  uint16[360] mm). 3 scans/0.3 s, about 280/360 valid values. Sector 210-240 deg is all zero (invalid) in the
  first scan: probably the robot's own structure; to be checked.
- Lidar orientation (which index = robot forward, rotation sense) unknown: URDF lidar_joint xyz 0.12 0.13 0.2325,
  rpy 0 0 0, but XV-11 angles may run clockwise. Checking with objects placed by the user.
- Orientation check (user: bin 29 cm diameter 20 cm in front of the lidar, flat box 35 cm to its left):
  bin at 347..22 deg, closest 244 mm; box at 72..114 deg, closest 394 mm at 92 deg. => index 0 = robot forward,
  counter-clockwise (90 = left), as in the URDF. Ranges are ~44 mm larger than the user's distances from the
  lidar housing (measured from the rotation axis).
- New `scripts/drive_guard.py dist_m dir_deg [speed] [stop_m] [csv]`: straight drive with odometry distance
  (mean |ticks| x 1.03 / 621.2), stops on >= 2 lidar points in the corridor ahead (footprint circle R 0.32 m +
  5 cm side margin, stop_m ahead of the circle), on no scan for 0.8 s, time cap, Ctrl+C; refuses to start without
  a scan or with an obstacle. Dry test on a live scan: 0 deg -> 37 points (bin), 90 deg -> 61 (box + bin edge),
  -90 and 180 deg -> 0 (no false hits from the robot's own structure there).
- Guard live test (bin ~80 cm ahead, measured by the user from the lidar housing; robot front is ~4 cm ahead of the
  lidar): stopped by OBSTACLE after 7.0 s, ticks 225/232/232 -> odometry 37.3/38.5/38.5 cm; user: travelled 42 cm,
  33 cm left between the front and the bin. Implied FORWARD coef ~1.13-1.14 (single run, +-2 cm -> 1.09-1.19),
  versus 1.03-1.06 sideways; to be checked on long runs. Stop gap 33 cm vs ~37-41 cm expected (scan age up to 0.3 s,
  coast); acceptable as a safety margin.
- First runs on the larger floor (user did not mark the starts, so no distance check):
  forward up to 4 m: stopped by OBSTACLE after 18.9 s, ticks 1027/1020/1022 -> 170.3/169.1/169.5 cm (x1.03);
  then left up to 3 m: stopped by OBSTACLE after 14.3 s (incl. ~1.5 s steering), ticks 680/687/684 ->
  112.7/113.9/113.4 cm. Guard worked both times. Turning in place with the guard is not implemented yet.
- End of session: `set_mode.py dev` (lidar off), Jetson shut down (`shutdown -h now`, ping down after 20 s).

### 2026-12-07 Plan: door and corridor runs
Honza: the study (where all floor tests ran, ~1 m free) has a 90 cm door to a fairly long corridor 120 cm wide.
The robot must be able to pass the door. Longer calibration runs (up to 5 m) will be in the corridor; the lidar
must watch for drift so the robot does not hit anything. Robot width 60 cm (Honza); safety margin 10 cm should be
enough to stop, and should allow both the door and the corridor.
Geometry from the repo: base_link.dae bounding box x -0.320..+0.199, y -0.278..+0.278 (55.6 cm wide, 52 cm long),
z up to 1.15 m; casters at (0.134, +-0.23), (-0.270, 0), caster link radius ~0.055. Current guard uses a circle
R 0.32 + 5 cm side margin = 74 cm corridor, front stop 25 cm beyond the circle.

### 2026-12-07 Door and corridor runs (drive_guard.py with triangle footprint)
- drive_guard.py: footprint = equilateral triangle side 0.60 (front side x +0.20, rear vertex x -0.32), points
  inside ignored (robot itself), stop when >= 2 points are or would be (within stop_m of travel, 2 cm steps)
  closer than 0.03 caster + 0.05 side margin = 8 cm. Synthetic door test: 5 cm off centre passes, 8 cm stops.
- Door run 1: motors were off (casters did not even steer for 72 s); guard stopped when Honza came close.
- Door run 2 (0.05 m/s): 506/505/506 ticks (83.9 cm), stopped ~25 cm before the door: opening seen from
  +0.54 to -0.35 m (centre 9.5 cm left). Honza measured 22 cm left / 10 cm right clearance (6 cm off centre).
  Short sideways moves need a shorter look-ahead (stop_m 0.25 refused with the wall 23 cm away; 0.10 worked).
- Shift left 0.06 m (39/40/38 ticks), then forward 1.5 m through the door: distance reached, no stop.
  Corridor ~120 cm, the robot ~10 cm right of its centre; narrowing ~1.6 m further (Honza: ~100 cm, former door to
  the dining room, not aligned with the corridor axis).
- Honza: at 0.05 m/s the speed wave looks like stop-and-go (sum per frame drops to ~0).
- Corridor run f1 (start marked in the study, aligned with the door axis; laser pointer mounted on the robot
  centre): 5 m at 0.1 m/s, guard stop after 47.0 s before the narrowing (right corner 28 cm from it, it is offset
  to the left). Ticks 2730/2729/2727 -> 452.5 cm (x1.03). Measured 443 cm, 14.5 cm right of the door axis,
  yaw ~3 deg right (estimate). => forward coef 443 / (2729 / 621.2) = 1.008.
- Corridor run b1: back 4.5 m (dir 180) at 0.1 m/s, distance reached after 46.9 s, no guard stop.
  Ticks 2722/2722/2721 (451.3 cm x1.03). Honza: front edge exactly on the start mark (0 cm), centre of the front
  side 1.2 cm right of the door axis, laser points where it did before the start (yaw back to the original).
  => back coef 443 / (2722 / 621.2) = 1.011; forward/back coef ~1.01 for all wheels (vs 1.03-1.06 from the short
  sideways runs in the study, +-2-3 % measurement error there).
  Drift is systematic and reverses with the direction: ~3 deg right yaw and 14.5 cm right offset after 4.43 m
  forward, both undone on the way back. Forward yaw right = FL travels more than FR for equal ticks:
  0.052 rad x 0.46 m track = 2.4 cm over 443 cm -> FL/FR real distance per tick differ by ~0.5 %
  (lateral check: 4.43 m x 0.052 / 2 = 11.6 cm vs 14.5 measured, consistent).
- Sideways long-run measurement: Honza rejects a laser along the front edge (not feasible) and plank seams (18 cm
  short boards, staggered rows, no reference). Decision: measure yaw and lateral position with the lidar (line fit
  to the corridor walls); walls always run parallel to the seams = the original forward axis; door and corridor
  widths vary. Honza measures the distance from the start mark.

### 2026-12-07 Power failure
Honza: at 15.43 V at rest the robot switched off hard and cannot be switched on. Charging LED: normally red while
charging, now blue when it should charge (2026-11-23 notes: blue = adapter present, red = after the manual charge
switch, presumably charging; the charge path also goes through an Arduino-controlled relay).
Honza's explanation of the power hold: a short press of the red button charges a capacitor in The Thing that
simulates the button press for ~2 s; that is enough for the Jetson to start and put voltage on the green front-panel
pin (normally the power LED), which then holds The Thing on. Shutdown = `sudo poweroff` on the Jetson -> the pin
drops -> The Thing, Arduino and everything switch off. Today the button had to be held ~3 s to start.
Running from the adapter the voltage display shows 16.8-17 V; adapter unplugged while running (battery only):
15.3 V. Charging LED stays blue (not charging), the wire from the charge switch goes into that module; Honza will
send photos to identify the module.
Jetson logs (read-only): previous boot ended abruptly (`last`: crash, no shutdown messages, last syslog line
18:39:30 group rekey), new boot "last reset is due to power on reset"; no thermal, panic or watchdog messages.
=> power was removed from outside; the Jetson did not shut down by itself (no RTC, timestamps before ntpdate are 1970).
Photos of the charge path (2026-12-07, hard to reach): a large DC-DC step-down module with two black heatsinks,
a toroid inductor, 470 uF capacitors and blue trim pots, blue LED lit - most likely the "DC Amper converter
300W" of the schema, an XL4016-class 300 W / 20 A buck converter with constant voltage + constant current
(CV/CC) as the charger; on these modules red = charging (current above the threshold), blue = no/low current
("full"). Next to it a Keyes SRly single-relay board with a wire labelled OUT (probably the charge relay).
Blue now = no charge current: the path to the pack is open (charge switch, relay, wire, fuse) or the BMS refuses
charge, or the CV setpoint is below the pack voltage. Not verified; measurements requested.
Charger module confirmed by Honza: XL4016 "DC/CC adjustable 0.2-9 A 300 W step-down, 5-40 V in, 1.2-35 V out",
two trim pots (left one labelled I [A]). Terminals OUT+, OUT-, IN-, IN+ (IN towards the robot edge).
OUT- -> manual charge switch -> T-Dean; OUT+ -> T-Dean directly. IN+ red wire through a TO-220 three-leg part on
an aluminium plate (marking not readable in the photo; likely a dual Schottky diode or a MOSFET), IN- direct;
origin of the IN wires not yet traced.
Hypothesis (not verified): input headroom. Adapter ~17 V (display 16.8-17 V) minus the TO-220 drop leaves
~16.2-16.5 V at IN; a buck converter needs ~1-2 V headroom, so OUT tops out at ~15-15.5 V = the pack's 15.43 V ->
almost no current -> blue LED. Would also explain why charging worked from 13.6 V on 2026-11-23. Fix candidates:
a higher-voltage adapter (19-24 V, within the other converters' range) or a different charger. Waiting for IN/OUT
measurements (switch off/on) and the part marking.
Honza rejects the headroom hypothesis: after the first charge from 13.6 V the pack reached ~16.8 V with this setup
(designed by a friend who knows electronics well); he wants full charges, not 70 %. Hypothesis dropped.
TO-220 part marking "D83-004", symbol two diodes joined at the cathodes: Fuji ESAD83-004, dual Schottky,
common cathode, 40 V, ~30 A (from memory, not checked against a datasheet) - an OR/backfeed diode in IN+.
IN/OUT terminals are hard to reach with the multimeter.
End of 2026-12-07: Honza shut down with `sudo poweroff`; Jetson and the whole robot switched off correctly. After
that the XL4016 charger LED stays blue while the adapter is plugged in and fades slowly after unplugging it =>
the charger input is fed from the adapter independently of The Thing / the power hold (input capacitors discharge
slowly; no sign of back-feed from the pack, charge switch state at that moment not noted).
Open for next time: measurements across the charge switch (off/on) and at the T-Dean while charging; the hard
power-off at rest (power removed from outside, cause unknown, start needed a ~3 s button hold).

### 2026-12-08 charger measurements (robot fully off overnight, Jetson off)
- Pack open-circuit at the T-Dean (disconnected): 15.03 V (yesterday after the hard power-off 15.43 V at the BMS
  output, measured at rest -> -0.40 V overnight with everything off; cause unknown: relaxation, quiescent drain or
  a weak cell).
- Adapter unloaded, unplugged from the robot: 17.58 V.
- Charger T-Dean side, disconnected from the pack, adapter in, charge switch ON: 17.37 V; switch OFF: 0.1 V.
  => converter and switch work. 17.37 V = adapter 17.58 V minus ~0.2 V Schottky at no load, so the converter is
  most likely in dropout (output follows the input); its CV setpoint is somewhere >= 17.37 V, not 16.8 V
  (4.34 V/cell). End of charge then depends on the BMS overvoltage cut and on the adapter level, not on the CV pot.
- T-Dean connected, measured between OUT+ and the charge switch (probably the pack-side terminal):
  switch ON 16.08 V, switch OFF 15.80 V. ON: 16.08 V is well below the 17.37 V open-circuit value => the charger
  is loaded, current flows into the pack (a BMS blocking charge would leave ~17.4 V). OFF: 15.80 V vs 15.03 V at
  rest => pack voltage raised by the preceding charging (surface charge). Charging appears to work today.
  LED colour during this not reported.
- Pack has no balance lead and the BMS is sealed in the wrap with the cells: cell voltages cannot be measured.
- LED during the 16.08 V measurement: blue. Charged ~30 min with blue LED while Honza traced the wires by hand;
  then the LED suddenly turned red (charging at the current limit). Honza considers the BMS high quality.
  Interpretation (not verified): an intermittent high-resistance contact in the charge path that moving the
  wires closed. That would explain the low current (blue) and could also explain the hard power-off at rest
  if the same contact is in the main supply path. Charging continues until the LED turns blue.
- Later: LED red, then switched to blue by itself (almost no touching). Charge switch ON, charger output 17.11 V
  (open-circuit earlier 17.37 V). No warm parts found during charging (converter heatsink not touched); the 230 V
  adapter was lukewarm. Either the pack is near full and the current tapered below the LED threshold, or the BMS
  cut charging (then ~open-circuit voltage). Pending: pack voltage alone (switch OFF, OUT+ to pack-side switch
  terminal, after 5-10 min rest) to decide.
- Robot on, adapter unplugged (battery only): voltage display 15.6 V under load => the pack charged only a little.
  Robot off again.
- Honza's hypothesis: the adapter connection. A 5.5/2.1 female barrel was added to the notebook adapter; an
  AliExpress Y cable (1 female, 2 male, thinner wires) links it to the robot's female barrel socket. Supporting
  numbers: the charger output fell from 17.37 V (no load) to 16.08 V while charging; the converter is in dropout,
  so its output follows its input, i.e. ~1.3 V was lost upstream (adapter, cable, barrel contacts, Schottky).
  A thin 24 AWG cable of ~1 m (~0.17 ohm both wires) plus barrel contacts would drop ~1 V at ~5 A; 5.5/2.1
  barrels are typically rated 3-5 A. A notebook adapter current limit (hiccup when the charger draws more than
  its rating) could also explain the red/blue switching. Proposed: read the adapter label, A/B test cable vs
  direct-screwed wires (charger output under load + LED), feel the cable/barrels after 10 min of charging.
- Photo of the pack connection (top plate edge): thick red/black pack leads go into a pair of large red bullet
  connector housings (4 mm class); a thin red/black pair is joined into the same housings and ends in a small
  yellow connector (looks like XT30, Honza calls it T-Dean), unplugged at the moment. A larger yellow XT60 sits
  on the perfboard with thick leads. Measured: small yellow connector 15.6 V; big red connector first 17.1 V,
  re-measured 15.6 V. They are the same node, so the 17.1 V reading was under different conditions (to confirm:
  was charging on?). If the pack terminals read ~17.1 V (charger open-circuit level) while charging is on and the
  pack rests at 15.6 V, no current enters the cells => the path inside the pack is open = BMS blocks charge.
  Candidate causes at 3.9 V/cell average: one cell reaching the overvoltage limit (cell imbalance; would also fit
  the hard power-off at "normal" pack voltage and the overnight drop) or the BMS charge overcurrent limit tripping
  when the charger runs at its current limit (would fit red -> blue after a while). Not verified.
- Confirmed: small yellow = XT30, and it is the charger connection (charger joined to the pack through it). Pack
  terminals (big red bullet connector) with charging ON: 17.14 V; charging OFF: 15.7 V. ON reading = charger
  open-circuit level (17.1-17.4 V) => practically no current enters the cells => BMS blocks charging (assuming the
  LED was blue; a ~1.4 V rise from real current would need several amps and the LED would be red).
  Cable/adapter hypothesis dropped. Next: pack label (capacity, max charge current, BMS limits), timing of
  red -> blue after reconnecting, optionally a lab supply at 16.8 V / ~1 A to see whether the BMS accepts charge.
- Pack has no label (custom build by a specialised company through an acquaintance). After reconnecting the XT30
  with charging on the LED shows only blue (no red phase at all). Next: lab supply Yihua 3010D at 16.7 V with a
  1 A current limit into the pack-side XT30 to see whether the BMS accepts any charge current.
- Lab supply test (Yihua 3010D, CV 16.70 V, CC raised to 1.00 A into the pack-side XT30): 1 A flowed for a short
  while (roughly the time to write a message, exact duration not noted), then current fell to 0 A, CV lit, 16.7 V.
  (Supply note: with the current knobs at zero it stays in CC even unloaded; voltage can only be set after some
  current limit is dialled in.)
  => BMS accepts charge, then cuts it after a short time even at 1 A: not charge overcurrent. Most likely one cell
  reaches the BMS overvoltage limit while the pack is at ~15.7 V (cell imbalance / weak cell: average of the rest
  ~3.8 V). A weak low-capacity cell also explains the hard power-off at rest (it hits undervoltage first) and the
  overnight drop. Not verifiable without cell access; the pack maker should check/balance it.
- After disconnecting the lab supply: pack 15.7 V (no gain from the short 1 A phase). Re-connected at 16.7 V / 1 A
  as a slow-balance attempt: still 0 A after ~5 min. Pack maker no longer operates in CZ; Honza may ask a friend
  (Petr) with battery experience to open the pack: measure series-group voltages at the BMS balance taps (no need
  to separate the spot-welded cells), inspect balance wires/welds, read the BMS model, balance the high/low group,
  then a capacity/self-discharge check per group.
- Slow-balance attempt ended: current never reappeared (0 A at 16.7 V CV); BMS does not release. Honza will ask Petr.

### 2026-12-11 Battery pack opened
- Honza removed the wrap and sent photos. Label found under the wrap: Bech Akku Power baterie s.r.o., "14,4V / 14,5Ah
  Li-Ion", KW 8/2022. Cells Samsung INR18650-29E, 20 cells, strip pattern on both weld faces = 4S5P. Internal BMS
  under a foam pad; sense wires B1 (green), B2 (under tape), B3 (white) go only to the BMS, no external balance lead.
- Wiring schematic, facts and the measurement/fix plan: [hardware/battery-pack.md](hardware/battery-pack.md).
- Working hypothesis unchanged from 2026-12-08: one group hits the BMS overvoltage limit at ~15.7 V pack (~0.4 V
  imbalance) or a broken sense wire. Next: the four group voltages on the strips.
- 2026-12-11 evening, Honza measured the group voltages on the strips at rest: B0–B1, B1–B2, B2–B3, B3–B4 all 4.04 V (16.16 V total). The groups are balanced, so the imbalance hypothesis is not supported. Next: the same measurement at the BMS sense connector, then a charge test at 16.7 V / 1 A.
