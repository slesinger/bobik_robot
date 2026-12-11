# Electrical

Sources:
- `docs/electrical/electrical-schema_v1.drawio`, pages *Power Distribution*, *Power: The Thing*, *Electrical* and *AMS5048A*. Honza confirmed that the power wiring matches it.
- `docs/electrical/baterie.ods`
- `bobik_arduino/README.md` and `lib/robot/robot_config.h`
- `bobik_driver/README.md`

Notation: no tag means documented and confirmed. **(planned)** means designed but not built. **[?]** means unverified ([../open-questions.md](../open-questions.md)).

## 1. Power distribution (as built)

```
  ~18 V laptop adapter (≈70 W) ── barrel jack ──┐       (planned: 17 V magnetic docking connector)
                                                ▼
                                   "The Thing" – charge & power-hold module
                                   (capacitive power holder ≈2 s, Power ON signal,
                                    voltage display, T-Dean battery connector)
                                                │
  Li-ion 4S battery 14.4 V (13–16.8 V), 15 Ah, BMS ──► Emergency switch ──► 13–16 V main bus
                                                                          │
              ┌───────────────────────────────┬───────────────────────────┼───────────────────────────┐
              ▼                               ▼                           ▼                           ▼
      Step-down 12 V                   Step-down 5 V              Relay (switched) ──► 13–16 V motor bus    Voltage display
      Jetson TK1, Kinect               Arduino + sensors              │                                (push button)
                                       ("5 V breadboard"), audio     ├─► 3× step-down 11 V / 45 W, one per caster → L298N
                                                                     └─► steppers (torso; later head/arm)
```

| Item | Details |
|---|---|
| Battery | Bech Akku Power, Li-ion **4S5P**, 20 × Samsung INR18650-29E, 14.4 V / 14.5 Ah (~206 Wh), 16.8 V full, internal BMS, built 2022 (KW 8). Details and wiring: [battery-pack.md](battery-pack.md) |
| Charging | ~18 V laptop adapter (~70 W) into the barrel jack on the side, then the on-board charge circuit ("The Thing"). The schema also has a "DC Amper converter 300 W" in the charging path [?] |
| Emergency switch | between the battery and the main bus, cuts everything |
| Motor relay | switches the motor bus. It is software-controllable: `bobik_robot` has a `motor_relay` service stub |
| Caster supply | each caster has its own step-down to 11 V, 45 W, feeding its L298N |
| Logic supply | step-down to 12 V for the Jetson and Kinect, and step-down to 5 V for the Arduino, sensors and audio |
| Power-hold | capacitive holder keeps power for about 2 s. The Power ON / Power OFF signals go to the Jetson: front-panel connector pin 4 is wired to the power system, for a clean shutdown (not used in software yet) |
| Voltage display | battery voltage, shown on a push button |

**Power budget** from `baterie.ods`, with the full planned robot:
- about 114 W total
- drive 30 W, steering 5 W, Jetson 15 W, Kinect 12 W
- the target was 30 min of runtime

Today's load, with no arm, is well below that.

**Operating rule:** for long sessions, run on mains power with a cable attached.

### Power distribution board

Perfboard with brass standoffs, hand soldered. Confirmed by Honza (2026-12-04) as the board in the robot. It is hard to reach once installed.

![Solder side of the power distribution board](power-board-solder-side-2022-06-20.jpg)

Photo of the **solder (bottom) side**, 2022-06-20, before installation; left and right are mirrored when seen from the component side. Original: `/home/fotky/2022/20220620_222735.jpg`. No photo of the component side has been found.

Rails, top to bottom, with the hand-written labels:

| Label | Connections visible on the solder side |
|---|---|
| `ALL TIME 16V` | red and black wire to `ALL 16V` |
| `MOTOR 16V` | none to the other rails; feed must be on the component side or external (expected: motor relay, not verified) |
| `ALL 16V` | from `ALL TIME 16V`; its minus is bridged to the `5V` block |
| `5V` | thin red and black wire leaving the board edge |

## 2. Motor drivers

- 3× L298N dual H-bridge, one per caster: channel A drives the wheel and channel B steers. Mounted on 3D-printed pillars (`el-l298n-pilar.stl`).
- Control: IN1/IN2 set the direction and ENA takes PWM at the default Arduino frequency (490 / 980 Hz).
  - Brake: IN1 = IN2 = LOW, ENA high.
  - Coast: ENA low.
- The schema shows current-sense outputs (`current R/W`), but the firmware does not use them.

## 3. Arduino Mega 2560 (base controller)

From the README and `robot_config.h`. The README also documents wire colours: yellow = PWM, green/blue = IN, and 1/2/3 stripes = FL/FR/R.

| Pin | Function |
|---|---|
| 4 / 5 / 6 | ENA (PWM) drive FL / FR / R |
| 44 / 45 / 46 | ENA (PWM) steering FL / FR / R |
| 28, 30 / 36, 38 / 37, 39 | IN1, IN2 drive FL / FR / R |
| 32, 34 / 40, 42 / 41, 43 | IN3, IN4 steering FL / FR / R |
| 22 / 24 / 26 | IR wheel-tick inputs. `robot_config.h` (source code, trusted) maps FL = 24, FR = 26, R = 22. The old README listed 22/24/26 and is wrong |
| 10 / 11 / 12 | AS5048A chip select FL / FR / R |
| 50 / 51 / 52 | SPI MISO / MOSI / SCK, shared by all AS5048A |
| 20 / 21 | I2C SDA / SCL for the MPU-9150 IMU |
| 9 | PWM for the XV-11 lidar motor |
| 14 / 15 | TX3 / RX3 to the Jetson UART (through the level shifter) |
| 13 | debug LED |

AS5048A cable colours: CS green, CLK blue, MOSI yellow, MISO white, VCC red, GND black. 5 V supply.

## 4. Jetson TK1 (on-board computer)

| Port | Connected to |
|---|---|
| UART1 `/dev/ttyTHS1` (J3A2 pin 65 RX, pin 68 TX) | Arduino, through a 1.8 V ↔ 5 V level shifter. LV and GND come from J3A1 pins 3 and 2. Runs at 19200 baud, because faster was unreliable through the shifter |
| micro-USB (USB0, OTG as host) | USB-serial converter for the XV-11 lidar (`/dev/ttyUSB0`, 115200 baud) |
| USB-A (the only one) | Kinect v1, through an Xbox 360 Kinect adapter (currently unplugged) |
| Audio jack | speaker, with no amplifier yet. An amplifier is in the design (planned) |
| Front-panel header pin 4 | power system (Power OFF signal for clean shutdown) |
| Ethernet | available, intended for tethered operation |
| WiFi | 5 GHz. The design mentions an Intel 7260 mini-PCIe card, and a TP-Link antenna is mounted on the robot |
| 12 V input | from the 12 V step-down |

Old OS: L4T 21.3 (Ubuntu 14.04) with the Grinch kernel. The full setup notes are in `bobik_driver/README.md`.

## 5. Sensors

| Sensor | Bus | Notes |
|---|---|---|
| 3× AS5048A steering angle | Arduino SPI | see [mechanical.md](mechanical.md) |
| 3× IR wheel ticks | Arduino GPIO, sampled by a ~1.25 kHz timer ISR | single channel, no direction |
| MPU-9150 (GY-9150) IMU | Arduino I2C | DMP quaternion + accelerometer + gyro. The orientation output was unusable in the EKF |
| Neato XV-11 lidar | Jetson USB-serial; motor PWM from Arduino pin 9 | 360 points, ~5 Hz, working |
| Kinect v1 | Jetson USB | RGB + depth 640×480 through libfreenect. The hardware works |

## 6. Designed but not built (from the *Electrical* page)

- Arm: 5 joints with steppers (TMC2130), DC joints, servos on a PWM board and a separate Arduino Nano.
- Head: pan and tilt steppers (A4988) with IR zero sensors.
- Torso stepper driver and end-stop.
- Touch display (HDMI), I2S mic array, audio amplifier, front and back USB cameras, PIR sensor, LEDs, laser range finder, Bluetooth.

See [planned-extensions.md](planned-extensions.md).


## Battery state (2026-11-23)

- Honza charged the battery to about 70 % about 2–3 years ago and then fully disconnected it. The BMS is inside the pack and will not be opened, so individual cell voltages are not accessible.
- Pack: custom made by a local company. The shape suggests 4S5P (4 × 5 = 20 cells). Looks like new, no visible damage or swelling.
- **Measured 2026-11-23, disconnected from the robot: 13.6 V** (about 3.4 V per cell, roughly 10–20 % charge). Consistent with 2–3 years of self-discharge plus BMS standby drain. No sign of a fault, and above the ~12 V protection cutoff.
- Next: charge it (4S Li-ion charger or bench supply, CV 16.8 V, current limit about 1.5 A, stop at about 0.1–0.2 A), watched, and record the charge delivered to estimate real capacity against the nominal 15 Ah. Do not use the robot's own charge circuit until its termination behaviour is known (see [open-questions.md](../open-questions.md)). Afterwards store at about 50–70 %.
- **First charge started 2026-11-23** through the robot's own charge path: ~18 V adapter (18 V measured with no load) into the cable prepared for the magnetic docking connector. The power module LED turned blue when the adapter was plugged in and red after the manual charge switch was turned on (presumably "charging"). Neither the pack nor the adapter got warm.
- **Charging path as explained by Honza (2026-11-23):**
  - The 17–18 V adapter plugs into the 230 V wall outlet. Its barrel jack is missing (not found), so it is provisionally wired to the "white cable" that is prepared for the future magnetic docking connector.
  - From there the path goes through the **manual charge switch**, then **in series a relay that the Arduino can switch** (a software charge switch), then to the battery. There is no charge controller or current limiter. Current limiting and overcharge protection are done by the BMS inside the pack (Honza's expectation: it passes only what healthy cells accept, and should stop a bit below 100 %).
  - The diagram (`docs/electrical/electrical-schema_v1.drawio`, page "Power: The Thing") shows this as a "Signal to charge" switch. It also shows 17.3 V, which is above the 16.8 V full voltage of 4S, so for the first charge the BMS behaviour is verified by hand (see [open-questions.md](../open-questions.md)).
- **Capacitive power holder** (the blue box in the diagram) contains two relays that are never closed at the same time. The whole system runs either from the 230 V adapter or from the battery.
- **Switches (corrected by Honza):** the big **emergency switch cuts the whole robot, including the Jetson and sensors**. The small **red switch cuts only the motor side**. Honza finds the opposite assignment more intuitive, but leaves it as it is for now.
- **Unknown thin yellow wire** leaves the battery pack next to the thick red and black power cables. Its purpose is not known. See [open-questions.md](../open-questions.md).
- **After about 30 min of charging (2026-11-23): 15.8 V measured with charging switched off and the pack unloaded** (about 3.95 V per cell, roughly 80 % if it were a rested reading). This is a surprisingly fast rise for a ~70 W adapter (about 3–4 A, so about 2 Ah in 30 min) on a nominal 15 Ah pack. Either it was surface charge right after disconnect, or the real capacity is much lower than 15 Ah. To be settled by a rested reading (10–15 min) and by measuring charge current and total charge until full. The adapter got warm but not hot.
- The charge path is a separate branch from the supply path (Honza). Robot supply: either the 230 V adapter or the battery, never both at once (the two relays in the capacitive power holder).

- **First boot 2026-11-23:** the Jetson is on the home network (WiFi, no Ethernet) at **192.168.1.21** (the address the legacy stack used), MAC a0:a8:cd:04:52:4a, answers ping in about 2 ms, SSH port 22 open. Powered from the 230 V adapter.
