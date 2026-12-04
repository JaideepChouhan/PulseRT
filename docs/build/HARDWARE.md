# Hardware

## Bill of materials

| # | Part | Qty | Notes |
|---|---|:-:|---|
| 1 | Tracked chassis with 2 DC gear motors | 1 | Motor stall current decides driver, fuse and wiring |
| 2 | Arduino UNO R3 (ATmega328P) | 1 | 16 MHz, 2 KB SRAM, 32 KB flash, 1 KB EEPROM |
| 3 | MPU-9250 breakout (GY-9250 style) | 1 | Check whether it is 3.3 V or 5 V tolerant (see below) |
| 4 | Cytron MDD20A dual motor driver | 1 | 20 A per channel, PWM + DIR mode |
| 5 | Raspberry Pi 4B 4 GB + 32 GB SD | 1 | Ubuntu 24.04.5 LTS, aarch64 |
| 6 | Motor battery (2S–3S LiPo or NiMH pack) | 1 | Match motor voltage and driver limits |
| 7 | 5 V buck converter, ≥ 3 A, with input capacitor | 1 | **Dedicated to the Pi**, not shared with motor noise |
| 8 | Master kill switch + inline fuse | 1 each | On the motor battery positive line |
| 9 | Capacitors: 100 nF ceramic (×2, one per motor), 470–1000 µF electrolytic at driver input | — | Motor noise suppression |
| 10 | Logic analyzer (8-ch USB, sigrok-compatible) | 1 | Phase 8 |
| 11 | Jumper wires, perfboard, heat-shrink, standoffs | — | Strain relief for every connector |
| 12 | *(Phase 10)* Quadrature encoders or hall sensors ×2 | 2 | For odometry and speed PID |
| 13 | *(Phase 12)* 2D LiDAR (e.g. RPLidar A1/C1 class) | 1 | First SLAM sensor |
| 14 | *(Phase 12)* USB camera or depth camera | 1 | Visual odometry experiments |

## Edge computer (your actual Pi)

| Property | Value |
|---|---|
| Board | Raspberry Pi 4 Model B Rev 1.4 |
| CPU | 4 × Cortex-A72, up to 1.8 GHz, aarch64 |
| RAM | 3.7 GiB usable, **no swap by default** |
| Storage | 29 GB SD card (about 25 GB free) |
| OS | Ubuntu 24.04.5 LTS (Noble), the target platform for ROS 2 Jazzy |

Practical consequences:

- Add small **zram** swap before compiling anything big or running SLAM.
- SD cards wear out. Keep logs light (`journald` volatile storage or `log2ram`), write measurement CSVs sparingly.
- Cooling matters: a heatsink and fan keep the Pi 4 from throttling during SLAM later.

## Block diagram and power

```mermaid
flowchart LR
    BAT[Battery pack] --> KILL{{Kill switch + fuse}}
    KILL --> DRV[MDD20A motor driver]
    DRV --> ML[Left motor]
    DRV --> MR[Right motor]
    KILL --> BUCK[5 V buck >= 3 A]
    BUCK --> PI[Raspberry Pi 4]
    PI -- USB --> UNO[Arduino UNO]
    UNO -- 5 V logic --> DRV
    UNO -- I2C --> IMU[MPU-9250 + AK8963]
    UNO -. D2 D3 .-> ENC[Encoders]
```

Power rules that prevent most "mysterious" failures:

1. **Common ground** between battery negative, MDD20A GND, and the UNO (the UNO gets it through the driver logic ground; verify with a multimeter).
2. **Never power the motors from USB.** The UNO is powered by the Pi's USB port (≈ 50–100 mA here).
3. **The Pi has its own buck converter.** Motor start/stall transients on a shared rail cause Pi under-voltage and USB drops.
4. Put the **kill switch and fuse** on the motor line. Test the kill switch before every driving session.
5. Keep motor wires **short, twisted**, and away from the IMU and I²C wires.

## Wiring

### UNO ↔ MDD20A (PWM + DIR mode)

| Signal | UNO pin | MDD20A pin | Notes |
|---|---|---|---|
| Left PWM | D5 | PWM1 | Timer0 PWM (~980 Hz) |
| Left DIR | D4 | DIR1 | |
| Right PWM | D6 | PWM2 | Timer0 PWM (~980 Hz) |
| Right DIR | D7 | DIR2 | |
| GND | GND | GND | Common ground |

D5/D6 PWM share **Timer0** with Arduino's `millis()`. Do not reconfigure Timer0 frequency without accounting for that. Timer1 is reserved for the RTOS tick.

### UNO ↔ MPU-9250

| MPU-9250 | UNO | Notes |
|---|---|---|
| VCC | 3V3 or 5V | **Check your breakout** (see below) |
| GND | GND | |
| SDA | A4 | |
| SCL | A5 | |
| AD0 | GND | I²C address `0x68` (AK8963 at `0x0C` in bypass mode) |
| INT | not used | Optional: wire to D3 later for data-ready |

> **3.3 V vs 5 V trap.** The MPU-9250 itself is a 3.3 V device. Many breakouts add a regulator, but the I²C
> pull-ups may still go to the supply you chose, and the UNO's internal pull-ups pull to 5 V. If your board does
> not explicitly say "5 V I²C tolerant", power it from **3V3** and put a bidirectional **I²C level shifter** between it and A4/A5.

### Mounting the IMU (axis convention)

Mount flat, chip **X forward**, **Y left**, **Z up** (matches ROS REP-103: x forward, y left, z up). If you mount differently, change only the `remap()` function in `firmware/imu.cpp` and document it. Keep the IMU **away from the motors and battery cables**: the magnetometer will see them.

### UNO ↔ Pi

USB-A to USB-B. The UNO enumerates as `/dev/ttyACM0` (VID:PID `2341:0043` for genuine boards). Use the udev symlink `/dev/pulsert-mcu` from [`deploy/99-pulsert.rules`](../GUIDE.md#phase-0--environment).

### Encoders (Phase 10)

| Signal | UNO pin |
|---|---|
| Left A | D2 (INT0) |
| Left B | D8 (PCINT) or any free GPIO |
| Right A | D3 (INT1) |
| Right B | D9 (PCINT) or any free GPIO |

## Tracked-robot notes

- A tracked chassis turns by **skid steering**: the tracks must scrub sideways to rotate. Expect:
  - Higher motor current during in-place turns (size your fuse and driver accordingly).
  - A minimum PWM (**stiction**) below which one track stalls.
  - **Wheel odometry underestimates rotation**; fuse it with the gyro (Phase 10 and ROS 2 EKF).
- Differential command mapping from joystick `(x, y)` to `(L, R)`:

```text
L = clamp(y + x, -1, 1) * 255
R = clamp(y - x, -1, 1) * 255
```

- Add a **slew-rate limit** in firmware so the gearbox and battery do not see step commands.

## Safety checklist (before every session)

- [ ] Wheels/tracks **off the ground** for the first power-up after any firmware change
- [ ] Kill switch tested
- [ ] Battery voltage checked; no hot connectors after the last run
- [ ] Cables strain-relieved and clear of the tracks
- [ ] Robot in an area with no stairs or edges; you are within reach
- [ ] Dashboard shows `LINK` green and counters at expected values before you give any throttle
