# Module 3 — Sensors, IMU and Protocol Design

**Goal:** understand what the MPU-9250 really measures, why raw numbers lie, how to fuse them, and how to move data reliably over a noisy wire.
**Pairs with:** GUIDE Phase 3 (and Phase 6 for the filter). **Time:** 1–2 weeks.

## Contents
1. [What an IMU measures](#1-what-an-imu-measures)
2. [Reading the MPU-9250](#2-reading-the-mpu-9250)
3. [Errors and calibration](#3-errors-and-calibration)
4. [Attitude estimation](#4-attitude-estimation)
5. [Protocol design](#5-protocol-design)
6. [CRC explained](#6-crc-explained)
7. [Time and sampling](#7-time-and-sampling)
8. [Exercises](#8-exercises)

---

## 1. What an IMU measures

| Sensor | Measures | Unit | Strength | Weakness |
|---|---|---|---|---|
| **Gyroscope** | Angular **rate** about x, y, z | rad/s | Smooth, fast, good short-term | **Drifts** when integrated (bias) |
| **Accelerometer** | **Specific force** (gravity + motion) | m/s² | Gives absolute roll/pitch from gravity when still | Noisy; confused by vibration/acceleration |
| **Magnetometer** (AK8963) | Magnetic field vector | µT | Absolute heading (yaw) | Distorted by motors, steel, battery wires |

An accelerometer at rest reads **+1 g upward on the axis pointing up** (it measures the reaction to gravity, not gravity itself). Flat and level with Z up: `(0, 0, +9.81)`.

Frame convention (ROS REP-103): **x forward, y left, z up**, right-handed. Positive yaw = counter-clockwise seen from above.

```text
         z (up)
         │   x (forward)
         │  ╱
         │ ╱
         └────── y (left)
```

## 2. Reading the MPU-9250

| Item | Value |
|---|---|
| I²C address | `0x68` (AD0 low) |
| `WHO_AM_I` (0x75) | `0x71` (MPU-9250), some clones return `0x73` or others: note yours |
| Accel/temp/gyro burst | start at `0x3B`, 14 bytes: AX_H AX_L AY.. AZ.. TEMP.. GX.. GY.. GZ.. (big-endian pairs) |
| Config | `ACCEL_CONFIG` (0x1C): ±4 g → 8192 LSB/g · `GYRO_CONFIG` (0x1B): ±500 °/s → 65.5 LSB/(°/s) |
| Sample rate / filter | `SMPLRT_DIV` (0x19), `CONFIG` (0x1A) DLPF, `ACCEL_CONFIG2` (0x1D) |
| Magnetometer access | Set `INT_PIN_CFG` (0x37) bit 1 `BYPASS_EN`, then the AK8963 appears at `0x0C` |
| AK8963 | `WIA` (0x00) = `0x48`; `CNTL1` (0x0A): 16-bit + continuous mode 2 (100 Hz) = `0x16`; data `HXL` (0x03) 7 bytes (little-endian, last byte `ST2` must be read to release the data) |
| Mag sensitivity adjust | Read fuse ROM (`ASAX/Y/Z`, 0x10) once; `Hadj = H · ((ASA − 128)/256 + 1)` |
| Mag axes | AK8963 axes differ from the MPU axes: remap (x↔y swap, z inverted on many boards). **Verify by rotating the board.** |

Choose the full-scale range deliberately: smaller range = better resolution but clips on hard bumps. Tracked robots vibrate; ±4 g and ±500 °/s are sensible.

Use **burst reads**: reading registers one by one gives samples from slightly different times (and costs bus time).

## 3. Errors and calibration

| Error | Effect | Fix |
|---|---|---|
| **Gyro bias** (offset when still) | Yaw drifts steadily | Average 200–500 stationary samples at boot; subtract |
| Gyro **temperature drift** | Bias changes as the chip warms | Re-run `CAL`; later, model bias vs temperature |
| **Accel offset/scale** | Wrong tilt | 6-position calibration |
| **Mag hard-iron** (constant offset from magnets/currents) | Circle in mag plot shifted from origin | Rotate in all directions, subtract center `(max+min)/2` |
| **Mag soft-iron** (distorts shape) | Circle becomes ellipse | Scale axes to equalize radii (or full ellipsoid fit) |
| **Noise** | Jitter in readings | Digital low-pass filter (DLPF) config; averaging |
| **Vibration** | Aliasing, accel garbage | Soft mounting, DLPF, mount away from motors |

Gyro bias calibration procedure on the MCU (`flags` bit2 set while running):

```text
sum = 0
for 200 samples (at 10 ms): sum += raw_gyro
bias = sum / 200          (store as int16, per axis)
reject calibration if peak-to-peak during the window > threshold   (robot moved)
```

Do **mag calibration with motors off** and the IMU mounted on the robot (the robot's own metal is part of the field).

## 4. Attitude estimation

**Roll and pitch from gravity** (when not accelerating):

```text
roll  = atan2(ay, az)
pitch = atan2(−ax, sqrt(ay² + az²))
```

**Yaw** cannot come from gravity; it needs the magnetometer, or gyro integration (drifts).

**Complementary filter** (simple, great for learning):

```text
angle = α · (angle + gyro · dt) + (1 − α) · accel_angle        α ≈ 0.98
```
Gyro is trusted short-term (high-pass); accelerometer corrects long-term (low-pass).

**Madgwick filter** (used on the Pi): quaternion state, gradient-descent correction toward gravity (and magnetic north when the mag is used). One tuning gain `β`. Works at 100 Hz comfortably in Python. Use the **IMU-only** variant for tracked robots with noisy magnetic environments, and add the mag only after you've checked it is trustworthy.

Why quaternions: no gimbal lock, cheap to integrate, smooth. Convert to Euler **only for display**.

**Kalman/EKF** is the heavier-weight, probabilistic version: covered in Module 6.

## 5. Protocol design

A good serial protocol answers these questions. See [PROTOCOL.md](../PROTOCOL.md) for PulseRT's answers.

| Question | Why it matters | PulseRT answer |
|---|---|---|
| How does the receiver find the start of a message? | Bytes get lost; you may start mid-stream | `0xAA 0x55` header + resync |
| How long is the message? | Parser needs to know where it ends | Explicit `LEN`, bounded per type |
| Is the message intact? | Noise, brown-outs, cable flicker | CRC-16 |
| What kind of message is it? | Extensibility | `TYPE` byte at a fixed offset |
| Byte order? | Mixed-endian bugs | Little-endian everywhere |
| What if it's from a newer firmware? | Forward compatibility | Ignore unknown types |
| Did the command arrive? | Safety | ACK with `seq` and status |
| What if frames are lost? | Gaps in data | `seq` counter in IMU frames |

Design principles:

1. **Never trust the header alone.** `0xAA 0x55` can appear in data. Trust header + length + CRC.
2. **Resync cheaply**: after a bad CRC, advance one byte past the false header and scan again.
3. **Bound every length** to stop one corrupted `LEN` from stalling the parser.
4. **Fixed-width types**, explicit packing (`__attribute__((packed))` or manual byte writes). Never `memcpy` a compiler-padded struct onto the wire.
5. **Test with garbage**: fuzz it (random bytes, truncated frames, bit flips).

Typical failure the CRC prevents: a motor-noise glitch flips a bit in the `L` field of a MOTOR command. Without a CRC the robot lunges; with a CRC the frame is dropped and the watchdog does its job.

## 6. CRC explained

A CRC treats the message as a big binary polynomial and takes the remainder when divided by a fixed generator polynomial. It detects:

- all single-bit errors,
- all double-bit errors within the message length limit,
- all odd numbers of bit errors (if the polynomial has factor `x+1`),
- all burst errors up to the CRC width (16 bits).

An XOR checksum misses, for example, two flipped bits in the same bit position of different bytes.

CRC-16/CCITT-FALSE: polynomial `0x1021`, initial value `0xFFFF`, MSB-first. Known check: `crc("123456789") = 0x29B1`. Implement it bitwise first (see PROTOCOL.md), then try a 16-entry (nibble) lookup table if CPU time matters. Don't spend 512 B of flash/RAM on a 256-entry table on this chip without a reason.

## 7. Time and sampling

- Sample at a **fixed period** (`vTaskDelayUntil`) and timestamp each sample with `micros()` **right after the I²C read completes**.
- **Nyquist:** sample rate must exceed twice the highest frequency you care about. 100 Hz sampling sees up to 50 Hz; vibration above that aliases into your data. Hence the sensor's digital low-pass filter.
- `micros()` wraps every 2³² µs ≈ 71.6 min: **unwrap** on the Pi.
- AK8963 updates at its own rate (100 Hz max): you may read the same mag sample twice; use the `DRDY` bit (and set `flags` bit1 when not ready).
- MCU and host clocks run at slightly different rates (crystal ppm error). See the clock-skew fit in [MEASUREMENTS.md](../MEASUREMENTS.md#2-end-to-end-latency).

## 8. Exercises

**E1.** Read `WHO_AM_I`, accel and gyro; print raw counts. Lay the board flat, then on each of its 6 faces; verify `±8192` on the right axis and explain the sign.

**E2.** Compute gyro bias with 200 samples. Integrate yaw for 60 s with and without bias subtraction; plot both.

**E3.** Record the magnetometer while rotating the robot slowly through a full circle; plot `mx` vs `my`. Find the hard-iron offset. Now power the motors and repeat. How much does the circle shift?

**E4.** Implement the complementary filter on the Pi; shake the board and observe. Tune α.

**E5.** Port the Madgwick filter; compare with E4 on a tilt-and-return test. Which returns to zero faster?

**E6.** Write the frame parser in Python. Fuzz it: random garbage, truncated frames, every single-bit flip of a valid frame. Count false accepts (expect zero).

**E7.** Deliberately corrupt the TX line (touch a wire, or inject errors in software). Plot CRC errors/second as the motors run.

**E8.** Prove aliasing: shake the IMU at 90 Hz and watch what appears in the 100 Hz stream; then change the DLPF and repeat.

### Checkpoint questions
1. What does an accelerometer read when the robot is in free fall?
2. Why does gyro-only yaw always drift?
3. Why do we trust header + length + CRC and not just the header?
4. What breaks first when motors turn on: gyro, accel, or magnetometer? Why?
5. How would you detect that the AK8963 returned stale data?
