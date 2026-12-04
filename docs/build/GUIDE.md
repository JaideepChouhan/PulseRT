# PulseRT — Build Guide

> The working document. [`README.md`](README.md) says what PulseRT *is*; this file says how to *build* it,
> in order, with a gate at the end of every phase. Study material lives in
> [`docs/learning/`](docs/learning/README.md). Read the matching module **before** each phase.

## Table of contents

1. [How to use this guide](#how-to-use-this-guide)
2. [What changed from the original plan](#what-changed-from-the-original-plan)
3. [Prerequisites](#prerequisites)
4. [Phase 0 — Environment](#phase-0--environment)
5. [Phase 1 — Bare-metal bootcamp](#phase-1--bare-metal-bootcamp-no-rtos-yet)
6. [Phase 2 — FreeRTOS skeleton](#phase-2--freertos-skeleton)
7. [Phase 3 — IMU + protocol](#phase-3--imu--protocol)
8. [Phase 4 — Motors + safety](#phase-4--motors--safety)
9. [Phase 5 — Health telemetry](#phase-5--health-telemetry)
10. [Phase 6 — Pi bridge](#phase-6--pi-bridge)
11. [Phase 7 — Dashboard](#phase-7--dashboard)
12. [Phase 8 — Measurement](#phase-8--measurement)
13. [Phase 9 — Integration, docs, demo](#phase-9--integration-docs-demo)
14. [Phase 10 — Encoders + speed PID](#phase-10--encoders--speed-pid)
15. [Phase 11 — Real-time Linux on the Pi](#phase-11--real-time-linux-on-the-pi)
16. [Phase 12 — ROS 2 Jazzy and SLAM](#phase-12--ros-2-jazzy-and-slam)
17. [Testing plan](#testing-plan)
18. [Troubleshooting](#troubleshooting)

---

## How to use this guide

- Work **in order**. Do not start a phase until the previous gate is ticked.
- Every phase has **Goal → Learn first → Tasks → Gate → Deliverable**. Tag the commit (`phase-N`) when the gate passes.
- Keep a lab notebook in `docs/measurements/`. Numbers from Phase 5 become design decisions; numbers from Phase 8 become your results table.
- **Never debug blind.** Print or measure first (stack HWM, GPIO toggle, logic analyzer), then change.
- Time estimates assume evenings and weekends. Double them for a first embedded project. The full plan is ~14–18 weeks to Phase 9 ("complete"), then optional phases.

---

## What changed from the original plan

These are deliberate improvements. Each one is also a learning topic.

| # | Original | Now | Why |
|---|---|---|---|
| 1 | Raspberry Pi 5 / "laptop or Pi" | **Raspberry Pi 4B 4 GB on the robot**, Ubuntu 24.04 | Matches your hardware. Ubuntu 24.04 is the supported platform for **ROS 2 Jazzy**. |
| 2 | Start directly with FreeRTOS | **Phase 1 bare-metal bootcamp** first | You cannot judge what an RTOS gives you until you have felt a super-loop's limits. |
| 3 | 43-byte IMU packet with `float`s, optional type byte, XOR checksum | **Uniform frame: header, type, length, payload, CRC-16**; IMU sent as **raw `int16`** (30 B) | The old IMU/VITALS formats were ambiguous to parse (a timestamp byte could equal a type byte). XOR misses many burst errors. AVR soft-float is slow; the Pi converts units for free. |
| 4 | Host → MCU as ASCII (`M 200 -150`) | **Binary frames with CRC and ACK** | A corrupted ASCII command can drive the motors. Same parser both directions. |
| 5 | 20 ms polling `CmdRxTask` | **Interrupt-driven UART + semaphore/notification** | Real ISR→task signalling and non-blocking TX. Stretch goal inside Phase 5. |
| 6 | Timer1 ISR every 50 µs for run-time stats | **`micros()` as the run-time counter** | A 20 kHz ISR would burn roughly 5 % CPU on a 16 MHz AVR. |
| 7 | Tick source assumed to be 1 kHz | **Phase 0 verifies the tick source** | The Arduino FreeRTOS library may default to the watchdog timer (coarse tick). You need a 1 ms tick for 10 ms periods. |
| 8 | RM bound quoted as 0.693 for 5 tasks | **0.743** (`n(2^(1/n)−1)`, n=5) | Original used the n→∞ limit. |
| 9 | `watchdog_resets` | Split into **`link_loss_events`** and **`mcu_resets`** (+ `MCUSR` reset cause) | They are different failures. |
| 10 | Dashboard filter in JS | **Madgwick filter on the Pi** | One authoritative attitude pipeline; reusable for ROS 2. |
| 11 | Open-loop PWM only | **Encoders + speed PID on the MCU** (Phase 10) | "Closed-loop control stays on the MCU" should be true. Needed for SLAM odometry. |
| 12 | Bridge on laptop | **Bridge on the robot as `systemd` services** | A robot that boots and works is a robot you can demo. |
| 13 | PREEMPT_RT + ROS 2 + RP2040 as vague extras | **Phases 11–12** with realistic Pi 4 scoping | See [FUTURE_ROS2_SLAM.md](docs/FUTURE_ROS2_SLAM.md). |

---

## Prerequisites

**Hardware** (details in [HARDWARE.md](docs/HARDWARE.md))

- [ ] Arduino UNO + USB cable, MPU-9250 breakout, Cytron MDD20A
- [ ] Tracked chassis + 2 DC gear motors + battery pack + **separate** 5 V buck converter (≥ 3 A) for the Pi
- [ ] Raspberry Pi 4B (4 GB) with Ubuntu 24.04 flashed (you already have this)
- [ ] Logic analyzer (8-ch USB clone is fine) for Phase 8
- [ ] Hardware **kill switch** on the motor battery line, and a fuse
- [ ] Breadboard, jumpers, a 100 µF + 100 nF capacitor set

**Software**

- [ ] Arduino IDE 2.x or `arduino-cli`
- [ ] Python 3.12 (ships with Ubuntu 24.04), `venv`, `git`
- [ ] `sigrok-cli` / PulseView on your laptop
- [ ] A browser on your phone/laptop

**Knowledge:** skim [`learning/01-embedded-fundamentals.md`](docs/learning/01-embedded-fundamentals.md) before Phase 1.

---

## Phase 0 — Environment

**Goal:** Pi and UNO both usable; a bare FreeRTOS blink running; repo skeleton created.
**Learn first:** [learning/01](docs/learning/01-embedded-fundamentals.md) §1–2.

### Tasks

**Pi (you already have Ubuntu 24.04 aarch64, 4 GB RAM, 29 GB SD, no swap):**

```bash
sudo apt update && sudo apt full-upgrade -y
sudo apt install -y git python3-venv python3-pip build-essential \
                    arduino-cli minicom sigrok-cli htop chrony
sudo usermod -aG dialout $USER           # serial access; log out/in afterwards
# Optional: a little swap protects builds/SLAM from OOM (SD cards wear, keep it small)
sudo apt install -y zram-config
```

If `arduino-cli` is not in apt, use the official install script from the Arduino CLI docs.

**Stable device name** (UNO may appear as `ttyACM0` or `ttyACM1`):

```bash
udevadm info -a -n /dev/ttyACM0 | grep -E 'idVendor|idProduct|serial' | head
# deploy/99-pulsert.rules
SUBSYSTEM=="tty", ATTRS{idVendor}=="2341", ATTRS{idProduct}=="0043", SYMLINK+="pulsert-mcu"
```

> UNO clones with a **CH340** chip show up as `ttyUSB*` and Ubuntu's `brltty` can grab them.
> Fix: `sudo apt remove brltty`.

**FreeRTOS on the UNO**

- [ ] `arduino-cli core install arduino:avr`
- [ ] Install the Arduino **FreeRTOS** library (Library Manager) or vendor the AVR port into `firmware/FreeRTOS/`
- [ ] **Find out which timer drives the tick.** Open `portable` / `port.c` of the port you chose.
      - If it uses the **watchdog timer**, the tick is ≥ 15 ms, which is too coarse. Switch to a timer-based tick.
      - Recommended: **Timer1 in CTC mode at 1 kHz** (`OCR1A = 249`, prescaler 64). Timer0 is `millis()` **and** PWM for pins 5/6; Timer2 is PWM for 3/11. Timer1 is free.
- [ ] `FreeRTOSConfig.h` starting point:

```c
#define configUSE_PREEMPTION                 1
#define configUSE_IDLE_HOOK                  1
#define configUSE_TICK_HOOK                  0
#define configCPU_CLOCK_HZ                   16000000UL
#define configTICK_RATE_HZ                   1000
#define configMAX_PRIORITIES                 6
#define configMINIMAL_STACK_SIZE             85      /* AVR: stack "words" are BYTES */
#define configTOTAL_HEAP_SIZE                256
#define configSUPPORT_STATIC_ALLOCATION      1
#define configSUPPORT_DYNAMIC_ALLOCATION     0
#define configCHECK_FOR_STACK_OVERFLOW       2
#define configUSE_MUTEXES                    1
#define configUSE_TASK_NOTIFICATIONS         1
#define configUSE_COUNTING_SEMAPHORES        0
#define configUSE_TRACE_FACILITY             1
#define configGENERATE_RUN_TIME_STATS        1
#define configUSE_TIMERS                     0
#define configMAX_TASK_NAME_LEN              6
#define INCLUDE_vTaskDelayUntil              1
#define INCLUDE_uxTaskGetStackHighWaterMark  1
#define INCLUDE_eTaskGetState                1
/* run-time counter without an extra ISR: */
#define portCONFIGURE_TIMER_FOR_RUN_TIME_STATS()  /* nothing */
#define portGET_RUN_TIME_COUNTER_VALUE()          ((uint32_t)micros())
```

- [ ] Implement `vApplicationStackOverflowHook` (blink an SOS pattern), `vApplicationGetIdleTaskMemory`, `vApplicationIdleHook` (`set_sleep_mode(SLEEP_MODE_IDLE); sleep_mode();`)
- [ ] Wire `configASSERT(x)` to "print + halt"

### Gate

- [ ] Compiles with `-Wall -Wextra` and zero warnings
- [ ] Blink task toggles the LED at **exactly 1 Hz** (verify with a logic analyzer or scope, not by eye)
- [ ] You can explain in two sentences which timer drives the tick and why

**Deliverable:** commit `phase-0`.

---

## Phase 1 — Bare-metal bootcamp (no RTOS yet)

**Goal:** Feel the problem the RTOS solves. Build each peripheral driver *without* FreeRTOS.
**Learn first:** [learning/01](docs/learning/01-embedded-fundamentals.md) all.

### Tasks (each is a small standalone sketch under `labs/`)

- [ ] **Lab 1: GPIO + timer.** Blink with `millis()`, then with a Timer1 compare ISR. Measure both on a scope.
- [ ] **Lab 2: PWM.** Drive one motor through the MDD20A with `analogWrite`; sweep duty; observe waveform at 490/980 Hz.
- [ ] **Lab 3: UART.** Write a **ring-buffer, interrupt-driven** TX/RX driver on USART0 (no `Serial`). Echo bytes. Measure max throughput.
- [ ] **Lab 4: I²C.** Raw register access (`Wire`): read `WHO_AM_I` (0x75, expect `0x71` or `0x73` depending on silicon), then burst-read 14 bytes of accel/temp/gyro.
- [ ] **Lab 5: AK8963.** Enable bypass (`INT_PIN_CFG` bit 1), read magnetometer WHO_AM_I (0x00 → `0x48`), run continuous mode 2 (100 Hz).
- [ ] **Lab 6: The super-loop pain.** Combine labs 2, 3 and 5 in one `loop()` at 100 Hz. Then add a deliberately slow 20 ms task. Watch the IMU period jitter and the watchdog logic get late. Record it. This is your "before" data for Phase 8.

### Gate

- [ ] All six labs run; you have a jitter capture from Lab 6 showing the super-loop failing
- [ ] You can answer: *What does an RTOS buy me that an ISR plus a state machine does not?*

**Deliverable:** `labs/` committed, tag `phase-1`.

---

## Phase 2 — FreeRTOS skeleton

**Goal:** Three tasks (Sensor, UartTx, Motor) plus the first queues, running on static allocation.
**Learn first:** [learning/02](docs/learning/02-freertos-and-rtos-theory.md) §1–5.

### Tasks

- [ ] `SensorTask` (prio 4, 10 ms, `vTaskDelayUntil`): sample IMU, push `imu_sample_t` into `imu_q`
- [ ] `UartTxTask` (prio 3): block on `imu_q`, build frame, write to TX ring
- [ ] `MotorTask` (prio 5, 10 ms): read `motor_q` with a timeout; apply PWM
- [ ] Static storage:

```c
#define IMU_Q_LEN   4
#define MOTOR_Q_LEN 2
typedef struct { uint32_t t_us; uint8_t seq, flags; int16_t a[3], g[3], m[3]; } imu_raw_t;  /* 24 B */
typedef struct { int16_t L, R; uint8_t seq; } motor_cmd_t;                                   /* 5 B  */

static StaticQueue_t imu_q_cb, motor_q_cb;
static uint8_t imu_q_mem[IMU_Q_LEN * sizeof(imu_raw_t)];
static uint8_t motor_q_mem[MOTOR_Q_LEN * sizeof(motor_cmd_t)];
```

- [ ] `imu_dropped` counter if `xQueueSend(..., 0)` fails
- [ ] Print stack HWM per task every 10 s over serial
- [ ] **Before trimming any buffer, print high-water marks.** Never shrink by feel.

### Gate

- [ ] `imu_raw_t` stream measured at **100 Hz ± 1** over 60 s
- [ ] No overflow hook triggers in 10 minutes
- [ ] Free SRAM reported by `arduino-cli compile` ≥ 300 B (first-cut expectation; will tighten in Phase 5)

**Deliverable:** `phase-2`.

---

## Phase 3 — IMU + protocol

**Goal:** Real sensor data in the real frame format, parsed correctly on the Pi.
**Learn first:** [learning/03](docs/learning/03-sensors-imu-and-protocols.md), [PROTOCOL.md](docs/PROTOCOL.md).

### Tasks

- [ ] Implement `protocol.cpp`: `frame_begin()`, `frame_put()`, CRC-16/CCITT-FALSE, `build_imu()`
- [ ] Gyro-bias calibration at boot (average 200 samples, motors stopped; store in RAM, optionally EEPROM)
- [ ] Count `i2c_errors` whenever `Wire.endTransmission() != 0` or `requestFrom` returns short
- [ ] `bridge/protocol.py`: `crc16`, `find_header`, `parse_frame`, `parse_imu` (shared by tests and the bridge)
- [ ] `bridge/tests/test_protocol.py` using the vectors in [PROTOCOL.md](docs/PROTOCOL.md)
- [ ] Write a quick `tools/dump_frames.py` that prints decoded IMU frames from the serial port

### Gate

- [ ] 60 s capture: **≥ 99.9 %** frames pass CRC; accel Z ≈ 1 g when flat; gyro ≈ 0 when still
- [ ] `pytest` passes: round-trip, single-bit-flip rejection on every byte, garbage-prefix resync

**Deliverable:** `phase-3`.

---

## Phase 4 — Motors + safety

**Goal:** Drive the tracks safely. Nothing upstream may keep a motor running.
**Learn first:** [learning/04](docs/learning/04-motors-and-control.md).

### Tasks

- [ ] `motors.cpp`: `set_motor(L, R)` using PWM + DIR; ±10 deadband; clamp to ±255; slew-rate limit (e.g. 40 PWM counts per 10 ms) to protect the gearbox and battery
- [ ] `CmdRxTask`: state machine parser for `MOTOR 0x10`, `CAL 0x11`, `PING 0x12`; reply `ACK 0x81`
- [ ] **Layer 1: command watchdog** in `MotorTask`: if `now − last_cmd ≥ WATCHDOG_MS (500)`, set outputs to 0 and increment `motor_stale_count`
- [ ] **Layer 2: AVR hardware watchdog** (`avr/wdt.h`, 1 s) petted by the *lowest-priority non-idle task or the idle hook*, so a hung scheduler resets the MCU. Record `MCUSR` at boot (`mcu_resets`, reset cause). Check that the port does not already use the WDT for its tick.
- [ ] Boot with motors **off** and outputs low *before* anything else in `setup()`
- [ ] Track-specific: when turning in place, tracks scrub. Add a per-side minimum PWM (stiction) and test on the real floor

### Gate

- [ ] `MOTOR 200 -150` then silence → tracks stop within 500 ms (logic analyzer on PWM pin)
- [ ] Command → PWM change < 20 ms
- [ ] Pull USB while driving → tracks stop; replug → robot does **not** lurch
- [ ] Deliberately hang `SensorTask` in an infinite loop → hardware WDT resets the MCU; motors default to off during reset

**Deliverable:** `phase-4`.

---

## Phase 5 — Health telemetry

**Goal:** Make the RTOS observable (the project's signature feature).
**Learn first:** [learning/02](docs/learning/02-freertos-and-rtos-theory.md) §6–9.

### Tasks

- [ ] `HealthTask` (prio 1, 500 ms): collect `uxTaskGetStackHighWaterMark`, `eTaskGetState`, queue fill, free heap, run-time counters per task
- [ ] **Avoid `vTaskGetRunTimeStats()`'s `sprintf`** on a 2 KB part. Use `vTaskGetInfo()` per task handle and send **cumulative counters**; the Pi computes percentages by differencing
- [ ] `sensor_jitter_us` = peak `|actual − expected|` over the last 50 periods
- [ ] `build_vitals()` per [PROTOCOL.md](docs/PROTOCOL.md) (63-byte payload)
- [ ] Mutex around shared motor state between `MotorTask` and `HealthTask` (priority inheritance is built in to `xSemaphoreCreateMutex`)
- [ ] `taskENTER_CRITICAL` around counters touched from ISRs
- [ ] **Stretch:** replace `Serial` RX with your own USART ISR that gives a binary semaphore (`xSemaphoreGiveFromISR`) or a direct-to-task notification; measure the difference
- [ ] Persist `link_loss_events` in EEPROM (batch writes: RAM accumulate, flush on CAL or every 50 increments)
- [ ] **Priority-inversion lab** behind `#ifdef DEMO_PRIORITY_INVERSION`: `CmdRxTask` takes a *non-inheriting* binary semaphore as a lock for 50 ms; `SensorTask` (middle priority) runs; `MotorTask` blocks on the lock. Capture on the logic analyzer, then switch to a real mutex and re-capture

### Gate

- [ ] VITALS at 2 Hz alongside IMU at 100 Hz, no queue drops
- [ ] `sensor_jitter_us` < 500 µs at idle
- [ ] Priority-inversion capture shows > 10 ms blocked before, < 1 ms after
- [ ] Pull USB, replug → `link_loss_events` +1 and persists across power cycle

**Deliverable:** `phase-5`.

---

## Phase 6 — Pi bridge

**Goal:** Reliable serial ↔ WebSocket gateway running as a service on the Pi.
**Learn first:** [learning/05](docs/learning/05-linux-edge-and-python-asyncio.md).

### Tasks

- [ ] `bridge/bridge.py` (asyncio): serial reader → frame parser → publisher → WebSocket clients; WebSocket commands → serial writer
- [ ] **Latest-value coalescing:** keep `latest["imu"]`, `latest["health"]`; per-client send loop at ≤ 50 Hz; skip a client whose write buffer is large (count `dropped`)
- [ ] **Command safety:** validate JSON, clamp L/R, rate-limit to 30 Hz; the bridge must keep sending `PING`/last command at ≥ 10 Hz *only while a client is actively sending*; if the client goes silent, stop sending and let the MCU watchdog do its job
- [ ] `bridge/attitude.py`: Madgwick (or complementary) filter from raw IMU; magnetometer hard-iron offsets from a calibration run
- [ ] `--port auto` via `serial.tools.list_ports` or `/dev/pulsert-mcu`
- [ ] Stats line every 5 s: `rx_imu=… rx_vitals=… crc_err=… resync=… dropped=… clients=…`
- [ ] `requirements.txt` (pin the versions **you tested**): `pyserial-asyncio-fast`, `websockets`, `orjson`, `pytest`
- [ ] `deploy/pulsert-bridge.service`:

```ini
[Unit]
Description=PulseRT bridge
After=network.target

[Service]
User=rasp
WorkingDirectory=/home/rasp/PulseRT/bridge
ExecStart=/home/rasp/PulseRT/bridge/.venv/bin/python bridge.py --port /dev/pulsert-mcu --ws-port 8765
Restart=always
RestartSec=1
Nice=-5

[Install]
WantedBy=multi-user.target
```

### Gate

- [ ] 60 s, one client: `dropped == 0`, `crc_err == 0`
- [ ] Browser throttled to "Slow 3G": `dropped` climbs but `rx_imu` still grows at 100/s
- [ ] Kill the browser: `clients=0`, serial keeps reading. Reconnect: resumes with no restart
- [ ] Reboot the Pi: bridge is up without logging in

**Deliverable:** `phase-6`.

---

## Phase 7 — Dashboard

**Goal:** A page a stranger understands in five seconds, usable from a phone.
**Learn first:** [learning/05](docs/learning/05-linux-edge-and-python-asyncio.md) §5.

```text
┌───────────────────────────────────────────────────────────────────┐
│ PulseRT                                   ● LINK  ● 100 Hz  ● WS  │
├──────────────┬────────────────────────────────────────────────────┤
│   MOTOR      │ ATTITUDE roll/pitch/yaw   [line chart, last 10 s]   │
│  (joystick)  ├───────────────────────┬────────────────────────────┤
│  L:0  R:0    │ STACK HWM [bars]      │ CPU SHARE [doughnut]       │
│ [CAL] [STOP] ├───────────────────────┼────────────────────────────┤
│              │ JITTER µs [sparkline] │ COUNTERS                   │
│              │                       │ link-loss / i2c / stale /  │
│              │                       │ imu-drops / uptime         │
├──────────────┴───────────────────────┴────────────────────────────┤
│ QUEUES  imu_q ▓▓░░  motor_q ░░     FREE HEAP 128 B                │
└───────────────────────────────────────────────────────────────────┘
```

### Tasks

- [ ] CSS Grid, dark theme, touch-friendly joystick (pointer events), no framework
- [ ] WebSocket reconnect with exponential backoff (1 → 2 → 4 … 30 s)
- [ ] Render with `requestAnimationFrame` (≤ 60 fps even if data arrives faster)
- [ ] Joystick → `{"type":"motor","L":…,"R":…}` at 20 Hz; release → zeros; **STOP** latches until the next deliberate touch
- [ ] `STALE` badge if no VITALS for > 2 s; `SENSOR STALE` if no IMU for > 200 ms
- [ ] Lock the screen orientation hints and large tap targets for phone use

### Gate

- [ ] Smooth at 60 fps on your laptop **and** phone
- [ ] USB pull → `STALE` within 2 s; replug clears it
- [ ] Perceived joystick latency < 100 ms over Wi-Fi

**Deliverable:** `phase-7`. Record a 15 s GIF.

---

## Phase 8 — Measurement

**Goal:** Produce evidence. This is what separates this project from a tutorial. Methods in [MEASUREMENTS.md](docs/MEASUREMENTS.md).

- [ ] **8.1 Jitter:** GPIO toggle (`MEASURE_JITTER`) → logic analyzer; 10 min idle + 10 min with motors at 100 %
- [ ] **8.2 Latency:** MCU timestamp → bridge → browser, with clock-skew linear fit
- [ ] **8.3 Stack HWM:** min across 10 min idle + 10 min loaded; right-size = `min_used × 1.25 + 4`; re-measure
- [ ] **8.4 CPU share:** from VITALS cumulative counters; Idle ≥ 70 %
- [ ] **8.5 "Before RTOS vs after":** compare Phase 1 Lab 6 jitter with the Phase 2+ jitter
- [ ] **8.6 Link-loss timing:** logic analyzer from last valid command to PWM = 0

### Gate

- [ ] Every `<fill>` in the README results table is replaced
- [ ] Each measurement doc has raw CSV + one plot + method paragraph

**Deliverable:** `phase-8`.

---

## Phase 9 — Integration, docs, demo

**Goal:** The finished, shareable project. After this, PulseRT is "complete".

- [ ] Mount everything on the tracked chassis; strain-relief all cables; add the kill switch
- [ ] Power test: motors stalled for 2 s, check the Pi does not brown out (`vcgencmd get_throttled` equivalent: watch `dmesg` for under-voltage)
- [ ] 1-hour soak with the robot driving in a loop; no unexpected resets
- [ ] **Capture list for the README** (names must match the README image links):
  - `docs/images/demo.gif`: 15 s drive + dashboard
  - `docs/images/robot.jpg`: clean photo of the robot
  - `docs/images/dashboard.png`: full dashboard screenshot
  - `docs/images/unplug.gif`: USB pull → tracks stop → `STALE`
  - `docs/images/priority_inversion.png`: before/after capture
- [ ] 2-minute video: hardware → boot → drive → unplug → recover → vitals tour
- [ ] Add `LICENSE` (MIT), CI workflow (`arduino-cli compile` + `pytest`), tag `v1.0.0`

### Gate

- [ ] A stranger can clone, flash, run, and drive within **20 minutes** using only the README
- [ ] CI green; all README links resolve

---

## Phase 10 — Encoders + speed PID

**Goal:** Real closed-loop control on the MCU; odometry for ROS 2.
**Learn first:** [learning/04](docs/learning/04-motors-and-control.md) §5–7.

- [ ] Add quadrature encoders (or hall sensors) to both motors. UNO external interrupts are on **D2/D3** (INT0/INT1); use pin-change interrupts if you need more pins
- [ ] Count in the ISR (volatile 16-bit, read inside a critical section); `MotorTask` converts to ticks/s
- [ ] **PI(D) speed controller** per track in `MotorTask` (20 ms), anti-windup on the integrator
- [ ] New frame types: `VEL_CMD 0x13` (target ticks/s or mm/s), `ODOM 0x03` (ticks, velocity)
- [ ] Tune with step responses; log to CSV; plot rise time and overshoot
- [ ] Tracked-robot odometry caveat: slip. Characterize a "yaw scale factor" from the IMU gyro vs encoder differential

### Gate

- [ ] Commanded 0.2 m/s holds within ±5 % on flat floor under battery sag
- [ ] Straight-line drift < 5° over 3 m (IMU-assisted heading hold)

---

## Phase 11 — Real-time Linux on the Pi

**Goal:** Understand what "soft real-time" means by measuring it.

- [ ] Baseline `cyclictest -t1 -p 80 -n -i 1000 -l 100000` under stress (`stress-ng --cpu 4`)
- [ ] Try the PREEMPT_RT kernel for your Pi (Ubuntu Pro offers a real-time kernel for Raspberry Pi; check current availability and support for 24.04 on the Pi 4 before committing, as kernel packaging changes)
- [ ] Re-measure; compare worst-case latency histograms
- [ ] Pin the bridge to a core, `chrt -f 50`, `isolcpus`; measure the bridge's end-to-end latency tail before/after
- [ ] Write the comparison in `docs/measurements/rt_linux.md`

---

## Phase 12 — ROS 2 Jazzy and SLAM

Full plan with feasibility analysis: **[docs/FUTURE_ROS2_SLAM.md](docs/FUTURE_ROS2_SLAM.md)**. Order:

1. `ros-jazzy-ros-base` on the Pi; bridge node publishing `/imu/data_raw`, `/imu/mag`, `/odom`; subscribing `/cmd_vel`
2. `robot_state_publisher`, `robot_localization` EKF, TF tree
3. 2D LiDAR + `slam_toolbox` (the realistic first SLAM on a Pi 4)
4. Visual odometry / visual SLAM, with heavy nodes offloaded to a laptop if the Pi's CPU saturates

---

## Testing plan

**Host-side (pytest, no hardware):**
- [ ] Frame round-trip for every type; IMU values equal to expected within 1e-6 after conversion
- [ ] Flip **every bit** of a valid frame → rejected
- [ ] `[0x00]*100 + frame` and `frame + garbage + frame` → both frames found
- [ ] Truncated frame followed by a valid one → resync, no crash
- [ ] Command validation: out-of-range, wrong type, missing keys → rejected

**Hardware-in-the-loop:**
- [ ] 1-hour soak, motors at 50 %, dashboard open: no unexpected resets
- [ ] USB pulled/replugged every 5 min for 1 hour: recovery < 2 s, `link_loss_events` matches
- [ ] Browser throttled to Slow 3G for 60 s: bridge stays at 100 Hz, UI recovers

**Failure injection:**
- [ ] Disconnect IMU SDA: `i2c_errors` climbs, `SensorTask` keeps its period, dashboard shows `SENSOR STALE`
- [ ] Short SDA to GND for 100 ms: driver recovers (toggle SCL 9 times to free a stuck bus), no hang
- [ ] Kill the bridge mid-drive: tracks stop < 500 ms
- [ ] Brown-out the Pi (briefly lower its supply on a bench PSU): MCU stays safe

**Documented design decision.** Should motors stop if the IMU dies? Default: **no**. Keep commands independent of IMU liveness
and show `SENSOR STALE`; otherwise a benign I²C glitch halts the robot. If you later add heading-hold or SLAM, revisit and write down the new policy in [RTOS_DESIGN.md](docs/RTOS_DESIGN.md).

---

## Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| Hangs at `vTaskStartScheduler` | Idle stack or kernel heap too small | Raise `configMINIMAL_STACK_SIZE` to 100, heap to 512 for bring-up, then right-size |
| Random resets | Stack overflow or WDT starvation | Stack hook prints task name; check HWM; check who pets the hardware WDT |
| Tick runs slow / `vTaskDelay(10)` takes 150 ms | Port uses the watchdog-timer tick | Switch to Timer1 CTC 1 kHz (Phase 0) |
| I²C reads return `0xFF`/zeros | Bus stuck, AD0 floating, or bypass not enabled | `Wire.setClock(100000)` while debugging; confirm `INT_PIN_CFG` bit 1 |
| I²C works at 3.3 V logic only | Breakout is a 3.3 V device and UNO pull-ups are 5 V | Add a level shifter or use a breakout with on-board shifting |
| `/dev/ttyACM0: Permission denied` | Not in `dialout` | `sudo usermod -aG dialout $USER`, re-login |
| Port vanishes mid-run | Brown-out on USB, or `brltty` (CH340) | Separate buck converter for the Pi; `sudo apt remove brltty` |
| CRC errors only when motors run | Electrical noise | 100 nF across each motor, bulk cap at driver, twisted/shorter wires, common ground star |
| Gyro heading drifts fast | Bias not calibrated or robot moved during CAL | Re-run `CAL` stationary; consider temperature drift |
| Mag yaw wrong near motors | Soft/hard-iron distortion from motors and steel | Mount the IMU away and high; run a figure-8 calibration with motors **off** |
| Pi throttles / under-voltage | Shared supply sags under motor load | Dedicated ≥ 3 A buck for the Pi, large input cap |
| WebSocket connects, no data | Wrong port or bridge not reading | Watch the 5 s stats line: `rx_imu=0` means serial, otherwise check browser console |
| Latency numbers in seconds | Clock offset not removed | Use the linear fit in `tools/latency_logger.py` |
| Tracks twitch at low PWM | Motor stiction + deadband | Tune `MIN_PWM` per side and the slew limit |
