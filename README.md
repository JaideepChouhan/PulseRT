<div align="center">

<img src="assets/banner.svg" alt="PulseRT" width="100%"/>

<br/>

[![Firmware](https://img.shields.io/badge/firmware-FreeRTOS%20on%20AVR-00e5a0?style=for-the-badge)](docs/build/RTOS_DESIGN.md)
[![Edge](https://img.shields.io/badge/edge-Raspberry%20Pi%204-c51a4a?style=for-the-badge&logo=raspberrypi&logoColor=white)](docs/build/HARDWARE.md)
[![Python](https://img.shields.io/badge/python-3.12-3776AB?style=for-the-badge&logo=python&logoColor=white)](#-quick-start)
[![OS](https://img.shields.io/badge/Ubuntu-24.04-E95420?style=for-the-badge&logo=ubuntu&logoColor=white)](docs/build/HARDWARE.md)
[![Next](https://img.shields.io/badge/next-ROS%202%20Jazzy-22314E?style=for-the-badge&logo=ros&logoColor=white)](docs/build/FUTURE_ROS2_SLAM.md)
[![License](https://img.shields.io/badge/license-MIT-blue?style=for-the-badge)](LICENSE)

### A tracked robot whose RTOS you can *watch breathe*.

**[Demo](#-demo)** ·
**[Architecture](#-architecture)** ·
**[Quick start](#-quick-start)** ·
**[Docs](#-documentation)** ·
**[Learning path](docs/learning/README.md)** ·
**[Roadmap](#-roadmap)**

</div>

---

## ✨ What is PulseRT?

PulseRT is a **three-tier robotics stack** built to learn embedded systems properly, from registers and
interrupts up to a live web dashboard.

A tracked, two-motor robot is controlled by an **Arduino UNO (ATmega328P) running FreeRTOS**. It streams
a **100 Hz 9-DOF IMU** plus its **own scheduler health** over a CRC-protected binary protocol to a
**Raspberry Pi 4** mounted on the robot. The Pi runs an asyncio bridge and serves a **browser dashboard**
you open from your phone or laptop.

Most hobby RTOS projects blink LEDs. PulseRT asks a harder question:

> **How do you prove an RTOS is healthy *while it is doing real work*?**

Every 500 ms the MCU reports per-task CPU share, stack high-water marks, queue fill, scheduler jitter,
I²C errors and link-loss events. When something goes wrong (cable pulled, bus glitch, starved task), you
see it **in the dashboard** instead of debugging a mystery lockup.

<table>
<tr>
<td width="33%" valign="top">

**🧠 Deterministic core**
Control loop, motor watchdog and sensor sampling live on the MCU. Nothing upstream can make them late.

</td>
<td width="33%" valign="top">

**🔭 Observable by design**
Stack usage, CPU share, jitter and queue depth stream live. The RTOS is a glass box.

</td>
<td width="33%" valign="top">

**🛡️ Fail-safe**
Kill the browser, the Pi, or the USB cable. The tracks stop within 500 ms on the MCU's own authority.

</td>
</tr>
</table>

---

## 🎬 Demo

<div align="center">

<!-- Replace with your real captures. Add your captures to assets/ using the file names below. -->
<img src="assets/demo.gif" alt="PulseRT driving demo" width="720"/>

*Driving the tracked robot from a phone while the dashboard shows the scheduler live.*

</div>

| 🤖 The robot | 📊 The dashboard | 🔌 Failure injection |
|:---:|:---:|:---:|
| <img src="assets/robot.jpg" width="260" alt="Tracked robot"/> | <img src="assets/dashboard.png" width="260" alt="Dashboard"/> | <img src="assets/unplug.gif" width="260" alt="Unplug test"/> |
| Tracked chassis, UNO + MPU-9250 + Pi 4 | Attitude, stack HWM, CPU share, jitter | USB pulled → tracks stop → `STALE` badge |

---

## 🏗 Architecture

<div align="center">
<img src="assets/architecture.svg" alt="Architecture" width="100%"/>
</div>

```mermaid
sequenceDiagram
    autonumber
    participant B as Browser
    participant P as bridge.py (Pi 4)
    participant U as UartTxTask
    participant S as SensorTask
    participant M as MotorTask

    loop every 10 ms
        S->>S: read MPU-9250 + AK8963 (I2C)
        S->>U: xQueueSend(imu_q)
        U-->>P: IMU frame 0x01 (30 B, CRC16)
    end
    P-->>B: JSON {"type":"imu"} (coalesced, ~30-60 Hz)

    loop every 500 ms
        U-->>P: VITALS frame 0x02 (69 B)
        P-->>B: JSON {"type":"health"}
    end

    B->>P: {"type":"motor","L":200,"R":-150}
    P->>M: MOTOR frame 0x10 via CmdRxTask + motor_q
    M->>M: PWM + refresh watchdog
    M-->>P: ACK 0x81
```

### The three rules that shape everything

1. **Control stays on the MCU.** The browser sends *intent*; it is never in the safety path.
2. **Health must never preempt control.** `HealthTask` is the lowest-priority non-idle task, so telemetry degrades first under overload.
3. **Strict protocol boundary.** Framed, versioned, CRC-checked, with resync after corruption. The same parser is unit-tested on the host.

---

## 🚀 Features

| | Feature | Where |
|---|---|---|
| ⏱ | FreeRTOS on a **2 KB SRAM** ATmega328P, 6 tasks, **static allocation only** | `firmware/` · [design](docs/build/RTOS_DESIGN.md) |
| 🧭 | **100 Hz 9-DOF** IMU (MPU-9250 + AK8963) with gyro-bias calibration | `firmware/imu.cpp` |
| 📦 | Custom **framed binary protocol**, CRC-16/CCITT, resync, versioned types | [protocol](docs/build/PROTOCOL.md) |
| 🩺 | **Live RTOS vitals**: CPU share, stack HWM, queue fill, jitter, resets | `firmware/health.cpp` |
| 🐕 | Two-layer safety: **command watchdog** in `MotorTask` + AVR hardware WDT | [design](docs/build/RTOS_DESIGN.md#safety-layers) |
| 🌉 | **asyncio bridge** with backpressure coalescing and auto-reconnect | `bridge/` |
| 🖥 | **No-build dashboard** (vanilla JS + Chart.js), phone-friendly joystick | `console/` |
| 🧮 | Madgwick attitude estimation on the Pi (keeps the AVR float-free) | `bridge/attitude.py` |
| ⚙️ | `systemd` services: robot boots, bridge and dashboard start automatically | `deploy/` |
| 📏 | Measured jitter, latency, stack and CPU numbers with raw data | [measurements](docs/build/MEASUREMENTS.md) |

**Coming next:** wheel encoders + on-MCU speed PID, **ROS 2 Jazzy**, LiDAR SLAM, then visual SLAM.
See [Roadmap](#-roadmap).

---

## 🧰 Hardware

| Part | Role | Notes |
|---|---|---|
| **Tracked chassis** + 2 DC gear motors | Skid-steer drive | Tracks slip when turning, so IMU yaw matters |
| **Arduino UNO** (ATmega328P, 16 MHz, 2 KB SRAM) | Real-time control node | Runs FreeRTOS |
| **MPU-9250** (accel + gyro + AK8963 mag) | Inertial sensing | I²C, 100 Hz |
| **Cytron MDD20A** | Dual 20 A motor driver | PWM + DIR mode |
| **Raspberry Pi 4 Model B, 4 GB** | Edge gateway | Ubuntu 24.04 LTS (aarch64), on the robot |
| **Battery + buck converter** | Power | Motors and Pi on separate regulated rails |

Full wiring, power and safety notes: **[docs/build/HARDWARE.md](docs/build/HARDWARE.md)**.

---

## 🧱 RTOS design at a glance

| Task | Prio | Period | Purpose |
|---|:-:|---|---|
| `MotorTask` | 5 | 10 ms | Apply PWM, **enforce command watchdog** |
| `SensorTask` | 4 | 10 ms (`vTaskDelayUntil`) | Read MPU-9250 + AK8963, timestamp |
| `UartTxTask` | 3 | event | Frame + CRC, push to the TX ring buffer |
| `CmdRxTask` | 2 | event (ISR semaphore) | Parse host frames, validate, enqueue |
| `HealthTask` | 1 | 500 ms | Collect RTOS stats → `VITALS` |
| Idle | 0 | — | `sleep_mode()` |

Rate-monotonic analysis, memory budget and the priority-inversion experiment live in
**[docs/build/RTOS_DESIGN.md](docs/build/RTOS_DESIGN.md)**.

---

## ⚡ Quick start

> Assumes the robot is assembled. See [HARDWARE.md](docs/build/HARDWARE.md) first if not.

### 1 · Flash the MCU (from the Pi or your laptop)

```bash
arduino-cli core install arduino:avr
arduino-cli compile --fqbn arduino:avr:uno firmware/
arduino-cli upload  --fqbn arduino:avr:uno -p /dev/ttyACM0 firmware/
```

The LED stays on for ~1 s while the gyro calibrates (**keep the robot still**), then turns off.

### 2 · Run the bridge on the Pi

```bash
sudo usermod -aG dialout $USER && newgrp dialout     # one-time serial permission
cd bridge
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
python bridge.py --port auto --ws-port 8765
```

### 3 · Serve the dashboard

```bash
cd console && python3 -m http.server 8080
# open  http://<pi-ip>:8080  from your phone or laptop
```

### 4 · Make it boot-and-go (recommended)

```bash
sudo cp deploy/pulsert-bridge.service deploy/pulsert-console.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now pulsert-bridge pulsert-console
```

### 5 · Drive

Drag the joystick. Release to stop. **CAL** recalibrates the gyro (tracks halt ~1 s). **STOP** is a latching stop.

---

## 📊 Results

Targets come from the design; **measured** values come from [`docs/build/MEASUREMENTS.md`](docs/build/MEASUREMENTS.md)
with raw CSVs in `docs/measurements/`. Fill the right column from your own captures.

| Metric | Target | Measured |
|---|---|---|
| IMU rate (60 s) | 100 Hz ± 1 | `<fill>` |
| `SensorTask` jitter, idle / motors 100 % (max) | < 500 µs / < 1 ms | `<fill>` |
| Latency IMU → bridge, p50 / p99 | < 5 / < 15 ms | `<fill>` |
| Latency IMU → browser (Wi-Fi), p50 / p99 | < 30 / < 80 ms | `<fill>` |
| Command → PWM change | < 20 ms | `<fill>` |
| Link-loss → motors stopped | ≤ 500 ms | `<fill>` |
| Idle CPU share, robot at rest | ≥ 70 % | `<fill>` |
| Free SRAM after right-sizing | ≥ 256 B | `<fill>` |
| Priority inversion, `MotorTask` blocked (plain → inheritance) | > 10 ms → < 1 ms | `<fill>` |

> Please publish only numbers you captured. They are the most credible part of this repo.

---

## 📁 Repository layout

```text
PulseRT/
├── README.md
├── LICENSE
├── assets/                      ← banner, architecture diagram, demo media
├── docs/
│   ├── build/                   ← how to build it
│   │   ├── GUIDE.md             ← phase-by-phase plan (start here)
│   │   ├── ROADMAP.md
│   │   ├── HARDWARE.md
│   │   ├── PROTOCOL.md
│   │   ├── RTOS_DESIGN.md
│   │   ├── MEASUREMENTS.md
│   │   └── FUTURE_ROS2_SLAM.md
│   └── learning/                ← study modules 1-6 + interview prep
├── firmware/                    ← Arduino sketch + FreeRTOS tasks   (added as you build)
├── bridge/                      ← Pi asyncio bridge + pytest suite   (added as you build)
├── console/                     ← browser dashboard                  (added as you build)
├── deploy/                      ← systemd units, udev rule           (added as you build)
└── tools/                       ← jitter / latency loggers           (added as you build)
```

---

## 📚 Documentation

| Doc | What you will find |
|---|---|
| [GUIDE.md](docs/build/GUIDE.md) | Phase-by-phase build instructions, acceptance gates, troubleshooting |
| [docs/build/ROADMAP.md](docs/build/ROADMAP.md) | Timeline, milestones, what is done and what is next |
| [docs/build/HARDWARE.md](docs/build/HARDWARE.md) | Bill of materials, wiring, power, safety |
| [docs/build/PROTOCOL.md](docs/build/PROTOCOL.md) | Wire format with verified test vectors |
| [docs/build/RTOS_DESIGN.md](docs/build/RTOS_DESIGN.md) | Tasks, scheduling analysis, memory, safety layers |
| [docs/build/MEASUREMENTS.md](docs/build/MEASUREMENTS.md) | How every number was captured |
| [docs/build/FUTURE_ROS2_SLAM.md](docs/build/FUTURE_ROS2_SLAM.md) | ROS 2 Jazzy and SLAM on a Pi 4: what fits, what doesn't |
| [docs/learning/](docs/learning/README.md) | Embedded fundamentals → RTOS → sensors → motors → Linux → ROS 2 |
| [docs/learning/INTERVIEW_PREP.md](docs/learning/INTERVIEW_PREP.md) | Questions this project lets you answer with evidence |

---

## 🗺 Roadmap

- [x] **Core:** FreeRTOS firmware, 100 Hz IMU, vitals, watchdogs
- [x] **Edge:** asyncio bridge, systemd deployment, WebSocket fan-out
- [x] **UI:** live dashboard, joystick control, failure indicators
- [x] **Measurement:** jitter, latency, stack, CPU share
- [ ] **Encoders + speed PID** on the MCU (tracked-robot odometry)
- [ ] **PREEMPT_RT** characterization on the Pi (`cyclictest`)
- [ ] **ROS 2 Jazzy** bridge node: `/imu/data_raw`, `/odom`, `/cmd_vel`
- [ ] **2D LiDAR SLAM** (`slam_toolbox`)
- [ ] **Visual SLAM / visual odometry** (offloaded to a laptop if the Pi 4 runs out of headroom)

Detailed plan: [docs/build/ROADMAP.md](docs/build/ROADMAP.md) and [docs/build/FUTURE_ROS2_SLAM.md](docs/build/FUTURE_ROS2_SLAM.md).

---

## 🎓 What building this teaches

Interrupts and timers · I²C bus behaviour · PWM and motor drivers · preemptive scheduling · rate-monotonic
analysis · priority inversion · stack and memory budgeting · binary protocol design · asyncio and
backpressure · clock-skew-aware latency measurement · Linux services · and, next, ROS 2 and SLAM.
The [learning path](docs/learning/README.md) turns each of those into a study module with exercises.

---

## 🙏 Acknowledgments & license

- FreeRTOS kernel and AVR port: MIT licensed.
- MPU-9250 / AK8963 constants follow the InvenSense and AKM public datasheets.
- Cytron MDD20A pinout from the Cytron user manual.

Released under the **MIT License**. See [LICENSE](LICENSE).

<div align="center">

**Built to learn how real-time systems stay honest.** ⭐ Star the repo if it helped you.

</div>
