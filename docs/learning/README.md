# PulseRT Learning Path

Six modules that take you from "what is a register?" to "why does my SLAM map drift?". Each one is paired with a
build phase in [`GUIDE.md`](../../GUIDE.md). The rule: **read the module, then build, then measure**.

## How the modules map to the build

| Module | Topic | Do it before | Time |
|---|---|---|---|
| [1](01-embedded-fundamentals.md) | Embedded fundamentals: MCU, memory, GPIO, timers, interrupts, UART, I²C, PWM | Phase 0–1 | 2–3 wk |
| [2](02-freertos-and-rtos-theory.md) | RTOS theory and FreeRTOS in practice | Phase 2, 5 | 2 wk |
| [3](03-sensors-imu-and-protocols.md) | IMU physics, sensor fusion, protocol design, CRC | Phase 3 | 1–2 wk |
| [4](04-motors-and-control.md) | Motor drivers, PWM, PID, tracked-robot kinematics, safety | Phase 4, 10 | 1–2 wk |
| [5](05-linux-edge-and-python-asyncio.md) | Linux services, asyncio, WebSockets, real-time Linux | Phase 6–7, 11 | 1–2 wk |
| [6](06-ros2-and-slam-primer.md) | ROS 2, TF, EKF, SLAM | Phase 12 | 2–3 wk |

## Module 1 — Embedded fundamentals
Registers, the AVR memory map, interrupts and timers, UART/I²C/PWM from first principles → [open](01-embedded-fundamentals.md)

## Module 2 — FreeRTOS and RTOS theory
Scheduling, queues, mutexes, priority inversion, rate-monotonic and response-time analysis → [open](02-freertos-and-rtos-theory.md)

## Module 3 — Sensors, IMU and protocols
Gyro/accel/mag physics, calibration, Madgwick, framing and CRC → [open](03-sensors-imu-and-protocols.md)

## Module 4 — Motors and control
H-bridges, PWM, deadband, PID, odometry on tracks, failsafes → [open](04-motors-and-control.md)

## Module 5 — Linux edge and Python asyncio
`systemd`, serial I/O, backpressure, WebSocket, `cyclictest` → [open](05-linux-edge-and-python-asyncio.md)

## Module 6 — ROS 2 and SLAM primer
Graph model, TF2, EKF, SLAM, what a Pi 4 can handle → [open](06-ros2-and-slam-primer.md)

---

## Study method that works for embedded

1. **Read** a section (30–45 min).
2. **Predict**: write down what you expect before running code ("this ISR should fire every 1 ms").
3. **Measure**: scope, logic analyzer, serial prints. A prediction that isn't tested isn't learning.
4. **Break it** on purpose (overflow a stack, unplug a cable) and explain *why* it failed.
5. **Write 5 lines** in your lab notebook: what you expected, what happened, what you learned.

## Core references

| Resource | Use it for |
|---|---|
| *Mastering the FreeRTOS Real Time Kernel* (free PDF, Richard Barry) | The RTOS bible; chapters 1–4, 6, 7 first |
| ATmega328P datasheet | Timers (§15–17), USART (§19), TWI (§22), interrupt vectors, `MCUSR`/WDT |
| MPU-9250 Product Spec + Register Map; AK8963 datasheet | Every register you touch |
| *Making Embedded Systems* (Elecia White) | Embedded design thinking |
| Liu & Layland (1973), "Scheduling Algorithms for Multiprogramming in a Hard-Real-Time Environment" | Origin of the RM bound |
| *Probabilistic Robotics* (Thrun, Burgard, Fox) | Filtering and SLAM theory (later) |
| ROS 2 Jazzy documentation and REP-103 / REP-105 | Frames, conventions, tutorials |
| Python `asyncio` docs | Tasks, queues, streams |
| Ben Eater's YouTube series on 6502/UART/I²C | Intuition for hardware protocols |

## Self-assessment ladder

| Level | You can… |
|---|---|
| 1 | Explain interrupt vs polling; blink with a timer ISR |
| 2 | Read a datasheet table and configure a peripheral by registers |
| 3 | Justify each FreeRTOS priority and compute a response time |
| 4 | Debug a hang using HWM, hooks and a logic analyzer |
| 5 | Design a framed protocol with resync and test it with fuzzed input |
| 6 | Explain closed-loop control, tune a PID, and defend the failsafe design |
| 7 | Run ROS 2 on the robot and explain each TF frame and covariance |

## Glossary

| Term | Meaning |
|---|---|
| **ISR** | Interrupt service routine, short code that runs when hardware signals an event |
| **WCET** | Worst-case execution time of a task |
| **Jitter** | Variation of a periodic event around its ideal time |
| **Tick** | The RTOS's periodic timer interrupt that drives scheduling |
| **HWM** | Stack high-water mark: minimum free stack ever observed |
| **Priority inversion** | A high-priority task waits on a low-priority one that a medium task is starving |
| **Preemption** | Running task is interrupted by a higher-priority ready task |
| **Static allocation** | All memory reserved at compile time; no `malloc` at runtime |
| **CRC** | Cyclic redundancy check, a strong error-detecting code |
| **Backpressure** | Slow consumer signalling (or forcing) a fast producer to slow down or drop |
| **Odometry** | Estimating motion from wheel/IMU data |
| **TF** | ROS transform tree of coordinate frames |
| **EKF** | Extended Kalman Filter, a state estimator for nonlinear systems |
| **SLAM** | Simultaneous Localization and Mapping |
