# PulseRT — Roadmap

Two goals drive the order of work:

1. **Learn embedded systems properly.** Every phase introduces a small set of concepts and ends with a measurable gate.
2. **End with a robot that works.** A tracked robot you can drive from a phone, whose RTOS you can inspect live. Then grow it into ROS 2 and SLAM.

## At a glance

```mermaid
gantt
    title PulseRT timeline (evenings and weekends)
    dateFormat  YYYY-MM-DD
    axisFormat  wk %U
    section Foundations
    P0 Environment                 :p0, 2026-12-07, 7d
    P1 Bare-metal bootcamp         :p1, after p0, 21d
    section Core system
    P2 FreeRTOS skeleton           :p2, after p1, 14d
    P3 IMU + protocol              :p3, after p2, 14d
    P4 Motors + safety             :p4, after p3, 14d
    P5 Health telemetry            :p5, after p4, 14d
    section Edge and UI
    P6 Pi bridge                   :p6, after p5, 14d
    P7 Dashboard                   :p7, after p6, 14d
    section Finish
    P8 Measurement                 :p8, after p7, 14d
    P9 Integration + docs + demo   :p9, after p8, 10d
    section Growth
    P10 Encoders + PID             :p10, after p9, 21d
    P11 Real-time Linux            :p11, after p10, 10d
    P12 ROS 2 + SLAM               :p12, after p11, 56d
```

Dates are illustrative; shift the start to when you begin. Total to "v1.0 complete" is roughly **18 weeks** part-time.

## Phase summary

| Phase | Outcome | Main concepts | Gate (short) | Est. |
|---|---|---|---|---|
| 0 | Toolchains ready, 1 Hz blink on FreeRTOS | Cross-compiling, flashing, tick source | LED exactly 1 Hz on a scope | 1 wk |
| 1 | Six bare-metal labs | GPIO, timers, ISRs, PWM, UART ring buffers, I²C | Super-loop failure captured | 3 wk |
| 2 | 3 tasks + queues | Tasks, queues, static allocation, stack sizing | 100 Hz ± 1 for 60 s | 2 wk |
| 3 | IMU frames parsed on a host | Sensor registers, framing, CRC, resync | ≥ 99.9 % CRC-good frames | 2 wk |
| 4 | Safe motor control | PWM/DIR, watchdogs, slew limiting | Stops ≤ 500 ms after link loss | 2 wk |
| 5 | Observable RTOS | Run-time stats, HWM, mutexes, priority inversion | Inversion > 10 ms → < 1 ms | 2 wk |
| 6 | Bridge as a service | asyncio, backpressure, systemd | Survives reboot, no drops | 2 wk |
| 7 | Dashboard | WebSocket, rendering, UX of failure | 60 fps, `STALE` works | 2 wk |
| 8 | Evidence | Jitter, latency, clock skew, statistics | README table filled | 2 wk |
| 9 | **v1.0** | Integration, power, documentation | Stranger runs it in 20 min | 1.5 wk |
| 10 | Encoders + speed PID | Interrupts, control theory, odometry | ±5 % speed hold | 3 wk |
| 11 | Real-time Linux | PREEMPT_RT, `cyclictest`, scheduling classes | Latency histogram before/after | 1.5 wk |
| 12 | ROS 2 Jazzy + SLAM | Nodes, TF, EKF, SLAM | Map built, robot localizes | 6–8 wk |

## Milestones

| Milestone | After | What you can show |
|---|---|---|
| **M1 "It breathes"** | P2 | A scope trace of a deterministic 100 Hz task |
| **M2 "It feels"** | P3 | Live IMU numbers parsed on the Pi |
| **M3 "It drives safely"** | P4 | Pull the cable, tracks stop |
| **M4 "It explains itself"** | P5 | Vitals including a priority-inversion capture |
| **M5 "It's online"** | P7 | Driving from your phone |
| **M6 "It's proven"** | P8 | A results table you can defend |
| **v1.0 "Complete"** | P9 | Demo video, tagged release |
| **v1.1 "Closed-loop"** | P10 | Speed-controlled, odometry-capable tracks |
| **v2.0 "ROS 2"** | P12 | `/odom`, TF, map in RViz |

## Weekly rhythm (suggested)

| Day | Activity |
|---|---|
| Mon–Tue | Study the module for this phase (1–2 h) |
| Wed–Thu | Build and debug (2–3 h) |
| Sat | Measure, write notes, commit, tag (3 h) |
| Sun | Light review; fix the one thing that annoyed you most |

## Scope guard rails

- **Do not add features** before a gate is green. Scope creep is the usual cause of unfinished embedded projects.
- **RAM is the budget.** Any new feature must state its SRAM cost first.
- **Measure before and after** any "optimization". If you cannot measure it, do not claim it.
- If a phase takes 2× the estimate, cut scope inside that phase (not the gate).

## Risks and mitigations

| Risk | Likelihood | Mitigation |
|---|---|---|
| 2 KB SRAM exhausted | High | Static allocation, HWM logging from Phase 2, no `String`, no `printf` floats |
| FreeRTOS tick source wrong | High | Phase 0 gate forces you to verify it |
| Motor noise corrupts I²C/UART | Medium | Caps at motors, short wires, CRC + resync, star ground |
| Pi brown-out under motor load | Medium | Separate buck converter, input capacitor, test in Phase 9 |
| Tracked robot odometry is poor | High | IMU yaw fusion, slip factor calibration, encoders on the *motor* shaft (Phase 10) |
| Pi 4 cannot run SLAM + ROS 2 smoothly | Medium | LiDAR SLAM first, offload visual SLAM to a laptop |
| Time sink on tooling | Medium | Use `arduino-cli` scripts, CI, and `make`-style helpers early |

## After v2.0: ideas

- Port the firmware to an **RP2040 (Pico)** to learn SMP, stream buffers, event groups and tickless idle
- Micro-ROS on a 32-bit MCU (not feasible on the UNO)
- Autonomous behaviours: wall following, waypoint navigation with Nav2
- Over-the-air parameter tuning from the dashboard
