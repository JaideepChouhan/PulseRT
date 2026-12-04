# Interview Prep

Questions this project lets you answer **with evidence**. Replace every `<fill>` with your own measured number.
Practise answering each in 60–90 seconds, out loud.

## Architecture and design

**Why three tiers?**
The MCU owns deterministic control and safety; the Pi does soft-real-time gateway work (parsing, filtering, networking, later ROS 2); the browser is a best-effort UI. The protocol boundary lets each tier fail independently. Killing the browser or the Pi cannot make the motors run away because the stop authority lives on the MCU.

**Why is `HealthTask` the lowest non-idle priority?**
Telemetry must never preempt control. Under overload, health reports go stale first and the dashboard shows it, while the control loop keeps its timing. Evidence: idle share `<fill>`%, Sensor jitter `<fill>` µs under load.

**Why did you decouple motor safety from IMU liveness?**
A benign I²C glitch should not halt the robot. The dashboard shows `SENSOR STALE` instead. If I add heading-hold, that decision gets revisited and documented.

**Why static allocation only?**
2 KB of SRAM leaves no room for fragmentation. Memory use is known at link time; `xPortGetFreeHeapSize()` stayed constant across a `<fill>`-hour soak.

**What changed from your original plan and why?**
Raw `int16` IMU frames with CRC-16 instead of floats with XOR (AVR soft-float cost, burst-error coverage); binary commands with ACK instead of ASCII (a corrupted command must not drive motors); `micros()` as run-time counter instead of a 20 kHz ISR; a bare-metal phase first so I could measure what the RTOS improved.

## RTOS

**Walk me through the schedulability analysis.**
Priorities are rate-monotonic with a safety tie-break. `U = Σ C/T ≈ <fill>` against the 5-task bound `5(2^(1/5) − 1) = 0.743`. That test is sufficient, not necessary, so I also did response-time analysis `R = C + B + Σ⌈R/Tj⌉Cj` and compared with the logic-analyzer worst case: predicted `<fill>`, measured `<fill>`.

**Describe the priority inversion you measured.**
`MotorTask` (5) waited on a lock held by `CmdRxTask` (2), which `SensorTask` (4) kept preempting. With a binary semaphore the block lasted `<fill>` µs; with a mutex, priority inheritance boosted `CmdRxTask` and the block dropped to `<fill>` µs.

**Mutex vs binary semaphore?**
A mutex has ownership and priority inheritance and is for mutual exclusion. A binary semaphore is for signalling and has neither. Using one as a lock invites unbounded inversion.

**Why `vTaskDelayUntil`?**
`vTaskDelay` is relative, so the period becomes delay + execution + interference and drifts. `vTaskDelayUntil` wakes on absolute tick times. Jitter went from `<fill>` (super-loop) to `<fill>` µs.

**How did you size stacks?**
Logged `uxTaskGetStackHighWaterMark` under idle and full load for 10 minutes each, took the minimum free, applied `used × 1.25 + 4`, rebuilt and re-ran. Saved `<fill>` bytes, leaving `<fill>` bytes free.

**What is the tick source and why does it matter?**
Timer1 CTC at 1 kHz. The default watchdog-based tick on some AVR ports is ≥ 15 ms, which cannot support 10 ms periods. Timer0 is `millis()` and PWM, so I couldn't use it.

**What can go wrong in an ISR→task handoff?**
Missing `volatile`, torn multi-byte reads, calling non-`FromISR` APIs, forgetting `portYIELD_FROM_ISR`. I used `vTaskNotifyGiveFromISR` and measured its latency against a binary semaphore: `<fill>` vs `<fill>` µs.

## Safety and reliability

**What happens when the WebSocket disconnects while driving?**
Nothing in the control loop. The bridge stops forwarding commands, and `MotorTask` zeros the outputs after 500 ms without a valid frame. Measured link-loss → PWM zero: `<fill>` ms.

**What if the firmware hangs?**
The AVR hardware watchdog (≈ 1 s), petted from a place that proves system liveness, resets the MCU; outputs are forced low first in `setup()`. I tested it by spinning a task forever.

**How do you know your protocol is robust?**
CRC-16/CCITT, bounded lengths, byte-wise resync, and a test suite that flips every bit of valid frames and prepends garbage. False accepts: 0 in `<fill>` trials. Live CRC error rate with motors at 100 %: `<fill>`.

## Measurement

**How did you measure latency across machines with different clocks?**
Timestamped frames on the MCU, fitted `t_host ≈ α·t_mcu + β` over ≥ 1000 samples to remove offset and rate drift, reported the residual distribution plus a loopback-measured fixed delay. Raw subtraction would show a meaningless clock offset.

**What was the most surprising result?**
Your own: for example, "SensorTask jitter tripled at full PWM until I added bulk and ceramic capacitors on the motor supply" or "the tick quantization dominated my jitter, not the scheduler".

## Linux, networking, ROS 2

**Why not do control on the Pi?**
Even with PREEMPT_RT, USB, Wi-Fi and a Python runtime add unbounded jitter. I measured `cyclictest` max `<fill>` µs (stock) vs `<fill>` µs (RT), and the end-to-end command latency tail still came from Wi-Fi.

**How does the bridge handle a slow browser?**
Latest-value coalescing per message type and per-client sending at a bounded rate; slow clients drop frames, the serial reader never blocks, and `dropped` is reported. An unbounded queue would exhaust RAM on a Pi without swap.

**How would you integrate ROS 2?**
A node reusing the tested protocol parser publishes `/imu/data_raw` and diagnostics, subscribes to `/cmd_vel`, and feeds an EKF. The MCU safety layers stay unchanged: `/cmd_vel` is just another source of intent.

**Why fuse the gyro with wheel odometry on tracks?**
Track slip makes wheel-derived yaw unreliable; the gyro gives accurate short-term yaw rate. The EKF weights them by calibrated covariances.

## "Tell me about a bug" template

1. **Symptom** (what you saw, with numbers)
2. **Hypotheses** (at least two)
3. **How you narrowed it** (the instrument: logic analyzer, HWM, stats line)
4. **Root cause**
5. **Fix and verification** (the before/after measurement)
6. **What you'd do to prevent it** (test, assertion, doc)

Prepare two of these from your own build (stack overflow, I²C lock-up, clock-offset latency, tick source, brown-out).

## Questions to ask the interviewer

- How do you validate timing behaviour on target hardware?
- How are watchdog and fault-recovery paths tested?
- How do you separate hard-real-time from best-effort work in your architecture?
