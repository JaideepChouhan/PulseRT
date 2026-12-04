# Measurements

Evidence for every claim in the README. Each section: **what**, **how**, **record here**.
Store raw captures as CSV in `docs/measurements/` and one plot per section in `docs/images/`.

> Publish only what you captured. State the resolution and the number of samples. Never over-claim.

## Test conditions (fill once)

| Item | Value |
|---|---|
| Firmware commit / tag | `<fill>` |
| Pi load during test | idle / `stress-ng` `<fill>` |
| Battery voltage | `<fill>` |
| Wi-Fi band, RSSI | `<fill>` |
| Date | `<fill>` |

---

## 1. SensorTask period jitter

**Instrumentation:** `#define MEASURE_JITTER` toggles D8 at the start of each `SensorTask` iteration (D9 at the end for execution time).

```c
void sensor_task(void *pv) {
    TickType_t last = xTaskGetTickCount();
    for (;;) {
#ifdef MEASURE_JITTER
        PORTB |= _BV(PB0);          /* D8 high: fast register write, ~125 ns */
#endif
        sample_imu();
        xQueueSend(imu_q, &s, 0);
#ifdef MEASURE_JITTER
        PORTB &= ~_BV(PB0);
#endif
        vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
    }
}
```

Use direct port writes, not `digitalWrite` (slow, adds its own jitter).

**Capture:** sigrok/PulseView at ≥ 1 MS/s (1 µs resolution is plenty), 10 min idle and 10 min with both motors at 100 %.
Export edges to CSV.

**Compute:** `period[i] = t[i+1] − t[i]`; `residual = period − 10 000 µs`. Report mean, std, p99, max of `|residual|`, plus a histogram.

| Condition | Mean period | Std | p99 `|res|` | Max `|res|` | Samples |
|---|---|---|---|---|---|
| Phase 1 super-loop (before RTOS) | `<fill>` | `<fill>` | `<fill>` | `<fill>` | `<fill>` |
| FreeRTOS, idle | `<fill>` | `<fill>` | `<fill>` | `<fill>` | `<fill>` |
| FreeRTOS, motors 100 % | `<fill>` | `<fill>` | `<fill>` | `<fill>` | `<fill>` |

Expect the 1 kHz tick to quantize release times to 1 ms edges; jitter below the tick comes from interrupt latency and critical sections. Mention this honestly.

---

## 2. End-to-end latency

**Definition:** time between the IMU sample (MCU `t_us`) and the moment the sample reaches (a) the bridge, (b) the browser UI thread.

**Problem:** MCU `micros()` and Pi `time.monotonic_ns()` have unrelated origins *and slightly different rates*.

**Method**

1. Bridge logs `(t_mcu_us, t_host_ns)` for each IMU frame; unwrap the 32-bit `t_us` (it rolls every 71.6 min).
2. Fit a line `t_host ≈ α · t_mcu + β` over ≥ 1000 samples (drop top/bottom 5 % as outliers; use the *minimum-delay envelope* fit for a tighter bound).
3. Residuals `t_host − (α t_mcu + β)` are the latency **variation**; add the fixed minimum delay (estimate it with a loopback: toggle a GPIO on PING and observe the ACK on the logic analyzer).
4. Browser leg: bridge adds `t_bridge_ns` to each JSON message; browser logs `performance.timeOrigin + performance.now()` on receipt; subtract after aligning clocks with the same linear-fit approach, or measure the round trip with a ping message and halve it.

Do **not** report `host_ns − mcu_ms` raw: it shows the clock offset, not latency.

| Leg | p50 | p99 | max | Samples |
|---|---|---|---|---|
| MCU → bridge (USB) | `<fill>` | `<fill>` | `<fill>` | `<fill>` |
| MCU → browser (Wi-Fi, phone) | `<fill>` | `<fill>` | `<fill>` | `<fill>` |
| Joystick → PWM change (round-trip, logic analyzer) | `<fill>` | `<fill>` | `<fill>` | `<fill>` |

---

## 3. Stack high-water marks

`uxTaskGetStackHighWaterMark()` returns the **minimum free stack ever** since the task started, so the number only decreases. Record the minimum across a long run, not the final value.

**Procedure**

1. Start with the generous stacks in [RTOS_DESIGN.md](RTOS_DESIGN.md).
2. Run 10 min idle + 10 min driving at full PWM, exercising CAL and command bursts.
3. Used = `initial − min_free`. New stack = `used × 1.25 + 4`.
4. Rebuild; re-run 20 min; confirm `min_free ≥ 4` for every task.

| Task | Initial | Min free | Used | New size | Re-run min free |
|---|---|---|---|---|---|
| Motor | `<fill>` | `<fill>` | `<fill>` | `<fill>` | `<fill>` |
| Sensor | `<fill>` | `<fill>` | `<fill>` | `<fill>` | `<fill>` |
| UartTx | `<fill>` | `<fill>` | `<fill>` | `<fill>` | `<fill>` |
| CmdRx | `<fill>` | `<fill>` | `<fill>` | `<fill>` | `<fill>` |
| Health | `<fill>` | `<fill>` | `<fill>` | `<fill>` | `<fill>` |
| Idle | `<fill>` | `<fill>` | `<fill>` | `<fill>` | `<fill>` |

Total stack bytes saved: `<fill>`. Free SRAM before / after: `<fill>` / `<fill>`.

---

## 4. CPU share

The MCU sends cumulative per-task run-time counters (µs from `micros()`). On the Pi:

```python
share[i] = (rt[i] - prev_rt[i]) / sum(rt[j] - prev_rt[j] for j in tasks)   # per 500 ms window
```

Record a 60 s window with the robot at rest and another while driving.

| Task | At rest (%) | Driving (%) |
|---|---|---|
| Motor | `<fill>` | `<fill>` |
| Sensor | `<fill>` | `<fill>` |
| UartTx | `<fill>` | `<fill>` |
| CmdRx | `<fill>` | `<fill>` |
| Health | `<fill>` | `<fill>` |
| **Idle** | `<fill>` (≥ 70 expected) | `<fill>` |

Sanity check: Sensor's share should be close to its measured `C/T`. If not, something is wrong with the counter or the measurement.

---

## 5. Safety timing

| Test | Method | Result |
|---|---|---|
| Last valid MOTOR frame → PWM = 0 | Logic analyzer, TX line and PWM pin | `<fill>` ms (target ≤ 510) |
| USB pull → PWM = 0 | Same | `<fill>` ms |
| Hang a task → hardware WDT reset | Analyzer on PWM + reset | `<fill>` ms |
| Recovery after replug (first IMU frame) | Bridge log | `<fill>` s |

---

## 6. Priority inversion

| Variant | `MotorTask` blocked (µs) | Capture |
|---|---|---|
| Binary semaphore (no inheritance) | `<fill>` | `docs/images/priority_inversion.png` |
| Mutex (inheritance) | `<fill>` | same |

---

## 7. Real-time Linux (Phase 11)

`cyclictest -t1 -p 80 -n -i 1000 -l 100000`, with and without `stress-ng --cpu 4`.

| Kernel | Avg (µs) | Max (µs) |
|---|---|---|
| Stock Ubuntu 24.04 (generic) | `<fill>` | `<fill>` |
| PREEMPT_RT | `<fill>` | `<fill>` |

---

## Statistics reminders

- Report **max** and **p99**, not only the mean: real-time systems fail in the tail.
- Say how long you ran. A 10 s capture cannot claim a worst case.
- Keep the raw CSV so anyone can recompute.
- One variable at a time: change one thing, re-measure.
