# RTOS Design

Everything here is a **design target** until you replace the estimates with your own measurements
(`docs/MEASUREMENTS.md`). Where a number is an estimate it is labelled *est.*

## Task set

| Task | Prio | Period / trigger | Stack (bytes, start) | Talks via | Responsibility |
|---|:-:|---|:-:|---|---|
| `MotorTask` | 5 | 10 ms, `vTaskDelayUntil` | 96 | `motor_q`, mutex | Apply PWM + DIR, slew limit, **command watchdog** |
| `SensorTask` | 4 | 10 ms, `vTaskDelayUntil` | 128 | `imu_q` | Read MPU-9250 + AK8963, timestamp, count I²C errors |
| `UartTxTask` | 3 | blocks on `imu_q` / `vitals_q` | 96 | TX ring | Build frame, CRC, enqueue bytes |
| `CmdRxTask` | 2 | notified by UART RX ISR | 96 | `motor_q` | Parse frames, validate, ACK |
| `HealthTask` | 1 | 500 ms | 128 | `vitals_q`, mutex | Collect stats, build VITALS |
| Idle | 0 | — | 85 | — | `sleep_mode()`, pet hardware WDT |

On AVR, `StackType_t` is one byte, so a stack "word" equals a byte.

### Why these priorities

- **Rate-monotonic assignment:** shorter period → higher priority. `MotorTask` and `SensorTask` share a 10 ms period; the tie is broken by **criticality** (safety first), a decision worth writing down in an interview.
- `UartTxTask` is below `SensorTask` so a slow serial write cannot delay sampling.
- `CmdRxTask` is intentionally low. Commands are event-driven and tolerant of a few ms; it also makes the priority-inversion experiment meaningful (it holds a lock `MotorTask` wants).
- **`HealthTask` is the lowest non-idle priority on purpose.** Telemetry must never preempt control. If the CPU is overloaded, health reports go stale first, and the stale-vitals badge in the dashboard becomes the symptom.

## Communication

```mermaid
flowchart LR
    ISR_RX([USART RX ISR]) -- notify --> CmdRx[CmdRxTask]
    CmdRx -- motor_cmd_t --> MQ[(motor_q)]
    MQ --> Motor[MotorTask]
    Sensor[SensorTask] -- imu_raw_t --> IQ[(imu_q)]
    IQ --> Tx[UartTxTask]
    Health[HealthTask] -- vitals --> VQ[(vitals_q)]
    VQ --> Tx
    Tx --> TXR[[TX ring buffer]]
    TXR --> ISR_TX([USART UDRE ISR])
    Motor <-- mutex --> Health
```

| Object | Type | Size | Policy |
|---|---|---|---|
| `imu_q` | queue, 4 × 24 B | 96 B + control block | Producer never blocks (`xQueueSend` timeout 0); count `imu_dropped` |
| `motor_q` | queue, 2 × 5 B | 10 B + control block | `MotorTask` waits with a timeout so it can run the watchdog |
| `vitals_q` | queue, 1 × 63 B | 63 B + control block | Overwrite semantics (latest wins): use `xQueueOverwrite` |
| `state_mutex` | mutex | control block | Priority inheritance (default for `xSemaphoreCreateMutex`) |

## Scheduling analysis

### Utilization (RM bound)

For `n` independent periodic tasks, RM is schedulable if `U ≤ n(2^(1/n) − 1)`.
For `n = 5`: `5(2^(0.2) − 1) = 0.743`.

| Task | Period T | WCET C *(est., replace with measured)* | C/T |
|---|---|---|---|
| `MotorTask` | 10 ms | 0.1 ms | 0.010 |
| `SensorTask` | 10 ms | 1.5 ms (I²C 400 kHz, 21 bytes + overhead) | 0.150 |
| `UartTxTask` | 10 ms (effective) | 0.3 ms | 0.030 |
| `CmdRxTask` | sporadic | 0.1 ms at ≤ 20 Hz | 0.002 |
| `HealthTask` | 500 ms | 2 ms | 0.004 |
| **Total** | | | **≈ 0.20** |

`0.20 < 0.743`, so the set is schedulable under RM assumptions. This test is *sufficient, not necessary*; the jitter histogram is the empirical proof.

### Response-time analysis (exact)

For task `i` with higher-priority set `hp(i)`:

```text
R_i = C_i + B_i + Σ_{j ∈ hp(i)} ceil(R_i / T_j) · C_j        (iterate until R_i converges)
```

Example for `SensorTask` (`C=1.5 ms`), higher-priority `MotorTask` (`C=0.1, T=10`), blocking `B≈0` (it holds no shared lock):

```text
R0 = 1.5
R1 = 1.5 + ceil(1.5/10)·0.1 = 1.6
R2 = 1.5 + ceil(1.6/10)·0.1 = 1.6   → converged. R_Sensor ≈ 1.6 ms ≪ 10 ms deadline
```

Do the same for `MotorTask` with its blocking time `B` (mutex held by `HealthTask`, bounded by the critical section length), then compare with the logic-analyzer measurement.

## Memory budget (2048 B SRAM)

*Estimates, not measurements.* Replace with `arduino-cli compile` output and the `HWM` table.

| Item | Bytes (est.) |
|---|---|
| Arduino core globals (`millis` counters, etc.) | ~ 10 |
| Task stacks: Motor 96, Sensor 128, UartTx 96, CmdRx 96, Health 128, Idle 85 | 629 |
| Task control blocks (6 × ~ 35 B with trace facility) | ~ 210 |
| Queues: control blocks (3 × ~ 76) + storage (96 + 10 + 63) | ~ 400 |
| UART TX ring (96 B) + RX ring (32 B) | 128 |
| Kernel heap (`configTOTAL_HEAP_SIZE`) | 256 |
| Application globals (calibration, counters, parser state, frame buffers) | ~ 180 |
| **Total** | **~ 1810** |
| **Free (for ISR stack growth and the main/ISR stack)** | **~ 240** |

If that is too tight (it may be), the first levers are: shrink the kernel heap to what `xPortGetFreeHeapSize()` proves is unused, right-size stacks from the measured HWM, shrink rings, and merge `vitals_q` into a shared struct guarded by the mutex.

**Rules:** static allocation only; no `String`; no `printf` with floats; no `new`/`malloc`; `PROGMEM` for constant tables; keep every buffer's size justified in a comment.

## Safety layers

| Layer | Mechanism | Detects | Reaction | Latency |
|:-:|---|---|---|---|
| 1 | Command watchdog in `MotorTask` | No valid MOTOR frame for 500 ms | Outputs → 0, `motor_stale++`, `link_loss_events++` | ≤ 510 ms |
| 2 | AVR hardware WDT (≈ 1 s), petted by idle hook or `HealthTask` | Scheduler hang, crash, starvation | MCU reset; outputs low in `setup()` | ≤ 1 s |
| 3 | Stack overflow hook | Overflow (`configCHECK_FOR_STACK_OVERFLOW = 2`) | Motors off, blink SOS, halt/reset | immediate |
| 4 | Boot sequence | Unknown prior state | Motor outputs forced low *first* in `setup()` | boot |
| 5 | Pi/bridge | Silent browser | Bridge stops sending commands; layer 1 does the rest | ≤ 510 ms |
| 6 | **Hardware** kill switch | Anything | Cuts motor power | physical |

The browser is **never** part of the safety path.

### Design decisions log

| Decision | Choice | Alternatives considered | Why |
|---|---|---|---|
| Motor liveness vs IMU liveness | **Decoupled** | Stop motors if IMU dead | Benign I²C glitch should not halt the robot; dashboard shows `SENSOR STALE` instead |
| Tick source | Timer1 CTC 1 kHz | Watchdog tick (15 ms) | 10 ms periods need ≤ 1 ms granularity |
| Run-time counter | `micros()` | Timer ISR @ 20 kHz | ISR overhead roughly 5 % CPU |
| IMU on the wire | Raw `int16` | `float` | AVR soft-float cost, bandwidth, simplicity |
| Command transport | Binary + CRC + ACK | ASCII | Noise safety, single parser |
| Attitude filter location | Pi | MCU | Float math off the AVR |

## Priority-inversion experiment

**Setup (`#ifdef DEMO_PRIORITY_INVERSION`)**

1. `CmdRxTask` (prio 2) takes lock `L` and holds it for 50 ms (`vTaskDelay` or busy loop).
2. `MotorTask` (prio 5) tries to take `L`, blocks.
3. `SensorTask` (prio 4) becomes ready and preempts `CmdRxTask`.

With a **binary semaphore** used as a lock there is no inheritance, so `MotorTask` waits for `CmdRxTask` *and* `SensorTask` (the classic unbounded inversion). With a **mutex**, `CmdRxTask` inherits priority 5 while holding the lock, finishes quickly, and `MotorTask` resumes.

Capture D8 (MotorTask blocked), D9 (CmdRx holds lock), D10 (SensorTask running) on the logic analyzer. Save as `docs/images/priority_inversion.png`.
Gate: blocking > 10 ms before, < 1 ms after.

## Verification checklist

- [ ] `SensorTask` period jitter within target (idle and motors loaded)
- [ ] `MotorTask` worst-case response time measured vs analysis
- [ ] Stack HWM min ≥ 4 bytes after right-sizing over a 20-minute run
- [ ] Kernel heap constant over a 1-hour soak
- [ ] Each safety layer tested by deliberately triggering it
