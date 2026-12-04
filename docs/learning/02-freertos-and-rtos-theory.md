# Module 2 — RTOS Theory and FreeRTOS

**Goal:** know *why* each RTOS feature exists, prove your task set is schedulable, and use FreeRTOS safely on 2 KB.
**Pairs with:** GUIDE Phases 2 and 5. **Time:** ~ 2 weeks.

## Contents
1. [What "real-time" means](#1-what-real-time-means)
2. [Tasks and the scheduler](#2-tasks-and-the-scheduler)
3. [Time: ticks, delays, periodic tasks](#3-time-ticks-delays-periodic-tasks)
4. [Queues](#4-queues)
5. [Semaphores, mutexes, notifications](#5-semaphores-mutexes-notifications)
6. [Priority inversion and inheritance](#6-priority-inversion-and-inheritance)
7. [Schedulability: RM and response time](#7-schedulability-rate-monotonic-and-response-time)
8. [Memory and stacks on a tiny MCU](#8-memory-and-stacks-on-a-tiny-mcu)
9. [Observability APIs](#9-observability-apis)
10. [Common bugs](#10-common-bugs-checklist)
11. [Exercises](#11-exercises)

---

## 1. What "real-time" means

Real-time means **correct timing is part of correctness**. It does not mean fast.

| Kind | Missing a deadline… | Example |
|---|---|---|
| **Hard** | is a failure | Motor stop on link loss |
| **Firm** | makes the result useless, system survives | A 100 Hz IMU sample that arrives 30 ms late |
| **Soft** | degrades quality | Dashboard refresh |

PulseRT puts hard/firm work on the MCU, soft work on the Pi, best-effort in the browser. Linux (even PREEMPT_RT) is not where you put a hard deadline unless you have measured it.

**Determinism** = bounded worst case. Average speed is irrelevant; the **tail** is what you design for.

## 2. Tasks and the scheduler

A **task** is a function with an infinite loop and its own stack. FreeRTOS keeps task states:

```mermaid
stateDiagram-v2
    [*] --> Ready: xTaskCreate
    Ready --> Running: scheduler picks highest priority
    Running --> Ready: preempted / yields
    Running --> Blocked: wait on queue, delay, semaphore
    Blocked --> Ready: event or timeout
    Running --> Suspended: vTaskSuspend
    Suspended --> Ready: vTaskResume
```

- **Preemptive, fixed-priority:** the highest-priority *Ready* task always runs. Equal priorities time-slice (if enabled).
- Higher number = higher priority in FreeRTOS.
- A task that never blocks and has high priority **starves** everything below it. Every task must block somewhere (delay, queue, notification).
- The **Idle task** runs when nothing else can. In PulseRT it sleeps the CPU and pets the hardware watchdog.

A context switch saves the registers and stack pointer of the old task and restores the new one. On AVR that is ~ 32 registers: measurable, roughly tens of microseconds budgeted with the tick ISR. Count it in your WCET.

```c
static StaticTask_t sensor_tcb;
static StackType_t  sensor_stack[128];            // bytes on AVR

xTaskCreateStatic(sensor_task, "SENS", 128, NULL, 4, sensor_stack, &sensor_tcb);
```

## 3. Time: ticks, delays, periodic tasks

The **tick** is a periodic interrupt (here 1 kHz). Time in FreeRTOS is counted in ticks.

| API | Behaviour | Use for |
|---|---|---|
| `vTaskDelay(n)` | Sleep **n ticks from now** | "Wait a bit", **not** periodic work |
| `vTaskDelayUntil(&last, n)` | Wake at `last + n`, absolute | **Fixed-period tasks** |

Why `vTaskDelay` drifts: the period becomes `n + execution_time + interference`.

```c
void sensor_task(void *pv) {
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        do_work();
        vTaskDelayUntil(&last, pdMS_TO_TICKS(10));   // wakes every 10 ms of tick time
    }
}
```

**Tick resolution** limits timing: with a 1 ms tick, wake-ups happen on 1 ms boundaries. Jitter smaller than the tick comes from interrupt latency and critical sections, not from the scheduler.

## 4. Queues

A queue copies items between tasks (or ISR → task) and lets the receiver **block** instead of polling.

```c
xQueueSend(imu_q, &sample, 0);                  // producer: never wait (drop and count)
xQueueReceive(imu_q, &sample, portMAX_DELAY);   // consumer: sleep until data
xQueueOverwrite(vitals_q, &v);                  // length-1 queue: latest value wins
```

Design questions per queue:

1. **Who blocks?** Producer in a periodic task should use timeout 0 and count drops. Consumer blocks.
2. **How deep?** Depth ≥ worst burst the consumer can lag behind. Each slot costs RAM.
3. **Copy cost:** items are copied. Keep them small, or pass an index into a static pool.
4. **Overflow policy:** drop newest, drop oldest, or overwrite? Choose per data type (telemetry: overwrite; commands: reject and ACK with error).

## 5. Semaphores, mutexes, notifications

| Primitive | Purpose | Owner? | Priority inheritance | Use for |
|---|---|:-:|:-:|---|
| Binary semaphore | **Signalling** (event) | no | no | ISR → task wake-up |
| Counting semaphore | Count events/resources | no | no | Event counting |
| **Mutex** | **Mutual exclusion** of shared data | **yes** (same task takes and gives) | **yes** | Protect shared state |
| Task notification | Lightweight signal/value to **one** task | — | no | Fastest ISR → task wake-up |
| Critical section | Disable interrupts briefly | — | — | Tiny ISR-shared counters |

Rules of thumb:

- **Signal with semaphores/notifications, protect with mutexes.** Never use a binary semaphore as a lock.
- Never take a mutex in an ISR. Use `...FromISR` variants only for signalling.
- Keep critical sections *tiny* and **bounded**: they add directly to every task's worst-case latency.
- Task notifications use no separate object, so they save RAM and are faster. Good on a 2 KB part.

ISR example:

```c
ISR(USART_RX_vect) {
    uint8_t b = UDR0;
    rx_ring_put(b);
    BaseType_t woke = pdFALSE;
    vTaskNotifyGiveFromISR(cmdrx_handle, &woke);
    portYIELD_FROM_ISR(woke);        // switch immediately if a higher-priority task became ready
}
```

## 6. Priority inversion and inheritance

**Inversion:** a high-priority task `H` waits for a lock held by low-priority `L`. If a medium task `M` preempts `L`, `H` effectively runs at `M`'s priority, and can wait **unboundedly**. (Mars Pathfinder, 1997.)

```text
prio
 H(5)      ┌─ blocked on lock ────────────────────────┐ run
 M(4)      │                  ████████ running ███████│
 L(2)  lock┘████ preempted by M, can't release ───────┘ finishes late
 time ────────────────────────────────────────────────▶
```

**Priority inheritance:** while `L` holds the lock, FreeRTOS raises `L` to `H`'s priority, so `M` can't preempt it. `H` waits only for `L`'s critical section.

PulseRT experiment: recreate it with a binary semaphore as a lock, measure the stall, switch to a mutex, measure again (see [RTOS_DESIGN](../RTOS_DESIGN.md#priority-inversion-experiment)).

**Other fixes:** priority ceiling, avoid shared locks (message passing), keep critical sections short.

## 7. Schedulability: rate-monotonic and response time

**Rate-monotonic (RM):** assign priority by period (shortest period = highest priority). It's optimal among fixed-priority schemes for periodic tasks with deadline = period.

**Utilization test (sufficient):**

```text
U = Σ Cᵢ/Tᵢ  ≤  n (2^(1/n) − 1)

n=1: 1.000   n=2: 0.828   n=3: 0.780   n=4: 0.757   n=5: 0.743   n→∞: 0.693 (ln 2)
```

If it passes, you are guaranteed schedulable. If `U` is higher, the set **may** still be schedulable. Use exact analysis.

**Response-time analysis (exact for fixed priority):**

```text
Rᵢ = Cᵢ + Bᵢ + Σ_{j ∈ hp(i)} ⌈Rᵢ / Tⱼ⌉ · Cⱼ        iterate from Rᵢ = Cᵢ until it stops changing
schedulable if Rᵢ ≤ Dᵢ
```

`Bᵢ` is **blocking time**: how long a lower-priority task can hold something `i` needs (a mutex section, a critical section, a non-preemptible I²C transfer).

**Worked example (all times ms)**

| Task | C | T | Prio |
|---|---|---|---|
| Motor | 0.2 | 10 | 5 |
| Sensor | 1.5 | 10 | 4 |
| Tx | 0.3 | 10 | 3 |

For Tx: `R = 0.3 + ⌈R/10⌉·0.2 + ⌈R/10⌉·1.5` → `R0=0.3` → `R1 = 0.3+0.2+1.5 = 2.0` → `R2 = 2.0` ✔ ≤ 10.

**Be honest about assumptions:** independent tasks, known WCET, negligible context-switch cost (include it if not), deadlines = periods. Your logic-analyzer data checks the model.

## 8. Memory and stacks on a tiny MCU

- **Static allocation only** (`configSUPPORT_DYNAMIC_ALLOCATION = 0`): no heap fragmentation, memory known at link time.
- **Stack sizing:** a task's stack must hold its call chain, local variables, **and one interrupt/context-switch frame** (~ 35 bytes on AVR for the saved context plus the ISR).
- `configCHECK_FOR_STACK_OVERFLOW = 2` fills stacks with a pattern and checks it on every context switch. It catches most, not all, overflows (a huge jump over the pattern slips through).
- Avoid big locals, recursion, `sprintf`, `float` printing.
- Budget: if `sum(stacks) + control blocks + queues + globals` ≈ 2 KB there is no room for the interrupt stack of the *running* task. Keep ≥ 200 B headroom.

## 9. Observability APIs

| What | API (enable in `FreeRTOSConfig.h`) | Notes |
|---|---|---|
| Stack min-free | `uxTaskGetStackHighWaterMark(handle)` | Monotonic, smaller is worse |
| Task state | `eTaskGetState(handle)` | Running/Ready/Blocked/Suspended |
| Per-task CPU | `configGENERATE_RUN_TIME_STATS` + `vTaskGetInfo()` | Provide `portGET_RUN_TIME_COUNTER_VALUE()` |
| Queue fill | `uxQueueMessagesWaiting(q)` | Detects consumer lag |
| Heap | `xPortGetFreeHeapSize()` | Should stay constant with static allocation |

Prefer `vTaskGetInfo()` per handle over `vTaskGetRunTimeStats()`: the latter formats text with `sprintf`, which costs flash and stack you don't have.

## 10. Common bugs checklist

- [ ] A task never blocks → starves lower priorities
- [ ] `vTaskDelay` used for periodic timing → drift
- [ ] Calling a non-`FromISR` API inside an ISR → corruption
- [ ] A mutex taken in an ISR or released by a different task → undefined
- [ ] Shared variable accessed from two tasks without a lock
- [ ] `volatile` missing on ISR-shared data
- [ ] Queue item type changed on one side only
- [ ] Stack too small only in a rare code path (so test under load)
- [ ] Hardware watchdog petted from a task that can't fail (it hides a hang): pet from a place that proves *liveness of the whole system*
- [ ] Holding a mutex across a blocking call

## 11. Exercises

**E1.** Create two tasks that toggle two pins at 10 ms and 15 ms. Capture both; explain the phasing. What is their hyper-period?

**E2.** Replace `vTaskDelayUntil` by `vTaskDelay` in a task that does 3 ms of work. Measure the actual period. Explain.

**E3.** Make a task at priority 5 that never blocks. What happens to the rest? Fix it two different ways.

**E4.** Build a producer at 100 Hz and a consumer that sometimes takes 50 ms. Pick a queue depth that never drops; prove it with a counter.

**E5.** Reproduce priority inversion (binary semaphore) and fix it (mutex). Capture both traces.

**E6.** Compute `R` for every PulseRT task by hand, then compare with the logic analyzer's worst-case.

**E7.** Replace a binary semaphore wake-up with a direct-to-task notification. Measure the ISR-to-task latency of both with a GPIO toggle.

**E8.** Right-size a task's stack with HWM, then shave it by 8 bytes and find the exact byte where the overflow hook fires.

### Checkpoint questions
1. Why is HealthTask the lowest-priority non-idle task?
2. What is the difference between a mutex and a binary semaphore besides the name?
3. When does the RM utilization test fail but the system is still schedulable?
4. Why must a periodic task use `vTaskDelayUntil`?
5. What could `B` (blocking) be for `MotorTask`, and how do you bound it?
