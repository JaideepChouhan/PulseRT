# Module 4 — Motors, Control and Safety

**Goal:** drive a tracked robot safely, then close the loop with encoders and a PID controller.
**Pairs with:** GUIDE Phase 4 (open-loop and safety) and Phase 10 (closed-loop). **Time:** 1–2 weeks.

## Contents
1. [How a DC motor behaves](#1-how-a-dc-motor-behaves)
2. [H-bridges and the MDD20A](#2-h-bridges-and-the-mdd20a)
3. [PWM control practicalities](#3-pwm-control-practicalities)
4. [Tracked (skid-steer) kinematics](#4-tracked-skid-steer-kinematics)
5. [Encoders and odometry](#5-encoders-and-odometry)
6. [PID control](#6-pid-control)
7. [Safety engineering](#7-safety-engineering)
8. [Exercises](#8-exercises)

---

## 1. How a DC motor behaves

Simplified model: torque `τ = Kt · I`, back-EMF `e = Ke · ω`, electrical `V = I·R + L·dI/dt + e`.

| Consequence | What you see |
|---|---|
| Speed ≈ proportional to voltage (no load) | PWM duty ≈ speed |
| **Stall current** = `V/R` | Huge current when blocked or starting; size fuse, wires, driver for it |
| Back-EMF opposes supply | Reversing direction at speed spikes current |
| Gearbox | Trades speed for torque; gears hate shock loads |
| **Stiction** | Below a minimum PWM the motor doesn't turn at all |
| Inductive kickback | Voltage spikes on switching → noise on I²C/UART |

## 2. H-bridges and the MDD20A

An H-bridge uses four switches to apply either polarity across the motor. **PWM + DIR mode** (what PulseRT uses):

| Pin | Meaning |
|---|---|
| `PWM` | Duty cycle sets average voltage (0–255 on `analogWrite`) |
| `DIR` | HIGH/LOW chooses polarity |

Do not reverse DIR at full PWM: ramp down, flip, ramp up (the firmware slew limiter does this for you).

**Noise control**

- 100 nF ceramic across each motor's terminals (as close as possible)
- A bulk electrolytic (470–1000 µF) at the driver's power input
- Twist motor wires; keep them away from I²C/UART; single-point (star) ground

## 3. PWM control practicalities

| Topic | Guidance |
|---|---|
| **Deadband** | Ignore commands in ±10 (noise); separately add a *minimum PWM* so a non-zero command actually moves the track |
| **Slew-rate limit** | Limit change per control period, e.g. 40 counts / 10 ms. Protects gearbox, battery and the Pi's power rail |
| **Clamp** | Always clamp to ±255 after all math |
| **Frequency** | ~ 980 Hz from Timer0 is audible but fine. Higher frequency = quieter, more switching loss |
| **Zero on boot** | Outputs low before anything else runs |
| **Zero on any fault** | Watchdog trip, stack overflow, I²C panic, CAL |

Joystick mapping (tank mix):

```text
throttle = y ∈ [−1, 1], turn = x ∈ [−1, 1]
L = clamp(throttle + turn)    R = clamp(throttle − turn)
```

## 4. Tracked (skid-steer) kinematics

Treat the robot like a differential drive with **track separation** `W` (measure centre-to-centre of the tracks) and
an **effective** separation `W_eff > W` because the tracks slip while turning.

```text
v = (v_R + v_L) / 2                  forward speed
ω = (v_R − v_L) / W_eff              yaw rate
```

| Problem | Why | Mitigation |
|---|---|---|
| Wheel odometry over-reports rotation or under-reports it | Track slip varies with floor and speed | Calibrate `W_eff` with a measured 360° spin; fuse the **gyro** for yaw |
| Straight lines curve | Unequal motors/tracks | Heading-hold using gyro yaw error |
| High current in-place turns | Tracks scrub | Fuse sized for it; limit turn rate |
| Bumpy carpet | Vibration in IMU | DLPF + soft mount |

## 5. Encoders and odometry

A quadrature encoder outputs two square waves A and B, 90° out of phase. Count edges; the order tells the direction.

```text
A: ─┐  ┌──┐  ┌──      forward: A leads B
B: ───┐  ┌──┐  ┌─
```

Implementation on the UNO: A on **INT0/INT1** (D2/D3), read B inside the ISR to get the direction; counts are `volatile int16_t`, read inside a critical section (see Module 1 §5).

```c
volatile int16_t left_ticks;
ISR(INT0_vect) { left_ticks += (PINB & _BV(PB0)) ? -1 : +1; }
```

Velocity: `ticks per control period / period`. Low counts at low speed make the estimate coarse; average over a window.

Odometry update (per period):

```text
d = (dL + dR)/2           dθ = (dR − dL)/W_eff
x += d·cos(θ + dθ/2)      y += d·sin(θ + dθ/2)      θ += dθ
```

It **always drifts**. That is why you fuse it (EKF, Module 6).

## 6. PID control

Goal: make measured speed `y` follow setpoint `r`.

```text
e(t) = r − y
u(t) = Kp·e + Ki·∫e dt + Kd·de/dt
```

| Term | Effect | Too much |
|---|---|---|
| **P** | Responds to error now | Oscillation |
| **I** | Removes steady-state error | Overshoot, **windup** |
| **D** | Damps; reacts to change | Amplifies noise |

For motor speed control a **PI** (Kd = 0) is usually enough.

Discrete implementation (fixed period `dt`, e.g. 20 ms):

```c
int16_t pi_step(pi_t *c, int16_t r, int16_t y) {
    int16_t e = r - y;
    c->i += (int32_t)c->ki * e;                 // accumulate
    c->i = clamp32(c->i, -I_MAX, I_MAX);        // anti-windup clamp
    int32_t u = (int32_t)c->kp * e + (c->i >> SHIFT);
    return clamp16(u, -255, 255);
}
```

Use integer/fixed-point math on AVR (no `float` in the loop). Add **feed-forward** (`u_ff = r · k_ff`) so the PI only corrects the remainder.

**Tuning procedure (step-response method)**

1. Set Ki = Kd = 0, small Kp.
2. Command a step (e.g. 0 → 0.2 m/s). Log `r`, `y`, `u` to CSV.
3. Raise Kp until it oscillates slightly, then back off ~ 40 %.
4. Add Ki until steady-state error disappears without much overshoot.
5. Test under **disturbance** (battery sag, carpet, pushing the track by hand).

Metrics to report: rise time, overshoot (%), settling time, steady-state error.

**Where it runs:** inside `MotorTask` at a fixed period; it needs deterministic timing, which is exactly why it belongs on the MCU and not on the Pi.

## 7. Safety engineering

Robots move; defects hurt. Habits:

1. **Fail-safe default:** loss of anything → stop.
2. **Independent layers:** command watchdog, hardware WDT, stack hook, physical kill switch ([RTOS_DESIGN](../RTOS_DESIGN.md#safety-layers)).
3. **Validate every command** (range, type, CRC), reject silently-bad data.
4. **No hidden state on reset:** boot with outputs low; never resume the last command.
5. **Test failure modes on purpose** and record the time to safe state.
6. **First power-up on a stand** (tracks off the ground) after any firmware change.
7. **Latching stop:** after STOP, require a deliberate action before motion resumes.
8. **Power:** separate regulator for the compute, fuse on the battery, a kill switch within reach.

A useful exercise: write a short **hazard table** (hazard, cause, mitigation, test) and keep it in the repo.

| Hazard | Cause | Mitigation | Test |
|---|---|---|---|
| Runaway robot | Link loss with last PWM held | MCU command watchdog 500 ms | Pull USB while driving |
| Lunge on reconnect | Stale command replayed | Commands expire; watchdog resets on valid frames only; boot with zeros | Replug while idle |
| Motor driven by corrupt frame | Electrical noise | CRC-16 | Fuzz and noise tests |
| Hung firmware | Starvation, deadlock | Hardware WDT | Spin a task forever |
| Pi brown-out | Shared supply sag | Dedicated buck converter | Stall motors 2 s |

## 8. Exercises

**E1.** Measure PWM duty → track speed (stopwatch over 1 m) for 8 levels. Plot; find stiction and saturation.

**E2.** Measure stall current at 25 % PWM for 1 s (with a clamp meter or the driver's current output if available). Check against fuse rating.

**E3.** Implement the slew limiter; capture a step command on the logic analyzer. What is the 0→100 % ramp time?

**E4.** Implement quadrature decoding; spin each wheel by hand 10 turns; verify count = PPR × gear ratio × 10.

**E5.** Calibrate `W_eff`: command a spin until the gyro says 360°, compare the encoder-derived angle, compute the factor.

**E6.** Implement PI speed control; produce a step-response plot and fill a table of rise/overshoot/settle for three gain sets.

**E7.** Demonstrate **integrator windup**: remove the clamp, hold the track still while commanding speed, release; record the overshoot. Then restore the clamp.

**E8.** Run the hazard-table tests; record the measured time-to-safe-state for each.

### Checkpoint questions
1. Why is back-EMF important when you reverse at speed?
2. Why must `W_eff` be calibrated rather than measured with a ruler?
3. Why does closed-loop speed control belong on the MCU?
4. What is integrator windup and how do you prevent it?
5. Which safety layer catches a firmware hang, and which catches a dead laptop?
