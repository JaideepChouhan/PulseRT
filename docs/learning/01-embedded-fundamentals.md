# Module 1 — Embedded Fundamentals

**Goal:** understand what the ATmega328P is doing under the Arduino API, so nothing later feels like magic.
**Pairs with:** GUIDE Phases 0–1. **Time:** 2–3 weeks.

## Contents
1. [What an MCU is](#1-what-an-mcu-is)
2. [The ATmega328P and its memory](#2-the-atmega328p-and-its-memory)
3. [Registers and GPIO](#3-registers-and-gpio)
4. [Timers and PWM](#4-timers-and-pwm)
5. [Interrupts](#5-interrupts)
6. [UART](#6-uart)
7. [I²C](#7-ic)
8. [Super-loop vs RTOS](#8-the-super-loop-and-why-it-breaks)
9. [Exercises](#9-exercises)

---

## 1. What an MCU is

A microcontroller is a CPU, memory and peripherals (timers, UART, ADC, I²C…) on one chip. You control peripherals by
reading and writing **registers**: memory-mapped bytes with special meaning. "Embedded" means your code runs directly
on that hardware with tight limits on RAM, CPU time and power, and often with **deadlines**.

| | Desktop PC | ATmega328P |
|---|---|---|
| Clock | ~ 3 GHz | 16 MHz |
| RAM | 16 GB | **2 KB** |
| Flash | SSD | 32 KB (code lives here) |
| OS | Yes | None (until you add an RTOS) |
| Failure mode | Slow | Corrupt memory, reset, motor runs away |

## 2. The ATmega328P and its memory

It is an 8-bit **Harvard** architecture: code and data have separate buses.

| Memory | Size | Holds | Notes |
|---|---|---|---|
| Flash | 32 KB | Program, `PROGMEM` constants | Survives power-off; limited write cycles |
| SRAM | 2 KB | Globals (`.data`, `.bss`), **heap**, **stack** | Lost at power-off; the scarce resource |
| EEPROM | 1 KB | Persistent settings | ~ 100 000 write cycles per cell: batch your writes |

```text
SRAM layout (low → high addresses)
┌───────────────┬──────────┬───────────────────────┬───────────────┐
│ registers/IO  │ .data +  │ heap (grows up) ──▶   │ ◀── stack     │
│ (0x00–0xFF)   │ .bss     │         ... free ...  │ (grows down)  │
└───────────────┴──────────┴───────────────────────┴───────────────┘
                                            collision = random crashes
```

**Key ideas**

- A **global** takes SRAM forever. A **local** lives on the stack while the function runs.
- **Stack overflow** silently corrupts neighbouring memory. Everything later is a symptom.
- `Serial.print("long text")` stores the string in SRAM unless you use `F("...")`. Check memory use after every change.
- With an RTOS each task has its **own stack**, so every task's size matters.

Check usage: `arduino-cli compile` prints "Global variables use X bytes". The remainder must cover heap and stack.

## 3. Registers and GPIO

Each port has three registers (example: port B):

| Register | Meaning |
|---|---|
| `DDRB` | Data direction: 1 = output |
| `PORTB` | Output value (or pull-up enable when input) |
| `PINB` | Read current pin level |

```c
DDRB  |= _BV(PB5);     // pin 13 output
PORTB |= _BV(PB5);     // high
PORTB &= ~_BV(PB5);    // low
PINB  |= _BV(PB5);     // writing 1 to PINx toggles the pin on ATmega328P
```

Why bother? `digitalWrite()` costs ~ 4–5 µs; a direct port write costs ~ 125 ns. For jitter measurement that difference matters.

**Pin map for this project**: D4/D5/D6/D7 motor driver, A4/A5 I²C, D8 jitter probe, D2/D3 encoders (later).

## 4. Timers and PWM

A timer is a hardware counter clocked from the CPU clock through a **prescaler**.
Frequency math: `f_timer = F_CPU / prescaler`. A compare-match fires when the counter equals `OCRnA`.

**Timer1 CTC at 1 kHz (RTOS tick)**

```text
F_CPU = 16 MHz, prescaler = 64  →  250 kHz timer clock
Compare every 250 counts        →  1 kHz   (OCR1A = 250 − 1 = 249)
```

```c
TCCR1A = 0;
TCCR1B = _BV(WGM12) | _BV(CS11) | _BV(CS10);   // CTC, prescaler 64
OCR1A  = 249;
TIMSK1 = _BV(OCIE1A);                          // enable compare-A interrupt
```

| Timer | Width | Used by Arduino for | Used by PulseRT for |
|---|---|---|---|
| Timer0 | 8-bit | `millis()`, `micros()`, PWM on D5/D6 | Same: do not change |
| Timer1 | 16-bit | PWM D9/D10, `Servo` | **RTOS tick** |
| Timer2 | 8-bit | PWM D3/D11, `tone()` | Free |

**PWM** fakes an analog level by switching fast: duty cycle = fraction of time high. Motors smooth it with their inductance. `analogWrite(5, 128)` on this board gives ≈ 50 % at ~ 980 Hz. Audible whine is normal; the MDD20A can accept far higher frequencies.

## 5. Interrupts

An **interrupt** pauses the main code, runs an ISR, then resumes. The CPU saves the program counter (and your ISR saves registers it uses). Latency from event to first ISR instruction on AVR is about 4–5 cycles plus finishing the current instruction, plus any time interrupts were disabled.

**ISR rules**

1. Be short. Set a flag, copy a byte, give a semaphore, leave.
2. Never `delay()`, `Serial.print`, or block.
3. Variables shared with main code must be `volatile`.
4. Multi-byte shared variables need **atomic access** (disable interrupts briefly): on an 8-bit CPU a 16-bit read is two instructions and an interrupt can land between them.

```c
volatile uint16_t ticks;
ISR(TIMER1_COMPA_vect) { ticks++; }

uint16_t read_ticks() {
    uint8_t s = SREG; cli();       // enter critical section
    uint16_t t = ticks;
    SREG = s;                      // restore interrupt state
    return t;
}
```

Interrupt priority on AVR is fixed by vector order, and **interrupts do not nest** unless you re-enable them manually. In an RTOS, ISRs use `...FromISR()` functions and may request a context switch on exit.

## 6. UART

Asynchronous serial: no clock wire; both ends agree on a baud rate. Each byte is sent as 1 start bit, 8 data bits, 1 stop bit (**8N1**) = **10 bit-times per byte**.

```text
idle ─┐ start  D0 D1 D2 D3 D4 D5 D6 D7  stop
      └─┐  ┌─┬──┬──┬──┬──┬──┬──┬──┐  ┌──── idle
        └──┘ ...                   └──┘
```

Throughput at 115200 baud ≈ **11 520 bytes/s**. Plan the budget: 100 Hz × 30-byte IMU frames = 3000 B/s (26 %).

**Why not just `Serial.write`?** On a full 64-byte TX buffer it **blocks the caller**, which in an RTOS is a real-time hazard. Your own driver uses a **ring buffer** + the UDRE (data-register-empty) interrupt, so the sender never waits:

```text
 producer (task)  →  [ ring buffer ]  →  ISR (UDRE) →  UDR0 → wire
 head++ (task)        tail++ (ISR)
```

One-producer/one-consumer ring buffers are safe without locks if `head` is written only by the producer and `tail` only by the consumer (and indices are 8-bit atomic).

## 7. I²C

Two wires (SDA, SCL), open-drain with pull-up resistors, one controller, many devices with 7-bit addresses.

| Concept | Why you care |
|---|---|
| Open-drain + pull-ups | Signals are pulled high; a stuck device holds the line low and the bus hangs |
| Address `0x68` (MPU) / `0x0C` (AK8963) | AD0 pin selects `0x68`/`0x69`; the mag appears only in **bypass mode** |
| Register read = write pointer, then read | Repeated start; `Wire.endTransmission(false)` |
| Burst reads | Read accel+temp+gyro in one 14-byte transaction so the samples are coherent |
| Clock | 100 kHz default, 400 kHz fast mode. At 400 kHz 21 bytes ≈ 0.6 ms of bus time plus overhead |
| Bus lock-up | Slave stuck mid-byte. Recovery: toggle SCL up to 9 times, send STOP |

`Wire` on AVR is interrupt-driven underneath but its calls **busy-wait in the caller**, and it is **not thread-safe**. Rule for PulseRT: **only `SensorTask` touches I²C.**

## 8. The super-loop and why it breaks

```c
void loop() {
    read_imu();          // 1.5 ms
    send_packet();       // blocks if buffer full
    parse_commands();
    check_watchdog();    // must run every ≤ 500 ms
    slow_thing();        // 20 ms once in a while
}
```

Problems: (1) period = sum of everything; (2) one slow function delays all others; (3) timing changes when you add code;
(4) the watchdog check is late exactly when you most need it. Interrupts help but give you no structure for priorities.

An RTOS provides **preemption** (urgent work interrupts less urgent work), **blocking** (tasks sleep until an event) and
**structure** (each job is its own loop with a priority). The cost is RAM (a stack per task) and complexity (shared state).
Phase 1 Lab 6 makes you feel the pain first.

## 9. Exercises

**E1 (GPIO).** Toggle D8 in a `while(1)` using `PORTB ^= ` and measure the frequency. Compare with `digitalWrite`. Explain the ratio.

**E2 (timers).** Configure Timer1 to fire at exactly 1 kHz. Toggle D8 inside the ISR. Check on a logic analyzer: period = 1000 µs? Then change the prescaler/OCR to get 2 kHz and 500 Hz, derive `OCR1A` first on paper.

**E3 (volatile).** Remove `volatile` from a flag set in an ISR; compile with `-O2`; observe the loop never exits. Disassemble (`avr-objdump -d`) and find why.

**E4 (atomicity).** Make an ISR increment a 16-bit counter every 100 µs while `loop()` reads it without protection and flags values that decrease. How often does a torn read happen?

**E5 (memory).** Write a function with `char buf[200]` on the stack called from a nest of three functions. Watch SRAM free with and without `F()` strings. Where does it break?

**E6 (UART).** Implement the TX ring buffer. Send 100 frames of 30 bytes at 100 Hz and measure the CPU time of the producer call vs `Serial.write`.

**E7 (I²C).** Read `WHO_AM_I`. Then unplug SDA during a read: what does `Wire` return? Add timeout handling and an error counter.

**E8 (PWM).** Plot duty vs measured motor speed (or current). Where is the deadband? Where does it saturate?

### Checkpoint questions
1. Why is `PINx |= bit` a toggle on this chip?
2. What is the interrupt latency budget for a 1 kHz tick on a 16 MHz AVR?
3. Why can't you call `Serial.print` inside an ISR?
4. A 16-bit variable is read in `loop()` and written in an ISR. What can go wrong?
5. Why does the UNO's `analogWrite` on D5 interact with `millis()`?
