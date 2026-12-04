# Module 5 — Linux Edge, Python asyncio and the Browser

**Goal:** build a bridge that never blocks, never lies about drops, survives reboots, and understand what "real-time Linux" means.
**Pairs with:** GUIDE Phases 6, 7 and 11. **Time:** 1–2 weeks.

## Contents
1. [Linux on the robot](#1-linux-on-the-robot)
2. [Serial on Linux](#2-serial-on-linux)
3. [asyncio mental model](#3-asyncio-mental-model)
4. [The bridge design](#4-the-bridge-design)
5. [WebSocket and the browser](#5-websocket-and-the-browser)
6. [systemd](#6-systemd)
7. [Real-time Linux](#7-real-time-linux)
8. [Networking and time](#8-networking-and-time)
9. [Exercises](#9-exercises)

---

## 1. Linux on the robot

Ubuntu 24.04 on a Pi 4 is a **general-purpose** OS: many processes, a scheduler tuned for throughput, an SD card, and no
hard timing guarantees. Use it for what it is good at (networking, parsing, UI, ROS 2) and keep hard deadlines on the MCU.

Habits for a robot computer:

| Habit | Why |
|---|---|
| Services via `systemd`, `Restart=always` | Robot boots to a working state |
| Minimal logging to SD | SD wear; use `journalctl --vacuum-size` or volatile journal |
| `chrony` for time | Timestamps and ROS 2 need a good clock |
| `htop`, `vmstat`, `iostat` | Know where CPU/IO goes before blaming code |
| Check power: `dmesg \| grep -i voltage` | Under-voltage looks like random bugs |
| Static IP or mDNS name | You will SSH in constantly |

## 2. Serial on Linux

The UNO shows up as `/dev/ttyACM0` (CDC-ACM). Permissions: member of `dialout`. A **udev rule** gives a stable name:

```text
SUBSYSTEM=="tty", ATTRS{idVendor}=="2341", ATTRS{idProduct}=="0043", SYMLINK+="pulsert-mcu"
```

Useful commands:

```bash
stty -F /dev/pulsert-mcu 115200 raw -echo      # raw 8N1, no line discipline surprises
timeout 3 xxd -c 30 /dev/pulsert-mcu           # eyeball frames (AA 55 01 18 ...)
dmesg | tail                                   # enumeration/brown-out messages
```

Opening the port toggles **DTR**, which **resets an UNO**. The bridge reconnecting resets the MCU: the robot restarts and
the reset counter increments. Decide whether that's acceptable (it is a good test of the boot-safe logic); or disable
auto-reset in hardware (a capacitor/cut-trace trick) if you must. Note it in your docs.

## 3. asyncio mental model

One thread, one **event loop**. Coroutines (`async def`) run until they `await`, then the loop runs something else.

```text
loop: while True: run ready callbacks → wait for I/O events → mark waiting coroutines ready
```

| Rule | Reason |
|---|---|
| **Never block** the loop (`time.sleep`, big CPU loops, sync file/serial I/O) | Everything stalls, including the serial reader |
| `await asyncio.sleep(0)` yields | Use in CPU-heavy loops |
| CPU work → `loop.run_in_executor` | Keeps the loop responsive |
| Use `asyncio.Queue` between coroutines | Backpressure primitive |
| Always handle task exceptions | An unhandled exception in a task is silent until awaited |

Typical shape:

```python
async def main():
    async with asyncio.TaskGroup() as tg:          # Python 3.11+
        tg.create_task(serial_reader())
        tg.create_task(publisher())
        tg.create_task(stats_printer())
        await websockets.serve(ws_handler, "0.0.0.0", 8765)
        await asyncio.Future()                     # run forever
```

## 4. The bridge design

```mermaid
flowchart LR
    SER[(serial port)] --> RD[serial_reader<br/>buffer + resync + CRC]
    RD -->|IMU| LIMU[latest imu]
    RD -->|VITALS| LH[latest health]
    LIMU --> PUB[per-client sender<br/>~50 Hz, drop if busy]
    LH --> PUB
    PUB --> WS((WebSocket clients))
    WS -->|JSON commands| VAL[validate + clamp + rate limit]
    VAL --> WR[serial_writer]
    WR --> SER
```

Key ideas:

1. **Read as fast as the data arrives; send as fast as each client can take.** Decouple with **latest-value coalescing**: store only the newest message per type; each client sender takes the latest at its own pace. Slow client → it simply sees fewer frames.
2. **Detect and count drops** instead of buffering without bound (unbounded queues = memory growth = OOM on a Pi without swap).
3. **Check the write buffer** (`transport.get_write_buffer_size()` or `await ws.drain()` with timeout) before sending to a client.
4. **Frame parser** as a pure function/class: `feed(bytes) -> list[frame]`; easy to unit test with recorded fixtures.
5. **Command path safety:** validate JSON schema, clamp values, rate-limit (≤ 30 Hz), refuse to forward if the sender hasn't spoken recently. **Let silence stop the robot.**
6. **Telemetry about the bridge itself:** `rx_imu`, `rx_vitals`, `crc_err`, `resync`, `dropped`, `clients` every 5 s.
7. **Reconnect logic** for the serial port: catch `SerialException`, backoff 0.5 s → 2 s, re-open.

Parser sketch:

```python
class FrameParser:
    def __init__(self): self.buf = bytearray()
    def feed(self, data: bytes):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(b"\xAA\x55")
            if i < 0: self.buf = self.buf[-1:]; break         # keep a possible lone 0xAA
            if i: del self.buf[:i]
            if len(self.buf) < 4: break
            n = self.buf[3]
            if n > MAX_LEN: del self.buf[:1]; continue          # corrupt length -> rescan
            if len(self.buf) < n + 6: break
            body = bytes(self.buf[2:4+n])
            crc = int.from_bytes(self.buf[4+n:6+n], "little")
            if crc16(body) == crc:
                out.append((self.buf[2], bytes(self.buf[4:4+n])))
                del self.buf[:6+n]
            else:
                self.crc_err += 1
                del self.buf[:1]                                # resync one byte later
        return out
```

## 5. WebSocket and the browser

WebSocket = a long-lived, full-duplex TCP connection upgraded from HTTP. Messages are framed; text or binary.

Client essentials:

```js
function connect() {
  const ws = new WebSocket(`ws://${location.hostname}:8765`);
  ws.onopen    = () => { backoff = 1000; setLink(true); };
  ws.onmessage = e => { latest[JSON.parse(e.data).type] = JSON.parse(e.data); };   // store, don't render
  ws.onclose   = () => { setLink(false); setTimeout(connect, backoff); backoff = Math.min(backoff*2, 30000); };
}
requestAnimationFrame(function draw(){ render(latest); requestAnimationFrame(draw); });   // ≤ 60 fps
```

| Topic | Guidance |
|---|---|
| Rendering | Receive at any rate, **render on `requestAnimationFrame`**; never touch the DOM per message |
| Charts | Fixed-size ring of points; `chart.update('none')` to skip animation |
| Joystick | Pointer Events (works for touch + mouse); send at 20 Hz while held, zeros on release/`pointercancel`/`visibilitychange` |
| Safety | Page hidden or socket closed → stop sending (the MCU watchdog does the rest) |
| Staleness UI | Timestamp each message; if `now − t > 2 s`, show `STALE` |
| Phone | `viewport` meta, `touch-action: none` on the joystick, large tap targets |
| Security | LAN-only; add a token if the robot shares a network with others. **Anyone who can reach the WebSocket can drive the robot.** |

## 6. systemd

A **unit** describes a service. Common fields: `ExecStart`, `Restart`, `After`, `User`, `Nice`.

```bash
sudo systemctl daemon-reload
sudo systemctl enable --now pulsert-bridge
systemctl status pulsert-bridge
journalctl -u pulsert-bridge -f          # live logs
journalctl -u pulsert-bridge -b          # logs since boot
```

Good practice: `Restart=always` + `RestartSec=1`; log counts not noise; test by `kill -9`-ing the process and by rebooting.

## 7. Real-time Linux

**Standard Linux** scheduling is `SCHED_OTHER` (fair share). Real-time classes `SCHED_FIFO`/`SCHED_RR` (priority 1–99) preempt
all normal tasks. But a general kernel still has **non-preemptible sections** (spinlocks, interrupt handlers), so worst-case
latency can be milliseconds.

**PREEMPT_RT** makes most of the kernel preemptible (threaded IRQs, sleeping spinlocks), shrinking the worst-case
latency to typically tens of microseconds on small boards.

| Tool | Use |
|---|---|
| `cyclictest -t1 -p 80 -n -i 1000 -l 100000` | Measure wake-up latency (avg/max µs) |
| `stress-ng --cpu 4 --io 2` | Create load while measuring |
| `chrt -f 50 <cmd>` | Run a process as `SCHED_FIFO` priority 50 |
| `taskset -c 3 <cmd>` | Pin to CPU 3 |
| `isolcpus=3` (kernel cmdline) | Keep the scheduler off a core for your task |

Experiment for Phase 11: measure on the stock kernel under load, switch to a PREEMPT_RT kernel for the Pi (check
availability for Ubuntu 24.04 on Pi 4; kernel packaging changes), repeat, and compare **max** latency, not average.
Also measure how much the bridge's end-to-end latency tail improves with `chrt` + pinning. It may be small, and
reporting a small or null result honestly is good engineering.

**Takeaway:** RT Linux reduces *scheduling* latency; USB, Wi-Fi and the Python interpreter still add jitter. That is exactly why
the safety path and control loop stay on the MCU.

## 8. Networking and time

- Wi-Fi latency is spiky (retries, power-save). Disable Wi-Fi power save on the Pi for lower jitter (`iw dev wlan0 set power_save off`, make persistent via NetworkManager/netplan).
- Use 5 GHz and a good AP position, or wired Ethernet when mapping later.
- `chrony` keeps the Pi clock sane; the MCU clock is separate: use the linear fit for latency and for aligning IMU time to host time.

## 9. Exercises

**E1.** Write the `FrameParser`, then feed it a recorded capture with random garbage injected between frames. Count recovered vs lost frames.

**E2.** Add a deliberately slow client (sleeps 200 ms per message). Prove the bridge's `rx_imu` stays at 100/s and `dropped` rises only for that client.

**E3.** Replace the coalescing sender with an unbounded `asyncio.Queue`; run for 10 min with a slow client; watch memory (`ps`/`htop`). Explain the result.

**E4.** Kill the bridge with `kill -9` while driving. Time from kill to tracks stopped. Time until systemd restarts it.

**E5.** Open and close the serial port repeatedly; observe the UNO reset (DTR). Count `mcu_resets`.

**E6.** Build the dashboard stale-badge logic; unplug USB and measure time to `STALE`.

**E7.** Run `cyclictest` stock vs under `stress-ng`; plot a latency histogram. Predict first, then compare.

**E8.** Pin the bridge to a core and give it `SCHED_FIFO`; compare p99 IMU delivery latency before/after.

### Checkpoint questions
1. Why is latest-value coalescing better than a queue for telemetry but wrong for commands?
2. Why does opening the serial port reset an UNO?
3. What does PREEMPT_RT change, and what does it *not* fix?
4. Why must the browser render on `requestAnimationFrame` rather than per message?
5. What's the safest behaviour when the WebSocket client goes silent?
