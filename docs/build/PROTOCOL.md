# Wire Protocol v2

One framing scheme in both directions (MCU ↔ Pi), over USB serial at **115200 8N1** (raise to 230400 later if needed).
All multi-byte fields are **little-endian**.

## Frame

```text
 0     1     2      3      4 ... 4+LEN-1     4+LEN  5+LEN
+-----+-----+------+------+---------------+--------+--------+
|0xAA |0x55 | TYPE | LEN  |   PAYLOAD     | CRC16 lo| CRC16 hi|
+-----+-----+------+------+---------------+--------+--------+
```

| Field | Size | Meaning |
|---|:-:|---|
| Header | 2 | `0xAA 0x55` |
| TYPE | 1 | Message type (table below) |
| LEN | 1 | Payload length in bytes (0–255) |
| PAYLOAD | LEN | Type-specific |
| CRC16 | 2 | **CRC-16/CCITT-FALSE** (poly `0x1021`, init `0xFFFF`, no reflection, no final XOR) over `TYPE, LEN, PAYLOAD` |

Total frame length = `LEN + 6`.

**Why this design:** the type is always at offset 2 and the length always at offset 3, so a parser never has to guess a
format. The CRC catches burst errors that an XOR checksum misses. The header can appear inside a payload by chance, so
the parser never trusts the header alone: it trusts **header + valid length + valid CRC**.

CRC check value: `crc16(b"123456789") == 0x29B1`.

### Reference CRC

```c
uint16_t crc16(const uint8_t *p, uint8_t n) {
    uint16_t crc = 0xFFFF;
    while (n--) {
        crc ^= (uint16_t)(*p++) << 8;
        for (uint8_t i = 0; i < 8; i++)
            crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
    }
    return crc;
}
```

```python
import binascii
def crc16(data: bytes) -> int:
    return binascii.crc_hqx(data, 0xFFFF)     # same algorithm
```

## Parser (receiver) state machine

```mermaid
stateDiagram-v2
    [*] --> SYNC1
    SYNC1 --> SYNC2: byte == 0xAA
    SYNC2 --> TYPE: byte == 0x55
    SYNC2 --> SYNC1: other (reprocess byte as SYNC1)
    TYPE --> LEN
    LEN --> PAYLOAD: LEN > 0
    LEN --> CRC_LO: LEN == 0
    PAYLOAD --> CRC_LO: LEN bytes read
    CRC_LO --> CRC_HI
    CRC_HI --> SYNC1: CRC ok -> dispatch / CRC bad -> count error, resync
```

On a CRC failure, **rewind to one byte after the false header** and rescan; do not discard the whole buffer, or you will drop a good frame that overlapped the bad one.
Bound `LEN` by the largest legal frame per type to avoid waiting on a corrupted length.

## Message types

| Type | Dir | Name | LEN |
|:-:|:-:|---|:-:|
| `0x01` | MCU → Pi | IMU (raw) | 24 |
| `0x02` | MCU → Pi | VITALS | 63 |
| `0x03` | MCU → Pi | ODOM *(Phase 10)* | TBD |
| `0x10` | Pi → MCU | MOTOR | 5 |
| `0x11` | Pi → MCU | CAL | 1 |
| `0x12` | Pi → MCU | PING | 1 |
| `0x13` | Pi → MCU | VEL_CMD *(Phase 10)* | TBD |
| `0x81` | MCU → Pi | ACK | 3 |

### `0x01` IMU, payload 24 B (frame 30 B)

| Offset | Type | Field | Notes |
|:-:|---|---|---|
| 0 | `u32` | `t_us` | `micros()` at sample time (wraps every ~71.6 min; unwrap on the Pi) |
| 4 | `u8` | `seq` | Increments per sample; gaps reveal drops |
| 5 | `u8` | `flags` | bit0 = I²C error this cycle, bit1 = mag not ready, bit2 = calibrating |
| 6 | `i16` ×3 | `ax, ay, az` | Raw, ±4 g range → 8192 LSB/g |
| 12 | `i16` ×3 | `gx, gy, gz` | Raw, ±500 °/s range → 65.5 LSB/(°/s) |
| 18 | `i16` ×3 | `mx, my, mz` | Raw AK8963, 16-bit mode → 0.15 µT/LSB (apply the factory sensitivity adjustment) |

Axes are already remapped to **x forward, y left, z up**. The MCU sends integers; the Pi converts to SI units and
subtracts calibration offsets. This keeps slow soft-float off the AVR.

At 100 Hz this is 3000 B/s, about 26 % of a 115200 baud link.

### `0x02` VITALS, payload 63 B (frame 69 B), every 500 ms

Struct format (Python): `'<I6H6B6IHHHHHBBBHH'`

| Offset | Type | Field |
|:-:|---|---|
| 0 | `u32` | `t_ms` |
| 4 | `u16`×6 | `stack_hwm[6]`: Motor, Sensor, UartTx, CmdRx, Health, Idle (bytes free; on AVR a stack "word" is 1 byte) |
| 16 | `u8`×6 | `state[6]`: `eTaskState` per task |
| 22 | `u32`×6 | `runtime[6]`: cumulative run-time counter (µs) per task; Pi differences it for CPU % |
| 46 | `u16` | `jitter_us_peak` (peak over the last 50 `SensorTask` periods) |
| 48 | `u16` | `i2c_errors` |
| 50 | `u16` | `motor_stale` (command-watchdog trips) |
| 52 | `u16` | `link_loss_events` (persisted in EEPROM) |
| 54 | `u16` | `mcu_resets` (persisted) |
| 56 | `u8` | `reset_cause` (copy of `MCUSR`: PORF/EXTRF/BORF/WDRF bits) |
| 57 | `u8` | `imu_q_fill` |
| 58 | `u8` | `motor_q_fill` |
| 59 | `u16` | `free_heap` (kernel heap, bytes) |
| 61 | `u16` | `imu_dropped` |

`eTaskState`: 0 Running, 1 Ready, 2 Blocked, 3 Suspended, 4 Deleted.

### `0x10` MOTOR, payload 5 B

| Offset | Type | Field |
|:-:|---|---|
| 0 | `i16` | `L` PWM-style command, −255…255 |
| 2 | `i16` | `R` |
| 4 | `u8` | `seq` |

The MCU clamps, applies the ±10 deadband and slew limit, and refreshes the command watchdog **only on a valid frame**.

### `0x11` CAL, payload 1 B: `seq`. Starts gyro-bias calibration; motors are forced to 0 for ~1 s.
### `0x12` PING, payload 1 B: `seq`. Refreshes link liveness without changing motor output.

### `0x81` ACK, payload 3 B

| Offset | Type | Field |
|:-:|---|---|
| 0 | `u8` | `acked_type` |
| 1 | `u8` | `seq` |
| 2 | `u8` | `status`: 0 OK, 1 bad length, 2 out of range, 3 busy (calibrating) |

## Verified test vectors

Generated with the reference CRC above (`binascii.crc_hqx`). Use them in `bridge/tests/test_protocol.py` and in the
firmware's host-side unit test.

| Frame | Length | Bytes (hex) |
|---|:-:|---|
| MOTOR `L=200, R=-150, seq=1` | 11 | `AA 55 10 05 C8 00 6A FF 01 55 FB` |
| CAL `seq=2` | 7 | `AA 55 11 01 02 BC AB` |
| PING `seq=3` | 7 | `AA 55 12 01 03 CD E2` |
| IMU `t_us=123456, seq=7, flags=0, a=(0,0,8192), g=(10,-5,3), m=(300,-120,-450)` | 30 | `AA 55 01 18 40 E2 01 00 07 00 00 00 00 00 00 20 0A 00 FB FF 03 00 2C 01 88 FF 3E FE 2C 19` |

The IMU vector decodes as **a = (0, 0, 8192), g = (10, −5, 3), m = (300, −120, −450)** in raw counts.

Expected decoded SI values for the IMU vector (accel ±4 g, gyro ±500 °/s, mag 0.15 µT/LSB, ignoring factory trim):

| Quantity | Value |
|---|---|
| `az` | 8192 / 8192 × 9.80665 = 9.807 m/s² |
| `gx, gy, gz` | 0.153, −0.076, 0.046 °/s |
| `mx, my, mz` | 45.0, −18.0, −67.5 µT |

## Compatibility and evolution

- **Version your types, not your header.** New message → new type code. Receivers must ignore unknown types (use `LEN` to skip them).
- **Add fields only at the end** of a payload and bump nothing: receivers read what they know. If you need to break a layout, allocate a new type.
- The v1 "43-byte float IMU packet" and its legacy visualizer are **retired**. If you still want a quick plot, write a 20-line script with the Python parser.
