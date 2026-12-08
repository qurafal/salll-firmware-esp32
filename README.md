# Smart Traffic Light - Slave Executor (ESP32)

Slave controller for an 8-stream traffic light system implementing orthogonal Micro-FSMs with a FreeRTOS-based coordinator. The ESP32 acts as a deterministic, fail-safe hardware executor in the SALLL / SIGAP-LALIN system.

## Hardware & Pinout

| Component | Detail |
|-----------|--------|
| Board | ESP32 (NodeMCU-32S) |
| Shift Registers | 3x 74HC595 (daisy-chained), SPI |
| Lamp Driver | ULN2803 (24 channels: 8R + 8Y + 8G) |
| Streams | 8 (0-7) |

### Pin Assignment

| GPIO | Function |
|------|----------|
| 18 | SPI SCK (74HC595 CLK) |
| 23 | SPI MOSI (74HC595 DATA) |
| 5  | 74HC595 LATCH |
| 4  | 74HC595 OE (Output Enable) |
| 25 | Motor ENA (LEDC PWM 1000 Hz 8-bit) |
| 26 | Motor IN1 |
| 27 | Motor IN2 |
| 32 | Encoder A (ISR RISING) |
| 33 | Encoder B |
| 14 | Limit Switch (aktif LOW) |
| RX/TX | UART to Master controller |

The 3 x 74HC595 registers are cascaded via SPI. `update_shift_registers(red, yellow, green)` transfers Green first (furthest register), then Yellow, then Red (closest register). Bit `i` set = lamp ON for stream `i` (Active-HIGH from ESP32; ULN2803 sinks to ground). OE is held HIGH during initialization and brought LOW only after all registers are cleared, preventing power-on lamp flicker.

## Build & Flashing (PlatformIO)

```bash
pio run               # Build firmware
pio run -t upload     # Build and upload to ESP32
pio device monitor    # Serial monitor at 115200 baud
```

## Boot & Fail-Safe Behavior

1. On boot, `sysState` starts as `FALLBACK_CYCLE`.
2. NVS (namespace `"sigap_cfg"`) is loaded. If a valid saved config exists, the fallback cycle runs from that data immediately.
3. If NVS is empty (`hasSavedConfig == false`), `FALLBACK_CYCLE` holds all 8 streams at `RED` safely — lamps are never dark or random.
4. `CMD_RESYNC (0x50)` is accepted in any state. If any stream is `GREEN`, it first transitions through `CLEARANCE_YELLOW` (`y_sec`) before all streams are locked to `DISABLED_RED` and `sysState` enters `BOOT_CONFIG`. If no stream is `GREEN`, the transition to `BOOT_CONFIG` is immediate.
5. `CMD_INIT (0x10)` is accepted in `BOOT_CONFIG` or `FALLBACK_CYCLE`. Config is written to NVS only when changed (`memcmp` comparison). On success, `sysState` becomes `RUNNING` and `ACK_INIT_OK (0x11)` is sent.
6. In `RUNNING`, a 5s watchdog is reset by `CMD_HEARTBEAT (0x40)`. On timeout, the system enters `FALLBACK_CYCLE` with draining mode (active GREEN streams clear through yellow/red first).

## Binary Protocol

Frame: `0xAB 0xCD 0xFF <LEN> <CMD> <PAYLOAD...>`

| CMD | Name | Payload | Description |
|-----|------|---------|-------------|
| 0x10 | CMD_INIT | `[Y_SEC][R_SEC][Matrix[0..7]][FallbackData...]` | Initialize config, enter RUNNING |
| 0x30 | CMD_SET_STREAM | `[StreamID][Target]` | Target=1 → GREEN, Target=0 → RED transition |
| 0x40 | CMD_HEARTBEAT | None | Reset 5s watchdog (RUNNING only) |
| 0x50 | CMD_RESYNC | None | Enter BOOT_CONFIG (with GREEN→YELLOW clearance) |
| 0x60 | CMD_MANUAL_SET | `[StreamID][Color]` | Force stream color (0=RED,1=YELLOW,2=GREEN,3=OFF); 0xFF=all streams. Enters MANUAL_OVERRIDE. |
| 0x70 | CMD_CAM_HOME | None | Homing motor kamera (ke posisi 0) |
| 0x71 | CMD_CAM_GOTO | `[TargetPos 0..7]` | Pindah kamera ke posisi 0..7 (45°/posisi) |

ACK (5 bytes): `AB CD FF 01 <ACK_CMD>`
- `0x11` ACK_INIT_OK — config accepted, RUNNING
- `0x31` ACK_TRANSITION — command accepted
- `0x32` ACK_CLEARED — stream completed CLEARANCE_RED → DISABLED_RED
- `0xFF` ACK_REJECTED — rejected (conflict/invalid)
- `0x72` ACK_CAM_DONE (6 byte: `AB CD FF 02 72 <pos>`) — homing/move selesai
- `0x73` ACK_CAM_ERROR (6 byte: `AB CD FF 02 73 <code>`) — error motor

Error codes: 0x01 NOT_HOMED, 0x02 BUSY, 0x03 BAD_TARGET, 0x04 TIMEOUT, 0x05 STALL, 0x06 WRONG_WAY, 0x07 LIMIT_MISS.

## Conflict Matrix

`Matrix[i]` is an 8-bit row where bit `j` set means stream `j` conflicts with stream `i`. The matrix is enforced in both `CMD_SET_STREAM` and the fallback scheduler — conflicting streams are never `GREEN` simultaneously.

## File Structure

```
src/
  main.h      - Enums, structs, shared globals (volatile), task declarations
  main.cpp    - Setup, shift register driver, FreeRTOS tasks, fallback scheduler
  processing.cpp - UART command handlers (CMD_INIT, CMD_SET_STREAM, CMD_HEARTBEAT, CMD_RESYNC), NVS write
  motor.h/cpp - Motor DC + encoder + limit switch controller (8-posisi kamera)
  comm.h/cpp  - Serial frame parser, ESP-NOW (debug only)
```
