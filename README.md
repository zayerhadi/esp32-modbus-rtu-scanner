# esp32-modbus-rtu-scanner
Zero-dependency ESP32 / ESP32-S3 Modbus RTU bus scanner over RS485 with DE/RE control, CRC-16, t3.5 framing, exception detection, and Hardware Watchdog.
# ESP32 Modbus RTU Bus Scanner

A lightweight, zero-dependency **ESP32 / ESP32-S3** firmware utility for discovering active **Modbus RTU** slave nodes across industrial **RS485** buses—built for real-world HVAC plant rooms, chillers, VFDs, energy meters, boilers, and PLC panels.

Unlike wrapper-based examples, this scanner constructs and parses raw Modbus RTU frames directly over `HardwareSerial`, giving clear visibility into timing, CRC errors, framing anomalies, and Modbus exception replies that still confirm a live device on the bus.

---

## Key Features

- **Zero external Modbus libraries:** Direct FC `0x03` (Read Holding Registers) framing and standard `CRC-16/Modbus` (`0xA001`) verification.
- **Exception-aware node detection:** Devices replying with `0x83` exceptions (such as `0x02 Illegal Data Address`) are still flagged as **active**, avoiding false negatives when register `0x0000` is unmapped.
- **Spec-aware RS485 timing:** Handles half-duplex `DE/RE` direction switching with `flush()` + post-TX guard margin and dynamic `t3.5` silent-interval calculation (including fixed timing above `19200` bps).
- **Industrial stability:** Built-in ESP32 hardware task watchdog (`esp_task_wdt`) compatible with both **Arduino-ESP32 Core 2.x (IDF 4.x)** and **Core 3.x (IDF 5.x)**.
- **Field diagnostics:** Reports active nodes, round-trip time (RTT), CRC errors, frame errors, and timeouts in a compact serial table.

---

## Hardware Wiring

Use a **3.3V-compatible RS485 transceiver** (e.g., `SP3485`, `SN65HVD72`, or an isolated module such as `ISO3082` / `ADM2483`) whenever connecting directly to an ESP32.

| Signal | ESP32 Default Pin | RS485 Transceiver Pin | Notes |
| --- | --- | --- | --- |
| UART2 RX | `GPIO 16` | `RO` (Receiver Output) | Reassign on ESP32-S3 boards |
| UART2 TX | `GPIO 17` | `DI` (Driver Input) | Reassign on ESP32-S3 boards |
| Direction | `GPIO 4` | `DE` + `/RE` tied together | `HIGH` = TX, `LOW` = RX |
| Power | `3V3` / `GND` | `VCC` / `GND` | Common logic reference |

> **Voltage-level warning:** Common low-cost `MAX485` modules run on `5V` and drive `RO` at `5V`, which can damage an ESP32 RX pin (`3.3V` max). Prefer a native `3.3V` transceiver, or place a voltage divider / level shifter on `RO` before powering up.

---

## Field Notes: RS485 Noise & Reliability

Most intermittent Modbus failures in mechanical rooms and switchgear panels come from the physical layer rather than firmware:

- **Termination:** Place a `120 Ω` resistor across `A` and `B` at the **two physical ends** of the trunk only—never at intermediate drops.
- **Fail-safe biasing:** If frequent `CRC ERROR` or `FRAME ERROR` messages appear during idle periods, verify bus pull-up (`A` to `VCC`) and pull-down (`B` to `GND`) bias resistors are present at one location.
- **Cable & topology:** Use shielded twisted pair in a **daisy-chain** topology; avoid star wiring and long stubs. Keep RS485 runs separated from VFD motor leads and 3-phase power cabling.
- **Shield grounding:** Bond the cable shield to earth at **one end only** to reduce ground-loop currents while still maintaining a signal reference (`SG` / common) where supported by field devices.
- **Isolation:** In noisy plant rooms or across separate panels with different ground potentials, use a **galvanically isolated RS485 transceiver** to protect the microcontroller and upstream devices.

---

## Configuration

Edit the `#define` constants at the top of `esp32_modbus_rtu_scanner.ino` before flashing:

| Constant | Default | Purpose |
| --- | --- | --- |
| `RS485_RX_PIN` / `RS485_TX_PIN` | `16` / `17` | UART2 pins connected to transceiver |
| `RS485_DE_RE_PIN` | `4` | Half-duplex driver/receiver enable pin |
| `MODBUS_BAUD` | `9600` | Bus baud rate (e.g., `4800`, `9600`, `19200`, `38400`, `115200`) |
| `MODBUS_SERIAL_CFG` | `SERIAL_8N1` | Frame format (change to `SERIAL_8E1` / `SERIAL_8O1` if needed) |
| `SCAN_START_ID` / `SCAN_END_ID` | `1` / `247` | Modbus RTU slave address sweep range |
| `TEST_START_REG` / `TEST_REG_COUNT` | `0x0000` / `1` | Holding register address and quantity to probe |
| `RESPONSE_TIMEOUT_MS` | `150` | Max wait per address before timeout |
| `MAX_RETRIES` | `1` | Extra attempts on timeout, CRC, or framing errors |

> At `9600` bps with `150 ms` timeout and `1` retry, a quiet 247-node bus takes roughly ~75 s worst case (`~35–40 s` with `0` retries). Narrow `SCAN_START_ID` / `SCAN_END_ID` during rapid commissioning checks.

---

## Quick Start (Arduino IDE)

1. Open `esp32_modbus_rtu_scanner.ino` in **Arduino IDE** with the **ESP32 board package** installed.
2. Adjust the pinout, `MODBUS_BAUD`, and `MODBUS_SERIAL_CFG` to match your target RS485 bus.
3. Select your ESP32 / ESP32-S3 board and COM port, then click **Upload**.
4. Open **Serial Monitor** at **`115200` baud** to view the automatic boot scan.

### Serial Commands
- `r` — Trigger a fresh RS485 bus scan
- `c` — Print the active pinout, timing, and scan parameters

---

## Example Serial Output *(Illustrative)*

```text
================================================
  ESP32 Modbus RTU Bus Scanner (RS485 Utility)
================================================

--- Bus Configuration ---
Baud Rate    : 9600 bps
Pins (RX/TX) : GPIO 16 / GPIO 17
DE/RE Pin    : GPIO 4
Scan Range   : ID 1 .. 247
Probe Reg    : 0x0000 (qty 1, FC 0x03)
Timeout/Retry: 150 ms / 1 retry(s)
t3.5 Interval: 4007 us
-------------------------

Starting RS485 Modbus RTU scan (ID 1..247 @ 9600 bps)...
ID   | Status             | Detail                           | RTT
-----+--------------------+----------------------------------+------
  1  | ACTIVE (OK)        | Reg[0x0000] =   245 (0x00F5)     | 23 ms
  4  | ACTIVE (EXC 0x02)  | Illegal Data Address             | 18 ms
 12  | CRC ERROR          | Check noise / termination / baud | 27 ms
-----+--------------------+----------------------------------+------
Scan complete in ~74 s | Active: 2 | CRC err: 1 | Frame err: 0 | Timeouts: 244
Commands: [r] rescan bus | [c] print config
```

---

## Safety & License

- Always follow local lockout/tagout and electrical safety procedures before wiring into live control panels.
- Active polling sends read-only FC `0x03` frames; avoid probing unknown buses during critical safety interlocks or unscheduled production operations.
- Released under the **MIT License**.

---

## Author

**Hadi Zayer** — Industrial IoT & Modbus Developer (14+ years field experience in commercial HVAC chillers, plant rooms, and industrial electrical controls)
- GitHub: [github.com/zayerhadi](https://github.com/zayerhadi)
- LinkedIn: [linkedin.com/in/hadi-zayer](https://www.linkedin.com/in/hadi-zayer)
