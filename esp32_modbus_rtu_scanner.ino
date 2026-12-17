/*
 * ESP32 Modbus RTU Bus Scanner (Zero External Modbus Library)
 *
 * Scans an RS485 bus for active Modbus RTU slave devices using Function Code 0x03
 * (Read Holding Registers), with half-duplex DE/RE control, dynamic CRC-16,
 * t3.5 silent-interval framing, exception detection, and Hardware Watchdog support.
 *
 * Compatible with Arduino-ESP32 Core 2.x (ESP-IDF 4.x) and 3.x (ESP-IDF 5.x).
 *
 * Author: Hadi Zayer (GitHub: https://github.com/zayerhadi)
 * License: MIT
 */

#include <Arduino.h>
#include <esp_idf_version.h>
#include <esp_task_wdt.h>

// -------------------- Hardware & Bus Configuration --------------------
// Default UART2 pins for classic ESP32 DevKit.
// On ESP32-S3 boards, update RX/TX to any free GPIOs wired to your transceiver.
#define RS485_RX_PIN        16
#define RS485_TX_PIN        17
#define RS485_DE_RE_PIN     4       // Tie DE and /RE together on half-duplex transceivers

#define MODBUS_BAUD         9600
#define MODBUS_SERIAL_CFG   SERIAL_8N1  // Change to SERIAL_8E1 / SERIAL_8O1 if required

// -------------------- Scan Configuration --------------------
#define SCAN_START_ID       1
#define SCAN_END_ID         247     // Standard Modbus RTU unicast range: 1..247
#define TEST_START_REG      0x0000
#define TEST_REG_COUNT      1       // Keep between 1 and 125
#define RESPONSE_TIMEOUT_MS 150     // Typical field timeout for chillers/VFDs/meters
#define MAX_RETRIES         1       // Additional retry attempts on timeout/CRC/frame error
#define WDT_TIMEOUT_SEC     10      // Hardware task watchdog timeout

// -------------------- Internal Constants --------------------
static constexpr size_t RX_BUF_SIZE = 256;
static constexpr uint8_t FC_READ_HOLDING = 0x03;

HardwareSerial rs485(2);

enum class ModbusStatus : uint8_t {
  Ok,
  Exception,
  Timeout,
  CrcError,
  FrameError
};

struct ModbusResult {
  ModbusStatus status = ModbusStatus::FrameError;
  uint8_t exceptionCode = 0;
  uint32_t rttMs = 0;
};

static uint32_t charTimeUs = 1145;
static uint32_t silentIntervalUs = 4008;
static uint32_t postTxGuardUs = 286;
static uint32_t lastBusActivityUs = 0;

// -------------------- Helper Functions --------------------
static void initBusTiming(uint32_t baud) {
  // Assume 11 bits per Modbus RTU character (start + 8 data + parity/stop)
  charTimeUs = (baud > 0) ? (11000000UL / baud) : 1145UL;

  // Per Modbus RTU spec: fixed timing above 19200 bps
  if (baud > 19200UL) {
    silentIntervalUs = 1750UL;
    postTxGuardUs = 100UL;
  } else {
    silentIntervalUs = (charTimeUs * 7UL) / 2UL;  // 3.5 character times
    postTxGuardUs = charTimeUs / 4UL;             // Margin before dropping DE
  }
}

static void initWatchdog() {
#if ESP_IDF_VERSION_MAJOR >= 5
  esp_task_wdt_config_t wdtConfig = {};
  wdtConfig.timeout_ms = static_cast<uint32_t>(WDT_TIMEOUT_SEC) * 1000UL;
  wdtConfig.idle_core_mask = 0;
  wdtConfig.trigger_panic = true;

  // Reconfigure if Arduino-ESP32 core already initialized the task watchdog
  if (esp_task_wdt_reconfigure(&wdtConfig) != ESP_OK) {
    esp_task_wdt_init(&wdtConfig);
  }
#else
  esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
#endif
  esp_task_wdt_add(nullptr);
}

static uint16_t modbusCRC16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]);
    for (uint8_t bit = 0; bit < 8; ++bit) {
      if (crc & 0x0001) {
        crc = (crc >> 1) ^ 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

static void waitForSilentInterval() {
  while (static_cast<uint32_t>(micros() - lastBusActivityUs) < silentIntervalUs) {
    esp_task_wdt_reset();
    delayMicroseconds(100);
  }
}

static void flushRxBuffer() {
  while (rs485.available() > 0) {
    rs485.read();
  }
}

static void printConfig() {
  Serial.println();
  Serial.println(F("--- Bus Configuration ---"));
  Serial.printf("Baud Rate    : %lu bps\n", static_cast<unsigned long>(MODBUS_BAUD));
  Serial.printf("Pins (RX/TX) : GPIO %d / GPIO %d\n", RS485_RX_PIN, RS485_TX_PIN);
  Serial.printf("DE/RE Pin    : GPIO %d\n", RS485_DE_RE_PIN);
  Serial.printf("Scan Range   : ID %d .. %d\n", SCAN_START_ID, SCAN_END_ID);
  Serial.printf("Probe Reg    : 0x%04X (qty %d, FC 0x03)\n", TEST_START_REG, TEST_REG_COUNT);
  Serial.printf("Timeout/Retry: %d ms / %d retry(s)\n", RESPONSE_TIMEOUT_MS, MAX_RETRIES);
  Serial.printf("t3.5 Interval: %lu us\n", static_cast<unsigned long>(silentIntervalUs));
  Serial.println(F("-------------------------"));
}

// -------------------- Modbus RTU Transaction --------------------
static ModbusResult readHoldingRegisters(uint8_t slaveId,
                                         uint16_t startReg,
                                         uint16_t regCount,
                                         uint16_t* outRegs) {
  ModbusResult result;
  if (regCount == 0 || regCount > 125 || outRegs == nullptr) {
    return result;
  }

  // Build FC 0x03 request frame
  uint8_t req[8];
  req[0] = slaveId;
  req[1] = FC_READ_HOLDING;
  req[2] = static_cast<uint8_t>((startReg >> 8) & 0xFF);
  req[3] = static_cast<uint8_t>(startReg & 0xFF);
  req[4] = static_cast<uint8_t>((regCount >> 8) & 0xFF);
  req[5] = static_cast<uint8_t>(regCount & 0xFF);

  const uint16_t reqCrc = modbusCRC16(req, 6);
  req[6] = static_cast<uint8_t>(reqCrc & 0xFF);         // CRC Low
  req[7] = static_cast<uint8_t>((reqCrc >> 8) & 0xFF);  // CRC High

  const size_t expectedNormalLen = 5 + (static_cast<size_t>(regCount) * 2);

  waitForSilentInterval();
  flushRxBuffer();

  // Transmit on RS485 bus
  digitalWrite(RS485_DE_RE_PIN, HIGH);
  delayMicroseconds(100);
  rs485.write(req, sizeof(req));
  rs485.flush();
  delayMicroseconds(postTxGuardUs);
  digitalWrite(RS485_DE_RE_PIN, LOW);

  // Receive response until inter-frame silence or timeout
  uint8_t rxBuf[RX_BUF_SIZE];
  size_t rxLen = 0;
  bool gotAnyByte = false;
  uint32_t lastByteUs = 0;
  const uint32_t startMs = millis();

  while ((millis() - startMs) < RESPONSE_TIMEOUT_MS) {
    esp_task_wdt_reset();

    while (rs485.available() > 0) {
      const int byteVal = rs485.read();
      if (byteVal < 0) {
        break;
      }
      if (rxLen < RX_BUF_SIZE) {
        rxBuf[rxLen++] = static_cast<uint8_t>(byteVal);
      }
      gotAnyByte = true;
      lastByteUs = micros();
    }

    if (gotAnyByte && static_cast<uint32_t>(micros() - lastByteUs) >= silentIntervalUs) {
      break;
    }
    delay(1);
  }

  lastBusActivityUs = gotAnyByte ? lastByteUs : micros();
  result.rttMs = millis() - startMs;

  if (!gotAnyByte) {
    result.status = ModbusStatus::Timeout;
    return result;
  }

  if (rxLen < 5) {
    result.status = ModbusStatus::FrameError;
    return result;
  }

  const uint16_t calcCrc = modbusCRC16(rxBuf, rxLen - 2);
  const uint16_t recvCrc = static_cast<uint16_t>(rxBuf[rxLen - 2]) |
                           (static_cast<uint16_t>(rxBuf[rxLen - 1]) << 8);
  if (calcCrc != recvCrc) {
    result.status = ModbusStatus::CrcError;
    return result;
  }

  if (rxBuf[0] != slaveId) {
    result.status = ModbusStatus::FrameError;
    return result;
  }

  // Exception response still confirms a live slave responded on the bus
  if (rxBuf[1] == (FC_READ_HOLDING | 0x80) && rxLen == 5) {
    result.status = ModbusStatus::Exception;
    result.exceptionCode = rxBuf[2];
    return result;
  }

  if (rxBuf[1] == FC_READ_HOLDING &&
      rxLen == expectedNormalLen &&
      rxBuf[2] == static_cast<uint8_t>(regCount * 2)) {
    for (uint16_t i = 0; i < regCount; ++i) {
      outRegs[i] = (static_cast<uint16_t>(rxBuf[3 + (2 * i)]) << 8) |
                   static_cast<uint16_t>(rxBuf[4 + (2 * i)]);
    }
    result.status = ModbusStatus::Ok;
    return result;
  }

  result.status = ModbusStatus::FrameError;
  return result;
}

static const char* exceptionDescription(uint8_t code) {
  switch (code) {
    case 0x01: return "Illegal Function";
    case 0x02: return "Illegal Data Address";
    case 0x03: return "Illegal Data Value";
    case 0x04: return "Slave Device Failure";
    case 0x06: return "Slave Device Busy";
    default:   return "Other Exception";
  }
}

// -------------------- Bus Scanner --------------------
static void scanBus() {
  uint16_t foundCount = 0;
  uint16_t timeoutCount = 0;
  uint16_t crcErrorCount = 0;
  uint16_t frameErrorCount = 0;
  uint16_t regs[TEST_REG_COUNT] = {0};

  const uint32_t scanStartMs = millis();

  Serial.println();
  Serial.printf("Starting RS485 Modbus RTU scan (ID %d..%d @ %lu bps)...\n",
                SCAN_START_ID, SCAN_END_ID, static_cast<unsigned long>(MODBUS_BAUD));
  Serial.println(F("ID   | Status             | Detail                           | RTT"));
  Serial.println(F("-----+--------------------+----------------------------------+------"));

  for (uint16_t id = SCAN_START_ID; id <= SCAN_END_ID; ++id) {
    esp_task_wdt_reset();

    ModbusResult res;
    for (uint8_t attempt = 0; attempt <= MAX_RETRIES; ++attempt) {
      res = readHoldingRegisters(static_cast<uint8_t>(id),
                                 TEST_START_REG,
                                 TEST_REG_COUNT,
                                 regs);

      if (res.status == ModbusStatus::Ok || res.status == ModbusStatus::Exception) {
        break;
      }
    }

    if (res.status == ModbusStatus::Ok) {
      ++foundCount;
      Serial.printf("%3u  | ACTIVE (OK)        | Reg[0x%04X] = %5u (0x%04X)      | %lu ms\n",
                    id, TEST_START_REG, regs[0], regs[0],
                    static_cast<unsigned long>(res.rttMs));
    } else if (res.status == ModbusStatus::Exception) {
      // An exception reply means the device exists, even if the probe register is unmapped
      ++foundCount;
      Serial.printf("%3u  | ACTIVE (EXC 0x%02X)  | %-32s | %lu ms\n",
                    id, res.exceptionCode, exceptionDescription(res.exceptionCode),
                    static_cast<unsigned long>(res.rttMs));
    } else if (res.status == ModbusStatus::CrcError) {
      ++crcErrorCount;
      Serial.printf("%3u  | CRC ERROR          | Check noise / termination / baud | %lu ms\n",
                    id, static_cast<unsigned long>(res.rttMs));
    } else if (res.status == ModbusStatus::FrameError) {
      ++frameErrorCount;
      Serial.printf("%3u  | FRAME ERROR        | Partial or unexpected response   | %lu ms\n",
                    id, static_cast<unsigned long>(res.rttMs));
    } else {
      ++timeoutCount;
    }
  }

  const uint32_t elapsedSec = (millis() - scanStartMs) / 1000UL;
  Serial.println(F("-----+--------------------+----------------------------------+------"));
  Serial.printf("Scan complete in ~%lu s | Active: %u | CRC err: %u | Frame err: %u | Timeouts: %u\n",
                static_cast<unsigned long>(elapsedSec),
                foundCount, crcErrorCount, frameErrorCount, timeoutCount);
  Serial.println(F("Commands: [r] rescan bus | [c] print config"));
}

// -------------------- Arduino Lifecycle --------------------
void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(RS485_DE_RE_PIN, OUTPUT);
  digitalWrite(RS485_DE_RE_PIN, LOW);  // Default to receive mode

  initBusTiming(MODBUS_BAUD);
  rs485.begin(MODBUS_BAUD, MODBUS_SERIAL_CFG, RS485_RX_PIN, RS485_TX_PIN);
  lastBusActivityUs = micros();

  initWatchdog();

  Serial.println();
  Serial.println(F("================================================"));
  Serial.println(F("  ESP32 Modbus RTU Bus Scanner (RS485 Utility)  "));
  Serial.println(F("================================================"));
  printConfig();

  scanBus();
}

void loop() {
  esp_task_wdt_reset();

  if (Serial.available() > 0) {
    const char cmd = static_cast<char>(Serial.read());
    if (cmd == 'r' || cmd == 'R') {
      scanBus();
    } else if (cmd == 'c' || cmd == 'C') {
      printConfig();
    }
  }

  delay(20);
}
