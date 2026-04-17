#include <SPI.h>
#include <mcp_can.h>

// --- Hardware ---
const int SPI_CS_PIN = 9;
MCP_CAN CAN(SPI_CS_PIN);

// --- Timing ---
const unsigned long STATE_DURATION        = 5000; // ms per state
const unsigned long BROADCAST_INTERVAL_MS = 100;  // ms between CAN broadcasts

// --- BMS Configuration ---
/**
 * @brief CAN addressing and bitrate for the Orion BMS 2.
 *
 * The Orion BMS 2 is broadcast-only; there is no query/response cycle.
 * id0/id2/id3 correspond to the three enabled message IDs (0x6B1 disabled).
 */
struct OrionConfig {
  unsigned long id0;     ///< First broadcast message ID  (default 0x6B0)
  unsigned long id2;     ///< Second broadcast message ID (default 0x6B2)
  unsigned long id3;     ///< Third broadcast message ID  (default 0x6B3)
  uint32_t      bitrate; ///< CAN bitrate constant, e.g. CAN_500KBPS
};

const OrionConfig BMS_CONFIG = { 0x6B0, 0x6B2, 0x6B3, CAN_500KBPS };

// --- State Machine ---
enum BmsState { IDLE, CHARGING, DISCHARGING, FAULT };

// --- BMS Simulator ---
/**
 * @brief Simulates an Orion BMS 2 on a CAN bus.
 *
 * Cycles through IDLE → CHARGING → DISCHARGING → FAULT every STATE_DURATION ms
 * and broadcasts three CAN messages at BROADCAST_INTERVAL_MS.
 */
struct OrionBms2 {
  OrionConfig   cfg;
  BmsState      state;
  unsigned long lastStateChange;
  unsigned long lastBroadcast;
  byte          rollingCounter; ///< 0–15, wraps each broadcast cycle

  // --- Telemetry ---
  int16_t  packCurrent;     ///< A × 10  (signed; negative = charging)
  uint16_t packVoltage;     ///< V × 10
  uint16_t packOpenVoltage; ///< V × 10
  uint8_t  packSoc;         ///< 0–100 %
  uint8_t  packCcl;         ///< Charge current limit, A
  int8_t   highTemp;        ///< °C
  int8_t   lowTemp;         ///< °C
  uint16_t dtcFlags;        ///< Fault bitmask (DTC Flags #1)
  uint8_t  relayState;      ///< Bit flags: bit0 = discharge relay, bit1 = charge relay

  void init(const OrionConfig& config) {
    cfg             = config;
    state           = IDLE;
    lastStateChange = millis();
    lastBroadcast   = millis();
    rollingCounter  = 0;
    applyState();
  }

  void applyState() {
    switch (state) {
      case IDLE:
        packCurrent     = 0;
        packVoltage     = 3720;  // 372.0 V
        packOpenVoltage = 3730;
        packSoc         = 80;
        packCcl         = 100;
        highTemp        = 28;
        lowTemp         = 24;
        dtcFlags        = 0x0000;
        relayState      = 0b00000000; // both relays open
        break;

      case CHARGING:
        packCurrent     = -200;  // -20.0 A (charging)
        packVoltage     = 3900;
        packOpenVoltage = 3880;
        packSoc         = 85;
        packCcl         = 200;
        highTemp        = 32;
        lowTemp         = 28;
        dtcFlags        = 0x0000;
        relayState      = 0b00000010; // charge relay closed
        break;

      case DISCHARGING:
        packCurrent     = 800;   // +80.0 A (discharging)
        packVoltage     = 3600;
        packOpenVoltage = 3650;
        packSoc         = 72;
        packCcl         = 0;
        highTemp        = 38;
        lowTemp         = 33;
        dtcFlags        = 0x0000;
        relayState      = 0b00000001; // discharge relay closed
        break;

      case FAULT:
        packCurrent     = 0;
        packVoltage     = 3400;
        packOpenVoltage = 3420;
        packSoc         = 65;
        packCcl         = 0;
        highTemp        = 55;
        lowTemp         = 40;
        dtcFlags        = 0x0001; // DTC bit 0 set
        relayState      = 0b00000000; // both relays open on fault
        break;
    }
  }

  void updateState() {
    if (millis() - lastStateChange < STATE_DURATION) return;
    lastStateChange = millis();
    state = static_cast<BmsState>((state + 1) % 4);
    applyState();
    const char* labels[] = { "IDLE", "CHARGING", "DISCHARGING", "FAULT" };
    Serial.println(labels[state]);
  }

  /**
   * @brief Send all three enabled broadcast messages.
   *
   * Call this on every BROADCAST_INTERVAL_MS tick. The rolling counter
   * advances after all three messages are sent.
   */
  void broadcast() {
    sendMsg0();
    sendMsg2();
    sendMsg3();
    rollingCounter = (rollingCounter + 1) & 0x0F; // wraps at 16
  }

private:
  /**
   * @brief 0x6B0 — Pack Current, Instantaneous Voltage, Open Voltage, SOC, Relay State.
   *
   * Byte layout (big-endian):
   *   [0-1] Pack Current      int16, A × 10
   *   [2-3] Pack Inst. Voltage uint16, V × 10
   *   [4-5] Pack Open Voltage  uint16, V × 10
   *   [6]   Pack SOC           uint8, %
   *   [7]   Relay State        uint8, bit flags
   */
  void sendMsg0() {
    byte buf[8];
    buf[0] = static_cast<uint16_t>(packCurrent) >> 8;
    buf[1] = static_cast<uint16_t>(packCurrent) & 0xFF;
    buf[2] = (packVoltage >> 8) & 0xFF;
    buf[3] =  packVoltage & 0xFF;
    buf[4] = (packOpenVoltage >> 8) & 0xFF;
    buf[5] =  packOpenVoltage & 0xFF;
    buf[6] =  packSoc;
    buf[7] =  relayState;
    CAN.sendMsgBuf(cfg.id0, 0, 8, buf);
  }

  /**
   * @brief 0x6B2 — High/Low Cell Voltage, High Temp ID, Rolling Counter, Checksum.
   *
   * Byte layout (big-endian):
   *   [0-1] High Cell Voltage  uint16, mV
   *   [2]   Low Cell Voltage   uint8,  mV / 16 (scale tbd — placeholder)
   *   [3]   High Temp ID       uint8,  sensor index
   *   [4]   High Temp          int8,   °C
   *   [5]   Low Temp           int8,   °C
   *   [6]   Rolling Counter    uint8,  0–15
   *   [7]   Checksum           uint8,  sum(buf[0..6]) % 256
   */
  void sendMsg2() {
    // Derive cell voltages from pack voltage (rough approximation for 96s pack)
    uint16_t highCellMv = static_cast<uint32_t>(packVoltage) * 100 / 96 + 20;
    uint8_t  lowCellMv  = static_cast<uint32_t>(packVoltage) * 100 / 96 / 16 - 1;

    byte buf[8];
    buf[0] = (highCellMv >> 8) & 0xFF;
    buf[1] =  highCellMv & 0xFF;
    buf[2] =  lowCellMv;
    buf[3] =  0; // high-temp thermistor ID
    buf[4] =  static_cast<byte>(highTemp);
    buf[5] =  static_cast<byte>(lowTemp);
    buf[6] =  rollingCounter;
    buf[7] =  checksum(buf, 7);
    CAN.sendMsgBuf(cfg.id2, 0, 8, buf);
  }

  /**
   * @brief 0x6B3 — Pack CCL, Pack SOC, DTC Flags, Rolling Counter, Checksum.
   *
   * Byte layout (big-endian):
   *   [0-1] Pack CCL (uint16, A × 10)
   *   [2]   Pack SOC (uint8, %)
   *   [3]   Reserved / 0x00
   *   [4-5] DTC Flags #1 (uint16)
   *   [6]   Rolling Counter (uint8, 0–15)
   *   [7]   Checksum (sum(buf[0..6]) % 256)
   */
  void sendMsg3() {
    uint16_t cclScaled = static_cast<uint16_t>(packCcl) * 10;

    byte buf[8];
    buf[0] = (cclScaled >> 8) & 0xFF;
    buf[1] =  cclScaled & 0xFF;
    buf[2] =  packSoc;
    buf[3] =  0x00;
    buf[4] = (dtcFlags >> 8) & 0xFF;
    buf[5] =  dtcFlags & 0xFF;
    buf[6] =  rollingCounter;
    buf[7] =  checksum(buf, 7);
    CAN.sendMsgBuf(cfg.id3, 0, 8, buf);
  }

  /** @brief Returns the sum of the first @p len bytes modulo 256. */
  static byte checksum(const byte* buf, byte len) {
    uint16_t sum = 0;
    for (byte i = 0; i < len; ++i) sum += buf[i];
    return static_cast<byte>(sum & 0xFF);
  }
};

// --- Global instance ---
OrionBms2 bms;

void setup() {
  Serial.begin(115200);

  if (CAN.begin(MCP_ANY, bms.cfg.bitrate, MCP_16MHZ) == CAN_OK) {
    Serial.println("CAN Init OK!");
  } else {
    Serial.println("CAN Init Failed! Check connections and CS pin.");
    while (1);
  }
  CAN.setMode(MCP_NORMAL);

  bms.init(BMS_CONFIG);
  Serial.println("Orion BMS 2 simulator started.");
}

void loop() {
  bms.updateState();

  if (millis() - bms.lastBroadcast >= BROADCAST_INTERVAL_MS) {
    bms.lastBroadcast = millis();
    bms.broadcast();
  }
}
