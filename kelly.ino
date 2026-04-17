#include <SPI.h>
#include <mcp_can.h>

// --- Hardware ---
const int SPI_CS_PIN = 9;
MCP_CAN CAN(SPI_CS_PIN);

// --- Controller Configuration ---
struct KellyConfig {
  const char*   name;
  unsigned long queryId;    // CAN ID the host sends to this controller
  unsigned long responseId; // CAN ID this controller replies with
};

// Edit these two lines to change CAN addressing
const KellyConfig LEFT_CONFIG  = { "LEFT",  0x01, 0x64 };
const KellyConfig RIGHT_CONFIG = { "RIGHT", 0x01, 0xC8 };

// --- Simulation ---
enum SimState { IDLE, ACCELERATING, BRAKING, ERROR_STATE };

const unsigned long STATE_DURATION      = 5000; // ms per state
const byte CAL_TPS_DEAD_ZONE_LOW        = 10;
const byte CAL_BRAKE_DEAD_ZONE_LOW      = 10;
const byte CAL_TPS_DEAD_ZONE_HIGH       = 245;
const byte CAL_BRAKE_DEAD_ZONE_HIGH     = 245;

// --- Controller ---
struct KellyController {
  KellyConfig  cfg;
  SimState     state;
  unsigned long lastStateChange;

  byte     tpsAd;
  byte     brakeAd;
  uint16_t rpm;
  byte     pwm;
  uint16_t errorCode;

  void init(const KellyConfig& config, unsigned long startOffset) {
    cfg = config;
    state = IDLE;
    // Subtract offset using unsigned wraparound so the first state transition
    // fires startOffset ms after setup(), not at STATE_DURATION ms.
    lastStateChange = millis() - startOffset;
    applyState();
  }

  void applyState() {
    switch (state) {
      case IDLE:
        tpsAd = 0; brakeAd = 0; rpm = 0; pwm = 0; errorCode = 0;
        break;
      case ACCELERATING:
        tpsAd = 200; brakeAd = 0; rpm = 3500; pwm = 85; errorCode = 0;
        break;
      case BRAKING:
        tpsAd = 0; brakeAd = 180; rpm = 1200; pwm = 15; errorCode = 0;
        break;
      case ERROR_STATE:
        tpsAd = 0; brakeAd = 0; rpm = 0; pwm = 0; errorCode = 0x4008;
        break;
    }
  }

  void updateState() {
    if (millis() - lastStateChange < STATE_DURATION) return;
    lastStateChange = millis();
    state = static_cast<SimState>((state + 1) % 4);
    applyState();
    const char* labels[] = { "IDLE", "ACCELERATING", "BRAKING", "ERROR" };
    Serial.print(cfg.name);
    Serial.print(": ");
    Serial.println(labels[state]);
  }

  void handleQuery(byte* rxBuf, byte len) {
    if (len == 0) return;

    byte command = rxBuf[0];
    byte txBuf[8] = {0};
    byte txLen = 0;

    switch (command) {

      case 0xF2: // CCP_FLASH_READ
        if (len >= 2) {
          switch (rxBuf[1]) {
            case 64: // INFO_MODULE_NAME — 8 ASCII bytes
              txLen = 8;
              txBuf[0]='K'; txBuf[1]='H'; txBuf[2]='B'; txBuf[3]='1';
              txBuf[4]='2'; txBuf[5]='6'; txBuf[6]='0'; txBuf[7]='1';
              break;
            case 83: // INFO_SOFTWARE_VER — BCD, "0101" = v1.1
              txLen = 2;
              txBuf[0] = 0x01; txBuf[1] = 0x01;
              break;
            case 4: // CAL_TPS_DEAD_ZONE_LOW
              txLen = 1;
              txBuf[0] = CAL_TPS_DEAD_ZONE_LOW;
              break;
            case 5: // CAL_BRAKE_DEAD_ZONE_LOW
              txLen = 1;
              txBuf[0] = CAL_BRAKE_DEAD_ZONE_LOW;
              break;
            case 38: // CAL_TPS_DEAD_ZONE_HIGH
              txLen = 1;
              txBuf[0] = CAL_TPS_DEAD_ZONE_HIGH;
              break;
            case 39: // CAL_BRAKE_DEAD_ZONE_HIGH
              txLen = 1;
              txBuf[0] = CAL_BRAKE_DEAD_ZONE_HIGH;
              break;
          }
        }
        break;

      case 0x1B: // CCP_A2D_BATCH_READ1
        txLen = 5;
        txBuf[0] = brakeAd; // Brake A/D
        txBuf[1] = tpsAd;   // TPS A/D
        txBuf[2] = 120;     // Control power A/D (dummy)
        txBuf[3] = 127;     // Vs A/D (~5V rail)
        txBuf[4] = 150;     // B+ A/D (dummy)
        break;

      case 0x1A: // CCP_A2D_BATCH_READ2 — three-phase currents and voltages
        txLen = 6;
        txBuf[0] = 128; // Ia A/D
        txBuf[1] = 128; // Ib A/D
        txBuf[2] = 128; // Ic A/D
        txBuf[3] = 110; // Va A/D
        txBuf[4] = 110; // Vb A/D
        txBuf[5] = 110; // Vc A/D
        break;

      case 0x33: // CCP_MONITOR1
        txLen = 6;
        txBuf[0] = pwm;
        txBuf[1] = (state == ERROR_STATE) ? 0 : 1; // motor enable
        txBuf[2] = 45; // motor temperature (C)
        txBuf[3] = 35; // controller temperature (C)
        txBuf[4] = 38; // high-side FETMOS heat sink (C)
        txBuf[5] = 37; // low-side FETMOS heat sink (C)
        break;

      case 0x37: // CCP_MONITOR2
        txLen = 5;
        txBuf[0] = (rpm >> 8) & 0xFF;      // MSB RPM
        txBuf[1] = rpm & 0xFF;              // LSB RPM
        txBuf[2] = 50;                       // current % of rated
        txBuf[3] = (errorCode >> 8) & 0xFF; // MSB error code
        txBuf[4] = errorCode & 0xFF;         // LSB error code
        break;

      case 0x42: // COM_SW_ACC — throttle switch status
        if (len >= 2 && rxBuf[1] == 0) { // COM_READING = 0
          txLen = 1;
          txBuf[0] = (state == ACCELERATING) ? 1 : 0;
        }
        break;

      case 0x43: // COM_SW_BRK — brake switch status
        if (len >= 2 && rxBuf[1] == 0) {
          txLen = 1;
          txBuf[0] = (state == BRAKING) ? 1 : 0;
        }
        break;

      case 0x44: // COM_SW_REV — reverse switch status
        if (len >= 2 && rxBuf[1] == 0) {
          txLen = 1;
          txBuf[0] = 0; // reverse not simulated
        }
        break;

      default: // CCP_INVALID_COMMAND
        txLen = 1;
        txBuf[0] = 0xE3;
        break;
    }

    if (txLen > 0) {
      CAN.sendMsgBuf(cfg.responseId, 0, txLen, txBuf);
    }
  }
};

KellyController leftMotor;
KellyController rightMotor;

void setup() {
  Serial.begin(115200);

  if (CAN.begin(MCP_ANY, CAN_1000KBPS, MCP_16MHZ) == CAN_OK) {
    Serial.println("CAN Init OK!");
  } else {
    Serial.println("CAN Init Failed! Check connections and CS pin.");
    while (1);
  }
  CAN.setMode(MCP_NORMAL);

  // Right motor starts mid-cycle so the two controllers are out of phase
  leftMotor.init(LEFT_CONFIG, 0);
  rightMotor.init(RIGHT_CONFIG, STATE_DURATION / 2);
}

void loop() {
  leftMotor.updateState();
  rightMotor.updateState();

  unsigned long rxId;
  byte len = 0;
  byte rxBuf[8];

  if (CAN.checkReceive() != CAN_MSGAVAIL) return;
  CAN.readMsgBuf(&rxId, &len, rxBuf);

  if (rxId == leftMotor.cfg.queryId)
    leftMotor.handleQuery(rxBuf, len);
  if (rxId == rightMotor.cfg.queryId)
    rightMotor.handleQuery(rxBuf, len);
}
