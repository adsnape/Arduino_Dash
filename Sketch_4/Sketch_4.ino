#include <SPI.h>
#include <mcp_can.h>
#include <math.h>

// ============================================================================
// USER CONFIGURATION & CALIBRATION
// ============================================================================
const int SPI_CS_PIN    = 10;         // MCP2515 Chip Select pin
const byte CAN_CRYSTAL  = MCP_16MHZ;  // Change to MCP_8MHZ if crystal says 8.000

const int RPM_PIN       = 2;          // Hardware Interrupt 0 (4N35 Optocoupler output)
const int SPEED_PIN     = 3;          // Hardware Interrupt 1 (Hall/Proximity speed sensor)
const int TEMP_PIN      = A0;         // Analogue Input (NTC Thermistor voltage divider)
const int HEADLIGHT_PIN = 6;          // Physical headlight input (via 10k / 4.7k divider from Terminal 58)
const int OIL_SENSOR_PIN = 4;   // G266 oil level/temp PWM -> cluster
const int OIL_PRESS_PIN  = 5;   // F1 oil pressure switch -> cluster
const bool OIL_INVERT_OUTPUT = false;  // true only with an inverting 12V level shifter

// CAN speed scale: raw value in 0x5A0 = km/h * SPEED_SCALE.
// 154 was measured on your cluster with the old 123 sketch (SPD 50 mph showed 40).
// Your older sketch used 135. Verify with SPD 20 / 50 / 80 / 100 and adjust:
//   new scale = old scale * (mph sent / mph shown on dial)
const uint32_t SPEED_SCALE = 154UL;

// Speed Calibration Constant (calculates km/h from pulse period in microseconds):
// Select ONE sensor profile by uncommenting it:
//   SENSOR_95VW9E731AA : 3-wire Hall-effect VSS (VW/Ford 95VW-9E731-AA).
//   (leave commented)  : use the fixed SPEED_CONST value below.
#define SENSOR_95VW9E731AA

#ifdef SENSOR_95VW9E731AA
  const float SENSOR_PULSES_PER_WHEEL_REV = 1.0;   // verify by roll test
  const float WHEEL_CIRCUMFERENCE_M       = 2.05;  // rolling circumference in metres
  // km/h = (circumference_m * 3.6e6) / (pulses_per_rev * period_us)
  const unsigned long SPEED_CONST =
      (unsigned long)((WHEEL_CIRCUMFERENCE_M * 3600000.0f) / SENSOR_PULSES_PER_WHEEL_REV);
#else
  const unsigned long SPEED_CONST = 724000UL;
#endif

// Calibration tip: roll exactly 100 m, count the pulses N shown by the CAL readout, then
// pulses_per_wheel_rev = N * WHEEL_CIRCUMFERENCE_M / 100.

const unsigned long SPEED_DEBOUNCE_US =
    (SPEED_CONST / 260UL / 2UL) > 1500UL ? 1500UL : (SPEED_CONST / 260UL / 2UL);
const byte SPEED_AVG_SAMPLES = 4;

// Coolant Thermistor Parameters (2.2k ohm pull-up resistor to 5V)
const float PULLUP_RESISTOR = 2200.0;
const float NTC_R25         = 2500.0;
const float NTC_BETA        = 3950.0;

// ============================================================================
// GLOBAL VARIABLES
// ============================================================================
MCP_CAN CAN(SPI_CS_PIN);

volatile unsigned long lastRpmMicros   = 0;
volatile unsigned long rpmPeriod       = 0;
volatile unsigned long lastSpeedMicros = 0;
volatile unsigned long speedPeriod     = 0;
volatile unsigned long speedPulseCount = 0;
unsigned long lastPrintedPulses        = 0;
unsigned long prevSerial               = 0;
float smoothedSpeedKmh                 = 0.0;

unsigned long zapPeriodMs = 0;     // 0 = off
const unsigned long ZAP_MS = 40;   // length of each zero (two 20 ms frames) WAS 40
unsigned long zapUntil = 0;
unsigned long lastZap = 0;

const unsigned long OIL_PULSE_DURATIONS[4] = { 50, 10, 10, 15 };
const uint8_t OIL_PULSE_STATES[4] = { HIGH, LOW, HIGH, LOW };
uint8_t oilStep = 0;
unsigned long lastOilStepTime = 0;

unsigned long prevTx10ms  = 0;
unsigned long prevTx20ms  = 0;
unsigned long prevTx100ms = 0;

uint16_t currentRpm      = 0;
uint16_t currentSpeedKmh = 0;
byte clusterTempByte     = 0xB8;  // Default ~90 C

// ---- Overrides set from Serial ----
bool overrideRpm   = false;
bool overrideSpeed = false;
bool overrideTemp  = false;
uint16_t setRpm      = 0;
uint16_t setSpeedKmh = 0;
byte setTempByte     = 0xB8;

// ---- Illumination & Ignition State ----
bool ignitionOn     = true;
bool dialsOn        = false;
uint8_t brightness  = 0x64;
bool overrideLights = false;
bool highBeamOn     = false;
bool calPrintOn     = true;

// ---- Probe values (change from Serial to find the right bits) ----
byte ignVal    = 0x01;   // value sent in 0x271 / 0x575 byte 0 when ignition is on
byte dialsBits = 0x00;   // 0x531 byte 0 bits when dials are on (0 = backlight not taken from here)
byte beamBits  = 0x0F;   // 0x531 byte 0 bits when high beam is on
int  probeFrame = -1;    // -1 = off, 0 = 0x470, 1 = 0x531
byte probeByte  = 0;
byte probeMask  = 0;

// ---- Indicators ----
const bool IND_FLASH = true;   // true = blink, false = solid
byte indFrame     = 2;         // where indicator bits go: 0 = 0x470, 1 = 0x531, 2 = both (as before)
byte indByteIdx   = 0;         // byte index used in the chosen frame(s)
byte indLeftMask  = 0x01;
byte indRightMask = 0x02;
byte indMode      = 0x00;      // logical: bit0 = left, bit1 = right (3 = hazards)

byte comfortBase[8] = {0x00, 0x00, 0x64, 0x00, 0x00, 0x00, 0x00, 0x00};  // 0x470 template

// ---- ABS / speed frame experiments ----
byte absMode   = 1;   // 0 = none, 1 = 0x1A0, 2 = zero 0x320, 3 = both
byte a1a0Mode  = 0;   // 0 = speed in 0x5A0 and 0x1A0, 1 = 0x5A0 only, 2 = 0x1A0 only, 3 = neither
byte s5A0b0    = 0x00;   // 0x5A0 byte 0 (the other sketch used 0xFF)
byte s5A0b7    = 0x00;   // 0x5A0 byte 7 (the other sketch used 0xAD)
uint8_t absCounter = 0;
bool dbgOn = false;      // loop-time / sent-value debug prints (DBG)

// ---- Serial command buffer ----
const byte CMD_BUF_LEN = 48;
char cmdBuf[CMD_BUF_LEN];
byte cmdLen = 0;

// ============================================================================
// INTERRUPT SERVICE ROUTINES (ISRs)
// ============================================================================
void onRpmPulse() {
  unsigned long now = micros();
  unsigned long diff = now - lastRpmMicros;
  if (diff > 3000) {
    rpmPeriod = diff;
    lastRpmMicros = now;
  }
}

void onSpeedPulse() {
  unsigned long now = micros();
  unsigned long diff = now - lastSpeedMicros;
  if (diff > SPEED_DEBOUNCE_US) {
    speedPeriod = diff;
    lastSpeedMicros = now;
    speedPulseCount++;
  }
}

// ============================================================================
// HELPER FUNCTIONS
// ============================================================================
byte tempCtoByte(int tC) {
  return (byte)constrain((int)((tC + 48.0) / 0.75), 0, 255);
}

byte readCoolantCanByte() {
  int adc = analogRead(TEMP_PIN);
  if (adc <= 10 || adc >= 1015) return 0xB8;  // fallback ~90 C if disconnected

  float rNtc = PULLUP_RESISTOR * ((1023.0 / (float)adc) - 1.0);
  float steinhart = log(rNtc / NTC_R25) / NTC_BETA;
  steinhart += 1.0 / (25.0 + 273.15);
  float tempC = (1.0 / steinhart) - 273.15;

  tempC = constrain(tempC, 40.0, 135.0);
  return (byte)((tempC + 48.0) / 0.75);
}

// ----------------------------------------------------------------------------
// Ignition wake-up, dial/needle illumination, high beam & indicators
// ----------------------------------------------------------------------------
void sendLightingFrames() {
  // Blinking indicator state
  byte activeInd = 0x00;
  if (indMode) {
    bool blinkOn = !IND_FLASH || ((millis() / 400) % 2 == 0);
    if (blinkOn) {
      if (indMode & 0x01) activeInd |= indLeftMask;
      if (indMode & 0x02) activeInd |= indRightMask;
    }
  }

  // 1. Ignition wake-up (ID 0x271)
  byte ign271[4] = {(byte)(ignitionOn ? ignVal : 0x00), 0x00, 0x00, 0x00};
  CAN.sendMsgBuf(0x271, 0, 4, ign271);
  delayMicroseconds(250);

  // 2. Legacy PQ35 ignition frame (ID 0x575)
  byte ign575[4] = {(byte)(ignitionOn ? ignVal : 0x00), 0x00, 0x00, 0x00};
  CAN.sendMsgBuf(0x575, 0, 4, ign575);
  delayMicroseconds(250);

  // 3. Comfort / Backlight / Indicators (ID 0x470) - byte 2 = backlight level
  byte comfortMsg[8];
  memcpy(comfortMsg, comfortBase, 8);
  comfortMsg[2] = dialsOn ? brightness : 0x00;
  if (indFrame == 0 || indFrame == 2) comfortMsg[indByteIdx] |= activeInd;
  if (probeFrame == 0) comfortMsg[probeByte] |= probeMask;
  CAN.sendMsgBuf(0x470, 0, 8, comfortMsg);
  delayMicroseconds(250);

  // 4. Clock & dial illumination dimming (ID 0x635)
  byte dim635[3] = {
    (byte)(dialsOn ? brightness : 0x00),
    (byte)(dialsOn ? brightness : 0x00),
    (byte)(dialsOn ? 0x01 : 0x00)
  };
  CAN.sendMsgBuf(0x635, 0, 3, dim635);
  delayMicroseconds(250);

  // 5. Exterior lights, high beam & turn signals (ID 0x531)
  byte beamByte = 0x00;
  if (dialsOn) beamByte |= dialsBits;
  if (highBeamOn) beamByte |= beamBits;
  byte lightsMsg[8] = {beamByte, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  if (indFrame == 1 || indFrame == 2) lightsMsg[indByteIdx] |= activeInd;
  if (probeFrame == 1) lightsMsg[probeByte] |= probeMask;
  CAN.sendMsgBuf(0x531, 0, 8, lightsMsg);
  delayMicroseconds(250);
}

// ----------------------------------------------------------------------------
// Serial command processor
// ----------------------------------------------------------------------------
void printHelp() {
  Serial.println(F("\n=== VW PQ35 Cluster Controller ==="));
  Serial.println(F("SPD n / SPD AUTO   speed in mph | SPDK n = km/h"));
  Serial.println(F("RPM n / RPM AUTO   rev counter"));
  Serial.println(F("TEMP n / TEMP AUTO coolant C"));
  Serial.println(F("IGN                toggle ignition | IGNV hex = ignition byte"));
  Serial.println(F("LIGHTS / LIGHTS AUTO / DIM 0-100 / + / -"));
  Serial.println(F("BEAM               toggle high beam | DB hex / BB hex = 0x531 byte0 bits"));
  Serial.println(F("LEFT / RIGHT / HAZ indicators"));
  Serial.println(F("INDMAP f b L R     f=0:0x470 1:0x531 2:both, byte, left hex, right hex"));
  Serial.println(F("PROBE f b hex      OR hex into frame f (0=0x470,1=0x531) byte b | PROBE OFF"));
  Serial.println(F("ABS n              0 none, 1 0x1A0, 2 zero 0x320, 3 both"));
  Serial.println(F("A1A0 n             0 both, 1 5A0 only, 2 1A0 only, 3 neither"));
  Serial.println(F("S5A0 b0 b7         0x5A0 bytes 0 and 7 (hex)"));
  Serial.println(F("RAW id b0..b7      send one frame (hex)"));
  Serial.println(F("CAL / DBG          toggle readouts | HELP\n"));
}

void processCommand(char* cmd) {
  int len = strlen(cmd);
  while (len > 0 && (cmd[len - 1] == ' ' || cmd[len - 1] == '\r' || cmd[len - 1] == '\n')) {
    cmd[--len] = '\0';
  }
  if (len == 0) return;
  for (int i = 0; i < len; i++) cmd[i] = toupper(cmd[i]);

  Serial.print(F("RX: "));
  Serial.println(cmd);

  if (strcmp(cmd, "IGN") == 0) {
    ignitionOn = !ignitionOn;
    Serial.print(F("Ignition & Needles: "));
    Serial.println(ignitionOn ? F("ON") : F("OFF"));
  } else if (strncmp(cmd, "IGNV ", 5) == 0) {
    ignVal = (byte)strtol(cmd + 5, NULL, 16);
    ignitionOn = true;
    Serial.print(F("Ignition byte = 0x"));
    Serial.println(ignVal, HEX);
  } else if (strcmp(cmd, "LIGHTS AUTO") == 0) {
    overrideLights = false;
    Serial.println(F("Dial Illumination: auto (headlight pin)"));
  } else if (strcmp(cmd, "LIGHTS") == 0 || strcmp(cmd, "DIALS") == 0) {
    overrideLights = true;
    dialsOn = !dialsOn;
    Serial.print(F("Dial Illumination (manual): "));
    Serial.println(dialsOn ? F("ON") : F("OFF"));
  } else if (strncmp(cmd, "DIM ", 4) == 0) {
    brightness = (uint8_t)constrain(atoi(cmd + 4), 0, 100);
    overrideLights = true;
    dialsOn = (brightness > 0);
    Serial.print(F("Brightness: "));
    Serial.print(brightness);
    Serial.println(F("%"));
  } else if (strcmp(cmd, "+") == 0) {
    brightness = (brightness <= 90) ? brightness + 10 : 100;
    overrideLights = true;
    dialsOn = true;
    Serial.print(F("Brightness: "));
    Serial.print(brightness);
    Serial.println(F("%"));
  } else if (strcmp(cmd, "-") == 0) {
    brightness = (brightness >= 10) ? brightness - 10 : 0;
    overrideLights = true;
    Serial.print(F("Brightness: "));
    Serial.print(brightness);
    Serial.println(F("%"));
  } else if (strcmp(cmd, "BEAM") == 0) {
    highBeamOn = !highBeamOn;
    Serial.print(F("High Beam: "));
    Serial.println(highBeamOn ? F("ON") : F("OFF"));
  } else if (strncmp(cmd, "DB ", 3) == 0) {
    dialsBits = (byte)strtol(cmd + 3, NULL, 16);
    Serial.print(F("dialsBits = 0x"));
    Serial.println(dialsBits, HEX);
  } else if (strncmp(cmd, "BB ", 3) == 0) {
    beamBits = (byte)strtol(cmd + 3, NULL, 16);
    Serial.print(F("beamBits = 0x"));
    Serial.println(beamBits, HEX);
  } else if (strcmp(cmd, "LEFT") == 0) {
    indMode = (indMode == 0x01) ? 0x00 : 0x01;
    Serial.println(indMode ? F("Left Indicator: ON") : F("Indicators: OFF"));
  } else if (strcmp(cmd, "RIGHT") == 0) {
    indMode = (indMode == 0x02) ? 0x00 : 0x02;
    Serial.println(indMode ? F("Right Indicator: ON") : F("Indicators: OFF"));
  } else if (strcmp(cmd, "HAZ") == 0) {
    indMode = (indMode == 0x03) ? 0x00 : 0x03;
    Serial.println(indMode ? F("Hazards: ON") : F("Indicators: OFF"));
  } else if (strncmp(cmd, "INDMAP ", 7) == 0) {
    char* t1 = strtok(cmd + 7, " ");
    char* t2 = strtok(NULL, " ");
    char* t3 = strtok(NULL, " ");
    char* t4 = strtok(NULL, " ");
    if (t1 && t2 && t3 && t4) {
      indFrame     = (byte)constrain(atoi(t1), 0, 2);
      indByteIdx   = (byte)constrain(atoi(t2), 0, 7);
      indLeftMask  = (byte)strtol(t3, NULL, 16);
      indRightMask = (byte)strtol(t4, NULL, 16);
      Serial.println(F("Indicator map set"));
    } else {
      Serial.println(F("INDMAP f b L R"));
    }
  } else if (strncmp(cmd, "PROBE ", 6) == 0) {
    if (strcmp(cmd + 6, "OFF") == 0) {
      probeFrame = -1;
      Serial.println(F("Probe off"));
    } else {
      char* t1 = strtok(cmd + 6, " ");
      char* t2 = strtok(NULL, " ");
      char* t3 = strtok(NULL, " ");
      if (t1 && t2 && t3) {
        probeFrame = constrain(atoi(t1), 0, 1);
        probeByte  = (byte)constrain(atoi(t2), 0, 7);
        probeMask  = (byte)strtol(t3, NULL, 16);
        Serial.print(F("Probe: frame "));
        Serial.print(probeFrame == 0 ? F("0x470") : F("0x531"));
        Serial.print(F(" byte "));
        Serial.print(probeByte);
        Serial.print(F(" |= 0x"));
        Serial.println(probeMask, HEX);
      } else {
        Serial.println(F("PROBE f b hex"));
      }
    }
  } else if (strncmp(cmd, "SPDK ", 5) == 0) {
    if (strcmp(cmd + 5, "AUTO") == 0) {
      overrideSpeed = false;
      Serial.println(F("Speed: sensor auto"));
    } else {
      overrideSpeed = true;
      setSpeedKmh = (uint16_t)constrain(atoi(cmd + 5), 0, 260);
      Serial.print(F("Speed override (km/h): "));
      Serial.println(setSpeedKmh);
    }
  } else if (strncmp(cmd, "SPD ", 4) == 0) {
    if (strcmp(cmd + 4, "AUTO") == 0) {
      overrideSpeed = false;
      Serial.println(F("Speed: sensor auto"));
    } else {
      int mph = constrain(atoi(cmd + 4), 0, 161);
      overrideSpeed = true;
      setSpeedKmh = (uint16_t)(((uint32_t)mph * 1609UL + 500UL) / 1000UL);
      Serial.print(F("Speed override: "));
      Serial.print(mph);
      Serial.print(F(" mph ("));
      Serial.print(setSpeedKmh);
      Serial.println(F(" km/h sent)"));
    }
  } else if (strncmp(cmd, "RPM ", 4) == 0) {
    if (strcmp(cmd + 4, "AUTO") == 0) {
      overrideRpm = false;
      Serial.println(F("RPM: sensor auto"));
    } else {
      overrideRpm = true;
      setRpm = (uint16_t)constrain(atoi(cmd + 4), 0, 8000);
      Serial.print(F("RPM override: "));
      Serial.println(setRpm);
    }
  } else if (strncmp(cmd, "TEMP ", 5) == 0) {
    if (strcmp(cmd + 5, "AUTO") == 0) {
      overrideTemp = false;
      Serial.println(F("Temp: sensor auto"));
    } else {
      int tC = constrain(atoi(cmd + 5), -40, 140);
      overrideTemp = true;
      setTempByte = tempCtoByte(tC);
      Serial.print(F("Temp override (C): "));
      Serial.println(tC);
    }
  } else if (strncmp(cmd, "ABS ", 4) == 0) {
    absMode = (byte)constrain(atoi(cmd + 4), 0, 3);
    Serial.print(F("absMode = "));
    Serial.println(absMode);
  } else if (strncmp(cmd, "A1A0 ", 5) == 0) {
    a1a0Mode = (byte)constrain(atoi(cmd + 5), 0, 3);
    Serial.print(F("a1a0Mode = "));
    Serial.println(a1a0Mode);
  } else if (strncmp(cmd, "S5A0 ", 5) == 0) {
    char* t1 = strtok(cmd + 5, " ");
    char* t2 = strtok(NULL, " ");
    if (t1 && t2) {
      s5A0b0 = (byte)strtol(t1, NULL, 16);
      s5A0b7 = (byte)strtol(t2, NULL, 16);
      Serial.println(F("0x5A0 bytes set"));
    } else {
      Serial.println(F("S5A0 b0 b7"));
    }
  } else if (strncmp(cmd, "RAW ", 4) == 0) {
    char* tok = strtok(cmd + 4, " ");
    if (tok) {
      unsigned long id = strtoul(tok, NULL, 16);
      byte buf[8] = {0, 0, 0, 0, 0, 0, 0, 0};
      byte n = 0;
      while (n < 8 && (tok = strtok(NULL, " ")) != NULL) {
        buf[n++] = (byte)strtol(tok, NULL, 16);
      }
      CAN.sendMsgBuf(id, 0, n, buf);
      Serial.print(F("Sent 0x"));
      Serial.print(id, HEX);
      Serial.print(F(" x"));
      Serial.println(n);
    }
  } else if (strcmp(cmd, "CAL") == 0) {
    calPrintOn = !calPrintOn;
    Serial.print(F("Calibration readout: "));
    Serial.println(calPrintOn ? F("ON") : F("OFF"));
  } else if (strcmp(cmd, "DBG") == 0) {
    dbgOn = !dbgOn;
    Serial.print(F("Debug: "));
    Serial.println(dbgOn ? F("ON") : F("OFF"));
  } else if (strcmp(cmd, "HELP") == 0 || strcmp(cmd, "?") == 0) {
    printHelp();
  } 
   else if (strncmp(cmd, "ZAP ", 4) == 0) {
    zapPeriodMs = (unsigned long)constrain(atoi(cmd + 4), 0, 60000);
    Serial.print(F("Zap period ms: "));
    Serial.println(zapPeriodMs);
  }
   else {
    Serial.print(F("Unknown command: "));
    Serial.println(cmd);
  }
}

void needleSweep() {
  const uint16_t maxRpm = 7000;
  const uint16_t maxSpeedKmh = 225;
  const int steps = 50;

  delay(250);

  for (int pass = 0; pass < 2; pass++) {
    for (int i = 0; i <= steps; i++) {
      int stepIndex = (pass == 0) ? i : (steps - i);

      uint16_t sweepRpm = map(stepIndex, 0, steps, 0, maxRpm);
      uint16_t sweepSpeed = map(stepIndex, 0, steps, 0, maxSpeedKmh);
      float sweepTempC = map(stepIndex, 0, steps, 50, 130);
      byte sweepTempByte = (byte)((sweepTempC + 48.0) / 0.75);

      // 1. RPM (ID 0x280)
      uint16_t rawRpm = sweepRpm * 4;
      byte rpmMsg[8] = {
        0x00, 0x00,
        (byte)(rawRpm & 0xFF), (byte)(rawRpm >> 8),
        0x00, 0x00, 0x00, 0x00
      };
      CAN.sendMsgBuf(0x280, 0, 8, rpmMsg);

      // 2. Speed (ID 0x5A0)
      uint16_t rawSpeed = (uint16_t)((uint32_t)sweepSpeed * SPEED_SCALE);
      byte speedMsg[8] = {
        0x00,
        (byte)(rawSpeed & 0xFF), (byte)(rawSpeed >> 8),
        0x00, 0x00, 0x00, 0x00, 0x00
      };
      CAN.sendMsgBuf(0x5A0, 0, 8, speedMsg);

      // 3. Coolant temp (ID 0x288)
      byte tempMsg[8] = {0x00, sweepTempByte, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
      CAN.sendMsgBuf(0x288, 0, 8, tempMsg);

      // 4. Keep airbag silent
      byte zeroMsg[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
      CAN.sendMsgBuf(0x050, 0, 8, zeroMsg);

      // 5. Ignition + lighting
      sendLightingFrames();

      delay(15);
    }
  }
}

void updateOilSensorSignal() {
  unsigned long now = millis();
  if (now - lastOilStepTime >= OIL_PULSE_DURATIONS[oilStep]) {
    lastOilStepTime = now;
    oilStep = (oilStep + 1) % 4;
    uint8_t state = OIL_PULSE_STATES[oilStep];
    if (OIL_INVERT_OUTPUT) state = (state == HIGH) ? LOW : HIGH;
    digitalWrite(OIL_SENSOR_PIN, state);
  }
}

void updateOilPressure(uint16_t rpm) {
  if (rpm > 800) {
    pinMode(OIL_PRESS_PIN, OUTPUT);
    digitalWrite(OIL_PRESS_PIN, LOW);   // grounded = pressure OK
  } else {
    pinMode(OIL_PRESS_PIN, INPUT);      // floating = engine stopped
  }
}

// ============================================================================
// SETUP
// ============================================================================
void setup() {
  Serial.begin(115200);

  pinMode(RPM_PIN, INPUT_PULLUP);
  pinMode(SPEED_PIN, INPUT_PULLUP);
  pinMode(HEADLIGHT_PIN, INPUT);
  pinMode(OIL_SENSOR_PIN, OUTPUT);
  pinMode(OIL_PRESS_PIN, INPUT);


  while (CAN_OK != CAN.begin(MCP_ANY, CAN_500KBPS, CAN_CRYSTAL)) {
    Serial.println(F("MCP2515 init failed, retrying..."));
    delay(100);
  }
  CAN.setMode(MCP_NORMAL);
  Serial.println(F("CAN BUS Ready (500kbps)."));

  dialsOn = (digitalRead(HEADLIGHT_PIN) == HIGH);

  needleSweep();

  pinMode(RPM_PIN, INPUT_PULLUP);
  pinMode(SPEED_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(RPM_PIN), onRpmPulse, FALLING);
  attachInterrupt(digitalPinToInterrupt(SPEED_PIN), onSpeedPulse, FALLING);

  printHelp();
}

// ============================================================================
// MAIN LOOP
// ============================================================================
void loop() {
  unsigned long nowMillis = millis();
  unsigned long nowMicros = micros();

  // Loop-time debug: report any pass slower than 30 ms
  static unsigned long lastLoopUs = 0;
  if (dbgOn) {
    unsigned long d = nowMicros - lastLoopUs;
    if (lastLoopUs != 0 && d > 30000UL) {
      Serial.print(F("slow loop us: "));
      Serial.println(d);
    }
  }
  lastLoopUs = nowMicros;

  // 0a. Serial commands (line-buffered)
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        processCommand(cmdBuf);
        cmdLen = 0;
      }
    } else if (cmdLen < CMD_BUF_LEN - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }

  // 0b. Headlight input drives dial lighting (unless overridden)
  if (!overrideLights) {
    dialsOn = (digitalRead(HEADLIGHT_PIN) == HIGH);
  }

  updateOilSensorSignal();

  // 1. Engine RPM every 10 ms
  if (nowMillis - prevTx10ms >= 10) {
    prevTx10ms = nowMillis;

    noInterrupts();
    unsigned long rPeriod = rpmPeriod;
    unsigned long rLast   = lastRpmMicros;
    interrupts();

    if ((nowMicros - rLast > 500000UL) || (rPeriod == 0)) {
      currentRpm = 0;
    } else {
      unsigned long calcRpm = 30000000UL / rPeriod;
      currentRpm = (calcRpm > 8000) ? 8000 : (uint16_t)calcRpm;
    }
    if (overrideRpm) currentRpm = setRpm;

    uint16_t rawRpm = currentRpm * 4;
    byte rpmMsg[8] = {
      0x49,
      0x00,
      (byte)(rawRpm & 0xFF),
      (byte)(rawRpm >> 8),
      0x00, 0x00, 0x00, 0x00
    };
    CAN.sendMsgBuf(0x280, 0, 8, rpmMsg);
  }
  updateOilPressure(currentRpm);

  // 2. Speed, coolant & ABS frames every 20 ms
  if (nowMillis - prevTx20ms >= 20) {
    prevTx20ms = nowMillis;

    noInterrupts();
    unsigned long sPeriod = speedPeriod;
    unsigned long sLast   = lastSpeedMicros;
    interrupts();

    if ((nowMicros - sLast > 2500000UL) || (sPeriod == 0)) {
      smoothedSpeedKmh = 0.0;
      currentSpeedKmh = 0;
    } else {
      float rawKmh = (float)SPEED_CONST / (float)sPeriod;
      if (rawKmh > 260.0) rawKmh = 260.0;
      smoothedSpeedKmh += (rawKmh - smoothedSpeedKmh) / (float)SPEED_AVG_SAMPLES;
      currentSpeedKmh = (uint16_t)(smoothedSpeedKmh + 0.5);
    }
    if (overrideSpeed) currentSpeedKmh = setSpeedKmh;

        if (zapPeriodMs > 0 && currentSpeedKmh > 0) {
      if (nowMillis - lastZap >= zapPeriodMs) {
        lastZap = nowMillis;
        zapUntil = nowMillis + ZAP_MS;
      }
      if (nowMillis < zapUntil) currentSpeedKmh = 0;
    }

    // CAN speed is always km/h; the cluster converts for an mph dial
    uint16_t rawSpeed = (uint16_t)((uint32_t)currentSpeedKmh * SPEED_SCALE);
    uint16_t raw5A0 = (a1a0Mode == 2 || a1a0Mode == 3) ? 0 : rawSpeed;
    uint16_t raw1A0 = (a1a0Mode == 1 || a1a0Mode == 3) ? 0 : rawSpeed;

    // Vehicle Speed (ID 0x5A0)
    byte speedMsg[8] = {
      s5A0b0,
      (byte)(raw5A0 & 0xFF),
      (byte)(raw5A0 >> 8),
      0x00, 0x00, 0x00, 0x00, s5A0b7
    };
    CAN.sendMsgBuf(0x5A0, 0, 8, speedMsg);

    // Coolant Temperature (ID 0x288)
    byte tempMsg[8] = {0x00, clusterTempByte, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    CAN.sendMsgBuf(0x288, 0, 8, tempMsg);

    // ABS frames (select with ABS n)
    if (absMode == 1 || absMode == 3) {
      byte absMsg[8] = {
        0x00,
        (byte)(raw1A0 & 0xFF),
        (byte)(raw1A0 >> 8),
        0x00,
        (byte)(0xF0 | (absCounter & 0x0F)),
        0xFE,
        0x00,
        0x00
      };
      byte chk = 0;
      for (byte i = 0; i < 7; i++) chk ^= absMsg[i];
      absMsg[7] = chk;
      CAN.sendMsgBuf(0x1A0, 0, 8, absMsg);
      absCounter = (absCounter + 1) & 0x0F;
    }
    if (absMode == 2 || absMode == 3) {
      byte absOld[8] = {0, 0, 0, 0, 0, 0, 0, 0};
      CAN.sendMsgBuf(0x320, 0, 8, absOld);
    }
  }

  // Serial readouts once per second
  if (nowMillis - prevSerial >= 1000) {
    prevSerial = nowMillis;
    if (calPrintOn) {
      noInterrupts();
      unsigned long pulses = speedPulseCount;
      interrupts();
      Serial.print(F("Speed: "));
      Serial.print(currentSpeedKmh);
      Serial.print(F(" km/h  Pulses/s: "));
      Serial.print(pulses - lastPrintedPulses);
      Serial.print(F("  Total pulses: "));
      Serial.println(pulses);
      lastPrintedPulses = pulses;
    }
    if (dbgOn) {
      Serial.print(F("dbg: kmh="));
      Serial.print(currentSpeedKmh);
      Serial.print(F(" raw="));
      Serial.print((uint16_t)((uint32_t)currentSpeedKmh * SPEED_SCALE));
      Serial.print(F(" dialsOn="));
      Serial.print(dialsOn);
      Serial.print(F(" bright="));
      Serial.println(brightness);
    }
  }

  // 3. Slow frames every 100 ms
  if (nowMillis - prevTx100ms >= 100) {
    prevTx100ms = nowMillis;

    if (!overrideTemp) clusterTempByte = readCoolantCanByte();
    else clusterTempByte = setTempByte;

    // Clear airbag warning (ID 0x050)
    byte airbagMsg[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    CAN.sendMsgBuf(0x050, 0, 8, airbagMsg);

    sendLightingFrames();
  }
}