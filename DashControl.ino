#include <SPI.h>
#include <mcp_can.h>
#include <math.h>

// ============================================================================
// USER CONFIGURATION & CALIBRATION
// ============================================================================
const int SPI_CS_PIN = 10;           // MCP2515 Chip Select pin
const byte CAN_CRYSTAL = MCP_16MHZ;  // Change to MCP_16MHZ if crystal says 16.000

const int RPM_PIN = 2;         // Hardware Interrupt 0 (4N35 Optocoupler output)
const int SPEED_PIN = 3;       // Hardware Interrupt 1 (Hall/Proximity speed sensor)
const int OIL_SENSOR_PIN = 4;  // G266 Oil Level/Temp PWM -> Cluster Pin 26 (36-pin) / Pin 11 (32-pin)
const int OIL_PRESS_PIN = 5;   // F1 Oil Pressure Switch -> Cluster Pin 25 (36-pin) / Pin 27 (32-pin)
const int TEMP_PIN = A0;       // Analogue Input (NTC Thermistor voltage divider)

const bool OIL_INVERT_OUTPUT = false;  // Set true ONLY if using an inverting NPN 12V level-shifter

// Speed Calibration Constant (calculates km/h from pulse period in microseconds):
// - Use 724000UL  for VW Vanagon 8-pulse inline sender (185R14C tyres)
// - Use 1230000UL for 6-bolt CV joint pickup (185R14C tyres)
// - Use 1290000UL for 6-bolt CV joint pickup (215/65R16 tyres)
const unsigned long SPEED_CONST = 724000UL;

// Coolant Thermistor Parameters (2.2k ohm pull-up resistor to 5V)
const float PULLUP_RESISTOR = 2200.0;  // Fixed resistor value in Ohms
const float NTC_R25 = 2500.0;          // Sensor resistance at 25°C (2500 for standard VW/Bosch)
const float NTC_BETA = 3950.0;         // Thermistor Beta coefficient

// Array sizing constants
const byte CAN_LEN = 8;
const byte NUM_OIL_STEPS = 4;
const byte CMD_BUF_LEN = 24;
const byte IDX_FIRST = 0;
const byte IDX_LAST = 7;



// ============================================================================
// GLOBAL VARIABLES
// ============================================================================
MCP_CAN CAN(SPI_CS_PIN);

volatile unsigned long lastRpmMicros = 0;
volatile unsigned long rpmPeriod = 0;
volatile unsigned long lastSpeedMicros = 0;
volatile unsigned long speedPeriod = 0;

unsigned long prevTx20ms = 0;
unsigned long prevTx100ms = 0;

const bool IND_FLASH = true;  // true = blink (~1.2 Hz), false = solid
byte indByteIdx = 0;          // Byte index in 0x470 for indicators
byte indLeftMask = 0x01;
byte indRightMask = 0x02;
byte indMode = 0x00;  // 0x00 = Off, 0x01 = Left, 0x02 = Right, 0x03 = Hazards


uint16_t currentRpm = 0;
uint16_t currentSpeedKmh = 0;
byte clusterTempByte = 0xB8;  // Default ~90°C
uint8_t absCounter = 0;       // Rolling alive counter for 0x1A0

// ---- G266 Oil Sensor PWM State ----
const unsigned long OIL_PULSE_DURATIONS[NUM_OIL_STEPS] = { 50, 10, 10, 15 };
const uint8_t OIL_PULSE_STATES[NUM_OIL_STEPS] = { HIGH, LOW, HIGH, LOW };
uint8_t oilStep = 0;
unsigned long lastOilStepTime = 0;

// ---- Serial command overrides ----
byte comfortBase[CAN_LEN] = { 0x00, 0x00, 0x64, 0x00, 0x00, 0x00, 0x00, 0x00 };  // 0x470 (Byte 2 = 100% backlight)
#define IND_LEFT_BIT indLeftMask
#define IND_RIGHT_BIT indRightMask

bool overrideRpm = false;
bool overrideSpeed = false;
bool overrideTemp = false;
uint16_t setRpm = 0;
uint16_t setSpeedKmh = 0;
byte setTempByte = 0xB8;
bool highBeamOn = false;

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
  if (diff > 1500) {
    speedPeriod = diff;
    lastSpeedMicros = now;
  }
}

// ============================================================================
// OIL SENSOR & OIL PRESSURE EMULATORS
// ============================================================================
void updateOilSensorSignal() {
  unsigned long now = millis();
  if (now - lastOilStepTime >= OIL_PULSE_DURATIONS[oilStep]) {
    lastOilStepTime = now;
    oilStep = (oilStep + 1) % NUM_OIL_STEPS;

    uint8_t state = OIL_PULSE_STATES[oilStep];
    if (OIL_INVERT_OUTPUT) {
      state = (state == HIGH) ? LOW : HIGH;
    }
    digitalWrite(OIL_SENSOR_PIN, state);
  }
}

void updateOilPressure(uint16_t rpm) {
  if (rpm > 800) {
    pinMode(OIL_PRESS_PIN, OUTPUT);
    digitalWrite(OIL_PRESS_PIN, LOW); // Grounded = oil pressure OK above 800 RPM
  } else {
    pinMode(OIL_PRESS_PIN, INPUT);    // Floating = engine stopped (0 RPM)
  }
}



// ============================================================================
// CAN FRAME SENDERS
// ============================================================================
// ============================================================================
// CAN FRAME SENDERS
// ============================================================================

void sendFastFrames(uint16_t rpm, uint16_t speedKmh, byte tempByte) {
  // 1. Engine RPM (ID 0x280)
  uint16_t rawRpm = rpm * 4;
  byte rpmMsg[CAN_LEN] = {
    0x49, 0x0E,
    (byte)(rawRpm & 0xFF), (byte)(rawRpm >> 8),
    0x0E, 0x00, 0x1B, 0x0E
  };
  CAN.sendMsgBuf(0x280, 0, CAN_LEN, rpmMsg);
  delayMicroseconds(250);

  // 2. Vehicle Speed (ID 0x5A0 - restored)
  uint16_t rawSpeed = (uint16_t)((uint32_t)speedKmh * 123UL);
  byte speedMsg[CAN_LEN] = {
    0xFF,
    (byte)(rawSpeed & 0xFF), (byte)(rawSpeed >> 8),
    0x00, 0x00, 0x00, 0x00, 0xAD
  };
  CAN.sendMsgBuf(0x5A0, 0, CAN_LEN, speedMsg);
  delayMicroseconds(250);

  // 3. Coolant Temp (ID 0x288)
  byte tempMsg[CAN_LEN] = {0x00, tempByte, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  CAN.sendMsgBuf(0x288, 0, CAN_LEN, tempMsg);
  delayMicroseconds(250);

  // 4. ABS Heartbeat (ID 0x1A0 - restored)
  byte absMsg[CAN_LEN] = {
    0x00,
    (byte)(rawSpeed & 0xFF),
    (byte)(rawSpeed >> 8),
    0x00,
    (byte)(0xF0 | (absCounter & 0x0F)),
    0xFE,
    0x00,
    0x00
  };
  byte chk = 0;
  for (byte i = 0; i < IDX_LAST; i++) {
    chk ^= absMsg[i];
  }
  absMsg[IDX_LAST] = chk;
  CAN.sendMsgBuf(0x1A0, 0, CAN_LEN, absMsg);
  absCounter = (absCounter + 1) & 0x0F;
}



  // VAG PQ35 CRC-8 (Poly 0x2F, Init 0xFF, XorOut 0xFF)
  byte crc = 0xFF;

void sendSlowFrames() {
  // Calculate blinking indicator state (~1.2 Hz: 400ms ON, 400ms OFF)
  byte activeInd = 0x00;
  if (indMode) {
    bool blinkOn = !IND_FLASH || ((millis() / 400) % 2 == 0);
    if (blinkOn) {
      activeInd = indMode;
    }
  }

  // 1. Comfort / Backlight / Blinking Indicators (ID 0x470)
  byte comfortMsg[CAN_LEN];
  memcpy(comfortMsg, comfortBase, CAN_LEN);
  comfortMsg[indByteIdx] |= activeInd;
  CAN.sendMsgBuf(0x470, 0, CAN_LEN, comfortMsg);
  delayMicroseconds(250);

  // 2. Blinking Turn Signals & High Beam (ID 0x531)
  // Byte 0: 0x0F = High beam | Byte 2: 0x01 = Left, 0x02 = Right, 0x03 = Hazards
  byte beamByte = highBeamOn ? 0x0F : 0x00;
  byte lightsMsg[CAN_LEN] = { beamByte, 0x00, activeInd, 0x00, 0x00, 0x00, 0x00, 0x00 };
  CAN.sendMsgBuf(0x531, 0, CAN_LEN, lightsMsg);
  delayMicroseconds(250);

  // 3. Fault-clearing module heartbeats
  byte airbagMsg[CAN_LEN] = { 0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };  // 0x050: Airbag & Seatbelt off
  byte epsMsg[CAN_LEN]    = { 0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };  // 0x3D0: Power Steering off
  byte engineMsg[CAN_LEN] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };  // 0x480: EPC / MIL / DPF off
  byte tpmsMsg[CAN_LEN]   = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };  // 0x2A0: Tyre Pressure off
  byte transMsg[CAN_LEN]  = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };  // 0x540: Gearbox off

  CAN.sendMsgBuf(0x050, 0, CAN_LEN, airbagMsg);
  delayMicroseconds(250);
  CAN.sendMsgBuf(0x3D0, 0, CAN_LEN, epsMsg);
  delayMicroseconds(250);
  CAN.sendMsgBuf(0x480, 0, CAN_LEN, engineMsg);
  delayMicroseconds(250);
  CAN.sendMsgBuf(0x2A0, 0, CAN_LEN, tpmsMsg);
  delayMicroseconds(250);
  CAN.sendMsgBuf(0x540, 0, CAN_LEN, transMsg);
  delayMicroseconds(250);
}

// ============================================================================
// HELPER FUNCTIONS
// ============================================================================
byte readCoolantCanByte() {
  int adc = analogRead(TEMP_PIN);

  if (adc <= 10 || adc >= 1015) {
    return 0xB8;
  }

  float rNtc = PULLUP_RESISTOR * ((1023.0 / (float)adc) - 1.0);
  float steinhart = log(rNtc / NTC_R25) / NTC_BETA;
  steinhart += 1.0 / (25.0 + 273.15);
  float tempC = (1.0 / steinhart) - 273.15;

  tempC = constrain(tempC, 40.0, 135.0);
  return (byte)((tempC + 48.0) / 0.75);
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

      updateOilSensorSignal();
      updateOilPressure(sweepRpm);
      sendFastFrames(sweepRpm, sweepSpeed, sweepTempByte);
      sendSlowFrames();

      delay(15);
    }
  }
}

void handleCommand(char *line) {
  for (char *p = line; *p; p++) *p = toupper(*p);

  char *cmd = strtok(line, " ");
  char *arg = strtok(NULL, " ");
  char *arg2 = strtok(NULL, " ");

  if (!cmd) return;

  if (!strcmp(cmd, "SPEED") && arg) {
    setSpeedKmh = constrain(atoi(arg), 0, 260);
    overrideSpeed = true;
    Serial.print(F("Speed = ")); Serial.print(setSpeedKmh); Serial.println(F(" km/h"));
  }
  else if (!strcmp(cmd, "MPH") && arg) {
    int mph = constrain(atoi(arg), 0, 155);
    setSpeedKmh = (uint16_t)((mph * 1609UL) / 1000UL);
    overrideSpeed = true;
    Serial.print(F("Speed = ")); Serial.print(mph); Serial.println(F(" mph"));
} else if (!strcmp(cmd, "RPM") && arg) {
    setRpm = constrain(atoi(arg), 0, 8000);
    overrideRpm = true;
    Serial.print(F("RPM = "));
    Serial.println(setRpm);
  } else if (!strcmp(cmd, "TEMP") && arg) {
    float tC = constrain(atof(arg), 40.0, 135.0);
    setTempByte = (byte)((tC + 48.0) / 0.75);
    overrideTemp = true;
    Serial.print(F("Temp = "));
    Serial.print(tC);
    Serial.println(F(" C"));
  } else if (!strcmp(cmd, "IND") && arg) {
    if (!strcmp(arg, "L")) indMode = IND_LEFT_BIT;
    else if (!strcmp(arg, "R")) indMode = IND_RIGHT_BIT;
    else if (!strcmp(arg, "H")) indMode = IND_LEFT_BIT | IND_RIGHT_BIT;
    else if (!strcmp(arg, "OFF")) indMode = 0;
    else {
      Serial.println(F("Usage: IND L|R|H|OFF"));
      return;
    }
    Serial.print(F("Indicators: "));
    Serial.println(arg);
  } else if (!strcmp(cmd, "BEAM") && arg) {
    highBeamOn = !strcmp(arg, "ON");
    Serial.print(F("High beam: "));
    Serial.println(highBeamOn ? F("ON") : F("OFF"));
  } else if (!strcmp(cmd, "AUTO")) {
    overrideRpm = overrideSpeed = overrideTemp = false;
    indMode = 0;
    highBeamOn = false;
    Serial.println(F("Live sensor mode"));
  } else if (!strcmp(cmd, "RAW") && arg && arg2) {
    byte idx = constrain(atoi(arg), IDX_FIRST, IDX_LAST);
    comfortBase[idx] = (byte)strtol(arg2, NULL, 16);
    Serial.print(F("0x470 byte "));
    Serial.print(idx);
    Serial.print(F(" = 0x"));
    Serial.println(comfortBase[idx], HEX);
  } else if (!strcmp(cmd, "CLEAR")) {
    for (byte i = 0; i < CAN_LEN; i++) comfortBase[i] = 0x00;
    const byte BACKLIGHT_BYTE = 2;
    comfortBase[BACKLIGHT_BYTE] = 0x64;
    Serial.println(F("0x470 cleared"));
  } else if (!strcmp(cmd, "IND") && arg) {
    if (!strcmp(arg, "L")) indMode = indLeftMask;
    else if (!strcmp(arg, "R")) indMode = indRightMask;
    else if (!strcmp(arg, "H")) indMode = indLeftMask | indRightMask;
    else if (!strcmp(arg, "OFF")) indMode = 0x00;
    else {
      Serial.println(F("Usage: IND L|R|H|OFF"));
      return;
    }
    Serial.print(F("Indicators: "));
    Serial.println(arg);
  }

  else {
    Serial.println(F("Cmds: RPM  | SPEED  | MPH  | TEMP  | IND L|R|H|OFF | BEAM ON|OFF | AUTO"));
  }
}
void pollSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        handleCommand(cmdBuf);
        cmdLen = 0;
      }
    } else if (cmdLen < CMD_BUF_LEN - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }
}
// ============================================================================
// MAIN SETUP & LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);
  Serial.println(F("=== ARDUINO BOOTED ==="));
  pinMode(RPM_PIN, INPUT_PULLUP);
  pinMode(SPEED_PIN, INPUT_PULLUP);
  pinMode(OIL_PRESS_PIN, INPUT);
  pinMode(OIL_SENSOR_PIN, OUTPUT);
  digitalWrite(OIL_SENSOR_PIN, OIL_INVERT_OUTPUT ? LOW : HIGH);
  lastOilStepTime = millis();
  if (CAN.begin(MCP_ANY, CAN_500KBPS, CAN_CRYSTAL) != CAN_OK) {
    Serial.println(F("MCP2515 init FAILED - check wiring and CAN_CRYSTAL"));
    while (1)
      ;
  }
  CAN.setMode(MCP_NORMAL);
  attachInterrupt(digitalPinToInterrupt(RPM_PIN), onRpmPulse, FALLING);
  attachInterrupt(digitalPinToInterrupt(SPEED_PIN), onSpeedPulse, FALLING);
  Serial.println(F("VW Cluster Driver Ready. Running sweep..."));
  needleSweep();
  Serial.println(F("Sweep complete."));
}
void loop() {
  pollSerial();
  updateOilSensorSignal();
  unsigned long nowMillis = millis();
  unsigned long nowMicros = micros();
  // ---- 20ms Task: Calculate Live Sensors & Send Fast CAN Frames ----
  if (nowMillis - prevTx20ms >= 20) {
    prevTx20ms = nowMillis;
    if (overrideRpm) {
      currentRpm = setRpm;
    } else {
      noInterrupts();
      unsigned long rPer = rpmPeriod;
      unsigned long rLast = lastRpmMicros;
      interrupts();
      if (rPer > 0 && (nowMicros - rLast) < 500000UL) {
        currentRpm = 30000000UL / rPer;
      } else {
        currentRpm = 0;
      }
    }
    if (overrideSpeed) {
      currentSpeedKmh = setSpeedKmh;
    } else {
      noInterrupts();
      unsigned long sPer = speedPeriod;
      unsigned long sLast = lastSpeedMicros;
      interrupts();
      if (sPer > 0 && (nowMicros - sLast) < 1000000UL) {
        currentSpeedKmh = SPEED_CONST / sPer;
      } else {
        currentSpeedKmh = 0;
      }
    }
    clusterTempByte = overrideTemp ? setTempByte : readCoolantCanByte();
    updateOilPressure(currentRpm);
    sendFastFrames(currentRpm, currentSpeedKmh, clusterTempByte);
  }
  // ---- 100ms Task: Send Comfort, Backlight, Indicators & Fault-Clear Frames ----
  if (nowMillis - prevTx100ms >= 100) {
    prevTx100ms = nowMillis;
    sendSlowFrames();
  }
  // Add this inside loop() right below the 100ms block to see live state every 1s:
static unsigned long prevDebug = 0;
if (nowMillis - prevDebug >= 1000) {
  prevDebug = nowMillis;
  Serial.print(F("ovrSpd=")); Serial.print(overrideSpeed);
  Serial.print(F(" kmh=")); Serial.print(currentSpeedKmh);
  Serial.print(F(" rpm=")); Serial.println(currentRpm);
}

}