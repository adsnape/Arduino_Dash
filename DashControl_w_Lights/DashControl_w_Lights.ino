#include <SPI.h>
#include <mcp_can.h>
#include <math.h>

// ============================================================================
// USER CONFIGURATION & CALIBRATION
// ============================================================================
const int SPI_CS_PIN = 10;           // MCP2515 Chip Select pin
const byte CAN_CRYSTAL = MCP_16MHZ;  // Change to MCP_8MHZ if crystal says 8.000

const int RPM_PIN = 2;         // Hardware Interrupt 0 (4N35 Optocoupler output)
const int SPEED_PIN = 3;       // Hardware Interrupt 1 (Hall/Proximity speed sensor)
const int OIL_SENSOR_PIN = 4;  // G266 Oil Level/Temp PWM -> Cluster Pin 26 (36-pin) / Pin 11 (32-pin)
const int OIL_PRESS_PIN = 5;   // F1 Oil Pressure Switch -> Cluster Pin 25 (36-pin) / Pin 27 (32-pin)
const int TEMP_PIN = A0;       // Analogue Input (NTC Thermistor voltage divider)
const int HEADLIGHT_PIN = 6;   // Physical Headlight Input (via 10k / 4.7k voltage divider from Terminal 58)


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
byte a1a0Mode = 3;   // 0 = speed in both, 1 = speed zeroed in 0x1A0, 2 = speed zeroed in 0x5A0


// Illumination & Ignition State
bool ignitionOn = true;       // Start with ignition ON so needles light up immediately
bool dialsOn = false;         // Controlled automatically by HEADLIGHT_PIN unless overridden
uint8_t brightness = 0x64;    // 100% brightness (0x00 to 0x64)
bool overrideLights = false;  // True when toggled manually via Serial
byte ignVal = 0x01;
byte dialsBits = 0x00;  // sent in 0x531 byte 0 when dialsOn
byte beamBits = 0x0F;   // sent in 0x531 byte 0 when highBeamOn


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
    digitalWrite(OIL_PRESS_PIN, LOW);  // Grounded = oil pressure OK above 800 RPM
  } else {
    pinMode(OIL_PRESS_PIN, INPUT);  // Floating = engine stopped (0 RPM)
  }
}

// ============================================================================
// SENSOR READERS
// ============================================================================
byte readCoolantTempByte() {
  int adc = analogRead(TEMP_PIN);
  if (adc <= 10 || adc >= 1015) return 0xB8;  // Fallback ~90°C if disconnected

  float rNtc = PULLUP_RESISTOR * ((float)adc / (1023.0 - (float)adc));
  float tempK = 1.0 / ((1.0 / 298.15) + (1.0 / NTC_BETA) * log(rNtc / NTC_R25));
  float tempC = tempK - 273.15;

  // VAG PQ35 Coolant scaling: (TempC + 48) / 0.75
  int rawTemp = (int)((tempC + 48.0) / 0.75);
  return (byte)constrain(rawTemp, 0, 255);
}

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

  // 2. Vehicle Speed (ID 0x5A0)
  uint16_t rawSpeed = (uint16_t)((uint32_t)speedKmh * 154UL);
  byte speedMsg[CAN_LEN] = {
    0xFF,
    (byte)(rawSpeed & 0xFF), (byte)(rawSpeed >> 8),
    0x00, 0x00, 0x00, 0x00, 0xAD
  };
  uint16_t raw5A0 = (a1a0Mode == 2 || a1a0Mode == 3) ? 0 : rawSpeed;
uint16_t raw1A0 = (a1a0Mode == 1 || a1a0Mode == 3) ? 0 : rawSpeed;


  CAN.sendMsgBuf(0x5A0, 0, CAN_LEN, speedMsg);
  delayMicroseconds(250);

  // 3. Coolant Temp (ID 0x288)
  byte tempMsg[CAN_LEN] = { 0x00, tempByte, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
  CAN.sendMsgBuf(0x288, 0, CAN_LEN, tempMsg);
  delayMicroseconds(250);

  // 4. ABS Heartbeat (ID 0x1A0)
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
  static unsigned long lastDbg = 0;
  if (millis() - lastDbg > 1000) {
    lastDbg = millis();
    Serial.print("spd=");
    Serial.print(speedKmh);
    Serial.print(" raw=");
    Serial.println(rawSpeed);
  }
}

void sendSlowFrames() {
  // Calculate blinking indicator state (~1.2 Hz: 400ms ON, 400ms OFF)
  byte activeInd = 0x00;
  if (indMode) {
    bool blinkOn = !IND_FLASH || ((millis() / 400) % 2 == 0);
    if (blinkOn) {
      activeInd = indMode;
    }
    Serial.print("dialsOn=");
    Serial.print(dialsOn);
    Serial.print(" bright=");
    Serial.println(brightness);
  }

  // 1. Powertrain Ignition Wake-Up (ID 0x271) -> Wakes cluster & illuminates red needles
  byte ign271[4] = { (byte)(ignitionOn ? ignVal : 0x00), 0x00, 0x00, 0x00 };
  CAN.sendMsgBuf(0x271, 0, 4, ign271);
  delayMicroseconds(250);

  // 2. Legacy PQ35 Ignition Frame (ID 0x575) -> Required by early 2004-2006 clusters
  byte ign575[4] = { (byte)(ignitionOn ? 0x01 : 0x00), 0x00, 0x00, 0x00 };
  CAN.sendMsgBuf(0x575, 0, 4, ign575);
  delayMicroseconds(250);

  // 3. Comfort / Backlight / Blinking Indicators (ID 0x470)
  byte comfortMsg[CAN_LEN];
  memcpy(comfortMsg, comfortBase, CAN_LEN);
  comfortMsg[2] = dialsOn ? brightness : 0x00;
  comfortMsg[indByteIdx] |= activeInd;
  CAN.sendMsgBuf(0x470, 0, CAN_LEN, comfortMsg);
  delayMicroseconds(250);

  // 4. Clock & Dial Illumination Dimming (ID 0x635)
  byte dim635[3] = {
    (byte)(dialsOn ? brightness : 0x00),
    (byte)(dialsOn ? brightness : 0x00),
    (byte)(dialsOn ? 0x01 : 0x00)
  };
  CAN.sendMsgBuf(0x635, 0, 3, dim635);
  delayMicroseconds(250);

  // 5. Exterior Lights, High Beam & Turn Signals (ID 0x531)
  // Byte 0: 0x05 = Sidelights/Dials ON, 0x0F = High beam ON
  byte beamByte = 0x00;
  if (dialsOn) beamByte |= dialsBits;
  if (highBeamOn) beamByte |= beamBits;
  byte lightsMsg[CAN_LEN] = { beamByte, 0x00, activeInd, 0x00, 0x00, 0x00, 0x00, 0x00 };
  CAN.sendMsgBuf(0x531, 0, CAN_LEN, lightsMsg);
  delayMicroseconds(250);

  // 6. Fault-clearing module heartbeats
  byte airbagMsg[CAN_LEN] = { 0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };  // 0x050: Airbag & Seatbelt off
  byte epsMsg[CAN_LEN] = { 0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };     // 0x3D0: Power Steering off
  byte engineMsg[CAN_LEN] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };  // 0x480: EPC / MIL / DPF off
  byte tpmsMsg[CAN_LEN] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };    // 0x2A0: Tyre Pressure off
  byte transMsg[CAN_LEN] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };   // 0x540: Gearbox off

  CAN.sendMsgBuf(0x050, 0, CAN_LEN, airbagMsg);
  delayMicroseconds(250);
  CAN.sendMsgBuf(0x3D0, 0, CAN_LEN, epsMsg);
  delayMicroseconds(250);
  CAN.sendMsgBuf(0x480, 0, CAN_LEN, engineMsg);
  delayMicroseconds(250);
  CAN.sendMsgBuf(0x2A0, 0, CAN_LEN, tpmsMsg);
  delayMicroseconds(250);
  CAN.sendMsgBuf(0x540, 0, CAN_LEN, transMsg);
}

// ============================================================================
// SERIAL COMMAND PROCESSOR
// ============================================================================
void processCommand(char* cmd) {
  Serial.print("RX: ");
  Serial.println(cmd);
  // Trim trailing spaces
  int len = strlen(cmd);
  while (len > 0 && (cmd[len - 1] == ' ' || cmd[len - 1] == '\r' || cmd[len - 1] == '\n')) {
    cmd[--len] = '\0';
  }
  if (len == 0) return;
  // Convert command to uppercase for easy matching
  for (int i = 0; i < len; i++) cmd[i] = toupper(cmd[i]);
  if (strcmp(cmd, "IGN") == 0) {
    ignitionOn = !ignitionOn;
    Serial.print("Ignition & Needles: ");
    Serial.println(ignitionOn ? "ON" : "OFF");

  } else if (strncmp(cmd, "DIM ", 4) == 0) {
    int val = constrain(atoi(cmd + 4), 0, 100);
    brightness = (uint8_t)val;
    dialsOn = (brightness > 0);
    overrideLights = true;
    Serial.print("Brightness set to: ");
    Serial.print(brightness);
    Serial.println("%");
  } else if (strcmp(cmd, "+") == 0) {
    brightness = (brightness <= 90) ? brightness + 10 : 100;
    dialsOn = true;
    overrideLights = true;
  } else if (strcmp(cmd, "-") == 0) {
    brightness = (brightness >= 10) ? brightness - 10 : 0;
    overrideLights = true;
  } else if (strcmp(cmd, "+") == 0) {
    brightness = (brightness <= 90) ? brightness + 10 : 100;
    dialsOn = true;
    Serial.print("Brightness: ");
    Serial.print(brightness);
    Serial.println("%");
  } else if (strcmp(cmd, "-") == 0) {
    brightness = (brightness >= 10) ? brightness - 10 : 0;
    Serial.print("Brightness: ");
    Serial.print(brightness);
    Serial.println("%");
  } else if (strcmp(cmd, "BEAM") == 0) {
    highBeamOn = !highBeamOn;
    Serial.print("High Beam: ");
    Serial.println(highBeamOn ? "ON" : "OFF");
  } else if (strcmp(cmd, "LEFT") == 0) {
    indMode = (indMode == IND_LEFT_BIT) ? 0x00 : IND_LEFT_BIT;
    Serial.println(indMode ? "Left Indicator: ON" : "Indicators: OFF");
  } else if (strcmp(cmd, "RIGHT") == 0) {
    indMode = (indMode == IND_RIGHT_BIT) ? 0x00 : IND_RIGHT_BIT;
    Serial.println(indMode ? "Right Indicator: ON" : "Indicators: OFF");
  } else if (strcmp(cmd, "HAZ") == 0) {
    indMode = (indMode == (IND_LEFT_BIT | IND_RIGHT_BIT)) ? 0x00 : (IND_LEFT_BIT | IND_RIGHT_BIT);
    Serial.println(indMode ? "Hazards: ON" : "Indicators: OFF");
  } else if (strncmp(cmd, "RPM ", 4) == 0) {
    if (strcmp(cmd + 4, "AUTO") == 0) {
      overrideRpm = false;
      Serial.println("RPM: Sensor Auto");
    } else {
      overrideRpm = true;
      setRpm = (uint16_t)constrain(atoi(cmd + 4), 0, 8000);
      Serial.print("RPM Override: ");
      Serial.println(setRpm);
    }


  } else if (strncmp(cmd, "SPD ", 4) == 0) {
    // SPD n = mph (or SPD AUTO)
    if (strcmp(cmd + 4, "AUTO") == 0) {
      overrideSpeed = false;
      Serial.println("Speed: Sensor Auto");
    } else {
      int mph = constrain(atoi(cmd + 4), 0, 161);
      overrideSpeed = true;
      setSpeedKmh = (uint16_t)(((uint32_t)mph * 1609UL + 500UL) / 1000UL);
      Serial.print("Speed Override: ");
      Serial.print(mph);
      Serial.print(" mph (");
      Serial.print(setSpeedKmh);
      Serial.println(" km/h sent)");
    }
  } else if (strncmp(cmd, "SPDK ", 5) == 0) {
    // SPDK n = km/h, for comparison (or SPDK AUTO)
    if (strcmp(cmd + 5, "AUTO") == 0) {
      overrideSpeed = false;
      Serial.println("Speed: Sensor Auto");
    } else {
      overrideSpeed = true;
      setSpeedKmh = (uint16_t)constrain(atoi(cmd + 5), 0, 260);
      Serial.print("Speed Override (km/h): ");
      Serial.println(setSpeedKmh);
    }


  } else if (strncmp(cmd, "TEMP ", 5) == 0) {
    if (strcmp(cmd + 5, "AUTO") == 0) {
      overrideTemp = false;
      Serial.println("Temp: Sensor Auto");
    } else {
      overrideTemp = true;
      int tC = constrain(atoi(cmd + 5), -40, 140);
      setTempByte = (byte)constrain((int)((tC + 48.0) / 0.75), 0, 255);
      Serial.print("Temp Override (°C): ");
      Serial.println(tC);
    }
  } else if (strcmp(cmd, "HELP") == 0 || strcmp(cmd, "?") == 0) {
    printHelp();
  } else if (strcmp(cmd, "LIGHTS AUTO") == 0) {
    overrideLights = false;
    Serial.println("Dial Illumination: Physical Pin 6 Auto");
  } else if (strcmp(cmd, "LIGHTS") == 0 || strcmp(cmd, "DIALS") == 0) {
    overrideLights = true;
    dialsOn = !dialsOn;
    Serial.print("Dial Illumination (Manual Override): ");
    Serial.println(dialsOn ? "ON" : "OFF");
  } else if (strncmp(cmd, "DB ", 3) == 0) {
    dialsBits = (byte)strtol(cmd + 3, NULL, 16);
    Serial.print("dialsBits = 0x");
    Serial.println(dialsBits, HEX);
  } else if (strncmp(cmd, "BB ", 3) == 0) {
    beamBits = (byte)strtol(cmd + 3, NULL, 16);
    Serial.print("beamBits = 0x");
    Serial.println(beamBits, HEX);
  } 
  
   else if (strncmp(cmd, "A1A0 ", 5) == 0) {
    a1a0Mode = atoi(cmd + 5);
    Serial.print("a1a0Mode = "); Serial.println(a1a0Mode);
   }
  
  
  else {
    Serial.print("Unknown command: ");
    Serial.println(cmd);
  }
}
void printHelp() {
  Serial.println("\n=== VW PQ35 Cluster Controller ===");
  Serial.println("IGN        -> Toggle Ignition & Red Needles");
  Serial.println("LIGHTS      -> Manual Toggle Dials (or LIGHTS AUTO)");
  Serial.println("DIM 0-100  -> Set Backlight Brightness % (e.g. DIM 75)");
  Serial.println("+ / -      -> Step Brightness Up / Down 10%");
  Serial.println("BEAM       -> Toggle High Beam Icon");
  Serial.println("LEFT/RIGHT -> Toggle Indicators | HAZ -> Hazards");
  Serial.println("RPM   -> Set RPM (or RPM AUTO)");
  Serial.println("SPD n  -> Set Speed in mph (or SPD AUTO) | SPDK n -> km/h");
  Serial.println("TEMP  -> Set Coolant °C (or TEMP AUTO)");
  Serial.println("HELP       -> Show this menu\n");
}
// ============================================================================
// SETUP & MAIN LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);
  pinMode(RPM_PIN, INPUT_PULLUP);
  pinMode(SPEED_PIN, INPUT_PULLUP);
  pinMode(OIL_SENSOR_PIN, OUTPUT);
  pinMode(OIL_PRESS_PIN, INPUT);
  pinMode(HEADLIGHT_PIN, INPUT);  // Uses external 10k/4.7k voltage divider to GND
  attachInterrupt(digitalPinToInterrupt(RPM_PIN), onRpmPulse, FALLING);
  attachInterrupt(digitalPinToInterrupt(SPEED_PIN), onSpeedPulse, FALLING);
  while (CAN_OK != CAN.begin(MCP_ANY, CAN_500KBPS, CAN_CRYSTAL)) {
    Serial.println("CAN BUS init failed, retrying...");
    delay(200);
  }
  CAN.setMode(MCP_NORMAL);
  Serial.println("CAN BUS Ready (500kbps).");
  printHelp();
}
void loop() {
  unsigned long now = millis();
  // 1. Read Serial Commands (line-buffered using cmdBuf)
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
  // 2. Emulate G266 Oil Level/Temp PWM
  updateOilSensorSignal();
  // 3. Calculate Live Sensor Values (with timeout if engine/wheels stop)
  noInterrupts();
  unsigned long rPer = rpmPeriod;
  unsigned long lastR = lastRpmMicros;
  unsigned long sPer = speedPeriod;
  unsigned long lastS = lastSpeedMicros;
  interrupts();
  unsigned long nowMicros = micros();
  if (overrideRpm) {
    currentRpm = setRpm;
  } else if (rPer > 0 && (nowMicros - lastR) < 500000UL) {
    currentRpm = (uint16_t)(30000000UL / rPer);  // 2 pulses per rev (4-cyl)
  } else {
    currentRpm = 0;
  }
  if (overrideSpeed) {
    currentSpeedKmh = setSpeedKmh;
  } else if (sPer > 0 && (nowMicros - lastS) < 500000UL) {
    currentSpeedKmh = (uint16_t)(SPEED_CONST / sPer);
  } else {
    currentSpeedKmh = 0;
  }
  clusterTempByte = overrideTemp ? setTempByte : readCoolantTempByte();
  updateOilPressure(currentRpm);
  // 4. Send Fast CAN Frames every 20ms (RPM, Speed, Temp, ABS)
  if (now - prevTx20ms >= 20) {
    prevTx20ms = now;
    sendFastFrames(currentRpm, currentSpeedKmh, clusterTempByte);
  }
  // 5. Send Slow CAN Frames every 100ms (Illumination, Ignition, Indicators, Heartbeats)
  if (now - prevTx100ms >= 100) {
    prevTx100ms = now;
    sendSlowFrames();
  }
  // 6. Read Physical Headlight Input Pin (unless manually overridden via Serial)
  if (!overrideLights) {
    dialsOn = (digitalRead(HEADLIGHT_PIN) == HIGH);
  }
}