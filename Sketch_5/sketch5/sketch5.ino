#include <SPI.h>
#include <mcp_can.h>
#include <math.h>

// ============================================================================
// USER CONFIGURATION & CALIBRATION
// ============================================================================
const int SPI_CS_PIN  = 10;        // MCP2515 Chip Select pin
const byte CAN_CRYSTAL = MCP_16MHZ; // Change to MCP_16MHZ if crystal says 16.000

const int RPM_PIN     = 2;         // Hardware Interrupt 0 (4N35 Optocoupler output)
const int SPEED_PIN   = 3;         // Hardware Interrupt 1 (Hall/Proximity speed sensor)
const int TEMP_PIN    = A0;        // Analogue Input (NTC Thermistor voltage divider)
const int HEADLIGHT_PIN = 6;       // Physical headlight input (via 10k / 4.7k voltage divider from Terminal 58)

// Speed Calibration Constant (calculates km/h from pulse period in microseconds):
// - Use 724000UL  for VW Vanagon 8-pulse inline sender (185R14C tyres)
// - Use 1230000UL for 6-bolt CV joint pickup (185R14C tyres)
// - Use 1290000UL for 6-bolt CV joint pickup (215/65R16 tyres)
//
// Select ONE sensor profile by uncommenting it:
//   SENSOR_95VW9E731AA : 3-wire Hall-effect VSS (VW/Ford 95VW-9E731-AA).
//   (leave commented)  : use the fixed SPEED_CONST_MANUAL value above.
#define SENSOR_95VW9E731AA

#ifdef SENSOR_95VW9E731AA
  // Hall sender output: square wave, one pulse per tooth passing the sensor.
  // !! CALIBRATE THESE TWO VALUES for your gearbox/tyres (see notes below) !!
  const float SENSOR_PULSES_PER_WHEEL_REV = 1.0;   // cable-driven from hub: ~1 pulse per wheel rev (verify by roll test)
  const float WHEEL_CIRCUMFERENCE_M       = 2.05;  // rolling circumference in metres
  // km/h = (circumference_m * 3.6e6) / (pulses_per_rev * period_us)
  const unsigned long SPEED_CONST =
      (unsigned long)((WHEEL_CIRCUMFERENCE_M * 3600000.0f) / SENSOR_PULSES_PER_WHEEL_REV);
#else
  const unsigned long SPEED_CONST = 724000UL;
#endif

// Calibration tip: drive (or roll) exactly 100 m, count the pulses N printed
// on Serial, then pulses_per_wheel_rev = N * WHEEL_CIRCUMFERENCE_M / 100.
// Then fine-tune against GPS: SPEED_CONST_new = SPEED_CONST * (GPS_kmh / shown_kmh).

// Debounce scales with calibration: half the pulse period at 260 km/h, capped at 1500us.
// (A fixed 1500us would cap the readout on a wheel-mounted ring with many teeth.)
const unsigned long SPEED_DEBOUNCE_US =
    (SPEED_CONST / 260UL / 2UL) > 1500UL ? 1500UL : (SPEED_CONST / 260UL / 2UL);

// Moving-average filter length for the Hall pulse period (smooths low-speed jitter)
const byte SPEED_AVG_SAMPLES = 4;

// Coolant Thermistor Parameters (2.2k ohm pull-up resistor to 5V)
const float PULLUP_RESISTOR = 2200.0; // Fixed resistor value in Ohms
const float NTC_R25         = 2500.0; // Sensor resistance at 25°C (2500 for standard VW/Bosch)
const float NTC_BETA        = 3950.0; // Thermistor Beta coefficient

// ============================================================================
// GLOBAL VARIABLES
// ============================================================================
MCP_CAN CAN(SPI_CS_PIN);

volatile unsigned long lastRpmMicros   = 0;
volatile unsigned long rpmPeriod       = 0;
volatile unsigned long lastSpeedMicros = 0;
volatile unsigned long speedPeriod     = 0;
volatile unsigned long speedPulseCount = 0; // total pulses (for calibration)
unsigned long lastPrintedPulses        = 0;
unsigned long prevSerial               = 0;
float smoothedSpeedKmh                 = 0.0;

unsigned long prevTx10ms  = 0;
unsigned long prevTx20ms  = 0;
unsigned long prevTx100ms = 0;

uint16_t currentRpm      = 0;
uint16_t currentSpeedKmh = 0;
byte clusterTempByte     = 0xB8; // Default ~90°C

// ---- Illumination & Ignition State ----
bool ignitionOn     = true;   // Start with ignition ON so needles light up immediately
bool dialsOn        = false;  // Controlled automatically by HEADLIGHT_PIN unless overridden
uint8_t brightness  = 0x64;   // 100% brightness (0x00 to 0x64)
bool overrideLights = false;  // True when set manually via Serial (LIGHTS / DIM / + / -)
bool highBeamOn     = false;
bool calPrintOn     = true;   // Once-per-second speed/pulse readout (toggle with CAL)
uint8_t absCounter  = 0;      // Rolling alive counter for 0x1A0

// CAN speed scaling for the dial (raw = km/h * scale). 123 is the value from DashControl_w_Lights.ino.
// If the needle reads high/low against GPS, tune this (NOT SPEED_CONST, which is the sensor calibration).
const uint32_t SPEED_CAN_SCALE = 123;

const bool IND_FLASH = true;  // true = blink (~1.2 Hz), false = solid
const byte indByteIdx   = 0;  // Byte index in 0x470 for indicators
const byte IND_LEFT_BIT  = 0x01;
const byte IND_RIGHT_BIT = 0x02;
byte indMode = 0x00;          // 0x00 = Off, 0x01 = Left, 0x02 = Right, 0x03 = Hazards

byte comfortBase[8] = {0x00, 0x00, 0x64, 0x00, 0x00, 0x00, 0x00, 0x00}; // 0x470 template

// ---- Serial command buffer ----
const byte CMD_BUF_LEN = 24;
char cmdBuf[CMD_BUF_LEN];
byte cmdLen = 0;

// ============================================================================
// INTERRUPT SERVICE ROUTINES (ISRs)
// ============================================================================
void onRpmPulse() {
  unsigned long now = micros();
  unsigned long diff = now - lastRpmMicros;
  // 3000us debounce (~10,000 RPM ceiling for 4-cyl single coil)
  if (diff > 3000) {
    rpmPeriod = diff;
    lastRpmMicros = now;
  }
}

void onSpeedPulse() {
  unsigned long now = micros();
  unsigned long diff = now - lastSpeedMicros;
  // 1500us debounce to block electrical noise (min period at 260 km/h is far above this)
  if (diff > SPEED_DEBOUNCE_US) {
    speedPeriod = diff;
    lastSpeedMicros = now;
    speedPulseCount++;
  }
}

// ============================================================================
// HELPER FUNCTIONS
// ============================================================================
byte readCoolantCanByte() {
  int adc = analogRead(TEMP_PIN);

  // Fallback to 90°C if sensor is open-circuit or shorted during bench test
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

// ----------------------------------------------------------------------------
// Ignition wake-up, dial/needle illumination, high beam & indicators
// ----------------------------------------------------------------------------
void sendLightingFrames() {
  // Blinking indicator state (~1.2 Hz: 400ms ON, 400ms OFF)
  byte activeInd = 0x00;
  if (indMode) {
    bool blinkOn = !IND_FLASH || ((millis() / 400) % 2 == 0);
    if (blinkOn) activeInd = indMode;
  }

  // 1. Powertrain Ignition Wake-Up (ID 0x271) -> wakes cluster & illuminates needles
  byte ign271[4] = {(byte)(ignitionOn ? 0x01 : 0x00), 0x00, 0x00, 0x00};
  CAN.sendMsgBuf(0x271, 0, 4, ign271);
  delayMicroseconds(250);

  // 2. Legacy PQ35 Ignition Frame (ID 0x575) -> required by early 2004-2006 clusters
  byte ign575[4] = {(byte)(ignitionOn ? 0x01 : 0x00), 0x00, 0x00, 0x00};
  CAN.sendMsgBuf(0x575, 0, 4, ign575);
  delayMicroseconds(250);

  // 3. Comfort / Backlight / Indicators (ID 0x470) - Byte 2 = backlight level
  byte comfortMsg[8];
  memcpy(comfortMsg, comfortBase, 8);
  comfortMsg[2] = dialsOn ? brightness : 0x00;
  comfortMsg[indByteIdx] |= activeInd;
  CAN.sendMsgBuf(0x470, 0, 8, comfortMsg);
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
  // Byte 0: 0x05 = sidelights/dials ON, 0x0F = high beam ON
  byte beamByte = 0x00;
  if (dialsOn) beamByte |= 0x05;
  if (highBeamOn) beamByte |= 0x0F;
  byte lightsMsg[8] = {beamByte, 0x00, activeInd, 0x00, 0x00, 0x00, 0x00, 0x00};
  CAN.sendMsgBuf(0x531, 0, 8, lightsMsg);
  delayMicroseconds(250);
}

// ----------------------------------------------------------------------------
// Serial command processor
// ----------------------------------------------------------------------------
void printHelp() {
  Serial.println("\n=== VW PQ35 Cluster Controller ===");
  Serial.println("IGN         -> Toggle ignition & needle lighting");
  Serial.println("LIGHTS      -> Manual toggle dial lighting | LIGHTS AUTO -> follow headlight pin");
  Serial.println("DIM 0-100   -> Set backlight brightness % (e.g. DIM 75)");
  Serial.println("+ / -       -> Step brightness up / down 10%");
  Serial.println("BEAM        -> Toggle high beam icon");
  Serial.println("LEFT/RIGHT  -> Toggle indicators | HAZ -> hazards");
  Serial.println("CAL         -> Toggle 1 Hz speed/pulse readout");
  Serial.println("HELP        -> Show this menu\n");
}

void processCommand(char* cmd) {
  int len = strlen(cmd);
  while (len > 0 && (cmd[len - 1] == ' ' || cmd[len - 1] == '\r' || cmd[len - 1] == '\n')) {
    cmd[--len] = '\0';
  }
  if (len == 0) return;
  for (int i = 0; i < len; i++) cmd[i] = toupper(cmd[i]);

  if (strcmp(cmd, "IGN") == 0) {
    ignitionOn = !ignitionOn;
    Serial.print("Ignition & Needles: ");
    Serial.println(ignitionOn ? "ON" : "OFF");
  } else if (strcmp(cmd, "LIGHTS AUTO") == 0) {
    overrideLights = false;
    Serial.println("Dial Illumination: following headlight pin (auto)");
  } else if (strcmp(cmd, "LIGHTS") == 0 || strcmp(cmd, "DIALS") == 0) {
    overrideLights = true;
    dialsOn = !dialsOn;
    Serial.print("Dial Illumination (manual): ");
    Serial.println(dialsOn ? "ON" : "OFF");
  } else if (strncmp(cmd, "DIM ", 4) == 0) {
    brightness = (uint8_t)constrain(atoi(cmd + 4), 0, 100);
    overrideLights = true;
    dialsOn = (brightness > 0);
    Serial.print("Brightness: ");
    Serial.print(brightness);
    Serial.println("%");
  } else if (strcmp(cmd, "+") == 0) {
    brightness = (brightness <= 90) ? brightness + 10 : 100;
    overrideLights = true;
    dialsOn = true;
    Serial.print("Brightness: ");
    Serial.print(brightness);
    Serial.println("%");
  } else if (strcmp(cmd, "-") == 0) {
    brightness = (brightness >= 10) ? brightness - 10 : 0;
    overrideLights = true;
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
  } else if (strcmp(cmd, "CAL") == 0) {
    calPrintOn = !calPrintOn;
    Serial.print("Calibration readout: ");
    Serial.println(calPrintOn ? "ON" : "OFF");
  } else if (strcmp(cmd, "HELP") == 0 || strcmp(cmd, "?") == 0) {
    printHelp();
  } else {
    Serial.print("Unknown command: ");
    Serial.println(cmd);
  }
}

// ----------------------------------------------------------------------------
// Fast frames: RPM, speed, coolant temp and the ABS (0x1A0) alive heartbeat.
// Without a valid 0x1A0 the cluster flags ABS and the red brake (!) symbol.
// ----------------------------------------------------------------------------
void sendFastFrames(uint16_t rpm, uint16_t speedKmh, byte tempByte) {
  // 1. Engine RPM (ID 0x280)
  uint16_t rawRpm = rpm * 4;
  byte rpmMsg[8] = {
    0x49, 0x0E,
    (byte)(rawRpm & 0xFF), (byte)(rawRpm >> 8),
    0x0E, 0x00, 0x1B, 0x0E
  };
  CAN.sendMsgBuf(0x280, 0, 8, rpmMsg);
  delayMicroseconds(250);

  // 2. Vehicle Speed (ID 0x5A0)
  uint16_t rawSpeed = (uint16_t)((uint32_t)speedKmh * SPEED_CAN_SCALE);
  byte speedMsg[8] = {
    0xFF,
    (byte)(rawSpeed & 0xFF), (byte)(rawSpeed >> 8),
    0x00, 0x00, 0x00, 0x00, 0xAD
  };
  CAN.sendMsgBuf(0x5A0, 0, 8, speedMsg);
  delayMicroseconds(250);

  // 3. Coolant Temp (ID 0x288)
  byte tempMsg[8] = {0x00, tempByte, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  CAN.sendMsgBuf(0x288, 0, 8, tempMsg);
  delayMicroseconds(250);

  // 4. ABS Heartbeat (ID 0x1A0): speed, rolling counter and XOR checksum
  byte absMsg[8] = {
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
  for (byte i = 0; i < 7; i++) chk ^= absMsg[i];
  absMsg[7] = chk;
  CAN.sendMsgBuf(0x1A0, 0, 8, absMsg);
  absCounter = (absCounter + 1) & 0x0F;
  delayMicroseconds(250);
}

// Module heartbeats that keep fault lamps off
void sendFaultClearFrames() {
  byte airbagMsg[8] = {0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // 0x050 Airbag & seatbelt
  byte epsMsg[8]    = {0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // 0x3D0 Power steering
  byte zeroMsg[8]   = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // 0x480 engine, 0x2A0 TPMS, 0x540 gearbox

  CAN.sendMsgBuf(0x050, 0, 8, airbagMsg);
  delayMicroseconds(250);
  CAN.sendMsgBuf(0x3D0, 0, 8, epsMsg);
  delayMicroseconds(250);
  CAN.sendMsgBuf(0x480, 0, 8, zeroMsg);
  delayMicroseconds(250);
  CAN.sendMsgBuf(0x2A0, 0, 8, zeroMsg);
  delayMicroseconds(250);
  CAN.sendMsgBuf(0x540, 0, 8, zeroMsg);
  delayMicroseconds(250);
}

void needleSweep() {
  const uint16_t maxRpm = 7000;      // Peak tachometer sweep value
  const uint16_t maxSpeedKmh = 225;  // Peak speedometer sweep value (~140 MPH)
  const int steps = 50;              // Smoothness of the sweep (50 steps * 15ms = 0.75s each way)

  // Brief pause to allow cluster LCD and stepper motors to boot on ignition
  delay(250);

  // Sweep UP (0 to Max) and DOWN (Max to 0)
  for (int pass = 0; pass < 2; pass++) {
    for (int i = 0; i <= steps; i++) {
      int stepIndex = (pass == 0) ? i : (steps - i);

      uint16_t sweepRpm = map(stepIndex, 0, steps, 0, maxRpm);
      uint16_t sweepSpeed = map(stepIndex, 0, steps, 0, maxSpeedKmh);
      // Sweep coolant temp from 50°C to 130°C and back
      float sweepTempC = map(stepIndex, 0, steps, 50, 130);
      byte sweepTempByte = (byte)((sweepTempC + 48.0) / 0.75);

      // 1. RPM, speed, coolant temp and ABS heartbeat (same frames as normal running)
      sendFastFrames(sweepRpm, sweepSpeed, sweepTempByte);

      // 2. Keep airbag, ABS, EPS, engine, TPMS and gearbox warnings silent
      sendFaultClearFrames();

      // 5. Ignition wake-up + dial/needle lighting (keeps needles lit during the sweep)
      sendLightingFrames();

      delay(15); // 15ms per step (~1.5 seconds total sweep duration)
    }
  }
}

// ============================================================================
// SETUP
// ============================================================================
void setup() {
  Serial.begin(115200);

  pinMode(RPM_PIN, INPUT_PULLUP);
  pinMode(SPEED_PIN, INPUT_PULLUP);
  pinMode(HEADLIGHT_PIN, INPUT); // External 10k/4.7k divider to GND
  // (Interrupts are attached after the needle sweep, below)

  while (CAN_OK != CAN.begin(MCP_ANY, CAN_500KBPS, CAN_CRYSTAL)) {
    Serial.println("MCP2515 init failed, retrying...");
    delay(100);
  }
  CAN.setMode(MCP_NORMAL);
  Serial.println("CAN BUS Ready (500kbps).");

  // Take the initial dial-lighting state from the headlight pin before the sweep
  dialsOn = (digitalRead(HEADLIGHT_PIN) == HIGH);

  // Perform power-up gauge staging sweep
  needleSweep();

  // Enable live engine & speed sensor interrupts after sweep finishes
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

  // 0a. Read serial commands (line-buffered)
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

  // 0b. Physical headlight input drives dial lighting (unless overridden via Serial)
  if (!overrideLights) {
    dialsOn = (digitalRead(HEADLIGHT_PIN) == HIGH);
  }

  // 1. High-Priority Powertrain Frame every 10ms (Engine RPM)
  if (nowMillis - prevTx10ms >= 10) {
    prevTx10ms = nowMillis;

    noInterrupts();
    unsigned long rPeriod = rpmPeriod;
    unsigned long rLast   = lastRpmMicros;
    interrupts();

    // Zero RPM if engine stalls (no ignition pulse for > 500ms)
    if ((nowMicros - rLast > 500000UL) || (rPeriod == 0)) {
      currentRpm = 0;
    } else {
      // 4-cylinder 4-stroke single coil = 2 pulses per rev = 30,000,000 us/min
      unsigned long calcRpm = 30000000UL / rPeriod;
      currentRpm = (calcRpm > 8000) ? 8000 : (uint16_t)calcRpm;
    }

    // (RPM is transmitted with the other fast frames in sendFastFrames, below)
  }

  // 2. Speed, Coolant & ABS Alive Frames every 20ms
  if (nowMillis - prevTx20ms >= 20) {
    prevTx20ms = nowMillis;

    noInterrupts();
    unsigned long sPeriod = speedPeriod;
    unsigned long sLast   = lastSpeedMicros;
    interrupts();

    // Zero speed if stationary (no wheel pulse for > 2.5 seconds).
    // Longer than before because at ~1 pulse/rev the gap between pulses is large at low speed
    // (about 2.0 m / 2.5 s = 2.9 km/h is the slowest speed shown).
    if ((nowMicros - sLast > 2500000UL) || (sPeriod == 0)) {
      smoothedSpeedKmh = 0.0;
      currentSpeedKmh = 0;
    } else {
      float rawKmh = (float)SPEED_CONST / (float)sPeriod;
      if (rawKmh > 260.0) rawKmh = 260.0;
      // Exponential smoothing (equivalent to a SPEED_AVG_SAMPLES-length average)
      smoothedSpeedKmh += (rawKmh - smoothedSpeedKmh) / (float)SPEED_AVG_SAMPLES;
      currentSpeedKmh = (uint16_t)(smoothedSpeedKmh + 0.5);
    }

    // RPM (0x280), Speed (0x5A0), Coolant (0x288) and ABS heartbeat (0x1A0)
    sendFastFrames(currentRpm, currentSpeedKmh, clusterTempByte);
  }

  // Serial speed/pulse readout once per second (for calibration)
  if (nowMillis - prevSerial >= 1000) {
    prevSerial = nowMillis;
    if (calPrintOn) {
    noInterrupts();
    unsigned long pulses = speedPulseCount;
    interrupts();
    Serial.print("Speed: ");
    Serial.print(currentSpeedKmh);
    Serial.print(" km/h  Pulses/s: ");
    Serial.print(pulses - lastPrintedPulses);
    Serial.print("  Total pulses: ");
    Serial.println(pulses);
    lastPrintedPulses = pulses;
    }
  }

  // 3. Slow Sensor Sampling & Warning Suppression every 100ms
  if (nowMillis - prevTx100ms >= 100) {
    prevTx100ms = nowMillis;

    clusterTempByte = readCoolantCanByte();

    // Fault-clearing heartbeats: airbag, EPS, engine, TPMS, gearbox
    sendFaultClearFrames();

    // Ignition wake-up, dial/needle lighting, high beam & indicators (0x271/0x575/0x470/0x635/0x531)
    sendLightingFrames();
  }
}