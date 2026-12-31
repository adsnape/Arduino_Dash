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

      // 1. Send RPM (ID 0x280)
      uint16_t rawRpm = sweepRpm * 4;
      byte rpmMsg[8] = {
        0x00, 0x00,
        (byte)(rawRpm & 0xFF), (byte)(rawRpm >> 8),
        0x00, 0x00, 0x00, 0x00
      };
      CAN.sendMsgBuf(0x280, 0, 8, rpmMsg);

      // 2. Send Speed (ID 0x5A0)
      uint16_t rawSpeed = sweepSpeed * 135;
      byte speedMsg[8] = {
        0x00,
        (byte)(rawSpeed & 0xFF), (byte)(rawSpeed >> 8),
        0x00, 0x00, 0x00, 0x00, 0x00
      };
      CAN.sendMsgBuf(0x5A0, 0, 8, speedMsg);

      // 3. Send Coolant Temp (ID 0x288)
      byte tempMsg[8] = {0x00, sweepTempByte, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
      CAN.sendMsgBuf(0x288, 0, 8, tempMsg);

      // 4. Keep Airbag & ABS silent + Backlight ON
      byte zeroMsg[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
      CAN.sendMsgBuf(0x050, 0, 8, zeroMsg);
      CAN.sendMsgBuf(0x320, 0, 8, zeroMsg);

      byte comfortMsg[8] = {0x00, 0x00, 0x64, 0x00, 0x00, 0x00, 0x00, 0x00};
      CAN.sendMsgBuf(0x470, 0, 8, comfortMsg);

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
  // (Interrupts are attached after the needle sweep, below)

  while (CAN_OK != CAN.begin(MCP_ANY, CAN_500KBPS, CAN_CRYSTAL)) {
    Serial.println("MCP2515 init failed, retrying...");
    delay(100);
  }
  CAN.setMode(MCP_NORMAL);

  // Perform power-up gauge staging sweep
  needleSweep();

  // Enable live engine & speed sensor interrupts after sweep finishes
  pinMode(RPM_PIN, INPUT_PULLUP);
  pinMode(SPEED_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(RPM_PIN), onRpmPulse, FALLING);
  attachInterrupt(digitalPinToInterrupt(SPEED_PIN), onSpeedPulse, FALLING);
}

// ============================================================================
// MAIN LOOP
// ============================================================================
void loop() {
  unsigned long nowMillis = millis();
  unsigned long nowMicros = micros();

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

    uint16_t rawRpm = currentRpm * 4;
    // Byte 0 = 0x49 (engine running status flag to suppress alternator warning)
    byte rpmMsg[8] = {
      0x49, 
      0x00, 
      (byte)(rawRpm & 0xFF), 
      (byte)(rawRpm >> 8), 
      0x00, 0x00, 0x00, 0x00
    };
    CAN.sendMsgBuf(0x280, 0, 8, rpmMsg);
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

    // Vehicle Speed (ID 0x5A0) - cluster converts km/h internally for MPH dial
    uint16_t rawSpeed = currentSpeedKmh * 135;
    byte speedMsg[8] = {
      0x00, 
      (byte)(rawSpeed & 0xFF), 
      (byte)(rawSpeed >> 8), 
      0x00, 0x00, 0x00, 0x00, 0x00
    };
    CAN.sendMsgBuf(0x5A0, 0, 8, speedMsg);

    // Coolant Temperature (ID 0x288)
    byte tempMsg[8] = {0x00, clusterTempByte, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    CAN.sendMsgBuf(0x288, 0, 8, tempMsg);

    // Steering/ABS Alive heartbeat (ID 0x320) to silence brake/ABS chime
    byte absMsg[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    CAN.sendMsgBuf(0x320, 0, 8, absMsg);
  }

  // Serial speed/pulse readout once per second (for calibration)
  if (nowMillis - prevSerial >= 1000) {
    prevSerial = nowMillis;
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

  // 3. Slow Sensor Sampling & Warning Suppression every 100ms
  if (nowMillis - prevTx100ms >= 100) {
    prevTx100ms = nowMillis;

    clusterTempByte = readCoolantCanByte();

    // Clear Airbag Warning (ID 0x050)
    byte airbagMsg[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    CAN.sendMsgBuf(0x050, 0, 8, airbagMsg);

    // Illumination / Backlight level (ID 0x470 - Byte 2 = 0x64 for 100% brightness)
    byte comfortMsg[8] = {0x00, 0x00, 0x64, 0x00, 0x00, 0x00, 0x00, 0x00};
    CAN.sendMsgBuf(0x470, 0, 8, comfortMsg);
  }
}