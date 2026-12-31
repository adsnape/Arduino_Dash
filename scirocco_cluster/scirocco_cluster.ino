/*
  VW Scirocco Mk3 / Golf Mk5 (PQ35) instrument cluster driver - Arduino Uno + MCP2515
  Cluster: 1K8920974A / 1K0920963D

  Wiring (Uno <-> MCP2515): CS=D10, SI=D11, SO=D12, SCK=D13, INT=D2 (unused here),
  VCC=5V, GND. MCP2515 CAN-H/CAN-L -> cluster CAN-H/CAN-L.
  Fuel level: PQ clusters read a resistive sender, NOT CAN. This sketch drives an
  X9C102 digital pot (CS=D7, INC=D8, U/D=D9) wired in place of the sender.
  Oil level/temp (G266): D4 -> Cluster Pin 26 (36-pin) or Pin 11 (32-pin Scirocco).

  Serial commands (115200 baud, newline terminated):
    r<rpm>   engine speed, e.g. r2500
    v<kmh>   road speed,   e.g. v50
    t<degC>  coolant temp, e.g. t90
    f<pct>   fuel level 0..100
    l / R / h / x   left / right / hazard / indicators off
    b0 / b1  high beam off / on
    k<0-100> backlight level
*/

#include <SPI.h>
#include <mcp_can.h>

// ---------------- Hardware config ----------------
#define CAN_CS_PIN        10
#define CAN_CRYSTAL       MCP_8MHZ     // CHECK the crystal on your module: 8.000 -> MCP_8MHZ, 16.000 -> MCP_16MHZ
#define CAN_SPEED         CAN_500KBPS  // PQ35 powertrain CAN

#define POT_CS_PIN        7
#define POT_INC_PIN       8
#define POT_UD_PIN        9
#define POT_STEPS         100          // X9C102 has 100 wiper steps
// TUNE: which wiper steps give "empty" and "full" on your cluster's fuel gauge.
#define FUEL_STEP_EMPTY   0
#define FUEL_STEP_FULL    99

#define OIL_SENSOR_PIN    4            // D4 -> Cluster G266 oil level/temp input
#define OIL_INVERT_OUTPUT false        // Set true ONLY if using an inverting NPN 12V level-shifter

// ---------------- State ----------------
struct ClusterState {
  uint16_t rpm        = 0;
  uint16_t speedKmh   = 0;
  int16_t  coolantC   = 90;
  uint8_t  fuelPct    = 50;
  uint8_t  turn       = 0;   // 0 off, 1 left, 2 right, 3 hazard
  bool     highBeam   = false;
  uint8_t  backlight  = 60;
} st;

MCP_CAN CAN0(CAN_CS_PIN);

// ---------------- Signal encoders ----------------

// 0x280 Engine RPM  [CONFIRMED-ELSEWHERE: Up!, Polo 6R, VAG forum]
// raw = rpm * 4, little-endian in bytes 2..3. Other bytes copied from the Up! project.
void sendRPM() {
  uint16_t raw = st.rpm * 4U;
  uint8_t d[8] = {0x49, 0x0E, (uint8_t)(raw & 0xFF), (uint8_t)(raw >> 8), 0x0E, 0x00, 0x1B, 0x0E};
  CAN0.sendMsgBuf(0x280, 0, 8, d);
}

// 0x5A0 Speed  [UNVERIFIED for PQ35]
#define SPEED_FRAME_ID    0x5A0
#define SPEED_RAW_PER_KMH 148UL
void sendSpeed() {
  uint16_t raw = (uint16_t)(st.speedKmh * SPEED_RAW_PER_KMH);
  uint8_t d[8] = {0xFF, (uint8_t)(raw & 0xFF), (uint8_t)(raw >> 8), 0x00, 0x00, 0x00, 0x00, 0xAD};
  CAN0.sendMsgBuf(SPEED_FRAME_ID, 0, 8, d);
}

// 0x288 Coolant temperature, byte 1  [UNVERIFIED]
struct TempPoint { int16_t c; uint8_t raw; };
const TempPoint TEMP_MAP[] = {
  {  50, 130 },
  {  90, 170 },   // TODO: needle should sit mid-scale around here; verify
  {  91, 207 },
  { 130, 240 },
};
uint8_t tempToRaw(int16_t c) {
  const uint8_t n = sizeof(TEMP_MAP) / sizeof(TEMP_MAP[0]);
  if (c <= TEMP_MAP[0].c) return TEMP_MAP[0].raw;
  for (uint8_t i = 1; i < n; i++) {
    if (c <= TEMP_MAP[i].c) {
      int16_t span = TEMP_MAP[i].c - TEMP_MAP[i - 1].c;
      int16_t off  = c - TEMP_MAP[i - 1].c;
      int16_t dr   = (int16_t)TEMP_MAP[i].raw - TEMP_MAP[i - 1].raw;
      return TEMP_MAP[i - 1].raw + (int32_t)dr * off / span;
    }
  }
  return TEMP_MAP[n - 1].raw;
}
void sendCoolant() {
  uint8_t d[8] = {0x00, tempToRaw(st.coolantC), 0, 0, 0, 0, 0, 0};
  CAN0.sendMsgBuf(0x288, 0, 8, d);
}

// 0x531 Lights: high beam + turn signals  [UNVERIFIED]
void sendLights() {
  uint8_t turnBits = 0;
  switch (st.turn) { case 1: turnBits = 0b001; break; case 2: turnBits = 0b110; break; case 3: turnBits = 0b111; break; }
  uint8_t d[8] = { (uint8_t)(st.highBeam ? 0x0F : 0x00), 0x00, turnBits, 0, 0, 0, 0, 0 };
  CAN0.sendMsgBuf(0x531, 0, 8, d);
}

// 0x1A0 ABS / ESP status (clears flashing red (!) brake light + 3 beeps)

/// 0x1A0 ABS / ESP (call every 20 ms)
void sendABS() {
  uint16_t raw = (uint16_t)(st.speedKmh * SPEED_RAW_PER_KMH);
  uint8_t d[8] = {0x18, (uint8_t)(raw & 0xFF), (uint8_t)(raw >> 8), 0x00, 0xFE, 0xFE, 0x00, 0xFF};
  CAN0.sendMsgBuf(0x1A0, 0, 8, d);
}

// Corrected Airbag & Body frames + EPS, Engine/EPC, TPMS, Gearbox (call every 100 ms)
void sendClearFaults() {
  uint8_t airbag[8] = {0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // 0x050: Airbag + Seatbelt off
  uint8_t eps[8]    = {0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // 0x3D0: Power Steering off
  uint8_t engine[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // 0x480: EPC / MIL / DPF off
  uint8_t body[8]   = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // 0x470: Battery / Bulb / Doors off
  uint8_t tpms[8]   = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // 0x2A0: Tyre Pressure off
  uint8_t trans[8]  = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // 0x540: Gearbox off

  CAN0.sendMsgBuf(0x050, 0, 8, airbag);
  CAN0.sendMsgBuf(0x3D0, 0, 8, eps);
  CAN0.sendMsgBuf(0x480, 0, 8, engine);
  CAN0.sendMsgBuf(0x470, 0, 8, body);
  CAN0.sendMsgBuf(0x2A0, 0, 8, tpms);
  CAN0.sendMsgBuf(0x540, 0, 8, trans);
}


// 0x635 Backlight  [UNVERIFIED] byte 1 = 0..100
void sendBacklight() {
  uint8_t d[8] = {0x00, st.backlight, 0, 0, 0, 0, 0, 0};
  CAN0.sendMsgBuf(0x635, 0, 8, d);
}

// ---------------- G266 Oil Level/Temp PWM Emulator ----------------
const unsigned long OIL_PULSE_DURATIONS[4] = {50, 10, 10, 15};
const uint8_t       OIL_PULSE_STATES[4]    = {HIGH, LOW, HIGH, LOW};
uint8_t             oilStep                = 0;
unsigned long       lastOilStepTime        = 0;

void oilSensorBegin() {
  pinMode(OIL_SENSOR_PIN, OUTPUT);
  digitalWrite(OIL_SENSOR_PIN, OIL_INVERT_OUTPUT ? LOW : HIGH);
  lastOilStepTime = millis();
}

void updateOilSensorSignal() {
  unsigned long now = millis();
  if (now - lastOilStepTime >= OIL_PULSE_DURATIONS[oilStep]) {
    lastOilStepTime = now;
    oilStep = (oilStep + 1) % 4;

    uint8_t state = OIL_PULSE_STATES[oilStep];
    if (OIL_INVERT_OUTPUT) {
      state = (state == HIGH) ? LOW : HIGH;
    }
    digitalWrite(OIL_SENSOR_PIN, state);
  }
}

// ---------------- Fuel level (resistive, via X9C102) ----------------
int8_t potPos = -1;  // unknown until homed

void potStep(bool up) {
  digitalWrite(POT_UD_PIN, up ? HIGH : LOW);
  digitalWrite(POT_INC_PIN, HIGH);
  delayMicroseconds(5);
  digitalWrite(POT_INC_PIN, LOW);   // wiper moves on the falling edge
  delayMicroseconds(5);
}
void potBegin() {
  pinMode(POT_CS_PIN, OUTPUT); pinMode(POT_INC_PIN, OUTPUT); pinMode(POT_UD_PIN, OUTPUT);
  digitalWrite(POT_CS_PIN, LOW);
  for (uint8_t i = 0; i < POT_STEPS + 5; i++) potStep(false);  // home to 0
  digitalWrite(POT_CS_PIN, HIGH);   // INC is low here, so nothing is stored to the pot's EEPROM
  potPos = 0;
}
void potSetFuel(uint8_t pct) {
  int target = FUEL_STEP_EMPTY + ((long)(FUEL_STEP_FULL - FUEL_STEP_EMPTY) * pct) / 100;
  if (target == potPos) return;
  digitalWrite(POT_CS_PIN, LOW);
  while (potPos < target) { potStep(true);  potPos++; }
  while (potPos > target) { potStep(false); potPos--; }
  digitalWrite(POT_CS_PIN, HIGH);
}

// ---------------- Serial command parser ----------------
char line[16]; uint8_t lineLen = 0;

void handleLine() {
  if (lineLen == 0) return;
  line[lineLen] = 0;
  long v = atol(line + 1);
  switch (line[0]) {
    case 'r': st.rpm      = constrain(v, 0, 7000);   break;
    case 'v': st.speedKmh = constrain(v, 0, 300);    break;
    case 't': st.coolantC = constrain(v, 40, 130);   break;
    case 'f': st.fuelPct  = constrain(v, 0, 100); potSetFuel(st.fuelPct); break;
    case 'k': st.backlight= constrain(v, 0, 100);    break;
    case 'l': st.turn = 1; break;
    case 'R': st.turn = 2; break;
    case 'h': st.turn = 3; break;
    case 'x': st.turn = 0; break;
    case 'b': st.highBeam = (v != 0); break;
    default: Serial.println(F("? r v t f k l R h x b"));
  }
  Serial.print(F("rpm=")); Serial.print(st.rpm);
  Serial.print(F(" kmh=")); Serial.print(st.speedKmh);
  Serial.print(F(" temp=")); Serial.print(st.coolantC);
  Serial.print(F(" fuel=")); Serial.println(st.fuelPct);
}

void pollSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { handleLine(); lineLen = 0; }
    else if (lineLen < sizeof(line) - 1) line[lineLen++] = c;
  }
}

// ---------------- Main ----------------
void setup() {
  Serial.begin(115200);
  if (CAN0.begin(MCP_ANY, CAN_SPEED, CAN_CRYSTAL) != CAN_OK) {
    Serial.println(F("MCP2515 init FAILED - check wiring and CAN_CRYSTAL (8 vs 16 MHz)"));
    while (1) {}
  }
  CAN0.setMode(MCP_NORMAL);
  potBegin();
  potSetFuel(st.fuelPct);
  oilSensorBegin();
  Serial.println(F("Cluster driver ready"));
}

uint32_t t20, t100, t200;
void loop() {
  pollSerial();
  updateOilSensorSignal();

  uint32_t now = millis();
  if (now - t20 >= 20) {      // fast frames (50 Hz)
    t20 = now;
    sendRPM();
    sendSpeed();
    sendCoolant();
    sendABS();
  }
  if (now - t100 >= 100) {    // medium frames (10 Hz)
    t100 = now;
    sendLights();
    sendClearFaults();
  }
  if (now - t200 >= 200) {    // slow frames (5 Hz)
    t200 = now;
 
    sendBacklight();
  }
    if (now - t20 >= 20) {      // fast frames (50 Hz)
    t20 = now;
    sendRPM();
    sendSpeed();
    sendCoolant();
    sendABS();                // <--- Add this line
  }

}
