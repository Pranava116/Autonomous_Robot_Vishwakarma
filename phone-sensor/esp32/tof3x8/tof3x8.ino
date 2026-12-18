// MINUSZERO sensor ESP32: 8x8 ToF (front) + 3 VL53L0X (left, right, back).
//
// Wiring (breadboard rows, holes a-e of a row are connected):
//   row 10 = 3V3 : ESP 3V3, 8x8 3V3, left VIN, right VIN, back VIN
//   row 12 = GND : ESP GND, 8x8 GND, left GND, right GND, back GND
//   row 14 = SDA : ESP D21, left SDA, right SDA, back SDA
//   row 16 = SCL : ESP D22, left SCL, right SCL, back SCL
//   direct      : 8x8 SDA -> D18, 8x8 SCL -> D19
//                 XSHUT left -> D25, right -> D26, back -> D27
//   STOP line   : D23 here -> motor ESP P27 (+ GND to GND)
//
// Libraries: "VL53L0X" by Pololu, "SparkFun VL53L5CX Arduino Library"
// Output (115200 baud):
//   T,<ms>,<left>,<right>,<back>,<safe>      mm; 0 = nothing in range, -1 = sensor error
//   Z,<ms>,<64 values>                        8x8 in mm, row by row, row 0 = top of the view,
//                                             column 0 = left of the view; -1 = no valid target
//   lines starting with # are info
#include <Wire.h>
#include <VL53L0X.h>
#include <SparkFun_VL53L5CX_Library.h>

// ---------- small sensors
const int N = 3;
const int XSHUT[N] = {25, 26, 27};
const uint8_t ADDR[N] = {0x30, 0x31, 0x32};
const char* NAME[N] = {"left", "right", "back"};
VL53L0X s[N];
bool ok[N];
int d[N] = {-1, -1, -1};

// ---------- 8x8
SparkFun_VL53L5CX imager;
VL53L5CX_ResultsData zd;
bool ok8 = false;
int z[64];
bool FLIP_ROWS = false;   // set after the orientation test (hand over the top of the sensor)
bool FLIP_COLS = true;    // SparkFun's own examples mirror the columns

// ---------- safety STOP line
const int SAFE_OUT = 23;
const int FRONT_STOP_MM = 150;     // something this close in front = stop
const int ROW_FROM = 2, ROW_TO = 5; // only the middle rows (top/bottom rows may see the floor / ceiling)
const uint32_t HOLD_MS = 300;
uint32_t lastDanger = 0, last8 = 0;

void setup() {
  Serial.begin(115200);
  delay(500);
  pinMode(SAFE_OUT, OUTPUT);
  digitalWrite(SAFE_OUT, LOW);
  Serial.println("# MINUSZERO tof3x8 starting");

  Wire.begin(21, 22);
  Wire.setClock(400000);
  for (int i = 0; i < N; i++) { pinMode(XSHUT[i], OUTPUT); digitalWrite(XSHUT[i], LOW); }
  delay(20);
  for (int i = 0; i < N; i++) {
    digitalWrite(XSHUT[i], HIGH);
    delay(15);
    s[i].setTimeout(100);
    ok[i] = s[i].init();
    if (!ok[i]) { Serial.printf("# %s sensor NOT FOUND: check its wires and XSHUT D%d\n", NAME[i], XSHUT[i]); continue; }
    s[i].setAddress(ADDR[i]);
    s[i].setMeasurementTimingBudget(33000);
    s[i].startContinuous(0);
    Serial.printf("# %s sensor OK\n", NAME[i]);
  }

  Wire1.begin(18, 19);
  Wire1.setClock(400000);
  Serial.println("# 8x8 starting, ~10 s ...");
  ok8 = imager.begin(0x29, Wire1);
  if (ok8) {
    imager.setResolution(64);
    imager.setRangingFrequency(15);
    imager.startRanging();
    Serial.println("# 8x8 OK");
  } else {
    Serial.println("# 8x8 NOT FOUND: check 3V3, GND, SDA->D18, SCL->D19");
  }
  for (int i = 0; i < 64; i++) z[i] = -1;
}

void readSmall() {
  for (int i = 0; i < N; i++) {
    if (!ok[i]) { d[i] = -1; continue; }
    if ((s[i].readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) == 0) continue;   // no new reading yet
    int v = s[i].readRangeContinuousMillimeters();
    d[i] = s[i].timeoutOccurred() ? -1 : (v >= 8000 ? 0 : v);
  }
}

bool read8() {
  if (!ok8 || !imager.isDataReady() || !imager.getRangingData(&zd)) return false;
  for (int r = 0; r < 8; r++)
    for (int c = 0; c < 8; c++) {
      int src = (FLIP_ROWS ? 7 - r : r) * 8 + (FLIP_COLS ? 7 - c : c);
      int st = zd.target_status[src];
      z[r * 8 + c] = (st == 5 || st == 9) ? zd.distance_mm[src] : -1;   // 5/9 = valid target
    }
  last8 = millis();
  return true;
}

void loop() {
  readSmall();
  bool fresh8 = read8();

  bool danger = false;
  if (ok8) {
    if (millis() - last8 > 500) danger = true;               // 8x8 stopped answering: not safe
    for (int r = ROW_FROM; r <= ROW_TO; r++)
      for (int c = 0; c < 8; c++) {
        int v = z[r * 8 + c];
        if (v > 20 && v < FRONT_STOP_MM) danger = true;
      }
  }
  if (danger) lastDanger = millis();
  bool safe = ok8 && (millis() - lastDanger > HOLD_MS);
  digitalWrite(SAFE_OUT, safe ? HIGH : LOW);

  static uint32_t lastT = 0;
  if (millis() - lastT >= 40) {                              // 25 lines/s
    lastT = millis();
    Serial.printf("T,%lu,%d,%d,%d,%d\n", millis(), d[0], d[1], d[2], safe ? 1 : 0);
  }
  if (fresh8) {
    Serial.printf("Z,%lu", millis());
    for (int i = 0; i < 64; i++) Serial.printf(",%d", z[i]);
    Serial.println();
  }
}
