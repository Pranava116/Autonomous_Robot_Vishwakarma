// MINUSZERO tof6: 6 VL53L0X laser sensors on one ESP32.
//   1 front-left (-20 deg)  XSHUT P25      4 left side   XSHUT P32
//   2 front-centre          XSHUT P26      5 right side  XSHUT P33
//   3 front-right (+20 deg) XSHUT P27      6 cliff (down) XSHUT P4
// All sensors: VIN -> 3V3, GND -> GND, SDA -> P21, SCL -> P22 (through the breadboard strips)
// Library: "VL53L0X" by Pololu
// Output (115200 baud), about 25 lines a second:
//   T,<ms>,<d1>,<d2>,<d3>,<d4>,<d5>,<d6>,<safe>    mm; 0 = nothing in range, -1 = sensor error
// Hardware STOP line to the motor ESP32: P23 here -> P27 there (+ GND to GND).
//   HIGH = safe. LOW = something under FRONT_STOP_MM ahead, or the cliff sensor lost the floor.
//   lines starting with # are info
#include <Wire.h>
#include <VL53L0X.h>

const int N = 6;
const int XSHUT[N] = {25, 26, 27, 32, 33, 4};
const uint8_t ADDR[N] = {0x30, 0x31, 0x32, 0x33, 0x34, 0x35};
const bool LONG_RANGE[N] = {true, true, true, false, false, false};  // front reaches ~2 m; sides/cliff stay precise
const char* NAME[N] = {"front-L", "front-C", "front-R", "left", "right", "cliff"};

const int SAFE_OUT = 23;          // -> motor ESP32 P27
const int FRONT_STOP_MM = 150;    // anything closer than this in front = stop
const bool CLIFF_ON = false;      // false while the cliff sensor is not mounted pointing at the floor
const int CLIFF_MAX_MM = 200;     // floor must be closer than this; farther / nothing = edge or hole
const uint32_t HOLD_MS = 300;     // stay stopped this long after the danger clears
uint32_t lastDanger = 0;
VL53L0X s[N];
bool ok[N];

void setup() {
  Serial.begin(115200);
  delay(500);
  pinMode(SAFE_OUT, OUTPUT);
  digitalWrite(SAFE_OUT, LOW);    // not safe until the sensors are running
  Serial.println("# MINUSZERO tof6 starting");
  Wire.begin(21, 22);
  Wire.setClock(400000);
  for (int i = 0; i < N; i++) { pinMode(XSHUT[i], OUTPUT); digitalWrite(XSHUT[i], LOW); }
  delay(20);
  for (int i = 0; i < N; i++) {                 // one at a time: each gets its own address
    digitalWrite(XSHUT[i], HIGH);
    delay(15);
    s[i].setTimeout(100);
    ok[i] = s[i].init();
    if (!ok[i]) {
      Serial.printf("# sensor %d (%s) NOT FOUND: check its wires and XSHUT P%d\n", i + 1, NAME[i], XSHUT[i]);
      continue;
    }
    s[i].setAddress(ADDR[i]);
    if (LONG_RANGE[i]) {
      s[i].setSignalRateLimit(0.1);
      s[i].setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 18);
      s[i].setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 14);
    }
    s[i].setMeasurementTimingBudget(33000);
    s[i].startContinuous(0);
    Serial.printf("# sensor %d (%s) OK\n", i + 1, NAME[i]);
  }
}

void loop() {
  int d[N];
  for (int i = 0; i < N; i++) {
    if (!ok[i]) { d[i] = -1; continue; }
    int v = s[i].readRangeContinuousMillimeters();
    if (s[i].timeoutOccurred()) d[i] = -1;
    else if (v >= 8000) d[i] = 0;
    else d[i] = v;
  }
  bool danger = false;
  for (int i = 0; i < 3; i++)                                // front sensors
    if (d[i] > 30 && d[i] < FRONT_STOP_MM) danger = true;
  if (CLIFF_ON && (d[5] <= 0 || d[5] > CLIFF_MAX_MM)) danger = true;   // floor gone (or cliff sensor error)
  if (danger) lastDanger = millis();
  bool safe = millis() - lastDanger > HOLD_MS;
  digitalWrite(SAFE_OUT, safe ? HIGH : LOW);
  Serial.printf("T,%lu,%d,%d,%d,%d,%d,%d,%d\n", millis(), d[0], d[1], d[2], d[3], d[4], d[5], safe ? 1 : 0);
}
