// MINUSZERO tof3: 3 front VL53L0X laser sensors on one ESP32.
// Wiring (all 3): VIN -> 3V3, GND -> GND, SDA -> P21, SCL -> P22
// XSHUT: sensor 1 (left, -20 deg) -> P25, sensor 2 (centre) -> P26, sensor 3 (right, +20 deg) -> P27
// Library: "VL53L0X" by Pololu (Tools > Manage Libraries)
// Output (115200 baud), about 30 lines a second:
//   T,<ms>,<d1>,<d2>,<d3>      distances in mm; 0 = nothing in range, -1 = sensor error
//   lines starting with # are info
#include <Wire.h>
#include <VL53L0X.h>

#define LONG_RANGE 1            // 1: up to ~2 m indoors (slightly noisier). 0: ~1.2 m, steadier

const int N = 3;
const int XSHUT[N] = {25, 26, 27};
const uint8_t ADDR[N] = {0x30, 0x31, 0x32};
VL53L0X s[N];
bool ok[N];

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("# MINUSZERO tof3 starting");
  Wire.begin(21, 22);
  Wire.setClock(400000);

  for (int i = 0; i < N; i++) {           // all sensors off
    pinMode(XSHUT[i], OUTPUT);
    digitalWrite(XSHUT[i], LOW);
  }
  delay(20);
  for (int i = 0; i < N; i++) {           // switch on one at a time, give each its own address
    digitalWrite(XSHUT[i], HIGH);
    delay(15);
    s[i].setTimeout(100);
    ok[i] = s[i].init();
    if (ok[i]) {
      s[i].setAddress(ADDR[i]);
#if LONG_RANGE
      s[i].setSignalRateLimit(0.1);
      s[i].setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 18);
      s[i].setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 14);
#endif
      s[i].setMeasurementTimingBudget(33000);
      s[i].startContinuous(0);
      Serial.printf("# sensor %d OK at 0x%02X\n", i + 1, ADDR[i]);
    } else {
      Serial.printf("# sensor %d NOT FOUND: check its XSHUT wire (P%d) and solder\n", i + 1, XSHUT[i]);
    }
  }
}

void loop() {
  int d[N];
  for (int i = 0; i < N; i++) {
    if (!ok[i]) { d[i] = -1; continue; }
    int v = s[i].readRangeContinuousMillimeters();
    if (s[i].timeoutOccurred()) d[i] = -1;
    else if (v >= 8000) d[i] = 0;          // 8190 / 8191 = nothing in range
    else d[i] = v;
  }
  Serial.printf("T,%lu,%d,%d,%d\n", millis(), d[0], d[1], d[2]);
}
