// MINUSZERO sensor ESP32: front 8x8 (VL53L5CX) + left / right / back (VL53L0X, "VL53LXX-V2")
//
// Wiring (each sensor has its own pins, nothing shared except power):
//   FRONT 8x8 : SDA 18, SCL 19, 3V3 -> ESP 3V3, GND -> common GND
//   LEFT      : SDA 22, SCL 23, VIN -> 5V row (ESP VIN), GND -> common GND
//   RIGHT     : SDA 25, SCL 26, VIN -> 5V row, GND -> common GND
//   BACK      : SDA 32, SCL 33, VIN -> 5V row, GND -> common GND
//   STOP line : GPIO 27 here -> motor ESP P27 (+ GND to GND). HIGH = safe.
//
// Libraries: "VL53L0X" by Pololu, "SparkFun VL53L5CX Arduino Library"
// Output (115200 baud):
//   T,<ms>,<left>,<right>,<back>,<safe>   mm; 0 = nothing in range, -1 = sensor error
//   Z,<ms>,<64 values>                     front 8x8 in mm, row 0 = top, col 0 = left; -1 = no target
//   # ...                                  info
#include <Wire.h>
#include <esp_task_wdt.h>
#include <VL53L0X.h>
#include <SparkFun_VL53L5CX_Library.h>

const int NS = 3;
const int SDA_PIN[NS] = {22, 25, 32};
const int SCL_PIN[NS] = {23, 26, 33};
const char* NAME[NS]  = {"left", "right", "back"};
VL53L0X sen[NS];
bool ok[NS];
int last[NS] = {-1, -1, -1};
int errs[NS] = {0, 0, 0};
uint32_t lastRetry[NS] = {0, 0, 0};

SparkFun_VL53L5CX imager;
VL53L5CX_ResultsData zd;
bool ok8 = false;
int z[64];
uint32_t last8 = 0;
bool FLIP_ROWS = false;   // fix after the orientation test if needed
bool FLIP_COLS = true;

const int SAFE_OUT = 27;
const int FRONT_STOP_MM = 150;
const int ROW_FROM = 2, ROW_TO = 5;     // middle rows only (top/bottom may see ceiling/floor)
const uint32_t HOLD_MS = 300;
uint32_t lastDanger = 0;

void use(int i) {
  Wire.end();
  Wire.begin(SDA_PIN[i], SCL_PIN[i]);
  Wire.setClock(400000);
  Wire.setTimeOut(50);                             // a stuck sensor can't hang the bus forever
}

bool startSide(int i) {
  use(i);
  sen[i].setTimeout(100);
  if (!sen[i].init()) return false;
  sen[i].setMeasurementTimingBudget(33000);
  sen[i].startContinuous(0);
  return true;
}

uint32_t lastTry8 = 0;
bool start8() {                                  // the 8x8 sometimes needs a second try
  for (int k = 0; k < 3 && !ok8; k++) {
    if (k) { Serial.println("# front 8x8 retry"); delay(300); }
    esp_task_wdt_reset();                          // each try takes ~10 s, don't let the watchdog fire
    ok8 = imager.begin(0x29, Wire1);
  }
  if (ok8) {
    imager.setResolution(64);
    imager.setRangingFrequency(15);
    imager.startRanging();
  }
  Serial.printf("# front 8x8: %s\n", ok8 ? "OK" : "NOT FOUND (check its PWR light, 3V3, GND, SDA->18, SCL->19)");
  lastTry8 = millis();
  return ok8;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  pinMode(SAFE_OUT, OUTPUT);
  digitalWrite(SAFE_OUT, LOW);
  Serial.println("# MINUSZERO sensors4 starting");
  for (int i = 0; i < NS; i++) {
    ok[i] = startSide(i);
    Serial.printf("# %s (SDA %d, SCL %d): %s\n", NAME[i], SDA_PIN[i], SCL_PIN[i], ok[i] ? "OK" : "NOT FOUND");
  }
  Wire1.begin(18, 19);
  Wire1.setClock(400000);
  Serial.println("# front 8x8 starting, ~10 s");
  start8();
  for (int i = 0; i < 64; i++) z[i] = -1;
  // watchdog: if the loop ever freezes (stuck I2C bus etc.) for 20 s, the ESP32 restarts itself
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wdt = { .timeout_ms = 20000, .idle_core_mask = 0, .trigger_panic = true };
  esp_task_wdt_reconfigure(&wdt);
#else
  esp_task_wdt_init(20, true);
#endif
  esp_task_wdt_add(NULL);
}

void readSides() {
  for (int i = 0; i < NS; i++) {
    if (!ok[i]) {                                   // missing at boot: try again every 2 s
      if (millis() - lastRetry[i] > 2000) {
        lastRetry[i] = millis();
        ok[i] = startSide(i);
        if (ok[i]) Serial.printf("# %s found\n", NAME[i]);
      }
      continue;
    }
    use(i);
    if ((sen[i].readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) == 0) {
      if (sen[i].timeoutOccurred()) errs[i]++;      // bus did not answer
      continue;                                     // no new reading yet
    }
    int v = sen[i].readRangeContinuousMillimeters();
    if (sen[i].timeoutOccurred()) { errs[i]++; last[i] = -1; }
    else { errs[i] = 0; last[i] = (v >= 8000) ? 0 : v; }
    if (errs[i] > 10) {                             // keeps failing: restart it
      Serial.printf("# %s not answering, restarting\n", NAME[i]);
      ok[i] = startSide(i);
      errs[i] = 0;
      last[i] = -1;
    }
  }
}

bool read8() {
  if (!ok8 || !imager.isDataReady() || !imager.getRangingData(&zd)) return false;
  for (int r = 0; r < 8; r++)
    for (int c = 0; c < 8; c++) {
      int src = (FLIP_ROWS ? 7 - r : r) * 8 + (FLIP_COLS ? 7 - c : c);
      int st = zd.target_status[src];
      z[r * 8 + c] = (st == 5 || st == 9) ? zd.distance_mm[src] : -1;
    }
  last8 = millis();
  return true;
}

void loop() {
  esp_task_wdt_reset();                              // "still alive"
  readSides();
  if (!ok8 && millis() - lastTry8 > 15000) start8();   // keep trying every 15 s
  bool fresh8 = read8();

  bool danger = !ok8 || (millis() - last8 > 500);
  for (int r = ROW_FROM; r <= ROW_TO; r++)
    for (int c = 0; c < 8; c++) {
      int v = z[r * 8 + c];
      if (v > 20 && v < FRONT_STOP_MM) danger = true;
    }
  if (danger) lastDanger = millis();
  bool safe = millis() - lastDanger > HOLD_MS;
  digitalWrite(SAFE_OUT, safe ? HIGH : LOW);

  static uint32_t lastT = 0;
  if (millis() - lastT >= 40) {
    lastT = millis();
    Serial.printf("T,%lu,%d,%d,%d,%d\n", millis(), ok[0] ? last[0] : -1, ok[1] ? last[1] : -1, ok[2] ? last[2] : -1, safe ? 1 : 0);
  }
  if (fresh8) {
    Serial.printf("Z,%lu", millis());
    for (int i = 0; i < 64; i++) Serial.printf(",%d", z[i]);
    Serial.println();
  }
}
