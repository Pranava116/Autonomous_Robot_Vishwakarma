#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

// MINUSZERO: ESP32 DevKit + two BTS7960s + six 12V motors.
// AUTO version: same web page for manual driving, plus USB commands from the rover brain (Mac / Pi):
//   ARM            arm the motors
//   V <a> <b>      speeds in %, -100..100 (A = left group, B = right group). Send at least every 0.4 s.
//   STOP           stop (stays armed)        ESTOP  latch emergency stop        RESET  clear emergency stop
// Status line every 100 ms: S,<armed>,<active>,<estop>,<fault>,<stopline_ok>,<appliedA>,<appliedB>,<reason>
// Hardware STOP line from the sensor ESP32: P27 here <- P23 there (+ GND to GND).
//   HIGH = safe. LOW or unplugged = motors cut instantly (fail-safe).
// Arduino-ESP32 3.x. Use a current-limited REGULATED 12V motor rail.
// Verify each wire, 5V logic supply, input-level compatibility and common GND.
// Install external pulldowns on PWM and enable inputs; use a physical motor cutoff.
// The web STOP is not a hardware emergency stop. Test with wheels off the ground.

// Confirmed mapping from the preceding wiring discussion.
constexpr int A_RPWM = 32, A_LPWM = 33, A_REN = 25, A_LEN = 26;
constexpr int B_RPWM = 19, B_LPWM = 18, B_REN = 17, B_LEN = 16;
constexpr bool INVERT_A = false, INVERT_B = false;
constexpr int MAX_PWM_PERCENT = 100; // Full PWM only on a validated 12V motor rail.
constexpr uint32_t PWM_HZ = 10000;
constexpr uint8_t PWM_BITS = 8;
constexpr uint32_t HEARTBEAT_MS = 400; // Web ping or USB V command must arrive this often.
constexpr int STOP_IN = 27;            // from sensor ESP32 GPIO 27 (HIGH = safe)
struct LineIn { char buf[48]; int len; };   // one line of text coming in (USB or Pi wires)
constexpr bool USE_STOP_LINE = true;   // set false to test motors without the sensor ESP32
constexpr uint32_t RAMP_MS = 400, REST_MS = 1000;
const char* AP_NAME = "MINUSZERO-ROVER";
const char* AP_PASSWORD = "Minuszero26"; // Change for your own lab.

WebServer server(80);
bool httpReady = false;
SemaphoreHandle_t motorLock = nullptr;
struct MotorState {
  bool ready = false, armed = false, estop = false, fault = false, active = false;
  uint32_t epoch = 1, started = 0, lastPing = 0, lastStop = 0;
  int targetA = 0, targetB = 0, appliedA = 0, appliedB = 0;
  const char* reason = "POWER_ON_LOCKED";
} s;
const int pwmPins[] = {A_RPWM,A_LPWM,B_RPWM,B_LPWM};
const int enablePins[] = {A_REN,A_LEN,B_REN,B_LEN};

// All state access is guarded by motorLock. No network I/O while locked.
void advanceEpoch() { if (++s.epoch == 0) ++s.epoch; }
void disableEnables() { for (int pin : enablePins) digitalWrite(pin, LOW); }
void stopLocked(const char* reason, bool disarm) {
  s.active = false;
  s.targetA = s.targetB = 0;
  s.lastStop = millis();
  if (disarm) s.armed = false;
  s.reason = reason;
  advanceEpoch(); // Invalidate delayed starts and all old heartbeats.
}
void checkDeadlineLocked(uint32_t now) {
  if (!s.active) return;
  if (now - s.lastPing >= HEARTBEAT_MS) stopLocked("LINK_TIMEOUT", true);
}

bool outputSide(int rpwm, int lpwm, int ren, int len, int speed) {
  int duty = abs(speed) * 255 / 100;
  bool ok = true;
  if (duty == 0) {
    digitalWrite(ren, LOW); digitalWrite(len, LOW);
    ok &= ledcWrite(rpwm, 0); ok &= ledcWrite(lpwm, 0);
    return ok;
  }
  if (speed > 0) { ok &= ledcWrite(lpwm, 0); ok &= ledcWrite(rpwm, duty); }
  else { ok &= ledcWrite(rpwm, 0); ok &= ledcWrite(lpwm, duty); }
  digitalWrite(ren, ok ? HIGH : LOW); digitalWrite(len, ok ? HIGH : LOW);
  return ok;
}

bool lineOk() { return !USE_STOP_LINE || digitalRead(STOP_IN) == HIGH; }
int approach(int cur, int target, int step) {
  if (target > cur) return min(target, cur + step);
  if (target < cur) return max(target, cur - step);
  return cur;
}

// A separate task services the deadman timer even if HTTP processing blocks.
void motorTask(void*) {
  const int STEP = max(1, (int)(100 * 10 / RAMP_MS));     // ramp: full speed change in RAMP_MS
  for (;;) {
    xSemaphoreTake(motorLock, portMAX_DELAY);
    uint32_t now = millis();
    checkDeadlineLocked(now);
    if (s.active && !lineOk()) stopLocked("STOP_LINE", false);  // sensor ESP32 says danger
    int a = 0, b = 0;
    if (s.ready && s.armed && !s.estop && !s.fault && s.active) {   // smooth changes while driving
      a = approach(s.appliedA, s.targetA, STEP);
      b = approach(s.appliedB, s.targetB, STEP);
    }
    if (a != s.appliedA || b != s.appliedB) {
      bool ok = outputSide(A_RPWM,A_LPWM,A_REN,A_LEN,INVERT_A ? -a : a);
      ok &= outputSide(B_RPWM,B_LPWM,B_REN,B_LEN,INVERT_B ? -b : b);
      if (!ok) {
        disableEnables();
        for (int pin : pwmPins) ledcWrite(pin, 0);
        s.fault = true;
        stopLocked("PWM_FAULT", true);
        a = b = 0;
      }
      s.appliedA = a; s.appliedB = b;
    }
    if (!s.active || !s.armed || s.estop || s.fault) disableEnables();
    xSemaphoreGive(motorLock);
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// Strict validation; malformed input must never become a movement command.
bool getInt(const char* name, int &out) {
  if (!server.hasArg(name)) return false;
  String v = server.arg(name);
  if (v.length() == 0 || v.length() > 4) return false;
  int pos = v[0] == '-' ? 1 : 0;
  if (pos >= (int)v.length()) return false;
  for (int i=pos; i<(int)v.length(); ++i) if (v[i]<'0' || v[i]>'9') return false;
  out = v.toInt();
  return out >= -MAX_PWM_PERCENT && out <= MAX_PWM_PERCENT;
}
bool getEpoch(uint32_t &out) {
  if (!server.hasArg("epoch")) return false;
  String v = server.arg("epoch");
  if (!v.length() || v.length() > 10) return false;
  uint64_t n = 0;
  for (unsigned i=0; i<v.length(); ++i) {
    if (v[i]<'0' || v[i]>'9') return false;
    n = n*10 + (v[i]-'0');
    if (n > UINT32_MAX) return false;
  }
  out = (uint32_t)n;
  return out != 0;
}
void replyState(int status) {
  MotorState snapshot;
  xSemaphoreTake(motorLock, portMAX_DELAY);
  checkDeadlineLocked(millis());
  snapshot = s;
  xSemaphoreGive(motorLock);
  char json[420];
  snprintf(json,sizeof(json),
    "{\"ready\":%s,\"armed\":%s,\"estop\":%s,\"fault\":%s,\"active\":%s,"
    "\"epoch\":%lu,\"targetA\":%d,\"targetB\":%d,\"appliedA\":%d,\"appliedB\":%d,"
    "\"limit\":%d,\"reason\":\"%s\"}",
    snapshot.ready?"true":"false",snapshot.armed?"true":"false",snapshot.estop?"true":"false",
    snapshot.fault?"true":"false",snapshot.active?"true":"false",(unsigned long)snapshot.epoch,
    snapshot.targetA,snapshot.targetB,snapshot.appliedA,snapshot.appliedB,MAX_PWM_PERCENT,snapshot.reason);
  server.sendHeader("Cache-Control","no-store");
  server.send(status,"application/json",json);
}
bool controlRequest() {
  // Custom same-origin header prevents ordinary cross-site form submissions.
  if (server.header("X-MZ-Control") == "1") return true;
  server.send(403,"text/plain","Control header required");
  return false;
}
void handleArm() {
  if (!controlRequest()) return;
  uint32_t epoch;
  if (!getEpoch(epoch)) { replyState(400); return; }
  xSemaphoreTake(motorLock,portMAX_DELAY);
  checkDeadlineLocked(millis());
  bool ok = s.ready && !s.estop && !s.fault && !s.active && epoch == s.epoch;
  if (ok) { s.armed = true; s.reason = "ARMED"; advanceEpoch(); }
  xSemaphoreGive(motorLock);
  replyState(ok?200:409);
}
void handleStart() {
  if (!controlRequest()) return;
  uint32_t epoch;
  int a,b;
  if (!getEpoch(epoch) || !getInt("a",a) || !getInt("b",b) || (!a && !b)) { replyState(400); return; }
  xSemaphoreTake(motorLock,portMAX_DELAY);
  uint32_t now = millis();
  checkDeadlineLocked(now);
  bool ok = s.ready && s.armed && !s.estop && !s.fault && !s.active &&
            !s.appliedA && !s.appliedB && epoch == s.epoch && now-s.lastStop >= REST_MS;
  if (ok) {
    advanceEpoch(); // Lease ID; no delayed duplicate starts can be accepted.
    s.targetA=a; s.targetB=b; s.started=s.lastPing=now;
    s.active=true; s.reason="MOVING";
  }
  xSemaphoreGive(motorLock);
  replyState(ok?200:409);
}
void handlePing() {
  if (!controlRequest()) return;
  uint32_t epoch;
  if (!getEpoch(epoch)) { replyState(400); return; }
  xSemaphoreTake(motorLock,portMAX_DELAY);
  uint32_t now=millis(); checkDeadlineLocked(now);
  bool ok=s.ready && s.armed && !s.estop && !s.fault && s.active && epoch==s.epoch;
  if (ok) s.lastPing=now;
  xSemaphoreGive(motorLock);
  replyState(ok?200:409);
}
void handleStop() {
  if (!controlRequest()) return;
  xSemaphoreTake(motorLock,portMAX_DELAY);
  stopLocked(s.estop?"ESTOP":s.fault?"PWM_FAULT":"STOPPED",false);
  xSemaphoreGive(motorLock); replyState(200);
}
void handleEmergency() {
  if (!controlRequest()) return;
  xSemaphoreTake(motorLock,portMAX_DELAY);
  s.estop=true; stopLocked("ESTOP",true);
  xSemaphoreGive(motorLock); replyState(200);
}
void handleReset() {
  if (!controlRequest()) return;
  uint32_t epoch;
  if (!getEpoch(epoch)) { replyState(400); return; }
  xSemaphoreTake(motorLock,portMAX_DELAY);
  bool ok=s.ready && !s.fault && !s.active && epoch==s.epoch;
  if (ok) { s.estop=false; stopLocked("RESET_DISARMED",true); }
  xSemaphoreGive(motorLock); replyState(ok?200:409);
}

const char PAGE[] PROGMEM = R"MZHTML(
<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>MINUSZERO | Motor Control</title>
<style>
:root{color-scheme:dark;--bg:#111827;--panel:#1e293b;--field:#334155;--muted:#9eb2c9;--text:#f8fafc;--green:#16a34a;--blue:#2563eb;--red:#dc2626;--gray:#475569}*{box-sizing:border-box}body{margin:0;background:var(--bg);font:16px system-ui,Arial,sans-serif;color:var(--text)}main{max-width:1100px;margin:0 auto;padding:22px 18px 42px}header{display:flex;align-items:center;justify-content:space-between;gap:16px;margin:0 0 20px}h1{font-size:25px;margin:0;letter-spacing:.06em}header p,.sub{color:var(--muted);margin:4px 0 0;font-size:14px}.status{padding:8px 12px;border:1px solid #41536a;border-radius:8px;font-size:13px;font-weight:750;white-space:nowrap}.green{color:#4ade80}.red{color:#fca5a5}.grid{display:grid;grid-template-columns:1fr 1fr;gap:16px}.card{background:var(--panel);padding:23px;border-radius:17px;margin-bottom:16px}.grid .card{margin:0 0 16px}.row{display:flex;justify-content:space-between;align-items:center;gap:10px}h2{margin:0;font-size:23px}h3{margin:0 0 14px;font-size:19px}.metric{text-align:center;padding:23px 0 15px}.value{font-size:52px;font-weight:750;line-height:1.1;font-variant-numeric:tabular-nums}.caption{font-size:13px;color:var(--muted)}.inputrow{display:flex;align-items:center;gap:12px;margin:10px 0}input[type=number]{background:var(--field);border:1px solid transparent;color:white;padding:12px;width:100%;text-align:center;font-size:24px;border-radius:9px;min-width:0}input:focus{outline:2px solid #60a5fa}.info{margin:14px 0;font-size:14px;color:#cdd8e6}.info strong{color:var(--text)}button{border:0;border-radius:9px;color:white;font-size:15px;font-weight:750;min-height:47px;padding:13px 10px;background:var(--gray);cursor:pointer;touch-action:none;user-select:none}button:hover:not(:disabled){filter:brightness(1.12)}button:focus-visible{outline:3px solid #93c5fd;outline-offset:2px}button:disabled{opacity:.42;cursor:not-allowed}button.held{outline:3px solid #c7f9ff;outline-offset:2px;filter:brightness(1.2)}.stack{display:grid;gap:9px}.forward{background:var(--green)}.reverse{background:var(--blue)}.danger{background:var(--red);min-height:58px;font-size:17px}.arm{background:#0f766e}.bar{display:flex;gap:10px;align-items:center;flex-wrap:wrap}.bar button{flex:1}.notice{font-size:14px;color:#c2d0df;line-height:1.5;margin:12px 0 0}.banner{background:#19263a;border:1px solid #435976;padding:13px 15px;border-radius:11px;margin-bottom:16px;font-size:14px;line-height:1.45}.controls{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:9px;max-width:500px;margin:12px auto}.controls button{min-height:50px}.controls .middle{background:#45566b}.fill{width:100%}.right{text-align:right}.fine{margin-top:10px;font-size:12px;color:var(--muted);line-height:1.5}.pill{font-size:13px;font-weight:650}.msg{min-height:20px;overflow-wrap:anywhere;color:#d3deea}kbd{font:12px monospace;padding:2px 5px;border:1px solid #65748a;border-radius:4px;color:#e8eef5}.numberwrap{flex:1}@media(max-width:660px){.grid{grid-template-columns:1fr}main{padding:14px 12px}header{align-items:flex-start}h1{font-size:21px}.card{padding:17px}.value{font-size:44px}.controls button{font-size:13px}header p{font-size:12px}}
</style></head><body><main>
<header><div><h1>MINUSZERO</h1><p>ESP32 + Dual BTS7960 &middot; Six-wheel drive</p></div><span class="status" id="link">CONNECTING</span></header>
<div class="banner"><div class="row"><strong id="state">DISARMED</strong><span class="caption">Local motor bench test</span></div><div id="message" class="msg" aria-live="polite">Connecting to controller...</div><div class="bar" style="margin-top:10px"><button class="arm" id="arm" disabled>ARM MOTORS</button><button id="disarm" disabled>DISARM / STOP</button></div></div>
<div class="grid">
<section class="card"><div class="row"><h2>MOTOR A</h2><span id="aState" class="pill green">STOPPED</span></div><p class="sub">Left group &middot; 3 motors</p><div class="metric"><div class="value"><span id="aValue">0</span>%</div><div class="caption">Applied PWM (not measured RPM)</div></div><label class="inputrow"><span class="caption">Requested<br>PWM %</span><span class="numberwrap"><input id="aSpeed" type="number" min="1" max="100" value="20" aria-label="Motor A PWM percent"></span></label><div class="row info"><span>PWM</span><strong id="aPwm">0 / 255</strong></div><div class="row info"><span>Direction</span><strong id="aDir">STOPPED</strong></div><div class="stack"><button class="forward" data-move="aF" disabled>FORWARD</button><button class="reverse" data-move="aB" disabled>REVERSE</button><button data-stop>STOP MOTOR A / ALL</button></div></section>
<section class="card"><div class="row"><h2>MOTOR B</h2><span id="bState" class="pill green">STOPPED</span></div><p class="sub">Right group &middot; 3 motors</p><div class="metric"><div class="value"><span id="bValue">0</span>%</div><div class="caption">Applied PWM (not measured RPM)</div></div><label class="inputrow"><span class="caption">Requested<br>PWM %</span><span class="numberwrap"><input id="bSpeed" type="number" min="1" max="100" value="20" aria-label="Motor B PWM percent"></span></label><div class="row info"><span>PWM</span><strong id="bPwm">0 / 255</strong></div><div class="row info"><span>Direction</span><strong id="bDir">STOPPED</strong></div><div class="stack"><button class="forward" data-move="bF" disabled>FORWARD</button><button class="reverse" data-move="bB" disabled>REVERSE</button><button data-stop>STOP MOTOR B / ALL</button></div></section>
</div>
<section class="card"><div class="row"><h3>Rover control</h3><span class="caption">Both motor groups</span></div><div class="controls"><span></span><button class="forward" data-move="F" disabled>&#8593; Forward</button><span></span><button class="reverse" data-move="L" disabled>&#8592; Left</button><button class="middle" data-stop>STOP</button><button class="reverse" data-move="R" disabled>Right &#8594;</button><span></span><button class="reverse" data-move="B" disabled>&#8595; Reverse</button><span></span></div><p class="notice" style="text-align:center">Hold a direction button or use <kbd>W</kbd> <kbd>A</kbd> <kbd>S</kbd> <kbd>D</kbd> / arrow keys. Release to stop. <kbd>Space</kbd> stops; <kbd>Esc</kbd> latches emergency stop.</p></section>
<section class="card"><h3>Emergency control</h3><div class="stack"><button class="danger" id="emergency">EMERGENCY STOP - ALL SIX MOTORS</button><button class="forward" id="reset" disabled>RESET EMERGENCY STOP</button></div><p class="notice">Reset never starts motors. Arm again before moving. Every STOP button disables both motor groups.</p><p class="fine">Control limits: <span id="limit">100</span>% PWM; continuous hold-to-drive (no fixed time limit); 600 ms heartbeat timeout; 1 second settling time. Actual stop distance depends on the hardware. Always keep a physical motor-power cutoff accessible.</p></section>
</main><script>
'use strict';
const $=id=>document.getElementById(id); const moves=[...document.querySelectorAll('[data-move]')];
let latest=null, online=false, gesture=null, busy=false, pollBusy=false, statusVersion=0, inhibitUntil=0;
const keyMap={ArrowUp:'F',ArrowDown:'B',ArrowLeft:'L',ArrowRight:'R',w:'F',s:'B',a:'L',d:'R'};
const reasons={POWER_ON_LOCKED:'Arm the motors to begin.',ARMED:'Ready. Hold a movement button.',MOVING:'Movement command active.',STOPPED:'Stopped. Allow wheels to settle before changing direction.',ESTOP:'Emergency stop latched. Inspect the rover before resetting.',RESET_DISARMED:'Reset complete. Motors remain disarmed.',LINK_TIMEOUT:'Heartbeat lost. Motors disarmed; arm again after checking the connection.',PWM_FAULT:'PWM fault. Power off and inspect wiring before restarting.',WIFI_FAULT:'Wi-Fi initialization failed.',TASK_FAULT:'Motor task initialization failed.'};
async function api(path,data,timeout=500){
 const c=new AbortController();const t=setTimeout(()=>c.abort(),timeout);
 try{const options={cache:'no-store',signal:c.signal};if(data!==undefined){options.method='POST';options.headers={'X-MZ-Control':'1'};options.body=new URLSearchParams(data);options.keepalive=true;}
 const response=await fetch('/api/'+path,options);const state=await response.json();if(!response.ok)throw Object.assign(new Error('Command refused'),{state});return state;
 }finally{clearTimeout(t);}
}
function show(state){
 latest=state;online=true;$('link').textContent='CONNECTED';$('link').className='status green';
 $('state').textContent=state.fault?'HARDWARE FAULT':state.estop?'EMERGENCY STOP':state.active?'DRIVING':state.armed?'ARMED':'DISARMED';
 $('state').className=state.estop||state.fault?'red':state.armed?'green':'';
 $('message').textContent=reasons[state.reason]||state.reason;
 for(const [id,v] of [['a',state.appliedA],['b',state.appliedB]]){const d=v>0?'FORWARD':v<0?'REVERSE':'STOPPED';$(id+'State').textContent=d;$(id+'Dir').textContent=d;$(id+'Value').textContent=Math.abs(v);$(id+'Pwm').textContent=Math.floor(Math.abs(v)*255/100)+' / 255';}
 $('limit').textContent=state.limit;for(const id of ['aSpeed','bSpeed'])$(id).max=state.limit;
 if(gesture&&gesture.lease&&(!state.active||state.epoch!==gesture.lease)) clearGesture();
 buttons();
}
function buttons(){
 const ok=online&&latest&&latest.ready&&!latest.fault&&!latest.estop;
 $('arm').disabled=!ok||busy||latest.armed||latest.active;
 $('disarm').disabled=!online||busy||!latest||!latest.armed;
 $('reset').disabled=!online||busy||!latest||!latest.estop||latest.fault;
 for(const b of moves)b.disabled=!(ok&&latest.armed)&&!(gesture&&gesture.button===b);
 for(const id of ['aSpeed','bSpeed'])$(id).disabled=!!gesture;
}
function offline(){online=false;$('link').textContent='LINK LOST';$('link').className='status red';$('message').textContent='Connection lost. Controller watchdog will disable movement; use the physical cutoff if required.';clearGesture();buttons();}
function clearGesture(){const g=gesture;gesture=null;if(g){clearTimeout(g.timer);if(g.button)g.button.classList.remove('held');}buttons();return g;}
function noteStop(){inhibitUntil=Date.now()+1100;statusVersion++;}
async function command(path,data={}){const version=++statusVersion;try{const result=await api(path,data);if(version===statusVersion)show(result);return result;}catch(e){if(version===statusVersion){if(e.state)show(e.state);else offline();}throw e;}}
async function stop(path='stop'){clearGesture();noteStop();try{await command(path);}catch(e){/* Hardware deadman remains independent of HTTP. */}}
function pwm(id){const n=Number($(id).value);return Number.isFinite(n)?Math.max(1,Math.min(latest.limit,Math.round(n))):20;}
function targets(dir){const a=pwm('aSpeed'),b=pwm('bSpeed');switch(dir){case'aF':return[a,0];case'aB':return[-a,0];case'bF':return[0,b];case'bB':return[0,-b];case'F':return[a,b];case'B':return[-a,-b];case'L':return[-a,b];case'R':return[a,-b];default:return[0,0];}}
async function start(dir,button,source){
 if(gesture||busy||!online||!latest||!latest.armed||latest.active||latest.estop||latest.fault||Date.now()<inhibitUntil)return;
 const g={button,source,lease:0,timer:0};gesture=g;if(button)button.classList.add('held');buttons();
 const [a,b]=targets(dir);let version=++statusVersion;
 try{const result=await api('start',{a,b,epoch:latest.epoch});
 if(gesture!==g){await stop();return;}
 if(!result.active||!result.armed){clearGesture();show(result);return;}
 g.lease=result.epoch;if(version===statusVersion)show(result);g.timer=setTimeout(()=>ping(g),120);
 }catch(e){if(gesture===g){clearGesture();if(e.state){show(e.state);inhibitUntil=Date.now()+250;}else{offline();await stop();}}}
}
async function ping(g){if(gesture!==g)return;const version=++statusVersion;
 try{const result=await api('ping',{epoch:g.lease},350);if(gesture!==g)return;
 if(version===statusVersion)show(result);if(gesture===g&&result.active&&result.epoch===g.lease)g.timer=setTimeout(()=>ping(g),120);else clearGesture();
 }catch(e){if(gesture===g){clearGesture();noteStop();if(e.state)show(e.state);else{offline();await stop();}}}}
async function poll(){if(pollBusy||gesture||busy)return;pollBusy=true;const version=statusVersion;
 try{const result=await api('state');if(version===statusVersion&&!gesture&&!busy)show(result);}catch(e){if(version===statusVersion&&!gesture&&!busy)offline();}finally{pollBusy=false;}}
async function changeArm(path){if(busy||!latest)return;busy=true;buttons();try{await command(path,{epoch:latest.epoch});}catch(e){}finally{busy=false;buttons();}}
for(const b of moves){b.addEventListener('pointerdown',e=>{if(e.button!==0)return;e.preventDefault();b.setPointerCapture(e.pointerId);start(b.dataset.move,b,'p'+e.pointerId);});for(const ev of ['pointerup','pointercancel','lostpointercapture'])b.addEventListener(ev,e=>{if(gesture&&gesture.source==='p'+e.pointerId)stop();});b.addEventListener('click',e=>e.preventDefault());}
for(const b of document.querySelectorAll('[data-stop]'))b.addEventListener('click',()=>stop());
$('arm').onclick=()=>changeArm('arm');$('reset').onclick=()=>changeArm('reset');$('emergency').onclick=()=>stop('emergency');$('disarm').onclick=()=>stop('disarm');
window.addEventListener('keydown',e=>{if(e.key==='Escape'){e.preventDefault();stop('emergency');return;}if(e.target.matches('input,textarea,select'))return;if(e.key===' '){e.preventDefault();stop();return;}const k=e.key.length===1?e.key.toLowerCase():e.key;const dir=keyMap[k];if(!dir)return;e.preventDefault();if(!e.repeat)start(dir,moves.find(b=>b.dataset.move===dir),'k'+k);});
window.addEventListener('keyup',e=>{const k=e.key.length===1?e.key.toLowerCase():e.key;if(gesture&&gesture.source==='k'+k){e.preventDefault();stop();}});
window.addEventListener('blur',()=>{if(gesture||(latest&&latest.active))stop();});document.addEventListener('visibilitychange',()=>{if(document.hidden&&(gesture||(latest&&latest.active)))stop();});window.addEventListener('pagehide',()=>{if(gesture||(latest&&latest.active))stop();});
setInterval(poll,500);poll();
</script></body></html>
)MZHTML";

void handleDisarm() {
  if (!controlRequest()) return;
  xSemaphoreTake(motorLock,portMAX_DELAY);
  stopLocked(s.estop?"ESTOP":s.fault?"PWM_FAULT":"STOPPED",true);
  xSemaphoreGive(motorLock); replyState(200);
}
// ---------------- commands from the rover brain ----------------
// Two ways in, both work at the same time:
//   USB cable (Serial)                       -> handy on the bench / from the Mac
//   3 wires to the Pi (Serial2): ESP GPIO 4 = RX  <- Pi pin 8  (GPIO14 TX)
//                                ESP GPIO 13 = TX -> Pi pin 10 (GPIO15 RX)
//                                ESP GND          -- Pi pin 6  (GND)
constexpr int PI_RX = 4, PI_TX = 13;
LineIn usbIn = {{0}, 0}, piIn = {{0}, 0};
uint32_t lastStatus = 0;

void handleSerialLine(char* L) {
  if (!motorLock) return;
  xSemaphoreTake(motorLock, portMAX_DELAY);
  uint32_t now = millis();
  checkDeadlineLocked(now);
  if (!strcmp(L, "ARM")) {
    if (s.ready && !s.estop && !s.fault) { s.armed = true; if (!s.active) s.reason = "ARMED"; }
  } else if (!strcmp(L, "STOP")) {
    stopLocked("STOPPED", false);
  } else if (!strcmp(L, "ESTOP")) {
    s.estop = true; stopLocked("ESTOP", true);
  } else if (!strcmp(L, "RESET")) {
    if (!s.fault && !s.active) { s.estop = false; stopLocked("RESET_DISARMED", true); }
  } else if (L[0] == 'V' && L[1] == ' ') {
    int a = 0, b = 0;
    if (sscanf(L + 2, "%d %d", &a, &b) == 2) {
      a = constrain(a, -MAX_PWM_PERCENT, MAX_PWM_PERCENT);
      b = constrain(b, -MAX_PWM_PERCENT, MAX_PWM_PERCENT);
      if (a == 0 && b == 0) {
        if (s.active) stopLocked("STOPPED", false);
      } else if (s.ready && s.armed && !s.estop && !s.fault && lineOk()) {
        s.targetA = a; s.targetB = b; s.lastPing = now;
        if (!s.active) { s.active = true; s.started = now; }
        s.reason = "AUTO";
      }
    }
  }
  xSemaphoreGive(motorLock);
}

void readLines(Stream& in, LineIn& L) {
  while (in.available()) {
    char c = in.read();
    if (c == '\n' || c == '\r') {
      if (L.len) { L.buf[L.len] = 0; handleSerialLine(L.buf); L.len = 0; }
    } else if (L.len < (int)sizeof(L.buf) - 1) {
      L.buf[L.len++] = c;
    } else {
      L.len = 0;                                       // garbage: drop the line
    }
  }
}

void serviceSerial() {
  readLines(Serial, usbIn);
  readLines(Serial2, piIn);
  if (motorLock && millis() - lastStatus >= 100) {
    lastStatus = millis();
    MotorState t;
    xSemaphoreTake(motorLock, portMAX_DELAY); t = s; xSemaphoreGive(motorLock);
    char out[96];
    snprintf(out, sizeof(out), "S,%d,%d,%d,%d,%d,%d,%d,%s\n", t.armed, t.active, t.estop, t.fault, lineOk(),
             t.appliedA, t.appliedB, t.reason);
    Serial.print(out);
    Serial2.print(out);
  }
}

void setup() {
  // Set safe levels before Wi-Fi starts or the webpage is available.
  for (int pin : enablePins) { digitalWrite(pin, LOW); pinMode(pin,OUTPUT); }
  for (int pin : pwmPins) { digitalWrite(pin, LOW); pinMode(pin,OUTPUT); }
  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, PI_RX, PI_TX);   // wires to the Pi (no USB needed)
  pinMode(STOP_IN, INPUT_PULLDOWN);       // unplugged = LOW = stop
  bool ok=true;
  for (int pin : pwmPins) { bool attached=ledcAttach(pin,PWM_HZ,PWM_BITS); ok &= attached; if(attached)ok &= ledcWrite(pin,0); }
  disableEnables();
  if (!ok) { Serial.println("PWM INIT FAILED: motors disabled"); return; }
  motorLock=xSemaphoreCreateMutex();
  if (!motorLock) { Serial.println("MUTEX INIT FAILED: motors disabled"); return; }
  s.epoch=esp_random(); if(!s.epoch)s.epoch=1;
  s.lastStop=millis(); s.ready=true;
  if(xTaskCreate(motorTask,"motor_deadman",4096,nullptr,3,nullptr)!=pdPASS) { s.ready=false;disableEnables();Serial.println("MOTOR TASK FAILED");return; }
  WiFi.mode(WIFI_AP);
  IPAddress ip(192,168,4,1), mask(255,255,255,0);
  if (!WiFi.softAPConfig(ip,ip,mask)||!WiFi.softAP(AP_NAME,AP_PASSWORD,1,0,1)) {
    xSemaphoreTake(motorLock,portMAX_DELAY);s.fault=true;stopLocked("WIFI_FAULT",true);xSemaphoreGive(motorLock);
    Serial.println("WIFI AP FAILED: motors disabled");return;
  }
  const char* headers[]={"X-MZ-Control"}; server.collectHeaders(headers,1);
  server.on("/",HTTP_GET,[]{server.sendHeader("Cache-Control","no-store");server.send_P(200,"text/html",PAGE);});
  server.on("/api/state",HTTP_GET,[]{replyState(200);});
  server.on("/api/arm",HTTP_POST,handleArm);
  server.on("/api/start",HTTP_POST,handleStart);
  server.on("/api/ping",HTTP_POST,handlePing);
  server.on("/api/stop",HTTP_POST,handleStop);
  server.on("/api/disarm",HTTP_POST,handleDisarm);
  server.on("/api/emergency",HTTP_POST,handleEmergency);
  server.on("/api/reset",HTTP_POST,handleReset);
  server.onNotFound([]{server.send(404,"text/plain","Not found");});
  server.begin();
  httpReady=true;
  Serial.println("MINUSZERO MOTOR WEB READY");
  Serial.print("Wi-Fi: ");Serial.println(AP_NAME);
  Serial.print("Open http://");Serial.println(WiFi.softAPIP());
  Serial.println("Motors DISARMED. Arm only when safe.");
}
void loop() {
  // Do not attempt to move motors from the HTTP loop.
  serviceSerial();
  if(httpReady) server.handleClient();
  delay(2);
}
