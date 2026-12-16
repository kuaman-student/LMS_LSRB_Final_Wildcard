// ================== control.ino — ESP32 Turn, IR Calibrate & Manual Test Server ==================
// Web server runs on Core 0 (own task); all motor / IMU / IR work runs on Core 1 (loop).
// Web handlers only QUEUE commands and read a snapshot, so the page keeps updating during turns.
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>
#include "control.h"

#define WIFI_AP_SSID       "LMS_PROJECTX_AP"
#define WIFI_AP_PASS       "projectx123"
#define MANUAL_TIMEOUT_MS  400
#define CAL_MIN_SPREAD_US  200     // per-sensor (max-min) below this = calibration did not see line + floor

IMU       imu;
Motors    motors;
Sensors   sensors;
Control   ctrl(imu, motors, sensors);
WebServer server(80);

bool         imuReady = false;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// ---- shared state (guarded by mux) ----
enum JobType : uint8_t { JOB_NONE, JOB_TURN, JOB_CAL };
struct JobReq   { JobType type; bool left, stick; float deg, startDeg; int pwm; };
struct ManualCmd{ bool active; int l, r; uint32_t ms; };
struct Snap     { float yaw; uint8_t w, b, mask; uint16_t vals[IR_SENSOR_COUNT]; char status[48]; };

JobReq    pending = { JOB_NONE };
ManualCmd man     = { false, 0, 0, 0 };
Snap      snap    = {};
volatile bool busy = false;

void setStatus(const char *s) {
    portENTER_CRITICAL(&mux);
    strncpy(snap.status, s, sizeof(snap.status) - 1);
    snap.status[sizeof(snap.status) - 1] = 0;
    portEXIT_CRITICAL(&mux);
}

// Copies the latest IMU + white/black result to the web side. Called from loop() AND from
// ctrl.tick (inside every blocking turn), which is what keeps the dashboard live while moving.
void publishSnapshot() {
    portENTER_CRITICAL(&mux);
    snap.yaw  = imu.yawDeg;
    snap.w    = ctrl.lastLine.whiteCount;
    snap.b    = ctrl.lastLine.blackCount;
    snap.mask = ctrl.lastLine.whiteMask;
    memcpy(snap.vals, ctrl.lastLine.avgVal, sizeof(snap.vals));
    portEXIT_CRITICAL(&mux);
}

static inline uint16_t _median3u16(uint16_t x, uint16_t y, uint16_t z) {
    if (x > y) { uint16_t t = x; x = y; y = t; }
    if (y > z) { uint16_t t = y; y = z; z = t; }
    if (x > y) { uint16_t t = x; x = y; y = t; }
    return y;
}

// 360-degree spin: records min/max of median-of-3 raw readings over the line AND the floor
void calibrateSensors360(int spinPwm = 85, uint32_t timeoutMs = 9000) {
    if (!imuReady) { setStatus("ERR: IMU not ready for 360 cal"); return; }

    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) { sensors.calMin[i] = QTRX_TIMEOUT_US; sensors.calMax[i] = 0; }

    uint16_t r[3][IR_SENSOR_COUNT];
    imu.zeroYaw();
    imu.update();
    int      pwm  = constrain(spinPwm, ctrl.minTurnPwm, 220);
    uint32_t t0   = millis();
    bool     full = false;

    setStatus("Rotating 360 deg...");
    while (millis() - t0 < timeoutMs) {
        imu.update();
        if (fabsf(imu.yawDeg) >= 358.0f) { full = true; break; }

        for (uint8_t k = 0; k < 3; k++) memcpy(r[k], sensors.readRaw(), sizeof(r[k]));
        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
            uint16_t m = _median3u16(r[0][i], r[1][i], r[2][i]);
            sensors.raw[i] = m;
            if (m < sensors.calMin[i]) sensors.calMin[i] = m;
            if (m > sensors.calMax[i]) sensors.calMax[i] = m;
        }
        publishSnapshot();                     // yaw keeps moving on the dashboard
        motors.setMotors(pwm, -pwm);
        delay(2);
        yield();
    }
    motors.brake();

    // Verify: every sensor must have seen both white and black
    uint16_t minSpread = 65535; uint8_t worst = 0;
    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
        uint16_t s = sensors.calMax[i] > sensors.calMin[i] ? sensors.calMax[i] - sensors.calMin[i] : 0;
        if (s < minSpread) { minSpread = s; worst = i; }
    }
    char buf[48];
    if (!full)                           snprintf(buf, sizeof(buf), "Cal TIMEOUT (%.0f deg only)", fabsf(imu.yawDeg));
    else if (minSpread < CAL_MIN_SPREAD_US) snprintf(buf, sizeof(buf), "CAL WEAK: S%u spread %u us", worst, minSpread);
    else                                 snprintf(buf, sizeof(buf), "360 IR Cal OK (min spread %u)", minSpread);
    setStatus(buf);
}

static const char INDEX_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>ProjectX Control & IR Dashboard</title>
<style>
  :root{--bg:#070b14;--card:#101728;--sub:#0b101e;--bdr:#22304d;--txt:#e6eef8;--mut:#8b9bb8;--cy:#00e5ff;--gn:#00e676;--rd:#ff3b5c;--am:#ffab00}
  *{box-sizing:border-box;margin:0;padding:0;font-family:system-ui,-apple-system,sans-serif}
  body{background:var(--bg);color:var(--txt);min-height:100vh;padding:14px;display:flex;justify-content:center}
  .wrap{width:100%;max-width:440px;display:flex;flex-direction:column;gap:12px}
  .card{background:var(--card);border:1px solid var(--bdr);border-radius:14px;padding:14px}
  .hdr{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px}
  .hdr h2{font-size:13px;letter-spacing:.6px;color:var(--cy);text-transform:uppercase}
  .pill{font:700 11px ui-monospace,monospace;padding:3px 9px;border-radius:99px;background:#1a2540;color:var(--mut)}
  .pill.on{background:rgba(0,230,118,.18);color:var(--gn)}
  .row{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:10px}
  .field{display:flex;flex-direction:column;gap:4px}
  .field label{font-size:11px;color:var(--mut)}
  input[type=number],select{background:var(--sub);border:1px solid var(--bdr);color:var(--txt);border-radius:8px;padding:8px 10px;font:600 13px ui-monospace,monospace;width:100%}
  .chk{display:flex;align-items:center;gap:8px;background:var(--sub);border:1px solid var(--bdr);border-radius:8px;padding:9px 10px;margin-bottom:10px;font-size:12px;cursor:pointer;user-select:none}
  .chk input{width:16px;height:16px;accent-color:var(--cy)}
  button{border-radius:10px;border:1px solid rgba(0,229,255,.35);background:#152038;color:var(--cy);font-weight:700;cursor:pointer;touch-action:none;user-select:none;-webkit-user-select:none}
  button.primary{width:100%;padding:11px;background:var(--cy);color:#070b14;font-size:13px}
  button.warn{width:100%;padding:10px;background:rgba(255,171,0,.14);border-color:var(--am);color:var(--am);font-size:12px}
  button.act{background:var(--cy);color:#070b14}
  .dpad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-bottom:10px}
  .dpad button{height:56px;font-size:18px}
  .stop{background:var(--rd)!important;border-color:var(--rd)!important;color:#fff!important;font-size:13px!important}
  .spd{background:var(--sub);border:1px solid var(--bdr);border-radius:8px;padding:8px 10px}
  .spd-top{display:flex;justify-content:space-between;font:700 11px ui-monospace,monospace;color:var(--mut);margin-bottom:5px}
  .spd-top b{color:var(--cy)}
  input[type=range]{width:100%;accent-color:var(--cy)}
  .sensors{display:grid;grid-template-columns:repeat(8,1fr);gap:5px;margin-top:6px}
  .sbox{background:var(--sub);border:1px solid var(--bdr);border-radius:8px;padding:6px 2px;text-align:center;font:700 10px ui-monospace,monospace}
  .sbox.w{background:#f2f6ff;color:#070b14;border-color:#fff}
  .sbox.b{background:#0b101e;color:var(--mut);border-color:#22304d}
  .sbox .idx{font-size:9px;opacity:.75}
  .sbox .clr{font-size:11px;margin-top:2px}
  .sbox .val{font-size:9px;margin-top:2px;opacity:.8}
  .status{font:11px ui-monospace,monospace;color:var(--mut);background:var(--sub);border:1px solid var(--bdr);border-radius:8px;padding:7px 9px;margin-top:8px;display:flex;justify-content:space-between;gap:8px}
  .status b{color:var(--txt);overflow:hidden;text-overflow:ellipsis;white-space:nowrap}
</style>
</head>
<body>
<div class="wrap">

  <!-- 1. IMU Turn & White-Line Stick -->
  <div class="card">
    <div class="hdr">
      <h2>IMU Turn Controller</h2>
      <span id="yawPill" class="pill">YAW: 0.0&deg;</span>
    </div>
    <div class="row">
      <div class="field">
        <label>Direction</label>
        <select id="turnDir">
          <option value="right">Right (+deg)</option>
          <option value="left">Left (-deg)</option>
        </select>
      </div>
      <div class="field">
        <label>Degrees</label>
        <input id="turnDeg" type="number" min="1" max="360" step="1" value="90">
      </div>
    </div>
    <div class="row">
      <div class="field">
        <label>Turn Speed (PWM)</label>
        <input id="turnPwm" type="number" min="55" max="255" step="5" value="100">
      </div>
      <div class="field">
        <label>Sensor Start Deg (&lt; Deg)</label>
        <input id="startDeg" type="number" min="0" max="359" step="1" value="55">
      </div>
    </div>
    <label class="chk">
      <input id="stickLine" type="checkbox" checked>
      <span>Stick to white line (sensor takeover after Sensor Start Deg)</span>
    </label>
    <button class="primary" onclick="runTurn()">EXECUTE TURN</button>
    <div class="status"><span>Status:</span><b id="stTurn">Idle</b></div>
  </div>

  <!-- 2. Separate Manual Control -->
  <div class="card">
    <div class="hdr">
      <h2>Manual Drive</h2>
      <span id="manPill" class="pill">STOPPED</span>
    </div>
    <div class="dpad">
      <span></span>
      <button data-dir="fwd">&#9650;</button>
      <span></span>
      <button data-dir="left">&#9664;</button>
      <button class="stop" onclick="stopManual()">STOP</button>
      <button data-dir="right">&#9654;</button>
      <span></span>
      <button data-dir="back">&#9660;</button>
      <span></span>
    </div>
    <div class="spd">
      <div class="spd-top"><span>MANUAL PWM</span><b id="manPwmVal">110</b></div>
      <input id="manPwm" type="range" min="45" max="255" step="5" value="110" oninput="$('manPwmVal').textContent=this.value">
    </div>
  </div>

  <!-- 3. 8 Sensors (Black / White) + 360 Calibrate -->
  <div class="card">
    <div class="hdr">
      <h2>IR Sensors (S0..S7)</h2>
      <span id="lineSummary" class="pill">W:0 B:8</span>
    </div>
    <button class="warn" onclick="cal360()">CALIBRATE SENSORS (360&deg; ROTATE)</button>
    <div id="sensorGrid" class="sensors"></div>
    <div class="status"><span>Last Action:</span><b id="stLast">Idle</b></div>
  </div>

</div>
<script>
const $ = id => document.getElementById(id);

// Build 8 sensor cards
const grid = $('sensorGrid');
for (let i = 0; i < 8; i++) {
  grid.innerHTML += `<div id="sc${i}" class="sbox b"><div class="idx">S${i}</div><div id="cc${i}" class="clr">B</div><div id="vc${i}" class="val">---</div></div>`;
}

async function runTurn() {
  const dir = $('turnDir').value;
  const deg = $('turnDeg').value;
  const pwm = $('turnPwm').value;
  const start = $('startDeg').value;
  const stick = $('stickLine').checked ? 1 : 0;
  $('stTurn').textContent = 'Turning...';
  try {
    const r = await fetch(`/turn?dir=${dir}&deg=${deg}&pwm=${pwm}&stick=${stick}&start=${start}`);
    const t = await r.text();
    $('stTurn').textContent = t;
    $('stLast').textContent = t;
  } catch (e) {
    $('stTurn').textContent = 'Request failed';
  }
}

async function cal360() {
  const pwm = $('turnPwm').value;
  $('stLast').textContent = 'Rotating 360°...';
  try {
    const r = await fetch(`/cal360?pwm=${pwm}`);
    $('stLast').textContent = await r.text();
  } catch (e) {
    $('stLast').textContent = 'Cal failed';
  }
}

// Separate manual control
let activeDir = null, hbTimer = null, heldKey = null;
function sendManual(dir) {
  const pwm = $('manPwm').value;
  fetch(`/manual?dir=${dir}&pwm=${pwm}`).catch(() => {});
}
function startManual(dir) {
  if (activeDir === dir) return;
  clearInterval(hbTimer);
  activeDir = dir;
  sendManual(dir);
  hbTimer = setInterval(() => sendManual(dir), 150);
  $('manPill').textContent = dir.toUpperCase();
  $('manPill').className = 'pill on';
  document.querySelectorAll('[data-dir]').forEach(b => b.classList.toggle('act', b.dataset.dir === dir));
}
function stopManual() {
  clearInterval(hbTimer); hbTimer = null; activeDir = null;
  sendManual('stop');
  $('manPill').textContent = 'STOPPED';
  $('manPill').className = 'pill';
  document.querySelectorAll('[data-dir]').forEach(b => b.classList.remove('act'));
}
document.querySelectorAll('[data-dir]').forEach(btn => {
  btn.addEventListener('pointerdown', e => { e.preventDefault(); startManual(btn.dataset.dir); });
  ['pointerup', 'pointercancel'].forEach(ev => btn.addEventListener(ev, stopManual));
  btn.addEventListener('pointerleave', e => { if (e.buttons) stopManual(); });
});
const KM = { ArrowUp:'fwd', w:'fwd', W:'fwd', ArrowDown:'back', s:'back', S:'back', ArrowLeft:'left', a:'left', A:'left', ArrowRight:'right', d:'right', D:'right' };
document.addEventListener('keydown', e => {
  if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
  if (e.key === ' ') { e.preventDefault(); heldKey = null; stopManual(); return; }
  const d = KM[e.key];
  if (d && !e.repeat) { e.preventDefault(); heldKey = e.key; startManual(d); }
});
document.addEventListener('keyup', e => { if (e.key === heldKey) { heldKey = null; stopManual(); } });
window.addEventListener('blur', () => { heldKey = null; stopManual(); });

// Poll 8 sensors + yaw
async function pollState() {
  try {
    const r = await fetch('/state');
    const d = await r.json();
    $('yawPill').textContent = `YAW: ${d.yaw.toFixed(1)}°`;
    $('lineSummary').textContent = `W:${d.w} B:${d.b}`;
    $('stLast').textContent = d.status; $('stTurn').textContent = d.status;
    for (let i = 0; i < 8; i++) {
      const isW = d.colors[i] === 'W';
      $(`sc${i}`).className = 'sbox ' + (isW ? 'w' : 'b');
      $(`cc${i}`).textContent = d.colors[i];
      $(`vc${i}`).textContent = d.vals[i];
    }
  } catch (e) {}
}
setInterval(pollState, 180);
pollState();
</script>
</body>
</html>
)HTML";

// ======================= HTTP HANDLERS (Core 0: queue only, never touch motors/sensors) =======================
void handleRoot() { server.send_P(200, "text/html", INDEX_HTML); }

void queueJob(const JobReq &j, const char *reply) {
    bool ok = false;
    portENTER_CRITICAL(&mux);
    if (!busy && pending.type == JOB_NONE) { pending = j; man.active = false; ok = true; }
    portEXIT_CRITICAL(&mux);
    server.send(200, "text/plain", ok ? reply : "Busy - wait for current action");
}

void handleTurn() {
    JobReq j = { JOB_TURN };
    j.left     = server.arg("dir") == "left";
    j.deg      = fabsf(server.arg("deg").toFloat());
    j.pwm      = constrain(server.arg("pwm").toInt(), ctrl.minTurnPwm, 255);
    j.stick    = server.arg("stick").toInt() != 0;
    j.startDeg = server.arg("start").toFloat();
    if (j.deg <= 0.0f) j.deg = 90.0f;
    if (j.stick && j.startDeg >= j.deg) j.startDeg = max(0.0f, j.deg - 15.0f);   // keep start < deg
    queueJob(j, "Turn started");
}

void handleCal360() {
    JobReq j = { JOB_CAL };
    j.pwm = constrain(server.arg("pwm").toInt(), ctrl.minTurnPwm, 220);
    queueJob(j, "Calibration started");
}

void handleManual() {
    String dir = server.arg("dir");
    int    pwm = constrain(server.arg("pwm").toInt(), 45, 255);
    ManualCmd m = { true, 0, 0, millis() };
    const char *st = "Manual STOP";
    if      (dir == "fwd")   { m.l =  pwm; m.r =  pwm; st = "Manual FWD"; }
    else if (dir == "back")  { m.l = -pwm; m.r = -pwm; st = "Manual BACK"; }
    else if (dir == "left")  { m.l = -pwm; m.r =  pwm; st = "Manual LEFT"; }
    else if (dir == "right") { m.l =  pwm; m.r = -pwm; st = "Manual RIGHT"; }
    else                     { m.active = false; }

    if (busy) { server.send(200, "text/plain", "Busy"); return; }
    portENTER_CRITICAL(&mux); man = m; portEXIT_CRITICAL(&mux);
    setStatus(st);
    server.send(200, "text/plain", st);
}

void handleState() {
    Snap s;
    portENTER_CRITICAL(&mux); s = snap; portEXIT_CRITICAL(&mux);

    char buf[420];
    int n = snprintf(buf, sizeof(buf), "{\"yaw\":%.1f,\"w\":%u,\"b\":%u,\"status\":\"%s\",\"colors\":[",
                     s.yaw, s.w, s.b, s.status);
    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++)
        n += snprintf(buf + n, sizeof(buf) - n, "%s\"%c\"", i ? "," : "", ((s.mask >> i) & 1) ? 'W' : 'B');
    n += snprintf(buf + n, sizeof(buf) - n, "],\"vals\":[");
    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++)
        n += snprintf(buf + n, sizeof(buf) - n, "%s%u", i ? "," : "", s.vals[i]);
    snprintf(buf + n, sizeof(buf) - n, "]}");
    server.send(200, "application/json", buf);
}

void webTask(void *) { for (;;) { server.handleClient(); delay(2); } }

// ======================= CONTROL (Core 1) =======================
void runJob(const JobReq &j) {
    busy = true;
    char buf[48];
    if (j.type == JOB_TURN) {
        setStatus("Turning...");
        TurnSide side = j.left ? TURN_LEFT : TURN_RIGHT;
        if (j.stick) {
            bool ok = ctrl.turnToLine(side, j.deg, j.startDeg, j.pwm);
            snprintf(buf, sizeof(buf), ok ? "Line locked after %.0f deg" : "No line lock, turned %.0f deg", fabsf(imu.yawDeg));
        } else {
            bool ok = ctrl.turnIMU(side, j.deg, j.pwm);
            snprintf(buf, sizeof(buf), ok ? "IMU turn OK (%.1f deg)" : "IMU turn timeout (%.1f deg)", fabsf(imu.yawDeg));
        }
        setStatus(buf);
    } else if (j.type == JOB_CAL) {
        calibrateSensors360(j.pwm);
    }
    ctrl.detectLine(3);
    publishSnapshot();
    busy = false;
}

void setup() {
    Serial.begin(115200);
    motors.begin();
    imuReady = imu.begin();
    if (imuReady) imu.calibrate();
    setStatus(imuReady ? "Idle" : "ERR: IMU not found");

    ctrl.tick   = publishSnapshot;     // dashboard data refreshed inside every blocking turn
    ctrl.tickMs = 40;

    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);
    server.on("/", handleRoot);
    server.on("/turn", handleTurn);
    server.on("/manual", handleManual);
    server.on("/cal360", handleCal360);
    server.on("/state", handleState);
    server.begin();
    xTaskCreatePinnedToCore(webTask, "web", 8192, NULL, 1, NULL, 0);

    Serial.printf("Control Dashboard -> http://%s (AP: %s | PASS: %s)\n",
                  WiFi.softAPIP().toString().c_str(), WIFI_AP_SSID, WIFI_AP_PASS);
}

void loop() {
    // 1. queued turn / calibration
    JobReq j; bool have = false;
    portENTER_CRITICAL(&mux);
    if (pending.type != JOB_NONE) { j = pending; pending.type = JOB_NONE; have = true; }
    portEXIT_CRITICAL(&mux);
    if (have) runJob(j);

    // 2. manual drive with failsafe
    static bool driving = false;
    ManualCmd m;
    portENTER_CRITICAL(&mux); m = man; portEXIT_CRITICAL(&mux);
    if (m.active && millis() - m.ms <= MANUAL_TIMEOUT_MS) {
        motors.setMotors(m.l, m.r);
        driving = true;
    } else if (driving) {
        motors.brake();
        driving = false;
        if (m.active) { portENTER_CRITICAL(&mux); man.active = false; portEXIT_CRITICAL(&mux); setStatus("Manual Failsafe"); }
    }

    // 3. always keep yaw + white/black readings fresh (idle, manual driving, anything)
    if (imuReady) imu.update();
    static uint32_t lastMs = 0;
    if (millis() - lastMs >= 80) {
        lastMs = millis();
        ctrl.detectLine(3);
        publishSnapshot();
    }
}
