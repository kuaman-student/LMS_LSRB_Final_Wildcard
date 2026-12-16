// ================== motor_dashboard.ino — ESP32 Wi-Fi Motor Test Server ==================
#include <WiFi.h>
#include <WebServer.h>
#include "motor.h"

#define WIFI_AP_SSID       "LMS_PROJECTX_AP"
#define WIFI_AP_PASS       "projectx123"
#define MANUAL_TIMEOUT_MS  400   // Auto-brake if browser drops connection

Motors    motors;
WebServer server(80);

bool          isDriving = false;
unsigned long lastCmdMs = 0;

static const char INDEX_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>ProjectX Motor Control</title>
<style>
  :root{--bg:#070b14;--card:#101728;--bdr:#22304d;--txt:#e6eef8;--mut:#8b9bb8;--cy:#00e5ff;--rd:#ff3b5c;--gn:#00e676}
  *{box-sizing:border-box;margin:0;padding:0;font-family:system-ui,-apple-system,sans-serif}
  body{background:var(--bg);color:var(--txt);min-height:100vh;display:flex;align-items:center;justify-content:center;padding:16px}
  .card{width:100%;max-width:340px;background:var(--card);border:1px solid var(--bdr);border-radius:16px;padding:18px;box-shadow:0 12px 32px rgba(0,0,0,.45)}
  .hdr{display:flex;justify-content:space-between;align-items:center;margin-bottom:14px}
  .hdr h1{font-size:15px;letter-spacing:.6px;color:var(--cy)}
  .pill{font:700 11px ui-monospace,monospace;padding:3px 9px;border-radius:99px;background:#1a2540;color:var(--mut)}
  .pill.on{background:rgba(0,230,118,.18);color:var(--gn)}
  .dpad{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;margin:10px 0 16px}
  button{height:68px;border-radius:12px;border:1px solid rgba(0,229,255,.3);background:#152038;color:var(--cy);font-size:22px;font-weight:700;cursor:pointer;touch-action:none;user-select:none;-webkit-user-select:none}
  button.act{background:var(--cy);color:#070b14;box-shadow:0 0 18px rgba(0,229,255,.55)}
  .stop{background:var(--rd);border-color:var(--rd);color:#fff;font-size:14px;letter-spacing:.5px}
  .stop:active{opacity:.8}
  .spd{background:#0b101e;border:1px solid var(--bdr);border-radius:10px;padding:10px 12px;margin-bottom:12px}
  .spd-top{display:flex;justify-content:space-between;font:700 12px ui-monospace,monospace;color:var(--mut);margin-bottom:6px}
  .spd-top b{color:var(--cy)}
  input[type=range]{width:100%;accent-color:var(--cy);cursor:pointer}
  .stat{background:#0b101e;border:1px solid var(--bdr);border-radius:10px;padding:8px 10px;font:12px ui-monospace,monospace;color:var(--mut);display:flex;justify-content:space-between}
  .stat b{color:var(--txt)}
  .hint{margin-top:10px;text-align:center;font-size:11px;color:var(--mut)}
</style>
</head>
<body>
<div class="card">
  <div class="hdr">
    <h1>MOTOR TEST</h1>
    <span id="state" class="pill">STOPPED</span>
  </div>

  <div class="dpad">
    <span></span>
    <button data-dir="fwd" title="Forward (W / Up)">&#9650;</button>
    <span></span>
    <button data-dir="left" title="Left (A / Left)">&#9664;</button>
    <button class="stop" onclick="stopDrive()" title="Brake (Space)">STOP</button>
    <button data-dir="right" title="Right (D / Right)">&#9654;</button>
    <span></span>
    <button data-dir="back" title="Backward (S / Down)">&#9660;</button>
    <span></span>
  </div>

  <div class="spd">
    <div class="spd-top"><span>PWM SPEED</span><b id="pwmVal">120</b></div>
    <input id="pwm" type="range" min="40" max="255" step="5" value="120" oninput="document.getElementById('pwmVal').textContent=this.value">
  </div>

  <div class="stat">
    <span>PWM L/R: <b id="lr">0 / 0</b></span>
    <span>Failsafe: <b>400ms</b></span>
  </div>
  <div class="hint">Hold button or WASD / Arrow keys &middot; Release or Space = brake</div>
</div>

<script>
const $ = id => document.getElementById(id);
const LABELS = { fwd: 'FORWARD', back: 'BACKWARD', left: 'LEFT', right: 'RIGHT' };
let activeDir = null, hbTimer = null, heldKey = null;

function sendDrive(dir) {
  const pwm = $('pwm').value;
  fetch(`/drive?dir=${dir}&pwm=${pwm}`)
    .then(r => r.text())
    .then(txt => { $('lr').textContent = txt; })
    .catch(() => {});
}

function setUI(dir) {
  const s = $('state');
  s.textContent = dir ? LABELS[dir] : 'STOPPED';
  s.className = 'pill' + (dir ? ' on' : '');
  document.querySelectorAll('[data-dir]').forEach(b => b.classList.toggle('act', b.dataset.dir === dir));
}

function startDrive(dir) {
  if (activeDir === dir) return;
  clearInterval(hbTimer);
  activeDir = dir;
  sendDrive(dir);
  hbTimer = setInterval(() => sendDrive(dir), 150);
  setUI(dir);
}

function stopDrive() {
  clearInterval(hbTimer);
  hbTimer = null;
  if (activeDir !== null) {
    activeDir = null;
    sendDrive('stop');
  } else {
    sendDrive('stop');
  }
  setUI(null);
}

document.querySelectorAll('[data-dir]').forEach(btn => {
  btn.addEventListener('pointerdown', e => { e.preventDefault(); startDrive(btn.dataset.dir); });
  ['pointerup', 'pointercancel'].forEach(ev => btn.addEventListener(ev, stopDrive));
  btn.addEventListener('pointerleave', e => { if (e.buttons) stopDrive(); });
});

const KEY_MAP = {
  ArrowUp: 'fwd', w: 'fwd', W: 'fwd',
  ArrowDown: 'back', s: 'back', S: 'back',
  ArrowLeft: 'left', a: 'left', A: 'left',
  ArrowRight: 'right', d: 'right', D: 'right'
};
document.addEventListener('keydown', e => {
  if (e.key === ' ') { e.preventDefault(); heldKey = null; stopDrive(); return; }
  const dir = KEY_MAP[e.key];
  if (dir && !e.repeat) { e.preventDefault(); heldKey = e.key; startDrive(dir); }
});
document.addEventListener('keyup', e => { if (e.key === heldKey) { heldKey = null; stopDrive(); } });
window.addEventListener('blur', () => { heldKey = null; stopDrive(); });
</script>
</body>
</html>
)HTML";

void handleRoot() {
    server.send_P(200, "text/html", INDEX_HTML);
}

void handleDrive() {
    String dir = server.arg("dir");
    int    pwm = constrain(server.arg("pwm").toInt(), 40, 255);

    if (dir == "fwd") {
        motors.setMotors(pwm, pwm);
        isDriving = true;
        lastCmdMs = millis();
    } else if (dir == "back") {
        motors.setMotors(-pwm, -pwm);
        isDriving = true;
        lastCmdMs = millis();
    } else if (dir == "left") {
        motors.setMotors(-pwm, pwm);
        isDriving = true;
        lastCmdMs = millis();
    } else if (dir == "right") {
        motors.setMotors(pwm, -pwm);
        isDriving = true;
        lastCmdMs = millis();
    } else {
        motors.brake();
        isDriving = false;
    }

    server.send(200, "text/plain", String(motors.pwmL) + " / " + String(motors.pwmR));
}

void setup() {
    Serial.begin(115200);
    motors.begin();

    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);

    server.on("/", handleRoot);
    server.on("/drive", handleDrive);
    server.begin();

    Serial.printf("Motor Dashboard -> http://%s (AP: %s | PASS: %s)\n",
                  WiFi.softAPIP().toString().c_str(), WIFI_AP_SSID, WIFI_AP_PASS);
}

void loop() {
    server.handleClient();

    // Failsafe: auto-brake if browser stops sending heartbeat
    if (isDriving && (millis() - lastCmdMs > MANUAL_TIMEOUT_MS)) {
        motors.brake();
        isDriving = false;
    }
}