// ================== dryRun.ino — setup + web dashboard for dryRun.h ==================
// Web server: Core 0 task (only queues jobs / reads a snapshot). Dry run + calibration: Core 1 (loop).
#include <WiFi.h>
#include <Preferences.h>
#include "dryRun.h"
#if WIFI_ENABLED
  #include <WebServer.h>
#endif

#define WIFI_AP_SSID  "LMS_PROJECTX_AP"
#define WIFI_AP_PASS  "projectx123"
#define LED_PIN       2

IMU       imu;
Motors    motors;
Sensors   sensors;
Encoders  enc;
Control   ctrl(imu, motors, sensors);
DryRun    dry(imu, motors, sensors, enc, ctrl);
#if WIFI_ENABLED
WebServer server(80);
#endif

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
SemaphoreHandle_t snapMx;
Preferences prefs;
#define BTN_PIN 5
uint8_t stage = 0;
struct Snap {
    DryInfo info;
    float yaw, gz;
    uint8_t mask, jmask, winCnt;
    uint16_t vals[IR_SENSOR_COUNT], jvals[IR_SENSOR_COUNT];
    uint16_t raw[IR_SENSOR_COUNT], cmin[IR_SENSOR_COUNT], cmax[IR_SENSOR_COUNT];
    float jconfL, jconfR;
    int pwmL, pwmR;
    DryRun::SampleTrace trace;
};
Snap snap;
volatile uint8_t job  = 0;       // 1 = dry run, 2 = calibrate IR 360, 3 = replay, 4 = save params, 5 = cal IMU, 6 = reset run
volatile bool    busy = false;
bool imuReady = false;

void publish() {
    if (busy && digitalRead(BTN_PIN) == LOW) dry.emergencyStop();
    if (!snapMx || xSemaphoreTake(snapMx, pdMS_TO_TICKS(5)) != pdTRUE) return;
    snap.info = dry.info;
    snap.yaw  = imu.yawDeg;  snap.gz = imu.gyroZ;
    snap.mask   = ctrl.lastLine.whiteMask;
    snap.jmask  = ctrl.lastLine.juncWhiteMask;
    snap.winCnt = ctrl.getWinCount();
    snap.jconfL = ctrl.lastLine.juncConfL;
    snap.jconfR = ctrl.lastLine.juncConfR;
    memcpy(snap.vals,  ctrl.lastLine.avgVal,  sizeof(snap.vals));
    memcpy(snap.jvals, ctrl.lastLine.juncAvg, sizeof(snap.jvals));
    memcpy(snap.raw,   sensors.raw,           sizeof(snap.raw));
    memcpy(snap.cmin,  sensors.calMin,        sizeof(snap.cmin));
    memcpy(snap.cmax,  sensors.calMax,        sizeof(snap.cmax));
    snap.pwmL = motors.pwmL; snap.pwmR = motors.pwmR; snap.trace = dry.trace;
    xSemaphoreGive(snapMx);
}

#if WIFI_ENABLED
static const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1"><title>ProjectX Dry Run</title>
<style>
:root{--bg:#060a12;--card:#0e1626;--sub:#090f1b;--bdr:#1e2d4a;--txt:#e6eef8;--mut:#8395b4;--cy:#00e5ff;--gn:#00e676;--rd:#ff3b5c;--am:#ffab00;--pu:#a78bfa}
*{box-sizing:border-box;margin:0;padding:0;font-family:system-ui,-apple-system,sans-serif}
body{background:var(--bg);color:var(--txt);padding:12px;display:flex;justify-content:center}
.wrap{width:100%;max-width:760px;display:flex;flex-direction:column;gap:12px}
.estop{width:100%;padding:15px;border:none;border-radius:12px;background:linear-gradient(135deg,#ff2a54,#d90429);color:#fff;font-size:15px;font-weight:800;letter-spacing:.8px;cursor:pointer;box-shadow:0 4px 18px rgba(255,42,84,.35)}
.estop:active{transform:scale(.99)}
.card{background:var(--card);border:1px solid var(--bdr);border-radius:14px;padding:14px}
.hdr{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px;gap:8px;flex-wrap:wrap}
.hdr h3{font-size:12px;letter-spacing:.7px;color:var(--cy);text-transform:uppercase}
.pill{font:700 11px ui-monospace,monospace;padding:4px 10px;border-radius:99px;background:#16223a;color:var(--mut);border:1px solid var(--bdr)}
.pill.run{background:rgba(0,229,255,.15);color:var(--cy);border-color:rgba(0,229,255,.4)}
.pill.ok{background:rgba(0,230,118,.15);color:var(--gn);border-color:rgba(0,230,118,.4)}
.pill.warn{background:rgba(255,171,0,.15);color:var(--am);border-color:rgba(255,171,0,.4)}
.pill.err{background:rgba(255,59,92,.18);color:var(--rd);border-color:rgba(255,59,92,.45)}
.st-msg{font:600 13px ui-monospace,monospace;color:var(--txt);background:var(--sub);border:1px solid var(--bdr);border-radius:9px;padding:9px 11px;margin-bottom:10px}
.btns{display:grid;grid-template-columns:repeat(auto-fit,minmax(135px,1fr));gap:8px}
button.act{border:1px solid var(--bdr);border-radius:10px;padding:10px 8px;font-size:12px;font-weight:700;cursor:pointer;background:#142038;color:var(--txt);transition:.12s}
button.act:hover{border-color:var(--cy)}
button.act:active{transform:scale(.98)}
button.go{background:var(--cy);color:#060a12;border-color:var(--cy)}
button.replay{background:rgba(0,230,118,.16);color:var(--gn);border-color:rgba(0,230,118,.45)}
button.cal{background:rgba(255,171,0,.14);color:var(--am);border-color:rgba(255,171,0,.4)}
button.rst{background:rgba(167,139,250,.14);color:var(--pu);border-color:rgba(167,139,250,.4)}
button.rbt{background:rgba(255,59,92,.12);color:#ff8fa3;border-color:rgba(255,59,92,.35)}
.sensors{display:grid;grid-template-columns:repeat(8,1fr);gap:6px}
@media(max-width:600px){.sensors{grid-template-columns:repeat(4,1fr)}}
.sbox{background:var(--sub);border:1px solid var(--bdr);border-radius:9px;padding:7px 3px;text-align:center;font:700 11px ui-monospace,monospace;transition:.08s}
.sbox.W{background:#f2f6ff;color:#060a12;border-color:#fff;box-shadow:0 0 10px rgba(255,255,255,.2)}
.sbox.B{background:#090f1b;color:var(--mut)}
.sbox .idx{font-size:9px;opacity:.75}
.sbox .clr{font-size:13px;margin:2px 0}
.sbox .val{font-size:10px;opacity:.95}
.sbox .meta{font-size:8.5px;font-weight:600;opacity:.78;margin-top:3px;line-height:1.3;border-top:1px solid rgba(131,149,180,.22);padding-top:3px}
.sbox.W .meta{border-top-color:rgba(6,10,18,.18)}
.kpis{display:grid;grid-template-columns:repeat(auto-fit,minmax(110px,1fr));gap:8px}
.kpi{background:var(--sub);border:1px solid var(--bdr);border-radius:9px;padding:8px 10px}
.kpi span{display:block;font-size:10px;color:var(--mut);text-transform:uppercase}
.kpi b{font:700 13px ui-monospace,monospace;color:var(--txt)}
.grid2{display:grid;grid-template-columns:1fr 1fr;gap:10px}
@media(max-width:560px){.grid2{grid-template-columns:1fr}}
.box{background:var(--sub);border:1px solid var(--bdr);border-radius:9px;padding:9px 10px}
.box label{display:block;font-size:10px;color:var(--mut);text-transform:uppercase;margin-bottom:4px}
.box pre{font:12px ui-monospace,monospace;white-space:pre-wrap;color:#dce8fa;word-break:break-word}
.log{max-height:175px;overflow-y:auto;background:var(--sub);border:1px solid var(--bdr);border-radius:9px;padding:9px 10px;font:11px/1.5 ui-monospace,monospace;color:#b8c9e6}
.slist{max-height:190px;overflow-y:auto;background:var(--sub);border:1px solid var(--bdr);border-radius:9px;padding:9px 10px;font:11px/1.5 ui-monospace,monospace;color:#9ef6ff}
.pgrid{display:grid;grid-template-columns:repeat(auto-fill,minmax(120px,1fr));gap:8px;margin-bottom:10px}
.pf{background:var(--sub);border:1px solid var(--bdr);border-radius:8px;padding:6px 8px}
.pf label{display:block;font-size:10px;color:var(--mut);margin-bottom:3px}
.pf input{width:100%;background:#0e1626;border:1px solid var(--bdr);border-radius:6px;color:var(--txt);padding:5px 7px;font:600 12px ui-monospace,monospace}
</style></head><body>
<div class="wrap">
  <button class="estop" onclick="es()">EMERGENCY STOP (SPACEBAR)</button>

  <div class="card">
    <div class="hdr">
      <h3>Mission Control</h3>
      <span id="stPill" class="pill">IDLE</span>
    </div>
    <div id="stMsg" class="st-msg">Idle</div>
    <div class="btns">
      <button class="act go" onclick="f('/start')">START DRY RUN</button>
      <button class="act replay" onclick="f('/run')">ACTUAL RUN</button>
      <button class="act cal" onclick="f('/cal')">CALIBRATE IR (&plusmn;45&deg; &times;2)</button>
      <button class="act cal" onclick="f('/imucal')">CALIBRATE IMU</button>
      <button class="act rst" onclick="f('/reset')">RESET RUN</button>
      <button class="act rbt" onclick="if(confirm('Reboot ESP32 now?'))f('/reboot')">REBOOT ESP32</button>
      <button class="act" onclick="f('/samples').then(()=>setTimeout(lt,150))">CAPTURE SAMPLES</button>
    </div>
  </div>

  <div class="card">
    <div class="hdr">
      <h3>IR Array (S0 .. S7)</h3>
      <span id="wbPill" class="pill">W:0 B:8</span>
    </div>
    <div class="sensors" id="sn"></div>
  </div>

  <div class="card">
    <div class="hdr">
      <h3>Live Telemetry</h3>
      <span id="rtPill" class="pill">FORWARD</span>
    </div>
    <div class="kpis" id="kpis"></div>
  </div>

  <div class="card">
    <div class="hdr"><h3>Maze Exploration State</h3></div>
    <div class="grid2">
      <div class="box"><label>Last Junction</label><pre id="jn">--</pre></div>
      <div class="box"><label>Stored Replay Route</label><pre id="ro">(none)</pre></div>
      <div class="box"><label>DFS Stack (id[opts&gt;took])</label><pre id="sk">(empty)</pre></div>
      <div class="box"><label>Current Path (LSRB)</label><pre id="pa">(empty)</pre></div>
    </div>
  </div>

  <div class="card">
    <div class="hdr"><h3>Event Log (Newest First)</h3></div>
    <div class="log" id="lg"></div>
  </div>
  <div class="card">
    <div class="hdr">
      <h3>Rolling / Captured Samples &amp; Time</h3>
      <div style="display:flex;gap:6px;align-items:center">
        <span id="smMeta" class="pill">0 smpl</span>
        <button class="act" onclick="f('/samples').then(()=>setTimeout(lt,150))" style="padding:4px 9px;font-size:11px">BURST</button>
        <button class="act" onclick="f('/live').then(()=>setTimeout(lt,120))" style="padding:4px 9px;font-size:11px">LIVE</button>
      </div>
    </div>
    <div id="winAvg" class="st-msg" style="font-size:11px;margin-bottom:8px">Win Avg: --</div>
    <div class="slist" id="smList">(waiting for samples...)</div>
  </div>

  <div class="card">
    <div class="hdr">
      <h3>PID &amp; Maze Parameters</h3>
      <div>
        <button class="act" onclick="ap()" style="padding:6px 12px">APPLY</button>
        <button class="act go" onclick="sv()" style="padding:6px 12px">SAVE TO FLASH</button>
      </div>
    </div>
    <div class="pgrid" id="pr"></div>
  </div>
</div>

<script>
const $=i=>document.getElementById(i);
const SN=['IDLE','CALIB','RUNNING','DONE','EXHAUSTED','E-STOP','ERROR'];
const SC=['','warn','run','ok','warn','err','err'];
const K=[
  ['kp','Kp'],['ki','Ki'],['kd','Kd'],
  ['base','Base PWM'],['creep','Creep PWM'],['turn','Turn PWM'],['ct','Cal Turn PWM'],
  ['run','Replay PWM'],['rc','Replay Creep'],
  ['dec','Decide (mm)'],['mov','Axle Move (mm)'],
  ['ts','90° IR Start'],['uts','180° IR Start'],
  ['end','End Box (mm)'],['dead','Dead End (mm)'],
  ['yk','Yaw Hold Kp'],['mt','Loop Tol (mm)'],
  ['fs','Follow Smpl'],['tos','Takeover Smpl'],
  ['js','Junc Smpl'],['cs','Cal Smpl'],['ws','Win Smpl'],['to','IR Timeout (us)']
];
$('sn').innerHTML=Array.from({length:8},(_,i)=>`<div class="sbox B"><div class="idx">S${i}</div><div class="clr">B</div><div class="val">---</div><div class="meta"><div>R:---</div><div>m:---</div><div>M:---</div></div></div>`).join('');
$('pr').innerHTML=K.map(k=>`<div class="pf"><label>${k[1]}</label><input id="p_${k[0]}" step="any"></div>`).join('');

const f=u=>fetch(u).catch(()=>{});
const es=()=>f('/estop');
function ap(){return fetch('/set?'+K.map(k=>k[0]+'='+encodeURIComponent($('p_'+k[0]).value)).join('&')).then(lp).catch(()=>{})}
function sv(){ap().then(()=>f('/save'))}
function lp(){fetch('/params').then(r=>r.json()).then(p=>K.forEach(k=>$('p_'+k[0]).value=p[k[0]]))}
document.addEventListener('keydown',e=>{
  if(e.target.tagName==='INPUT')return;
  if(e.code==='Space'){e.preventDefault();es();}
});

async function u(){
  try{
    const s=await(await fetch('/state')).json();
    const pill=$('stPill');
    pill.textContent=SN[s.st]||'IDLE';
    pill.className='pill '+(SC[s.st]||'');
    $('stMsg').textContent=s.msg;

    let wc=0;
    const b=$('sn').children;
    for(let i=0;i<8;i++){
      if(s.c[i]==='W')wc++;
      b[i].className='sbox '+s.c[i];
      b[i].children[1].textContent=s.c[i];
      b[i].children[2].textContent='N:'+s.v[i];
      const m=b[i].children[3].children;
      m[0].textContent='R:'+s.r[i];
      m[1].textContent='m:'+s.mn[i];
      m[2].textContent='M:'+s.mx[i];
    }
    $('wbPill').textContent=`W:${wc} B:${8-wc}`;

    const rtp=$('rtPill');
    rtp.textContent=s.rt?'BACKTRACKING':'EXPLORING';
    rtp.className='pill '+(s.rt?'warn':'run');

    $('kpis').innerHTML=[
      ['Yaw / GyroZ',`${s.yaw}° / ${s.gz}`],
      ['Heading / Pos',`H${s.hdg} (${s.px}, ${s.py})`],
      ['Segment',`${s.seg} mm`],
      ['Motor PWM',`${s.pl} / ${s.pr}`],
      ['Line Error',`${s.err}`],
      ['PID (P/I/D)',`${s.pt} / ${s.it} / ${s.dt}`],
      ['Nodes / Stack',`${s.nj} / ${s.sp}`]
    ].map(x=>`<div class="kpi"><span>${x[0]}</span><b>${x[1]}</b></div>`).join('');

    $('jn').textContent=s.jn||'--';
    $('sk').textContent=s.sk||'(empty)';
    $('pa').textContent=s.pa||'(empty)';
    $('ro').textContent=s.ro||'(none)';
    $('lg').innerHTML=s.lg.map(l=>`<div>${l.replace(/</g,'&lt;')}</div>`).join('');
    $('winAvg').textContent=`Win(${s.wc}) Avg: [${(s.jv||[]).join(', ')}] | Conf L:${s.cl} R:${s.cr}`;
    if(s.smSeq!==lastSmSeq){lastSmSeq=s.smSeq;lt();}
  }catch(e){}
  setTimeout(u,80);
}
let lastSmSeq=-1;
async function lt(){
  try{
    const d=await(await fetch('/trace')).json();
    const sm=d.sm||[];
    const hz=d.tot>0?Math.round((sm.length*1000)/d.tot):0;
    $('smMeta').textContent=`${d.tag||'LIVE'} | ${sm.length} smpl | ${d.tot}ms (${hz}Hz)`;
    $('smList').innerHTML=sm.length?sm.map(x=>`<div>#${String(x.i).padStart(2,'0')} +${x.t}ms : [${x.v.join(', ')}]</div>`).join(''):'(no samples yet)';
  }catch(e){}
}
lp();u();lt();
</script></body></html>)HTML";

static void esc(String &o, const char *s) { for (; *s; s++) o += (*s == '"' || *s == '\\' || *s < 32) ? ' ' : *s; }

static float argFloat(const char *name, float cur, float lo, float hi) {
    if (!server.hasArg(name)) return cur;
    String v = server.arg(name); v.trim();
    if (v.length() == 0) return cur;
    return constrain(v.toFloat(), lo, hi);
}

static int argInt(const char *name, int cur, int lo, int hi) {
    if (!server.hasArg(name)) return cur;
    String v = server.arg(name); v.trim();
    if (v.length() == 0) return cur;
    return constrain(v.toInt(), lo, hi);
}

void handleState() {
    Snap s;
    if (!snapMx || xSemaphoreTake(snapMx, pdMS_TO_TICKS(50)) != pdTRUE) { server.send(503, "text/plain", "busy"); return; }
    s = snap; xSemaphoreGive(snapMx);
    const DryInfo &i = s.info;
    String j; j.reserve(8192);
    j += "{\"st\":"; j += (int)i.state;
    j += ",\"msg\":\""; esc(j, i.status);
    j += "\",\"yaw\":"; j += String(s.yaw, 1);
    j += ",\"gz\":";    j += String(s.gz, 1);
    j += ",\"hdg\":";   j += i.hdg;
    j += ",\"rt\":";    j += i.retreat ? 1 : 0;
    j += ",\"px\":";    j += i.px;
    j += ",\"py\":";    j += i.py;
    j += ",\"seg\":";   j += String(i.segMm, 0);
    j += ",\"pl\":";    j += s.pwmL;
    j += ",\"pr\":";    j += s.pwmR;
    j += ",\"err\":";   j += String(i.err, 0);
    j += ",\"pt\":";    j += String(i.pTerm, 1);
    j += ",\"it\":";    j += String(i.iTerm, 1);
    j += ",\"dt\":";    j += String(i.dTerm, 1);
    j += ",\"nj\":";    j += i.nJ;
    j += ",\"sp\":";    j += i.sp;
    j += ",\"c\":[";
    for (uint8_t k = 0; k < IR_SENSOR_COUNT; k++) { if (k) j += ","; j += ((s.mask >> k) & 1) ? "\"W\"" : "\"B\""; }
    j += "],\"v\":[";
    for (uint8_t k = 0; k < IR_SENSOR_COUNT; k++) { if (k) j += ","; j += s.vals[k]; }
    j += "],\"r\":[";
    for (uint8_t k = 0; k < IR_SENSOR_COUNT; k++) { if (k) j += ","; j += s.raw[k]; }
    j += "],\"mn\":[";
    for (uint8_t k = 0; k < IR_SENSOR_COUNT; k++) { if (k) j += ","; j += s.cmin[k]; }
    j += "],\"mx\":[";
    for (uint8_t k = 0; k < IR_SENSOR_COUNT; k++) { if (k) j += ","; j += s.cmax[k]; }
    j += "],\"jn\":\""; esc(j, i.junc);
    j += "\",\"sk\":\""; esc(j, i.stack);
    j += "\",\"pa\":\""; esc(j, i.path);
    j += "\",\"ro\":\""; esc(j, i.route);
    j += "\",\"wc\":"; j += (int)s.winCnt;
    j += ",\"cl\":";   j += String(s.jconfL, 0);
    j += ",\"cr\":";   j += String(s.jconfR, 0);
    j += ",\"jv\":[";
    for (uint8_t k = 0; k < IR_SENSOR_COUNT; k++) { if (k) j += ","; j += s.jvals[k]; }
    j += "],\"smSeq\":"; j += (unsigned int)s.trace.seq;
    j += ",\"lg\":[";
    for (int k = 0; k < DR_LOG_N && k < i.logSeq; k++) {
        if (k) j += ",";
        j += "\""; esc(j, i.log[(i.logSeq - 1 - k) % DR_LOG_N]); j += "\"";
    }
    j += "]}";
    server.send(200, "application/json", j);
}

void handleTrace() {
    Snap s;
    if (!snapMx || xSemaphoreTake(snapMx, pdMS_TO_TICKS(50)) != pdTRUE) { server.send(503, "text/plain", "busy"); return; }
    s = snap; xSemaphoreGive(snapMx);
    String j; j.reserve(4800);
    j += "{\"seq\":"; j += (unsigned int)s.trace.seq;
    j += ",\"tag\":\""; esc(j, s.trace.tag);
    j += "\",\"tot\":"; j += String(s.trace.totalUs / 1000.0f, 2);
    j += ",\"sm\":[";
    uint8_t scnt = min(s.trace.count, (uint8_t)CTRL_MAX_JUNC_WIN);
    for (uint8_t k = 0; k < scnt; k++) {
        if (k) j += ",";
        j += "{\"i\":"; j += (int)(k + 1);
        j += ",\"t\":"; j += String(s.trace.timeMs[k], 2);
        j += ",\"v\":[";
        for (uint8_t c = 0; c < IR_SENSOR_COUNT; c++) { if (c) j += ","; j += s.trace.val[k][c]; }
        j += "]}";
    }
    j += "]}";
    server.send(200, "application/json", j);
}

void handleParams() {
    DryParams p = dry.getStaged();
    String j = "{\"kp\":" + String(p.kp, 4) + ",\"ki\":" + String(p.ki, 4) + ",\"kd\":" + String(p.kd, 3) +
               ",\"base\":" + p.baseSpeed + ",\"creep\":" + p.creepSpeed + ",\"turn\":" + p.turnSpeed + ",\"ct\":" + p.calTurnSpeed +
               ",\"dec\":" + p.decideMm + ",\"mov\":" + p.moveMm + ",\"ts\":" + p.turnStartDeg + ",\"uts\":" + p.uTurnStartDeg +
               ",\"end\":" + p.endBoxMm + ",\"dead\":" + p.deadEndMm + ",\"yk\":" + p.yawKp +
               ",\"run\":" + p.runSpeed + ",\"rc\":" + p.runCreep + ",\"mt\":" + p.matchTolMm +
               ",\"fs\":" + p.followSamples + ",\"tos\":" + p.takeoverSamples +
               ",\"js\":" + p.juncSamples + ",\"cs\":" + p.calSamples + ",\"ws\":" + p.juncWinSamples + ",\"to\":" + p.irTimeoutUs + "}";
    server.send(200, "application/json", j);
}

void handleSet() {
    DryParams p = dry.getStaged();
    p.kp              = argFloat("kp",   p.kp,              0.0f,   5.0f);
    p.ki              = argFloat("ki",   p.ki,              0.0f,   5.0f);
    p.kd              = argFloat("kd",   p.kd,              0.0f,  10.0f);
    p.baseSpeed       = argInt("base",   p.baseSpeed,        30,    255);
    p.creepSpeed      = argInt("creep",  p.creepSpeed,       30,    255);
    p.turnSpeed       = argInt("turn",   p.turnSpeed,        30,    255);
    p.calTurnSpeed    = argInt("ct",     p.calTurnSpeed,     30,    220);
    p.decideMm        = argFloat("dec",  p.decideMm,        0.0f, 500.0f);
    p.moveMm          = argFloat("mov",  p.moveMm,          0.0f, 500.0f);
    p.turnStartDeg    = argFloat("ts",   p.turnStartDeg,    0.0f,  85.0f);
    p.uTurnStartDeg   = argFloat("uts",  p.uTurnStartDeg,   0.0f, 175.0f);
    p.endBoxMm        = argFloat("end",  p.endBoxMm,        1.0f, 500.0f);
    p.deadEndMm       = argFloat("dead", p.deadEndMm,       1.0f, 500.0f);
    p.yawKp           = argFloat("yk",   p.yawKp,           0.0f,  50.0f);
    p.runSpeed        = argInt("run",    p.runSpeed,         30,    255);
    p.runCreep        = argInt("rc",     p.runCreep,         30,    255);
    p.matchTolMm      = argFloat("mt",   p.matchTolMm,      1.0f, 500.0f);
    p.followSamples   = (uint8_t)argInt("fs",  p.followSamples,    1, 120);
    p.takeoverSamples = (uint8_t)argInt("tos", p.takeoverSamples,  1, 120);
    p.juncSamples     = (uint8_t)argInt("js",  p.juncSamples,      1, 120);
    p.calSamples      = (uint8_t)argInt("cs",  p.calSamples,       1, 120);
    p.juncWinSamples  = (uint8_t)argInt("ws",  p.juncWinSamples,   1, CTRL_MAX_JUNC_WIN);
    p.irTimeoutUs     = (uint16_t)argInt("to", p.irTimeoutUs,    400, QTRX_TIMEOUT_US);
    if (p.moveMm < p.decideMm) p.moveMm = p.decideMm;
    dry.stageParams(p);
    server.send(200, "text/plain", "ok");
}

void queue(uint8_t j) {
    bool ok = false;
    portENTER_CRITICAL(&mux);
    if (!busy && job == 0) { job = j; ok = true; }
    portEXIT_CRITICAL(&mux);
    server.send(200, "text/plain", ok ? "started" : "busy");
}

void webTask(void *) { for (;;) { server.handleClient(); delay(2); } }
#endif // WIFI_ENABLED

void setup() {
    Serial.begin(115200);
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);
    pinMode(BTN_PIN, INPUT_PULLUP);
    snapMx = xSemaphoreCreateMutex();
    motors.begin();
    enc.begin();
    sensors.begin();
    imuReady = imu.begin();
    if (imuReady) imu.calibrate();

    dry.ledPin  = LED_PIN;
    dry.tick    = publish;
    ctrl.tick   = publish;
    dry.tickMs  = 25;
    ctrl.tickMs = 25;
    if (!imuReady) {
        dry.info.state = DR_ERROR;
        strcpy(dry.info.status, "ERR: IMU not found (SDA=21, SCL=22)");
    }

    prefs.begin("projectx", false);
    uint16_t cm[IR_SENSOR_COUNT], cx[IR_SENSOR_COUNT];
    if (prefs.getBytesLength("cmin") == sizeof(cm) && prefs.getBytesLength("cmax") == sizeof(cx)) {
        prefs.getBytes("cmin", cm, sizeof(cm)); prefs.getBytes("cmax", cx, sizeof(cx));
        memcpy(sensors.calMin, cm, sizeof(cm)); memcpy(sensors.calMax, cx, sizeof(cx));
        if (sensors.isCalibrated()) stage = 1;
    }
    if (ctrl.useRawThreshold && stage == 0) stage = 1;
    DryParams sp;
    if (prefs.getBytesLength("par18c") == sizeof(sp)) {
        prefs.getBytes("par18c", &sp, sizeof(sp));
        if (sp.moveMm < sp.decideMm) sp.moveMm = sp.decideMm;
        sp.followSamples   = constrain(sp.followSamples,   (uint8_t)1, (uint8_t)120);
        sp.takeoverSamples = constrain(sp.takeoverSamples, (uint8_t)1, (uint8_t)120);
        sp.juncSamples     = constrain(sp.juncSamples,     (uint8_t)1, (uint8_t)120);
        sp.calSamples      = constrain(sp.calSamples,      (uint8_t)1, (uint8_t)120);
        sp.calTurnSpeed    = constrain(sp.calTurnSpeed,    30, 220);
        sp.juncWinSamples  = constrain(sp.juncWinSamples,  (uint8_t)1, (uint8_t)CTRL_MAX_JUNC_WIN);
        sp.irTimeoutUs     = constrain(sp.irTimeoutUs,     (uint16_t)400, (uint16_t)QTRX_TIMEOUT_US);
        dry.loadParams(sp);
    } else {
        dry.loadParams(dry.p);
    }
    String rt = prefs.getString("route", "#");
    if (rt != "#") { dry.setRoute(rt.c_str()); if (stage >= 1) stage = 2; }

#if WIFI_ENABLED
    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);
    server.on("/",       []() { server.send_P(200, "text/html", PAGE); });
    server.on("/state",  handleState);
    server.on("/params", handleParams);
    server.on("/set",    handleSet);
    server.on("/start",  []() { queue(1); });
    server.on("/cal",    []() { queue(2); });
    server.on("/run",    []() { queue(3); });
    server.on("/save",   []() { queue(4); });
    server.on("/imucal", []() { queue(5); });
    server.on("/reset",  []() { queue(6); });
    server.on("/trace",   handleTrace);
    server.on("/samples", []() { queue(7); });
    server.on("/live",    []() { queue(8); });
    server.on("/estop",  []() { dry.emergencyStop(); server.send(200, "text/plain", "stopped"); });
    server.on("/reboot", []() {
        dry.emergencyStop();
        server.send(200, "text/plain", "rebooting");
        delay(250);
        ESP.restart();
    });
    server.begin();
    xTaskCreatePinnedToCore(webTask, "web", 8192, NULL, 1, NULL, 0);
    Serial.printf("Dashboard -> http://%s\n", WiFi.softAPIP().toString().c_str());
#else
    WiFi.disconnect(true, true);
    WiFi.mode(WIFI_OFF);
    Serial.println("Competition Mode: Wi-Fi OFF (Button: 1=Cal, 2=Dry Run, 3=Actual Run)");
#endif
}

void loop() {
    // Multi-click push button: 1 click = IR Cal (2), 2 clicks = Dry Run (1), 3 clicks = Actual Run (3)
    static bool     btnPrev     = HIGH;
    static uint32_t btnDebounce = 0;
    static uint32_t btnLastRel  = 0;
    static uint8_t  btnClicks   = 0;
    static constexpr uint32_t BTN_DEBOUNCE_MS  = 35;
    static constexpr uint32_t BTN_MULTI_WIN_MS = 450;

    if (!busy) {
        bool rawBtn = digitalRead(BTN_PIN);
        uint32_t nowMs = millis();
        if (rawBtn != btnPrev && (nowMs - btnDebounce >= BTN_DEBOUNCE_MS)) {
            btnDebounce = nowMs;
            btnPrev = rawBtn;
            if (rawBtn == HIGH) {
                if (btnClicks < 3) btnClicks++;
                btnLastRel = nowMs;
            }
        }
        if (btnClicks > 0 && btnPrev == HIGH &&
            (btnClicks >= 3 || (nowMs - btnLastRel >= BTN_MULTI_WIN_MS))) {
            uint8_t targetJob = (btnClicks == 1) ? 2 : (btnClicks == 2) ? 1 : 3;
            btnClicks = 0;
            portENTER_CRITICAL(&mux);
            if (job == 0) job = targetJob;
            portEXIT_CRITICAL(&mux);
        }
    } else {
        btnClicks = 0;
        btnPrev   = digitalRead(BTN_PIN);
    }

    uint8_t j = 0;
    portENTER_CRITICAL(&mux);
    if (job) { j = job; job = 0; busy = true; }
    portEXIT_CRITICAL(&mux);

    if (j == 4) {
        DryParams sp = dry.getStaged();
        prefs.putBytes("par18c", &sp, sizeof(sp));
        dry.applyPending();
        dry.info.state = DR_IDLE;
        strcpy(dry.info.status, "Params saved to flash");
    } else if (j == 6) {
        dry.resetState(true, imuReady);
        prefs.remove("route");
        stage = dry.hasValidIRCal() ? 1 : 0;
    } else if (j == 7) {
        dry.collectAndPrintSamples();
    } else if (j == 8) {
        dry.unlockLiveTrace();
    } else if (j) {
        if (!imuReady) {
            dry.info.state = DR_ERROR;
            strcpy(dry.info.status, "ERR: IMU not found (SDA=21, SCL=22)");
            Serial.println(dry.info.status);
        } else {
            if (j == 1) { if (dry.run()) { prefs.putString("route", dry.route()); stage = 2; } }
            if (j == 2) {
                if (dry.calibrate360()) {
                    prefs.putBytes("cmin", sensors.calMin, IR_SENSOR_COUNT * sizeof(uint16_t));
                    prefs.putBytes("cmax", sensors.calMax, IR_SENSOR_COUNT * sizeof(uint16_t));
                    if (stage == 0) stage = 1;
                }
            }
            if (j == 3) dry.replay();
            if (j == 5) dry.calibrateIMU(true);
        }
    }
    if (j) { busy = false; dry.applyPending(); ctrl.detectLine(ctrl.detectSamples); publish(); }

    if (imuReady) imu.update();
    static uint32_t last = 0;
    if (millis() - last >= 80) {
        last = millis();
        dry.applyPending();
        ctrl.detectLine(ctrl.detectSamples);
        if (!dry.trace.locked) dry.snapshotRollingWindow("LIVE", false);
        publish();
    }
}