#include "webui.h"
#include "config.h"
#include <Arduino.h>
#include <LittleFS.h>

// Cap concurrent WebSocket clients. Each AsyncWebSocket client carries ~5 KB
// of TCP/WS state on ESP8266; a stray browser tab left open elsewhere can
// otherwise eat into the heap mid-reflow.
static const uint8_t MAX_WS_CLIENTS = 2;

// Minimal inline HTML — served from flash so no LittleFS upload needed.
// For a richer UI, put index.html in data/ and upload with "Upload Filesystem".
static const char INDEX_HTML[] PROGMEM = R"rawhtml(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Reflow Controller</title>
<style>
  :root{--bg:#111;--card:#1e1e1e;--accent:#f90;--text:#eee;--muted:#888;--green:#3f3;--red:#f44}
  *{box-sizing:border-box;margin:0;padding:0}
  body{background:var(--bg);color:var(--text);font-family:system-ui,sans-serif;padding:1rem}
  h1{color:var(--accent);margin-bottom:1rem;font-size:1.4rem}
  .grid{display:grid;grid-template-columns:1fr 1fr;gap:1rem;margin-bottom:1rem}
  .card{background:var(--card);border-radius:8px;padding:1rem}
  .card h2{font-size:.8rem;color:var(--muted);text-transform:uppercase;margin-bottom:.5rem}
  .big{font-size:2.5rem;font-weight:bold;line-height:1}
  .stage{font-size:1.1rem;color:var(--accent);margin:.5rem 0}
  .row{display:flex;gap:.5rem;margin-bottom:.5rem}
  button{padding:.6rem 1.2rem;border:none;border-radius:6px;font-size:.9rem;cursor:pointer;font-weight:bold}
  .btn-start{background:var(--green);color:#000}
  .btn-stop{background:var(--red);color:#fff}
  .btn-save{background:#444;color:#eee}
  .btn-hold{background:var(--accent);color:#000}
  .btn-start:disabled,.btn-stop:disabled,.btn-save:disabled,.btn-hold:disabled{opacity:.4;cursor:default}
  input.holdsp{width:5rem;padding:.55rem;border:none;border-radius:6px;background:#333;color:#eee;font-size:.9rem}
  canvas{width:100%;height:200px;background:var(--card);border-radius:8px;display:block}
  .sp{color:var(--muted);font-size:.8rem}
  .fault{color:var(--red)}
  .ok{color:var(--green)}
  .ssrs{display:flex;gap:.5rem;flex-wrap:wrap;margin-top:.5rem}
  .ssr{padding:.2rem .5rem;border-radius:4px;font-size:.75rem;background:#333}
  .ssr.on{background:var(--accent);color:#000}
</style>
</head>
<body>
<h1>⟵ Reflow Controller</h1>
<div class="grid">
  <div class="card">
    <h2>Temperature</h2>
    <div class="big" id="temp1">--.-</div>
    <div class="sp">°C</div>
    <div class="stage" id="stage">IDLE</div>
    <div class="sp">Setpoint: <span id="setpoint">--</span> °C &nbsp; Elapsed: <span id="elapsed">0:00</span></div>
    <div class="ssrs">
      <span class="ssr" id="ssr1">TOP</span>
      <span class="ssr" id="ssr2">BOT</span>
    </div>
  </div>
  <div class="card">
    <h2>Profile (SAC305)</h2>
    <div class="sp">Preheat → <b>150 °C</b> @ 1.5 °C/s</div>
    <div class="sp">Soak <b>150 °C</b> for <b>90 s</b></div>
    <div class="sp">Ramp → <b>250 °C</b> @ 2.5 °C/s</div>
    <div class="sp">Peak <b>250 °C</b> for <b>10 s</b></div>
    <div class="sp">Cool → fan until &lt; 50 °C</div>
  </div>
</div>
<div class="row">
  <button class="btn-start" id="btnStart" onclick="sendCmd('start')">Start</button>
  <button class="btn-stop"  id="btnStop"  onclick="sendCmd('abort')" disabled>Abort</button>
  <button class="btn-save"  id="btnSave"  onclick="downloadCsv()" disabled>Save CSV</button>
  <span class="sp" id="csvCount" style="align-self:center"></span>
</div>
<div class="row">
  <input class="holdsp" type="number" id="holdSp" min="30" max="285" step="1" value="100">
  <span class="sp" style="align-self:center">°C</span>
  <button class="btn-hold" id="btnHold" onclick="sendHold()">Hold &amp; GO</button>
</div>
<canvas id="chart"></canvas>
<script>
const canvas = document.getElementById('chart');
const ctx    = canvas.getContext('2d');
const MAX_PTS = 300;
let t1Hist = [], spHist = [], tHist = [], running = false;

// CSV capture: an unbounded log of every telemetry sample seen while the
// controller is in an active state. Reset on each new run so one click of
// "Save CSV" gets exactly the just-finished run, byte-compatible with the
// serial CSV format (t_s,temp_c,state,sp,duty_pct,fault).
let csvLog = [];
let runStartLocal = 0;
let prevRunning = false;

function sendCmd(cmd) {
  if (ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify({cmd}));
}
function sendHold() {
  const sp = +document.getElementById('holdSp').value;
  if (!isFinite(sp)) return;
  if (ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify({cmd:'hold', sp}));
}

function fmt(n){ return isNaN(n) ? '--.-' : n.toFixed(1); }
function fmtTime(s){ const m=Math.floor(s/60); return m+':'+String(s%60).padStart(2,'0'); }
function pad2(n){ return String(n).padStart(2,'0'); }
function tsForFile(){
  const d = new Date();
  return d.getFullYear() + '-' + pad2(d.getMonth()+1) + '-' + pad2(d.getDate())
       + '_' + pad2(d.getHours()) + '-' + pad2(d.getMinutes()) + '-' + pad2(d.getSeconds());
}
function downloadCsv(){
  if (csvLog.length === 0) return;
  let s = 't_s,temp_c,state,sp,duty_pct,fault\n';
  for (const r of csvLog) {
    const fault = '0x' + r.fault.toString(16).toUpperCase().padStart(2,'0');
    s += r.t.toFixed(1) + ',' + r.temp.toFixed(2) + ',' + r.state
       + ',' + r.sp.toFixed(1) + ',' + r.duty + ',' + fault + '\n';
  }
  const blob = new Blob([s], {type:'text/csv'});
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = 'reflow_' + tsForFile() + '.csv';
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}

function drawChart() {
  const W = canvas.width = canvas.offsetWidth;
  const H = canvas.height = canvas.offsetHeight;
  ctx.clearRect(0, 0, W, H);
  ctx.fillStyle = '#1e1e1e';
  ctx.fillRect(0, 0, W, H);

  const N = t1Hist.length;
  if (N < 2) return;

  const allTemps = [...t1Hist, ...spHist].filter(v => v > -200);
  const minT = Math.max(0, Math.min(...allTemps) - 10);
  const maxT = Math.ceil((Math.max(...allTemps) + 20) / 50) * 50;
  const pad = {t:10, b:20, l:35, r:10};

  const tNow   = tHist[N - 1];
  const tFirst = tHist[0];
  // Floor of 1s avoids div-by-zero on the very first frames.
  const span   = Math.max(1000, tNow - tFirst);

  const xOf = t => pad.l + ((t - tFirst) / span) * (W - pad.l - pad.r);
  const yOf = v => pad.t + (1 - (v - minT) / (maxT - minT)) * (H - pad.t - pad.b);

  // Y grid (temperature)
  ctx.lineWidth = 1;
  for (let t = 0; t <= maxT; t += 50) {
    if (t < minT || t > maxT) continue;
    const y = yOf(t);
    ctx.strokeStyle = '#333';
    ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(W - pad.r, y); ctx.stroke();
    ctx.fillStyle = '#666'; ctx.font = '10px monospace';
    ctx.textAlign = 'left';
    ctx.fillText(t + '°', 2, y + 4);
  }

  // X grid (time-ago). Tick step scales with the visible span so labels
  // stay legible from "first few seconds" to "full 6-min reflow".
  const spanS = span / 1000;
  let tickStep;
  if      (spanS <  30) tickStep = 5;
  else if (spanS < 120) tickStep = 15;
  else if (spanS < 360) tickStep = 30;
  else if (spanS < 900) tickStep = 60;
  else                  tickStep = 120;
  ctx.fillStyle = '#666'; ctx.font = '10px monospace';
  ctx.textAlign = 'center';
  for (let s = 0; s <= spanS; s += tickStep) {
    const x = xOf(tNow - s * 1000);
    if (x < pad.l - 1) break;
    ctx.strokeStyle = '#333';
    ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, H - pad.b); ctx.stroke();
    ctx.fillText(s === 0 ? 'now' : '-' + s + 's', x, H - 6);
  }

  function plotLine(hist, color) {
    ctx.beginPath(); ctx.strokeStyle = color; ctx.lineWidth = 2;
    let first = true;
    for (let i = 0; i < hist.length; i++) {
      const v = hist[i];
      if (v < -200) { first = true; continue; }
      const x = xOf(tHist[i]);
      const y = yOf(v);
      first ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
      first = false;
    }
    ctx.stroke();
  }

  plotLine(spHist, '#f903');  // setpoint dim orange
  plotLine(t1Hist, '#f90');   // T1 orange
}

const ws = new WebSocket('ws://' + location.host + '/ws');
ws.onopen  = () => console.log('ws open');
ws.onclose = () => console.log('ws closed');
ws.onmessage = e => {
  const d = JSON.parse(e.data);
  document.getElementById('temp1').textContent   = fmt(d.t1) + ' °C';
  document.getElementById('stage').textContent   = d.state;
  document.getElementById('setpoint').textContent= fmt(d.sp);
  document.getElementById('elapsed').textContent = fmtTime(d.elapsed);

  document.getElementById('temp1').className = 'big ' + (d.t1_fault ? 'fault' : '');

  ['ssr1','ssr2'].forEach(id => {
    document.getElementById(id).className = 'ssr' + (d[id] ? ' on' : '');
  });

  running = d.state !== 'IDLE' && d.state !== 'DONE' && d.state !== 'ERROR';
  document.getElementById('btnStart').disabled = running;
  document.getElementById('btnHold').disabled  = running;
  document.getElementById('btnStop').disabled  = !running;

  // CSV capture: reset the buffer on the IDLE/DONE/ERROR -> run transition.
  // Match the serial CSV's filter (skip IDLE and DONE) so the file mirrors
  // what `pio device monitor` would log over UART for the same run.
  if (running && !prevRunning) {
    csvLog = [];
    runStartLocal = Date.now();
  }
  if (d.state !== 'IDLE' && d.state !== 'DONE') {
    const t_s = (Date.now() - runStartLocal) / 1000;
    csvLog.push({
      t:     t_s,
      temp:  d.t1,
      state: d.state,
      sp:    d.sp,
      duty:  d.duty,
      fault: d.fault
    });
  }
  prevRunning = running;
  document.getElementById('btnSave').disabled = csvLog.length === 0;
  document.getElementById('csvCount').textContent =
    csvLog.length ? csvLog.length + ' samples' : '';

  if (t1Hist.length >= MAX_PTS) { t1Hist.shift(); spHist.shift(); tHist.shift(); }
  t1Hist.push(d.t1); spHist.push(d.sp); tHist.push(Date.now());
  drawChart();
};

window.addEventListener('resize', drawChart);
</script>
</body>
</html>)rawhtml";

WebUI::WebUI(ReflowController& ctrl, ThermocoupleManager& tc)
    : _ctrl(ctrl), _tc(tc)
{}

void WebUI::begin() {
    _ws.onEvent([this](AsyncWebSocket* s, AsyncWebSocketClient* c,
                       AwsEventType t, void* arg, uint8_t* data, size_t len) {
        onWsEvent(s, c, t, arg, data, len);
    });
    _server.addHandler(&_ws);

    _server.on("/", HTTP_GET, [](AsyncWebServerRequest* req) {
        req->send_P(200, "text/html", INDEX_HTML);
    });

    _server.on("/status", HTTP_GET, [this](AsyncWebServerRequest* req) {
        char buf[256];
        buildTelemetryJson(buf, sizeof(buf));
        req->send(200, "application/json", buf);
    });

    _server.begin();
    Serial.println("# [WEB] Server started on port 80");
}

void WebUI::pushUpdate() {
    if (_ws.count() == 0) return;
    char buf[256];
    size_t len = buildTelemetryJson(buf, sizeof(buf));
    _ws.textAll(buf, len);
}

void WebUI::cleanup() {
    _ws.cleanupClients();
}

size_t WebUI::buildTelemetryJson(char* buf, size_t bufLen) {
    auto tc1 = _tc.tc1();

    JsonDocument doc;
    doc["t1"]       = isnan(tc1.tempC) ? -999.0f : tc1.tempC;
    doc["t1_fault"] = tc1.fault;
    doc["state"]    = stateName(_ctrl.state());
    doc["sp"]       = _ctrl.setpoint();
    doc["pid_out"]  = _ctrl.pidOutput();
    doc["duty"]     = _ctrl.dutyPercent();        // 0..100, matches serial CSV
    doc["fault"]    = _tc.faultCode();            // raw MAX31856 fault byte
    doc["elapsed"]  = (uint32_t)_ctrl.elapsedS();
    doc["ssr1"]     = _ctrl.ssrTop();
    doc["ssr2"]     = _ctrl.ssrBot();

    return serializeJson(doc, buf, bufLen);
}

void WebUI::onWsEvent(AsyncWebSocket* server, AsyncWebSocketClient* client,
                      AwsEventType type, void* arg, uint8_t* data, size_t len) {
    if (type == WS_EVT_CONNECT) {
        // _ws.count() already includes this client at WS_EVT_CONNECT time.
        if (_ws.count() > MAX_WS_CLIENTS) {
            Serial.printf("# [WS] Client #%u rejected (cap=%u)\n",
                          client->id(), MAX_WS_CLIENTS);
            client->close();
            return;
        }
        Serial.printf("# [WS] Client #%u connected (now %u)\n",
                      client->id(), _ws.count());
        char buf[256];
        size_t len = buildTelemetryJson(buf, sizeof(buf));
        client->text(buf, len);
    } else if (type == WS_EVT_DATA) {
        auto* info = (AwsFrameInfo*)arg;
        if (info->final && info->index == 0 && info->len == len &&
            info->opcode == WS_TEXT) {
            data[len] = '\0';
            handleCommand((char*)data, len);
        }
    }
}

void WebUI::handleCommand(const char* json, size_t len) {
    JsonDocument doc;
    if (deserializeJson(doc, json, len) != DeserializationError::Ok) return;

    const char* cmd = doc["cmd"];
    if (!cmd) return;

    if (strcmp(cmd, "start") == 0) {
        ReflowProfile p;
        p.preheatEndTemp    = PROFILE_PREHEAT_END_TEMP;
        p.soakTemp          = PROFILE_SOAK_TEMP;
        p.soakDurationMs    = PROFILE_SOAK_DURATION_MS;
        p.peakTemp          = PROFILE_RAMP_TO_PEAK_TEMP;
        p.peakDurationMs    = PROFILE_PEAK_DURATION_MS;
        p.coolSafeTemp      = PROFILE_COOL_SAFE_TEMP;
        p.preheatRateC_s    = PROFILE_PREHEAT_RATE_C_S;
        p.rampRateC_s       = PROFILE_RAMP_RATE_C_S;
        _ctrl.start(p);
        Serial.println("# [CMD] start");
    } else if (strcmp(cmd, "hold") == 0) {
        float sp = doc["sp"] | 0.0f;
        if (sp >= 30.0f && sp <= TEMP_MAX_SAFE) {
            _ctrl.hold(sp);
            Serial.printf("# [CMD] hold %.1fC\n", sp);
        } else {
            Serial.printf("# [CMD] hold rejected: %.1fC out of [30, %.0f]\n",
                          sp, TEMP_MAX_SAFE);
        }
    } else if (strcmp(cmd, "abort") == 0) {
        _ctrl.abort();
        Serial.println("# [CMD] abort");
    }
}
