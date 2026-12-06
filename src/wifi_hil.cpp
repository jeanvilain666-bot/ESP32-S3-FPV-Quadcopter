#include "wifi_hil.hpp"
#include "config_store.hpp"

#if defined(ENABLE_WIFI_HIL) && defined(ARDUINO)
#include <Arduino.h>
#include <WebServer.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include <cstdio>

namespace fc::hw {

namespace {

WebServer g_http(80);
WiFiUDP g_udp;

// Snapshot updated from main loop for HTTP JSON responses
AttitudeState g_att{};
Vec3 g_raw_gyro{};
Vec3 g_filt_gyro{};
MotorOutputs g_motors{};
PidTelemetry g_pid_telem{};
FaultStatus g_fault{};
float g_vbat = 0.0f;
float g_notch_hz = 220.0f;
float g_fft32[32] = {};
bool g_armed = false;
FlightControllerCore* g_fc_ptr = nullptr;
FlightConfig* g_cfg_ptr = nullptr;

const char kDashboardHtml[] PROGMEM = R"HTML(<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32-S3 FPV Digital Twin & PID Tuner</title>
<style>
body{margin:0;background:#0b1017;color:#e6edf3;font-family:system-ui,sans-serif;padding:16px}
h1{font-size:18px;margin:0 0 12px;color:#58a6ff}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:14px}
.card{background:#151c27;border:1px solid #263244;border-radius:10px;padding:14px}
canvas{width:100%;height:170px;background:#090d13;border-radius:6px;display:block}
label{display:flex;justify-content:space-between;font-size:13px;margin:6px 0}
input[type=range]{width:58%}
button{background:#1f6feb;color:#fff;border:0;padding:8px 14px;border-radius:6px;cursor:pointer;font-weight:600}
.stat{font-family:monospace;font-size:13px;line-height:1.6}
</style></head><body>
<h1>ESP32-S3 FPV Flight Controller — Live Wi-Fi HIL & Zero-Cable PID Tuner</h1>
<div class="grid">
  <div class="card"><h3>Live Telemetry & Motors</h3><div id="stat" class="stat">Connecting...</div><canvas id="att" width="320" height="170"></canvas></div>
  <div class="card"><h3>Live Gyro FFT Spectrum & Dynamic Notch</h3><canvas id="fft" width="320" height="170"></canvas></div>
  <div class="card"><h3>Roll / Pitch PID & Dynamic Notch</h3>
    <label>Roll Kp <span id="rkpv">0.0014</span><input id="rkp" type="range" min="0.0004" max="0.0040" step="0.0001" value="0.0014"></label>
    <label>Roll Ki <span id="rkiv">0.0018</span><input id="rki" type="range" min="0.0002" max="0.0050" step="0.0001" value="0.0018"></label>
    <label>Roll Kd <span id="rkdv">0.000022</span><input id="rkd" type="range" min="0.000000" max="0.000080" step="0.000002" value="0.000022"></label>
    <label>Pitch Kp <span id="pkpv">0.0015</span><input id="pkp" type="range" min="0.0004" max="0.0040" step="0.0001" value="0.0015"></label>
    <label>Dynamic Notch <input id="dnot" type="checkbox" checked></label>
    <button onclick="applyPid()">Apply Gains (Disarmed Only)</button>
    <div id="msg" class="stat" style="margin-top:8px;color:#3fb950"></div>
  </div>
</div>
<script>
['rkp','rki','rkd','pkp'].forEach(id=>{document.getElementById(id).oninput=e=>document.getElementById(id+'v').textContent=e.target.value;});
async function applyPid(){
  const p=new URLSearchParams({rkp:rkp.value,rki:rki.value,rkd:rkd.value,pkp:pkp.value,dyn:dnot.checked?1:0});
  const r=await fetch('/api/pid',{method:'POST',body:p});
  document.getElementById('msg').textContent=await r.text();
}
async function tick(){
  try{
    const d=await (await fetch('/api/telemetry')).json();
    document.getElementById('stat').innerHTML=
      `ARMED: <b>${d.armed?'YES':'NO'}</b> | VBAT: <b>${d.vbat.toFixed(2)}V</b> | NOTCH: <b>${d.notch_hz.toFixed(1)}Hz</b><br>`+
      `ATT R:${d.att[0].toFixed(1)}° P:${d.att[1].toFixed(1)}° Y:${d.att[2].toFixed(1)}° | FAULT: ${d.fault>=0?'M'+(d.fault+1):'OK'}<br>`+
      `M1:${(d.m[0]*100)|0}% M2:${(d.m[1]*100)|0}% M3:${(d.m[2]*100)|0}% M4:${(d.m[3]*100)|0}%`;
    const c=document.getElementById('fft'),g=c.getContext('2d');
    g.fillStyle='#090d13';g.fillRect(0,0,c.width,c.height);
    const bw=c.width/d.fft.length;
    d.fft.forEach((v,i)=>{const h=Math.min(c.height-10,v*5);g.fillStyle='#58a6ff';g.fillRect(i*bw,c.height-h,bw-1,h);});
    const nx=(d.notch_hz/500)*c.width;g.strokeStyle='#f85149';g.beginPath();g.moveTo(nx,0);g.lineTo(nx,c.height);g.stroke();
    const ac=document.getElementById('att'),ag=ac.getContext('2d');
    ag.fillStyle='#090d13';ag.fillRect(0,0,ac.width,ac.height);
    ag.save();ag.translate(ac.width/2,ac.height/2);ag.rotate(-d.att[0]*Math.PI/180);
    const py=d.att[1]*2;ag.fillStyle='#1d3557';ag.fillRect(-200,-200+py,400,200);
    ag.fillStyle='#3d2b1f';ag.fillRect(-200,py,400,200);
    ag.strokeStyle='#3fb950';ag.beginPath();ag.moveTo(-120,py);ag.lineTo(120,py);ag.stroke();ag.restore();
  }catch(e){}
  setTimeout(tick,80);
}
tick();
</script></body></html>)HTML";

String build_telemetry_json() {
  char buf[768];
  int n = std::snprintf(
      buf, sizeof(buf),
      "{\"armed\":%d,\"vbat\":%.2f,\"notch_hz\":%.1f,\"fault\":%d,"
      "\"att\":[%.2f,%.2f,%.2f],\"gyro\":[%.1f,%.1f,%.1f],"
      "\"m\":[%.3f,%.3f,%.3f,%.3f],\"pid_r\":[%.4f,%.4f,%.4f],\"fft\":[",
      g_armed ? 1 : 0, g_vbat, g_notch_hz, g_fault.fault_active ? g_fault.failed_motor : -1,
      g_att.roll_deg, g_att.pitch_deg, g_att.yaw_deg,
      g_filt_gyro.x, g_filt_gyro.y, g_filt_gyro.z,
      g_motors.m[0], g_motors.m[1], g_motors.m[2], g_motors.m[3],
      g_pid_telem.roll.p, g_pid_telem.roll.i, g_pid_telem.roll.d);
  String s(buf, static_cast<size_t>(n > 0 ? n : 0));
  for (int i = 0; i < 32; ++i) {
    char fb[16];
    std::snprintf(fb, sizeof(fb), "%.1f%s", g_fft32[i], (i < 31) ? "," : "");
    s += fb;
  }
  s += "]}";
  return s;
}

}  // namespace

void WifiHilServer::begin(const char* ap_ssid, const char* ap_pass, uint16_t udp_port) {
  udp_port_ = udp_port;
  WiFi.mode(WIFI_AP);
  WiFi.softAP(ap_ssid, ap_pass);
  g_udp.begin(udp_port_);

  g_http.on("/", HTTP_GET, []() { g_http.send_P(200, "text/html", kDashboardHtml); });
  g_http.on("/api/telemetry", HTTP_GET, []() {
    g_http.send(200, "application/json", build_telemetry_json());
  });
  g_http.on("/api/pid", HTTP_POST, []() {
    if (g_armed || !g_cfg_ptr || !g_fc_ptr) {
      g_http.send(409, "text/plain", "Blocked: disarm drone before changing PID gains.");
      return;
    }
    if (g_http.hasArg("rkp")) g_cfg_ptr->roll.kp = clampf(g_http.arg("rkp").toFloat(), 0.0f, 0.02f);
    if (g_http.hasArg("rki")) g_cfg_ptr->roll.ki = clampf(g_http.arg("rki").toFloat(), 0.0f, 0.02f);
    if (g_http.hasArg("rkd")) g_cfg_ptr->roll.kd = clampf(g_http.arg("rkd").toFloat(), 0.0f, 0.002f);
    if (g_http.hasArg("pkp")) g_cfg_ptr->pitch.kp = clampf(g_http.arg("pkp").toFloat(), 0.0f, 0.02f);
    if (g_http.hasArg("dyn")) g_cfg_ptr->enable_dynamic_notch = (g_http.arg("dyn").toInt() != 0);
    g_fc_ptr->configure(*g_cfg_ptr);
    ConfigStore store;
    const bool saved = store.save(*g_cfg_ptr);
    g_http.send(200, "text/plain",
                saved ? "Applied & saved PID config to ESP32-S3 NVS flash!"
                      : "Applied PID config live!");
  });
  g_http.begin();
  started_ = true;
  Serial.printf("[HIL] Wi-Fi AP '%s' IP=%s (HTTP :80, UDP :%u)\n",
                ap_ssid, WiFi.softAPIP().toString().c_str(), udp_port_);
}

void WifiHilServer::poll(FlightControllerCore& fc_core,
                         FlightConfig& cfg,
                         bool armed,
                         const AttitudeState& att,
                         const Vec3& raw_gyro_dps,
                         const Vec3& filt_gyro_dps,
                         const MotorOutputs& motors,
                         float vbat_volts,
                         float dyn_notch_hz,
                         const float* fft_bins_64,
                         const FaultStatus& fault,
                         uint64_t now_us) {
  if (!started_) return;
  g_fc_ptr = &fc_core;
  g_cfg_ptr = &cfg;
  g_armed = armed;
  g_att = att;
  g_raw_gyro = raw_gyro_dps;
  g_filt_gyro = filt_gyro_dps;
  g_motors = motors;
  g_pid_telem = fc_core.last_telemetry();
  g_vbat = vbat_volts;
  g_notch_hz = dyn_notch_hz;
  g_fault = fault;
  if (fft_bins_64) {
    for (int i = 0; i < 32; ++i) {
      g_fft32[i] = 0.5f * (fft_bins_64[2 * i] + fft_bins_64[2 * i + 1]);
    }
  }

  g_http.handleClient();

  if (now_us - last_udp_us_ >= 20000) {  // 50 Hz UDP telemetry stream to Blender
    last_udp_us_ = now_us;
    String json = build_telemetry_json();
    g_udp.beginPacket(IPAddress(255, 255, 255, 255), udp_port_);
    g_udp.print(json);
    g_udp.endPacket();
  }
}

}  // namespace fc::hw

#else
namespace fc::hw {
void WifiHilServer::begin(const char*, const char*, uint16_t) {}
void WifiHilServer::poll(FlightControllerCore&, FlightConfig&, bool, const AttitudeState&,
                         const Vec3&, const Vec3&, const MotorOutputs&, float, float,
                         const float*, const FaultStatus&, uint64_t) {}
}  // namespace fc::hw
#endif
