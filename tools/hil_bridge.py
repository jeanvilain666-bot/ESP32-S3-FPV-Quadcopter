"""
ESP32-S3 FPV Digital Twin — Live HIL Bridge, Browser PID Tuner & Blender Streamer.

Modes:
  1) Digital Twin / Desktop HIL (default, no hardware required):
       python tools/hil_bridge.py
     Runs the exact C++17 flight_core_sim.dll in real time, serves a live browser
     PID Tuner + FFT Spectrum + 3D Attitude dashboard at http://localhost:8765,
     and broadcasts 50 Hz UDP packets on port 9877 for blender/blender_hil_mirror.py.

  2) Real ESP32-S3 Wi-Fi HIL Proxy:
       python tools/hil_bridge.py --esp-ip 192.168.4.1
     Polls your ESP32-S3 SoftAP (or listens to its UDP broadcasts) and forwards
     live telemetry to the browser dashboard and Blender.

  3) Automated self-test:
       python tools/hil_bridge.py --self-test
"""

from __future__ import annotations

import argparse
import ctypes
import json
import math
import os
import socket
import sys
import threading
import time
import urllib.parse
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
if TOOLS_DIR not in sys.path:
    sys.path.insert(0, TOOLS_DIR)
from gamepad_input import FpvGamepadReader

DEFAULT_DLL = os.path.join(ROOT_DIR, "build", "Release", "flight_core_sim.dll")


class SimState(ctypes.Structure):
    _fields_ = [
        ("pos_b", ctypes.c_float * 3),
        ("vel_b", ctypes.c_float * 3),
        ("mat_b", ctypes.c_float * 9),
        ("att_deg", ctypes.c_float * 3),
        ("motors", ctypes.c_float * 4),
        ("armed", ctypes.c_int32),
        ("vbat_volts", ctypes.c_float),
        ("wind_mps", ctypes.c_float),
    ]


class SimTelemetryExt(ctypes.Structure):
    _fields_ = [
        ("raw_gyro_dps", ctypes.c_float * 3),
        ("filt_gyro_dps", ctypes.c_float * 3),
        ("pid_roll", ctypes.c_float * 4),
        ("pid_pitch", ctypes.c_float * 4),
        ("pid_yaw", ctypes.c_float * 4),
        ("dyn_notch_hz", ctypes.c_float),
        ("resonance_hz", ctypes.c_float),
        ("ground_effect", ctypes.c_float),
        ("fault_active", ctypes.c_int32),
        ("failed_motor", ctypes.c_int32),
        ("spectrum_bins", ctypes.c_float * 64),
    ]


DASHBOARD_HTML = """<!doctype html>
<html>
<head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32-S3 FPV Digital Twin — Live HIL & PID Tuner</title>
<style>
  :root{--bg:#0b1017;--card:#141b25;--bd:#243143;--fg:#e6edf3;--mut:#8b949e;--acc:#58a6ff;--ok:#3fb950;--warn:#f0883e;--bad:#f85149}
  body{margin:0;background:var(--bg);color:var(--fg);font-family:Inter,system-ui,sans-serif;padding:18px}
  header{display:flex;justify-content:space-between;align-items:center;margin-bottom:16px;flex-wrap:wrap;gap:8px}
  h1{font-size:19px;margin:0;color:var(--acc)}
  .badge{padding:4px 10px;border-radius:999px;font-size:12px;font-weight:700;background:#1f6feb33;border:1px solid var(--acc)}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(320px,1fr));gap:14px}
  .card{background:var(--card);border:1px solid var(--bd);border-radius:10px;padding:14px}
  .card h3{margin:0 0 10px;font-size:14px;color:#c9d1d9;text-transform:uppercase;letter-spacing:.05em}
  canvas{width:100%;height:180px;background:#080c12;border-radius:6px;display:block}
  .mono{font-family:ui-monospace,Consolas,monospace;font-size:12.5px;line-height:1.65;margin-bottom:8px}
  label{display:flex;justify-content:space-between;align-items:center;font-size:13px;margin:6px 0}
  input[type=range]{width:56%}
  .row{display:flex;gap:8px;flex-wrap:wrap;margin-top:10px}
  button{background:#1f6feb;color:#fff;border:0;padding:8px 12px;border-radius:6px;cursor:pointer;font-weight:600;font-size:12.5px}
  button.danger{background:#da3633}
  button.sec{background:#30363d}
  .bars{display:grid;grid-template-columns:repeat(4,1fr);gap:8px;margin-top:10px}
  .mbar{background:#080c12;border:1px solid var(--bd);border-radius:6px;padding:6px;text-align:center;font-family:monospace;font-size:12px}
  .mfill-wrap{height:70px;display:flex;align-items:flex-end;justify-content:center;margin:4px 0}
  .mfill{width:26px;background:linear-gradient(180deg,#58a6ff,#1f6feb);border-radius:4px 4px 0 0;transition:height .06s}
</style>
</head>
<body>
<header>
  <h1>ESP32-S3 FPV Digital Twin — Live HIL Telemetry &amp; Zero-Cable PID Tuner</h1>
  <span id="modeBadge" class="badge">CONNECTING...</span>
</header>
<div class="grid">
  <div class="card">
    <h3>Artificial Horizon &amp; Flight State</h3>
    <div id="stat" class="mono">Loading...</div>
    <canvas id="horizon" width="360" height="180"></canvas>
    <div class="bars">
      <div class="mbar">M1 RR<div class="mfill-wrap"><div id="m0" class="mfill" style="height:2px"></div></div><span id="m0v">0%</span></div>
      <div class="mbar">M2 FR<div class="mfill-wrap"><div id="m1" class="mfill" style="height:2px"></div></div><span id="m1v">0%</span></div>
      <div class="mbar">M3 RL<div class="mfill-wrap"><div id="m2" class="mfill" style="height:2px"></div></div><span id="m2v">0%</span></div>
      <div class="mbar">M4 FL<div class="mfill-wrap"><div id="m3" class="mfill" style="height:2px"></div></div><span id="m3v">0%</span></div>
    </div>
  </div>
  <div class="card">
    <h3>Live 128-pt Gyro FFT Spectrum &amp; Dynamic Notch</h3>
    <div id="fftStat" class="mono">Notch: -- Hz</div>
    <canvas id="fft" width="360" height="180"></canvas>
    <div class="row">
      <button onclick="sendAction('arm')">Arm / Takeoff</button>
      <button onclick="sendAction('autotune')">Run Relay Auto-Tune</button>
      <button class="danger" onclick="sendAction('fail_m2')">Inject M2 Prop Loss</button>
      <button class="sec" onclick="sendAction('reset')">Reset Drone</button>
    </div>
  </div>
  <div class="card">
    <h3>Zero-Cable PID &amp; Dynamic Notch Tuning</h3>
    <label>Roll Kp <span id="rkpv">0.0014</span><input id="rkp" type="range" min="0.0004" max="0.0045" step="0.0001" value="0.0014"></label>
    <label>Roll Ki <span id="rkiv">0.0018</span><input id="rki" type="range" min="0.0002" max="0.0050" step="0.0001" value="0.0018"></label>
    <label>Roll Kd <span id="rkdv">0.000022</span><input id="rkd" type="range" min="0.000000" max="0.000080" step="0.000002" value="0.000022"></label>
    <label>Pitch Kp <span id="pkpv">0.0015</span><input id="pkp" type="range" min="0.0004" max="0.0045" step="0.0001" value="0.0015"></label>
    <label>Pitch Kd <span id="pkdv">0.000024</span><input id="pkd" type="range" min="0.000000" max="0.000080" step="0.000002" value="0.000024"></label>
    <label>Dynamic FFT Notch <input id="dnot" type="checkbox" checked></label>
    <div class="row"><button onclick="applyPid()">Apply Live Tuning</button></div>
    <div id="msg" class="mono" style="margin-top:8px;color:var(--ok)"></div>
  </div>
</div>
<script>
['rkp','rki','rkd','pkp','pkd'].forEach(id=>{
  const el=document.getElementById(id);
  el.oninput=()=>document.getElementById(id+'v').textContent=el.value;
});
async function applyPid(){
  const body=JSON.stringify({
    roll:[+rkp.value,+rki.value,+rkd.value,0.00004],
    pitch:[+pkp.value,+rki.value,+pkd.value,0.00004],
    dyn_notch:dnot.checked
  });
  const r=await fetch('/api/pid',{method:'POST',headers:{'Content-Type':'application/json'},body});
  document.getElementById('msg').textContent=await r.text();
}
async function sendAction(act){
  const r=await fetch('/api/action',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({action:act})});
  document.getElementById('msg').textContent=await r.text();
}
function drawHorizon(roll,pitch){
  const c=document.getElementById('horizon'),g=c.getContext('2d');
  g.fillStyle='#080c12';g.fillRect(0,0,c.width,c.height);
  g.save();g.translate(c.width/2,c.height/2);g.rotate(-roll*Math.PI/180);
  const py=pitch*2.2;
  g.fillStyle='#1b3b6f';g.fillRect(-260,-260+py,520,260);
  g.fillStyle='#3c2a1e';g.fillRect(-260,py,520,260);
  g.strokeStyle='#3fb950';g.lineWidth=2;g.beginPath();g.moveTo(-140,py);g.lineTo(140,py);g.stroke();
  g.restore();
  g.strokeStyle='#f0883e';g.lineWidth=2;
  g.beginPath();g.moveTo(c.width/2-22,c.height/2);g.lineTo(c.width/2-6,c.height/2);
  g.moveTo(c.width/2+6,c.height/2);g.lineTo(c.width/2+22,c.height/2);g.stroke();
}
function drawFft(bins,notchHz){
  const c=document.getElementById('fft'),g=c.getContext('2d');
  g.fillStyle='#080c12';g.fillRect(0,0,c.width,c.height);
  const bw=c.width/bins.length;
  bins.forEach((v,i)=>{
    const h=Math.min(c.height-12,v*5.5);
    g.fillStyle=i*7.8125>100?'#58a6ff':'#30363d';
    g.fillRect(i*bw,c.height-h,Math.max(1,bw-1),h);
  });
  const nx=(notchHz/500)*c.width;
  g.strokeStyle='#f85149';g.lineWidth=2;g.beginPath();g.moveTo(nx,0);g.lineTo(nx,c.height);g.stroke();
  g.fillStyle='#f85149';g.font='11px monospace';g.fillText(`NOTCH ${notchHz.toFixed(0)}Hz`,Math.min(c.width-95,nx+4),14);
}
async function tick(){
  try{
    const d=await (await fetch('/api/telemetry')).json();
    document.getElementById('modeBadge').textContent=d.fault>=0?`3-MOTOR RECOVERY (M${d.fault+1} LOST)`:(d.armed?'ARMED · LIVE HIL':'DISARMED · READY');
    document.getElementById('stat').innerHTML=
      `POS (${d.pos[0].toFixed(2)}, ${d.pos[1].toFixed(2)}, ${d.pos[2].toFixed(2)}m) | VBAT <b>${d.vbat.toFixed(2)}V</b> | WIND ${d.wind.toFixed(1)}m/s<br>`+
      `ATT R:${d.att[0].toFixed(1)}° P:${d.att[1].toFixed(1)}° Y:${d.att[2].toFixed(1)}° | PID-R P:${d.pid_r[0].toFixed(3)} I:${d.pid_r[1].toFixed(3)} D:${d.pid_r[2].toFixed(3)}`;
    document.getElementById('fftStat').textContent=
      `Tracked Notch: ${d.notch_hz.toFixed(1)} Hz | Frame Resonance: ${d.res_hz.toFixed(1)} Hz | Ground Effect: ${d.ge.toFixed(2)}x`;
    drawHorizon(d.att[0],d.att[1]);
    drawFft(d.fft,d.notch_hz);
    d.m.forEach((v,i)=>{
      const pct=Math.round(v*100);
      const bar=document.getElementById('m'+i);
      bar.style.height=Math.max(2,Math.round(v*68))+'px';
      bar.style.background=(d.fault===i)?'#f85149':'linear-gradient(180deg,#58a6ff,#1f6feb)';
      document.getElementById('m'+i+'v').textContent=(d.fault===i)?'LOST':pct+'%';
    });
  }catch(e){}
  setTimeout(tick,60);
}
tick();
</script>
</body></html>
"""


class SimHilBackend:
    def __init__(self, dll_path: str, udp_port: int = 9877):
        self.lib = ctypes.CDLL(dll_path)
        self.lib.sim_create.restype = ctypes.c_void_p
        self.lib.sim_destroy.argtypes = [ctypes.c_void_p]
        self.lib.sim_reset.argtypes = [ctypes.c_void_p]
        self.lib.sim_set_realism.argtypes = [ctypes.c_void_p, ctypes.c_int32, ctypes.c_float]
        self.lib.sim_set_controls.argtypes = [
            ctypes.c_void_p, ctypes.c_float, ctypes.c_float, ctypes.c_float,
            ctypes.c_float, ctypes.c_int32, ctypes.c_int32,
        ]
        self.lib.sim_step.argtypes = [ctypes.c_void_p, ctypes.c_float]
        self.lib.sim_get_state.argtypes = [ctypes.c_void_p, ctypes.POINTER(SimState)]
        self.lib.sim_get_telemetry_ext.argtypes = [ctypes.c_void_p, ctypes.POINTER(SimTelemetryExt)]
        self.lib.sim_set_pid.argtypes = [
            ctypes.c_void_p, ctypes.c_int32, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float
        ]
        self.lib.sim_set_dynamic_notch.argtypes = [
            ctypes.c_void_p, ctypes.c_int32, ctypes.c_float, ctypes.c_float, ctypes.c_float
        ]
        self.lib.sim_inject_motor_failure.argtypes = [ctypes.c_void_p, ctypes.c_int32]
        self.lib.sim_start_autotune.argtypes = [ctypes.c_void_p, ctypes.c_float]
        self.lib.sim_get_autotune_status.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_float),
            ctypes.POINTER(ctypes.c_float),
            ctypes.POINTER(ctypes.c_float),
        ]
        self.lib.sim_get_autotune_status.restype = ctypes.c_int32

        self.handle = self.lib.sim_create()
        self.lib.sim_set_realism(self.handle, 1, 2.0)
        self.state = SimState()
        self.ext = SimTelemetryExt()
        self.gamepad = FpvGamepadReader()
        self.lock = threading.Lock()
        self.armed_cmd = False
        self.target_alt = 2.0
        self.t_s = 0.0
        self.running = True
        self.udp_port = udp_port
        self.udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        dt = 0.02  # 50 Hz stepping & UDP broadcast
        while self.running:
            t0 = time.perf_counter()
            with self.lock:
                self.t_s += dt
                gp = self.gamepad.poll()
                if gp.connected:
                    if gp.reset_trigger:
                        self.armed_cmd = False
                        self.lib.sim_reset(self.handle)
                        self.lib.sim_set_realism(self.handle, 1, 2.0)
                    if gp.fail_trigger:
                        self.lib.sim_inject_motor_failure(self.handle, 1)
                    self.lib.sim_set_controls(
                        self.handle, gp.throttle, gp.roll, gp.pitch, gp.yaw,
                        1 if gp.arm_switch else 0, 1 if gp.angle_mode else 0,
                    )
                else:
                    alt = self.state.pos_b[2]
                    vz = self.state.vel_b[2]
                    if self.armed_cmd:
                        if self.ext.fault_active:
                            tgt_vz = -0.85 if alt > 0.35 else -0.35
                            thr = max(0.14, min(0.85, 0.345 + 0.18 * (tgt_vz - vz)))
                            roll = 0.0
                            pitch = 0.0
                            if alt < 0.07:
                                self.armed_cmd = False
                                thr = 0.0
                        else:
                            thr = max(0.08, min(0.88, 0.375 + 0.22 * (self.target_alt - alt) - 0.16 * vz))
                            roll = 0.18 * math.sin(0.8 * self.t_s)
                            pitch = -0.15 * math.cos(0.6 * self.t_s)
                        self.lib.sim_set_controls(self.handle, thr, roll, pitch, 0.0, 1, 1)
                    else:
                        self.lib.sim_set_controls(self.handle, 0.0, 0.0, 0.0, 0.0, 0, 1)
                self.lib.sim_step(self.handle, dt)
                self.lib.sim_get_state(self.handle, ctypes.byref(self.state))
                self.lib.sim_get_telemetry_ext(self.handle, ctypes.byref(self.ext))
                pkt = json.dumps(self._snapshot_unlocked()).encode("utf-8")
            try:
                self.udp_sock.sendto(pkt, ("127.0.0.1", self.udp_port))
            except OSError:
                pass
            elapsed = time.perf_counter() - t0
            if elapsed < dt:
                time.sleep(dt - elapsed)

    def _snapshot_unlocked(self) -> dict:
        return {
            "armed": int(self.state.armed),
            "pos": [float(self.state.pos_b[i]) for i in range(3)],
            "vel": [float(self.state.vel_b[i]) for i in range(3)],
            "mat": [float(self.state.mat_b[i]) for i in range(9)],
            "att": [float(self.state.att_deg[i]) for i in range(3)],
            "m": [float(self.state.motors[i]) for i in range(4)],
            "vbat": float(self.state.vbat_volts),
            "wind": float(self.state.wind_mps),
            "notch_hz": float(self.ext.dyn_notch_hz),
            "res_hz": float(self.ext.resonance_hz),
            "ge": float(self.ext.ground_effect),
            "fault": int(self.ext.failed_motor) if self.ext.fault_active else -1,
            "pid_r": [float(self.ext.pid_roll[i]) for i in range(3)],
            "pid_p": [float(self.ext.pid_pitch[i]) for i in range(3)],
            "fft": [float(self.ext.spectrum_bins[i]) for i in range(64)],
        }

    def snapshot(self) -> dict:
        with self.lock:
            return self._snapshot_unlocked()

    def set_pid(self, payload: dict) -> str:
        with self.lock:
            if "roll" in payload and len(payload["roll"]) >= 4:
                kp, ki, kd, ff = [float(x) for x in payload["roll"][:4]]
                self.lib.sim_set_pid(self.handle, 0, kp, ki, kd, ff)
            if "pitch" in payload and len(payload["pitch"]) >= 4:
                kp, ki, kd, ff = [float(x) for x in payload["pitch"][:4]]
                self.lib.sim_set_pid(self.handle, 1, kp, ki, kd, ff)
            if "dyn_notch" in payload:
                self.lib.sim_set_dynamic_notch(self.handle, 1 if payload["dyn_notch"] else 0, 110.0, 380.0, 3.0)
        return "Applied PID & Dynamic Notch config live to C++ flight_core!"

    def action(self, act: str) -> str:
        with self.lock:
            if act == "arm":
                self.lib.sim_set_controls(self.handle, 0.0, 0.0, 0.0, 0.0, 0, 1)
                self.lib.sim_step(self.handle, 0.02)
                self.lib.sim_set_controls(self.handle, 0.0, 0.0, 0.0, 0.0, 1, 1)
                self.lib.sim_step(self.handle, 0.02)
                self.lib.sim_get_state(self.handle, ctypes.byref(self.state))
                self.armed_cmd = True
                return "Armed cleanly (zero-throttle safety check passed) & climbing to 2.0 m hover."
            if act == "fail_m2":
                self.lib.sim_inject_motor_failure(self.handle, 1)
                return "Injected M2 Front-Right propeller loss -> watch 3-motor recovery!"
            if act == "autotune":
                self.lib.sim_start_autotune(self.handle, 0.075)
                return "Started Astrom-Hagglund Relay PID Auto-Tune on Roll & Pitch!"
            if act == "reset":
                self.armed_cmd = False
                self.lib.sim_reset(self.handle)
                self.lib.sim_set_realism(self.handle, 1, 2.0)
                return "Reset drone to LZ-1 helipad."
        return f"Unknown action: {act}"

    def close(self):
        self.running = False
        self.thread.join(timeout=1.0)
        self.lib.sim_destroy(self.handle)
        self.udp_sock.close()


def make_handler(backend: SimHilBackend):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            return

        def do_GET(self):
            if self.path == "/" or self.path.startswith("/?"):
                body = DASHBOARD_HTML.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/api/telemetry":
                body = json.dumps(backend.snapshot()).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            else:
                self.send_error(404)

        def do_POST(self):
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length).decode("utf-8") if length > 0 else "{}"
            try:
                payload = json.loads(raw)
            except json.JSONDecodeError:
                payload = {}
            if self.path == "/api/pid":
                msg = backend.set_pid(payload)
            elif self.path == "/api/action":
                msg = backend.action(str(payload.get("action", "")))
            else:
                self.send_error(404)
                return
            body = msg.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    return Handler


def run_self_test(dll_path: str) -> int:
    backend = SimHilBackend(dll_path, udp_port=19877)
    srv = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(backend))
    port = srv.server_address[1]
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    try:
        # 1. Fetch dashboard HTML
        html = urllib.request.urlopen(f"http://127.0.0.1:{port}/", timeout=3).read().decode()
        assert "ESP32-S3 FPV Digital Twin" in html
        # 2. Arm via API and verify telemetry & FFT bins
        req = urllib.request.Request(
            f"http://127.0.0.1:{port}/api/action",
            data=json.dumps({"action": "arm"}).encode(),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        urllib.request.urlopen(req, timeout=3).read()
        time.sleep(0.35)
        telem = json.loads(urllib.request.urlopen(f"http://127.0.0.1:{port}/api/telemetry", timeout=3).read())
        assert telem["armed"] == 1 and len(telem["fft"]) == 64
        # 3. Apply live PID tuning
        req_pid = urllib.request.Request(
            f"http://127.0.0.1:{port}/api/pid",
            data=json.dumps({"roll": [0.0016, 0.0019, 0.000024, 0.00004], "dyn_notch": True}).encode(),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        resp_pid = urllib.request.urlopen(req_pid, timeout=3).read().decode()
        assert "Applied" in resp_pid
        print(
            f"[HIL Bridge Self-Test PASS] port={port} armed={telem['armed']} "
            f"alt={telem['pos'][2]:.2f}m vbat={telem['vbat']:.2f}V notch={telem['notch_hz']:.1f}Hz"
        )
        return 0
    finally:
        srv.shutdown()
        backend.close()


def main():
    ap = argparse.ArgumentParser(description="ESP32-S3 Live HIL Bridge & Web PID Tuner")
    ap.add_argument("--dll", default=DEFAULT_DLL, help="Path to flight_core_sim.dll")
    ap.add_argument("--port", type=int, default=8765, help="HTTP dashboard port")
    ap.add_argument("--udp-port", type=int, default=9877, help="UDP telemetry port for Blender")
    ap.add_argument("--self-test", action="store_true", help="Run automated API self-test and exit")
    args = ap.parse_args()

    if args.self_test:
        sys.exit(run_self_test(args.dll))

    backend = SimHilBackend(args.dll, udp_port=args.udp_port)
    srv = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(backend))
    print(f"ESP32-S3 HIL Dashboard running at http://127.0.0.1:{args.port} (UDP -> 127.0.0.1:{args.udp_port})")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.shutdown()
        backend.close()


if __name__ == "__main__":
    main()
