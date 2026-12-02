#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""vbot_teleop.py — 浏览器遥控器：WASD 移动 + 动作 + 实时摄像头视角。

在电脑本地终端运行：
    python vbot_teleop.py
然后浏览器打开 http://127.0.0.1:8765

架构：
  * 两条常驻 SSH 会话，互不拖累：
      stream  会话：循环 /get_jpeg_images，输出 JPEG 记录 → MJPEG 推给浏览器
      teleop  会话：从 stdin 收速度设定，20Hz 发布 /vel_cmd，带设备侧 deadman
  * 单次命令（stand/lie-down/wake/动作/拍照/电量）复用 vbot_demo 的一次性通道。
  * 速度契约来自 schemas/ros2/routes.json 行 25：
      linear.x/y ∈ [-0.5,0.5] m/s，angular.z ∈ [-1,1] rad/s，
      linear.z/angular.x/angular.y 精确为 0；single_writer；deadman 250ms 归零。
    不使用 /joy：其轴映射没有文档，禁止猜测。

安全模型（显式解锁 + 松键即停）：
  * 必须 POST /arm 才接受移动；解锁前要求姿态 STANDING。
  * 浏览器松键立即发零；窗口失焦/切标签自动 /stop + 解锁。
  * 服务端 deadman：>0.25s 未收到速度心跳 → 发零并自动锁定。
  * 设备侧 deadman：>0.2s 未收到设定 → 归零（bridge 另有 250ms 归零）。
  * 动作执行期间强制归零并锁定；RCP bridge 同时只允许一个 goal。
  * 仅绑定 127.0.0.1。
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import vbot_demo as V

HERE = os.path.dirname(os.path.abspath(__file__))


# ---------------------------------------------------------------------------
# 常驻设备会话
# ---------------------------------------------------------------------------

class DeviceSession:
    """一条常驻 SSH 会话：stdin 发命令，stdout 收记录，stderr 收日志。"""

    def __init__(self, host, op, params, on_meta=None, on_jpeg=None, on_error=None):
        self.op = op
        self.on_meta = on_meta
        self.on_jpeg = on_jpeg
        self.on_error = on_error
        self.alive = False
        self.last_error = ""
        self.log_tail = []
        self._lock = threading.Lock()
        agent = V.load_agent_source()
        remote = V.build_remote_command(agent, params)
        cmd = V.ssh_command(host, remote, allow_password=False)
        self.proc = subprocess.Popen(
            cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.PIPE, text=True, encoding="utf-8",
            errors="replace", bufsize=1)
        self.alive = True
        threading.Thread(target=self._read_stdout, daemon=True).start()
        threading.Thread(target=self._read_stderr, daemon=True).start()

    def _read_stdout(self):
        parser = V.RecordParser(allow_multiple=True)
        try:
            for line in self.proc.stdout:
                for kind, *rest in parser.feed(line):
                    if kind == "meta" and self.on_meta:
                        self.on_meta(rest[0])
                    elif kind == "jpeg" and self.on_jpeg:
                        self.on_jpeg(rest[0], rest[1])
                    elif kind == "error":
                        self.last_error = rest[0].get("message", "")
                        if self.on_error:
                            self.on_error(rest[0])
            parser.finish()
        except V.DemoError as exc:
            self.last_error = exc.message
        except OSError:
            pass
        except BaseException as exc:
            import traceback
            self.last_error = "{}: {}".format(type(exc).__name__, exc)
            self.log_tail.append(traceback.format_exc())
        finally:
            self.alive = False

    def _read_stderr(self):
        try:
            for line in self.proc.stderr:
                self.log_tail.append(line.rstrip("\n"))
                del self.log_tail[:-40]
        except OSError:
            pass

    def send(self, obj):
        with self._lock:
            if not self.alive or self.proc.stdin is None:
                return False
            try:
                self.proc.stdin.write(json.dumps(obj) + "\n")
                self.proc.stdin.flush()
                return True
            except (OSError, ValueError):
                self.alive = False
                return False

    def close(self):
        self.send({"t": "quit"})
        try:
            self.proc.stdin.close()
        except OSError:
            pass
        try:
            self.proc.wait(timeout=6)
        except subprocess.TimeoutExpired:
            self.proc.kill()
        self.alive = False


# ---------------------------------------------------------------------------
# 服务器状态
# ---------------------------------------------------------------------------

class TeleopState:
    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self.armed = False
        self.action_busy = False
        self.last_vel_ts = 0.0
        self.commanded = (0.0, 0.0, 0.0)
        self.posture = None
        self.battery = None
        self.stream_stats = {"fps": 0.0, "frames": 0, "last_frame_ts": 0.0}
        self.frame_seq = 0
        self.frame = None
        self.frame_cond = threading.Condition()
        self.pending_snap = False
        self.snap_path = None
        self.snap_event = threading.Event()
        self.events = []
        self.stream = None
        self.teleop = None
        self.host = args.host

    def note(self, msg):
        with self.lock:
            self.events.append({"ts": time.time(), "msg": msg})
            del self.events[:-60]

    # -- 会话回调 --
    def on_stream_meta(self, meta):
        phase = meta.get("phase")
        if phase == "started":
            self.note("图传已启动 {}fps {}x{}".format(
                meta.get("fps"), meta.get("width"), meta.get("height")))
        elif phase in ("frame_timeout", "frame_error"):
            self.note("图传丢帧: {}".format(phase))
        elif phase == "stopped":
            self.note("图传停止，共 {} 帧".format(meta.get("frames")))

    def on_jpeg(self, data, meta):
        with self.frame_cond:
            self.frame_seq += 1
            self.frame = data
            self.stream_stats["frames"] = self.frame_seq
            self.stream_stats["last_frame_ts"] = time.time()
            self.frame_cond.notify_all()
        if self.pending_snap:
            self.pending_snap = False
            try:
                V.validate_jpeg(data)
                clean = V.strip_eoi_padding(data)[0]
                self.snap_path = V.save_photo(clean, os.path.join(HERE, "photos"))
                self.note("截图 → {}".format(self.snap_path))
            except V.DemoError as exc:
                self.snap_path = None
                self.note("截图失败: {}".format(exc.message))
            self.snap_event.set()

    def on_teleop_meta(self, meta):
        phase = meta.get("phase")
        if phase == "status":
            with self.lock:
                self.posture = meta.get("posture")
                self.commanded = tuple(meta.get("commanded") or (0, 0, 0))
        elif phase == "started":
            self.note("速度控制已启动（deadman {}s）".format(meta.get("deadman_s")))
        elif phase == "stopped":
            self.note("速度控制停止，已发零指令")

    def start_sessions(self):
        self.stream = DeviceSession(
            self.host, "stream",
            {"VBOT_OP": "stream", "VBOT_STREAM_FPS": self.args.fps,
             "VBOT_WIDTH": self.args.width, "VBOT_HEIGHT": self.args.height,
             "VBOT_QUALITY": self.args.quality},
            on_meta=self.on_stream_meta, on_jpeg=self.on_jpeg)
        self.teleop = DeviceSession(
            self.host, "teleop", {"VBOT_OP": "teleop"},
            on_meta=self.on_teleop_meta)
        self.note("已连接设备 {}".format(self.host))

    def stop_sessions(self):
        for sess in (self.teleop, self.stream):
            if sess:
                sess.close()
        self.armed = False

    # -- 安全逻辑 --
    def send_vel(self, vx, vy, wz):
        with self.lock:
            if not self.armed or self.action_busy:
                return False, "未解锁或动作执行中"
            if not self.teleop or not self.teleop.alive:
                return False, "速度控制会话断开"
            self.last_vel_ts = time.time()
            self.commanded = (vx, vy, wz)
        ok = self.teleop.send({"t": "vel", "vx": vx, "vy": vy, "wz": wz})
        return ok, "" if ok else "发送失败"

    def send_stop(self, disarm=True):
        if self.teleop:
            self.teleop.send({"t": "stop"})
        with self.lock:
            self.commanded = (0.0, 0.0, 0.0)
            self.last_vel_ts = 0.0
            if disarm:
                self.armed = False
        self.note("急停归零" + ("并锁定" if disarm else ""))

    def arm(self):
        with self.lock:
            if self.action_busy:
                return False, "动作执行中，不能解锁"
            posture = self.posture or {}
            if posture.get("posture_name") != "STANDING":
                return False, "当前姿态 {}，请先 stand".format(posture.get("posture_name"))
            if not self.teleop or not self.teleop.alive:
                return False, "速度控制会话断开"
            self.armed = True
            self.last_vel_ts = time.time()
        self.note("已解锁，WASD 可控")
        return True, ""

    def watchdog(self):
        while True:
            time.sleep(0.05)
            with self.lock:
                armed = self.armed
                stale = armed and (time.time() - self.last_vel_ts) > 0.25
            if stale:
                self.send_stop(disarm=True)
                self.note("服务端 deadman：速度心跳丢失，自动锁定")
            # 会话死亡检测
            if self.teleop and not self.teleop.alive and self.armed:
                self.send_stop(disarm=True)
                self.note("速度控制会话断开，自动锁定")

    def snapshot(self):
        with self.lock:
            posture = self.posture
            battery = self.battery
            armed = self.armed
            busy = self.action_busy
            commanded = self.commanded
            events = list(self.events)
        now = time.time()
        fps = 0.0
        if self.stream_stats["last_frame_ts"]:
            age = now - self.stream_stats["last_frame_ts"]
            fps = self.stream_stats["frames"] and round(
                min(self.args.fps, 1.0 / max(age, 0.001)), 1) or 0.0
        return {
            "armed": armed, "action_busy": busy,
            "commanded": list(commanded),
            "posture": posture, "battery": battery,
            "stream_alive": bool(self.stream and self.stream.alive),
            "teleop_alive": bool(self.teleop and self.teleop.alive),
            "frame_seq": self.frame_seq,
            "frame_age": round(now - self.stream_stats["last_frame_ts"], 2)
            if self.stream_stats["last_frame_ts"] else None,
            "events": events[-25:],
            "limits": {"vx": 0.5, "vy": 0.5, "wz": 1.0},
            "stream_error": self.stream.last_error if self.stream else "",
            "teleop_error": self.teleop.last_error if self.teleop else "",
            "device_log": (self.stream.log_tail[-6:] if self.stream else [])
            + (self.teleop.log_tail[-6:] if self.teleop else []),
        }


# ---------------------------------------------------------------------------
# HTTP
# ---------------------------------------------------------------------------

HTML = r"""<!doctype html>
<html lang="zh"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>VBOT 遥控器</title>
<style>
:root{--bg:#0d1117;--panel:#161b22;--line:#30363d;--fg:#e6edf3;--dim:#8b949e;
--acc:#58a6ff;--ok:#3fb950;--warn:#d29922;--bad:#f85149}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--fg);
font:14px/1.5 -apple-system,"PingFang SC",sans-serif}
header{display:flex;align-items:center;gap:12px;padding:10px 16px;
border-bottom:1px solid var(--line)}
header h1{font-size:16px;margin:0;font-weight:600}
.dot{width:9px;height:9px;border-radius:50%;background:var(--bad)}
.dot.on{background:var(--ok)}
main{display:grid;grid-template-columns:minmax(0,1fr) 340px;gap:14px;padding:14px}
#view{position:relative;background:#000;border:1px solid var(--line);
border-radius:8px;overflow:hidden;min-height:360px}
#view img{width:100%;display:block}
#overlay{position:absolute;left:10px;top:10px;background:rgba(0,0,0,.55);
padding:6px 10px;border-radius:6px;font-size:12px;color:#fff}
#lockbanner{position:absolute;inset:auto 0 0 0;padding:8px;text-align:center;
background:rgba(248,81,73,.85);color:#fff;font-weight:600}
.panel{background:var(--panel);border:1px solid var(--line);border-radius:8px;
padding:12px;margin-bottom:12px}
.panel h2{font-size:13px;margin:0 0 8px;color:var(--dim);font-weight:600;
letter-spacing:.04em}
button{background:#21262d;color:var(--fg);border:1px solid var(--line);
border-radius:6px;padding:7px 10px;cursor:pointer;font-size:13px}
button:hover{border-color:var(--acc)}
button:disabled{opacity:.45;cursor:not-allowed}
#arm{width:100%;padding:12px;font-size:15px;font-weight:700}
#arm.armed{background:var(--ok);border-color:var(--ok);color:#04260f}
#arm:not(.armed){background:var(--bad);border-color:var(--bad);color:#fff}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:6px}
.keys{display:grid;grid-template-columns:repeat(3,44px);gap:4px;justify-content:center;
margin:8px 0}
.key{height:38px;display:flex;align-items:center;justify-content:center;
border:1px solid var(--line);border-radius:6px;background:#21262d;font-weight:600}
.key.down{background:var(--acc);color:#04260f;border-color:var(--acc)}
.kv{display:flex;justify-content:space-between;font-size:13px;padding:2px 0}
.kv b{font-variant-numeric:tabular-nums}
#log{height:120px;overflow:auto;font:11px/1.5 ui-monospace,monospace;color:var(--dim);
background:#0d1117;border:1px solid var(--line);border-radius:6px;padding:6px}
.badge{padding:2px 8px;border-radius:10px;font-size:12px;background:#21262d}
.badge.ok{background:var(--ok);color:#04260f}.badge.bad{background:var(--bad);color:#fff}
</style></head><body>
<header><h1>VBOT 遥控器</h1>
<span class="dot" id="dStream"></span><span style="font-size:12px;color:var(--dim)">图传</span>
<span class="dot" id="dTeleop"></span><span style="font-size:12px;color:var(--dim)">控制</span>
<span class="badge" id="bPosture">姿态 ?</span>
<span class="badge" id="bBattery">电量 ?</span>
<span style="flex:1"></span>
<span style="font-size:12px;color:var(--dim)" id="fps"></span></header>
<main>
<div>
  <div id="view"><img id="cam" alt="camera">
    <div id="overlay">等待图传…</div>
    <div id="lockbanner">已锁定 — 点击右侧「解锁」后才能移动</div>
  </div>
  <div class="panel"><h2>事件</h2><div id="log"></div></div>
</div>
<div>
  <div class="panel"><button id="arm">解锁（ARM）</button>
    <div style="font-size:12px;color:var(--dim);margin-top:6px">
      解锁前需 STANDING。松键即停；空格急停；失焦自动锁定。</div></div>
  <div class="panel"><h2>移动（按住生效）</h2>
    <div class="keys">
      <div></div><div class="key" data-k="w">W</div><div></div>
      <div class="key" data-k="a">A</div><div class="key" data-k="s">S</div>
      <div class="key" data-k="d">D</div>
      <div class="key" data-k="q">Q</div><div></div><div class="key" data-k="e">E</div>
    </div>
    <div style="font-size:12px;color:var(--dim)">W/S 前后 · A/D 转向 · Q/E 横移 ·
      Shift 慢速 · 空格 急停</div>
    <div class="kv"><span>vx / vy / wz</span><b id="vel">0 / 0 / 0</b></div>
  </div>
  <div class="panel"><h2>姿态</h2><div class="grid">
    <button data-act="wake">退出低功耗</button><button data-act="stand">站起</button>
    <button data-act="lie-down">趴下</button><button data-act="safe-stop">安全停止</button>
  </div></div>
  <div class="panel"><h2>动作（RCP 预设，串行）</h2><div class="grid">
    <button data-rcp="actions/WAVE.json">挥手</button>
    <button data-rcp="actions/SITUP.json">坐下</button>
    <button data-rcp="actions/SHAKEHAND.json">握手</button>
    <button data-rcp="actions/HIGH_FIVE_R.json">击掌</button>
    <button data-rcp="actions/HAPPYBIRTHDAY.json">生日</button>
    <button data-rcp="atom/look_forward.json">头部回正</button>
  </div></div>
  <div class="panel"><h2>其他</h2><div class="grid">
    <button id="snap">截图存到电脑</button><button id="reconnect">重连会话</button>
  </div></div>
</div>
</main>
<script>
const $=s=>document.querySelector(s);
const keys=new Set(); let armed=false, busy=false, slow=false, hb=null;
const MAP={w:[1,0,0],s:[-1,0,0],a:[0,0,1],d:[0,0,-1],q:[0,1,0],e:[0,-1,0]};
function setpoint(){let vx=0,vy=0,wz=0;
  for(const k of keys){const m=MAP[k];if(m){vx+=m[0];vy+=m[1];wz+=m[2];}}
  const s=slow?0.3:1.0;
  return [Math.max(-1,Math.min(1,vx))*0.5*s,
          Math.max(-1,Math.min(1,vy))*0.5*s,
          Math.max(-1,Math.min(1,wz))*1.0*s];}
async function post(p,b){const r=await fetch(p,{method:'POST',
  headers:{'Content-Type':'application/json'},body:JSON.stringify(b||{})});
  return r.json();}
function sendVel(){const [vx,vy,wz]=setpoint();
  $('#vel').textContent=vx.toFixed(2)+' / '+vy.toFixed(2)+' / '+wz.toFixed(2);
  if(armed&&!busy)post('/vel',{vx,vy,wz});}
function refreshKeys(){document.querySelectorAll('.key').forEach(el=>
  el.classList.toggle('down',keys.has(el.dataset.k)));}
addEventListener('keydown',e=>{
  if(e.repeat)return;
  const k=e.key.toLowerCase();
  if(k===' '){e.preventDefault();post('/stop');setArmed(false);return;}
  if(k==='shift'){slow=true;sendVel();return;}
  if(MAP[k]){e.preventDefault();keys.add(k);refreshKeys();sendVel();}});
addEventListener('keyup',e=>{
  const k=e.key.toLowerCase();
  if(k==='shift'){slow=false;sendVel();return;}
  if(MAP[k]){keys.delete(k);refreshKeys();sendVel();}});
addEventListener('blur',()=>{keys.clear();refreshKeys();post('/stop');setArmed(false);});
document.addEventListener('visibilitychange',()=>{if(document.hidden){
  keys.clear();refreshKeys();post('/stop');setArmed(false);}});
function setArmed(v){armed=v;$('#arm').classList.toggle('armed',v);
  $('#arm').textContent=v?'已解锁 — 点击锁定':'解锁（ARM）';
  $('#lockbanner').style.display=v?'none':'block';}
$('#arm').onclick=async()=>{
  if(armed){await post('/disarm');setArmed(false);}
  else{const r=await post('/arm');if(r.ok)setArmed(true);else alert(r.error);}};
document.querySelectorAll('[data-act]').forEach(b=>b.onclick=async()=>{
  b.disabled=true;await post('/posture-action',{name:b.dataset.act});b.disabled=false;});
document.querySelectorAll('[data-rcp]').forEach(b=>b.onclick=async()=>{
  b.disabled=true;await post('/action',{preset:b.dataset.rcp});b.disabled=false;});
$('#snap').onclick=async()=>{const r=await post('/photo');alert(r.path||r.error);};
$('#reconnect').onclick=async()=>{await post('/reconnect');};
async function poll(){try{const s=await (await fetch('/state')).json();
  $('#dStream').classList.toggle('on',s.stream_alive);
  $('#dTeleop').classList.toggle('on',s.teleop_alive);
  const p=s.posture||{};
  $('#bPosture').textContent='姿态 '+(p.posture_name||'?')+' / '+(p.motion_name||'?');
  $('#bPosture').className='badge '+(p.posture_name==='STANDING'?'ok':'');
  $('#bBattery').textContent=s.battery!=null?('电量 '+s.battery+'%'):'电量 ?';
  $('#fps').textContent=s.frame_age!=null?('帧龄 '+s.frame_age+'s · #'+s.frame_seq):'';
  $('#overlay').textContent=(p.current_action||'')+'  '+(s.armed?'ARMED':'LOCKED');
  if(s.armed!==armed)setArmed(s.armed);
  busy=s.action_busy;
  $('#log').innerHTML=s.events.map(e=>new Date(e.ts*1000).toLocaleTimeString()+' '+e.msg)
    .join('<br>');$('#log').scrollTop=$('#log').scrollHeight;
}catch(e){} }
setInterval(poll,500);
// 解锁后无论是否按键都发心跳（无键=零设定）。
// 只在按键时发会让服务端 deadman 在解锁_idle 时误判丢失而自动锁定。
setInterval(()=>{if(armed&&!busy)sendVel();},100);
$('#cam').src='/stream.mjpeg';
poll();
</script></body></html>
"""


class Handler(BaseHTTPRequestHandler):
    state: TeleopState = None
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass

    def _json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        st = self.state
        if self.path == "/" or self.path.startswith("/index"):
            body = HTML.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/state":
            self._json(st.snapshot())
        elif self.path.startswith("/stream.mjpeg"):
            self.send_response(200)
            self.send_header("Content-Type",
                             "multipart/x-mixed-replace; boundary=vbotframe")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last = 0
            try:
                while True:
                    with st.frame_cond:
                        st.frame_cond.wait_for(lambda: st.frame_seq != last, timeout=2.0)
                        seq, data = st.frame_seq, st.frame
                    if data is None or seq == last:
                        continue
                    last = seq
                    self.wfile.write(b"--vbotframe\r\nContent-Type: image/jpeg\r\n"
                                     b"Content-Length: " + str(len(data)).encode() +
                                     b"\r\n\r\n")
                    self.wfile.write(data)
                    self.wfile.write(b"\r\n")
                    self.wfile.flush()
            except (OSError, BrokenPipeError, ConnectionResetError):
                pass
        else:
            self._json({"error": "not found"}, 404)

    def do_POST(self):
        st = self.state
        length = int(self.headers.get("Content-Length") or 0)
        try:
            body = json.loads(self.rfile.read(length) or b"{}")
        except ValueError:
            body = {}
        path = self.path
        if path == "/arm":
            ok, err = st.arm()
            self._json({"ok": ok, "error": err})
        elif path == "/disarm":
            st.send_stop(disarm=True)
            self._json({"ok": True})
        elif path == "/stop":
            st.send_stop(disarm=True)
            self._json({"ok": True})
        elif path == "/vel":
            vx = float(body.get("vx", 0)); vy = float(body.get("vy", 0))
            wz = float(body.get("wz", 0))
            ok, err = st.send_vel(vx, vy, wz)
            self._json({"ok": ok, "error": err})
        elif path == "/posture-action":
            name = body.get("name", "")
            self._run_one_shot(name)
        elif path == "/action":
            self._run_rcp(body.get("preset", ""))
        elif path == "/photo":
            self._run_photo()
        elif path == "/reconnect":
            st.stop_sessions()
            st.start_sessions()
            self._json({"ok": True})
        else:
            self._json({"error": "not found"}, 404)

    def _run_one_shot(self, name):
        st = self.state
        op = {"stand": "stand", "lie-down": "lie_down",
              "safe-stop": "safe_stop", "wake": "wake"}.get(name)
        if not op:
            self._json({"ok": False, "error": "未知姿态命令"})
            return
        st.send_stop(disarm=True)
        st.action_busy = True
        st.note("执行 {} …".format(name))
        try:
            agent = V.load_agent_source()
            stream = V.run_on_device(st.host, agent,
                                     {"VBOT_OP": op, "VBOT_MOTION_TIMEOUT": 25.0,
                                      "VBOT_SERVICE_TIMEOUT": 5.0},
                                     timeout=70)
            st.note("{} 完成".format(name))
            self._json({"ok": True})
        except V.DemoError as exc:
            st.note("{} 失败: {}".format(name, exc.message))
            self._json({"ok": False, "error": exc.message})
        finally:
            st.action_busy = False

    def _run_rcp(self, preset):
        st = self.state
        if not preset:
            self._json({"ok": False, "error": "未指定预设"})
            return
        st.send_stop(disarm=True)
        st.action_busy = True
        st.note("执行预设 {} …".format(preset))
        try:
            agent = V.load_agent_source()
            V.run_on_device(st.host, agent,
                            {"VBOT_OP": "rcp", "VBOT_PRESET": preset,
                             "VBOT_MOTION_TIMEOUT": 30.0}, timeout=70)
            st.note("预设 {} 完成".format(preset))
            self._json({"ok": True})
        except V.DemoError as exc:
            st.note("预设失败: {}".format(exc.message))
            self._json({"ok": False, "error": exc.message})
        finally:
            st.action_busy = False

    def _run_photo(self):
        st = self.state
        # /get_jpeg_images 的 single-writer 占用按会话持有：一次性调用会被 REJECTED。
        # 让图传会话自己拍一张高分辨率帧（snap），复用同一写者。
        if not st.stream or not st.stream.alive:
            self._json({"ok": False, "error": "图传会话断开，无法截图"})
            return
        st.snap_event.clear()
        st.snap_path = None
        st.pending_snap = True
        st.stream.send({"t": "snap", "width": 1920, "height": 1080, "quality": 90})
        if st.snap_event.wait(timeout=12):
            if st.snap_path:
                self._json({"ok": True, "path": st.snap_path})
            else:
                self._json({"ok": False, "error": "截图校验或保存失败"})
        else:
            st.pending_snap = False
            self._json({"ok": False, "error": "截图超时"})


def battery_poller(state):
    while True:
        try:
            agent = V.load_agent_source()
            stream = V.run_on_device(state.host, agent,
                                     {"VBOT_OP": "battery", "VBOT_SAMPLE_TIMEOUT": 8},
                                     timeout=40)
            metas = [m for m in stream.metas if m.get("op") == "battery"]
            if metas:
                state.battery = V.parse_soc(metas[-1])["percent"]
        except V.DemoError:
            state.battery = None
        time.sleep(15)


def main(argv=None):
    parser = argparse.ArgumentParser(description="VBOT 浏览器遥控器")
    parser.add_argument("--host", default=os.environ.get("VBOT_HOST", V.DEFAULT_HOST))
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--fps", type=float, default=3.0)
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--quality", type=int, default=70)
    args = parser.parse_args(argv)

    state = TeleopState(args)
    state.start_sessions()
    threading.Thread(target=state.watchdog, daemon=True).start()
    threading.Thread(target=battery_poller, args=(state,), daemon=True).start()
    Handler.state = state

    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    print("遥控器已启动: http://127.0.0.1:{}".format(args.port))
    print("设备 {}  图传 {}fps {}x{}  仅本机可访问".format(
        args.host, args.fps, args.width, args.height))
    print("Ctrl+C 停止（会向设备发零指令并关闭会话）")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        state.stop_sessions()
        server.server_close()
        print("已停止，设备速度已归零")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())