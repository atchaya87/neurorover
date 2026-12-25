"""Drive the rover from a web page: mouse or touch joystick, or W/A/S/D.

Also shows the webcam, battery and motor current, and has a victory spin.

With muscle_launch.py there is also a muscle mode, driven by simulated EMG.

Publishes:  /cmd_vel        (geometry_msgs/Twist)
            /emg/fake_flex  (std_msgs/Int32, which simulated muscle is flexing)
            /emg/calibrate  (std_msgs/Empty)
Listens:    /rover/status   (std_msgs/String, from roboclaw_drive_node)
            /emg/view       (std_msgs/String, from emg_processor_node)
            /cmd_vel_emg    (geometry_msgs/Twist, from command_mapper_node)
Camera:     ustreamer on this Pi, started by drive_launch.py

Start it, then open the link it prints on any device on the same network.
The rover moves only while the mouse button or a key is held down. The one
exception is the victory spin, which any click or key press cancels.

Don't run keyboard_drive.py at the same time: both send to /cmd_vel.
"""

import http.client
import json
import math
import os
import secrets
import signal
import socket
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import rclpy
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Empty, Int32, String

PORT = 8000
MAX_LINEAR = 0.375   # m/s with the stick fully forward
MAX_ANGULAR = 2.5    # rad/s with the stick fully sideways
PERIOD_S = 0.05
CAMERA = ("127.0.0.1", 8080)  # where ustreamer runs
STALE_AFTER_S = 0.3  # stop if the page goes quiet (Wi-Fi drop, closed tab)

# Only someone with the printed link can drive.
KEY = secrets.token_hex(3)


class Stick:
    """Latest joystick position, shared between the web and ROS threads."""

    def __init__(self):
        self.changed = threading.Condition()
        self.forward = self.turn = 0.0
        self.muscle = False  # muscle mode: gestures drive the rover
        self.flex = 0        # simulated muscle being flexed, 1-4
        self.driver = None
        self.updated = float("-inf")

    def set(self, driver, forward, turn, muscle, flex):
        """Return False if somebody else is driving."""
        with self.changed:
            fresh = time.monotonic() - self.updated < STALE_AFTER_S
            busy = self.forward or self.turn or self.muscle
            if fresh and busy and driver != self.driver:
                return False
            if not (forward or turn or muscle) and driver != self.driver:
                return True  # an idle page has nothing to say
            self.driver, self.forward, self.turn = driver, forward, turn
            self.muscle, self.flex = muscle, flex if muscle else 0
            self.updated = time.monotonic()
            self.changed.notify()
            return True

    def wait(self, timeout):
        """Wait for a change, then return (forward, turn, muscle, flex)."""
        with self.changed:
            self.changed.wait(timeout)
            if time.monotonic() - self.updated > STALE_AFTER_S:
                self.forward = self.turn = 0.0
                self.muscle, self.flex = False, 0
            return self.forward, self.turn, self.muscle, self.flex


stick = Stick()


class Status:
    """Latest battery and motor readings."""

    def __init__(self):
        self.values = {}
        self.updated = float("-inf")

    def receive(self, msg):
        self.values = json.loads(msg.data)
        self.updated = time.monotonic()

    def current(self):
        return self.values if time.monotonic() - self.updated < 3 else {}


status = Status()


class Emg:
    """Recent signal traces for the page, and the latest gesture command."""

    def __init__(self):
        self.views = deque(maxlen=20)  # one second
        self.count = 0
        self.command = Twist()
        self.updated = float("-inf")
        self.calibrate = threading.Event()

    def receive_view(self, msg):
        self.count += 1
        self.views.append((self.count, json.loads(msg.data)))

    def receive_command(self, msg):
        self.command = msg
        self.updated = time.monotonic()

    def current_command(self):
        fresh = time.monotonic() - self.updated < STALE_AFTER_S
        return self.command if fresh else Twist()

    def since(self, seen):
        """Views the page has not had yet. A restarted Pi counts from 0 again."""
        views = list(self.views)
        if seen > self.count:
            seen = 0
        return {"count": self.count, "views": [view for count, view in views if count > seen]}


emg = Emg()


def clean(value):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError("not a number")
    return max(-1.0, min(1.0, value))


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"   # keep the connection open: less delay
    disable_nagle_algorithm = True  # send replies immediately
    timeout = 10

    def reply(self, status, body=b"", kind="text/plain"):
        self.send_response(status)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        url = urlparse(self.path)
        if url.path == "/camera":
            self.send_photo()
        elif url.path != "/":
            self.reply(404)
        elif parse_qs(url.query).get("k") != [KEY]:
            self.reply(403, b"Use the full link printed in the terminal.")
        else:
            self.reply(200, PAGE.encode(), "text/html; charset=utf-8")

    def send_photo(self):
        """Pass on one camera frame. The page asks again when it has drawn it."""
        if self.headers.get("X-Key") != KEY:
            self.reply(403)
            return
        camera = http.client.HTTPConnection(*CAMERA, timeout=1)
        try:
            camera.request("GET", "/snapshot")
            photo = camera.getresponse()
            body = photo.read()
            online = photo.status == 200 and photo.getheader("X-UStreamer-Online") != "false"
        except (OSError, http.client.HTTPException):
            online = False
        finally:
            camera.close()
        if online:
            self.reply(200, body, "image/jpeg")
        else:
            self.reply(503)

    def do_POST(self):
        try:
            size = int(self.headers.get("Content-Length", 0))
            if not 0 < size < 1000:
                raise ValueError("bad size")
            data = json.loads(self.rfile.read(size))
            if self.headers.get("X-Key") != KEY:
                self.reply(403)
                return
            flex = int(data.get("flex", 0))
            accepted = stick.set(
                str(data["id"]), clean(data["forward"]), clean(data["turn"]),
                data.get("muscle") is True, flex if 0 <= flex <= 4 else 0,
            )
            if accepted and data.get("calibrate") is True:
                emg.calibrate.set()
            answer = {**status.current(), "emg": emg.since(int(data.get("seen", 0)))}
        except (ValueError, KeyError, TypeError):
            self.close_connection = True
            self.reply(400)
            return
        self.reply(200 if accepted else 409, json.dumps(answer).encode(), "application/json")

    def log_message(self, *args):
        pass  # one line per joystick update would flood the terminal


def my_address():
    # The address you used for ssh is one that certainly works.
    ssh = os.environ.get("SSH_CONNECTION", "").split()
    if len(ssh) == 4:
        return ssh[2]
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        try:
            probe.connect(("192.0.2.1", 9))  # sends nothing
            return probe.getsockname()[0]
        except OSError:
            return "localhost"


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupt)

    node = rclpy.create_node("web_drive")
    publisher = node.create_publisher(Twist, "/cmd_vel", 1)
    flex_publisher = node.create_publisher(Int32, "/emg/fake_flex", 1)
    calibrate_publisher = node.create_publisher(Empty, "/emg/calibrate", 1)
    node.create_subscription(String, "/rover/status", status.receive, 1)
    node.create_subscription(String, "/emg/view", emg.receive_view, 5)
    node.create_subscription(Twist, "/cmd_vel_emg", emg.receive_command, 1)
    try:
        server = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
        server.daemon_threads = True
        threading.Thread(target=server.serve_forever, daemon=True).start()
        print(f"\n  Open this to drive:  http://{my_address()}:{PORT}/?k={KEY}\n", flush=True)

        while True:
            forward, turn, muscle, flex = stick.wait(PERIOD_S)
            for _ in range(6):  # each call handles one waiting message
                rclpy.spin_once(node, timeout_sec=0)
            command = Twist()
            if forward or turn:  # the joystick and W/A/S/D always win
                command.linear.x = forward * MAX_LINEAR
                command.angular.z = turn * MAX_ANGULAR
            elif muscle:
                command = emg.current_command()
            publisher.publish(command)
            flex_publisher.publish(Int32(data=flex))
            if emg.calibrate.is_set():
                emg.calibrate.clear()
                calibrate_publisher.publish(Empty())
    except KeyboardInterrupt:
        pass
    finally:
        # A second Ctrl+C must not interrupt the stop.
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)
        publisher.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


PAGE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
<title>Neurover</title>
<link rel="icon" href="data:,">
<style>
  * { box-sizing: border-box; }
  html, body { height: 100%; margin: 0; }
  body {
    display: flex; flex-direction: column; align-items: center;
    justify-content: space-between; gap: 16px; padding: 24px;
    background: #10171c; color: #e9eff2;
    font: 16px/1.4 system-ui, sans-serif;
    user-select: none; -webkit-user-select: none; overflow: hidden;
  }
  header { width: 100%; max-width: 640px; display: flex; justify-content: space-between; align-items: center; }
  h1 { font-size: 22px; font-weight: 650; margin: 0; }
  #status { color: #9db0ba; font-variant-numeric: tabular-nums; }
  #status.bad { color: #ff9b85; font-weight: 600; }
  #pad {
    width: min(74vw, 56vh); aspect-ratio: 1;
    border-radius: 50%; background: #1a252c; border: 2px solid #34464f;
    touch-action: none; cursor: grab;
  }
  #pad.live { border-color: #ffb52e; cursor: grabbing; }
  #pad::before, #pad::after { content: ""; position: absolute; background: #2a3942; }
  #pad::before { left: 50%; top: 8%; bottom: 8%; width: 2px; margin-left: -1px; }
  #pad::after { top: 50%; left: 8%; right: 8%; height: 2px; margin-top: -1px; }
  #knob {
    position: absolute; z-index: 1; left: 50%; top: 50%; width: 30%; height: 30%;
    margin: -15% 0 0 -15%; border-radius: 50%; background: #5b7380;
    will-change: transform; pointer-events: none;
  }
  #pad.live #knob { background: #ffb52e; }
  #view { position: fixed; inset: 0; width: 100%; height: 100%; object-fit: cover; display: none; }
  header, footer { position: relative; z-index: 1; }
  #pad { position: relative; z-index: 1; }
  .camera #view { display: block; }
  .lost #view { visibility: hidden; }
  .camera header, .camera footer { pointer-events: none; }  /* don't cover the joystick */
  .camera .button { pointer-events: auto; }
  .camera header, .camera footer { max-width: none; }
  .camera #pad {
    position: fixed; left: 50%; bottom: 24px; margin-left: calc(min(44vw, 38vh) / -2);
    width: min(44vw, 38vh); background: #10171c99;
  }
  .camera dl { background: #10171ccc; padding: 8px 12px; border-radius: 8px; }
  .camera h1, .camera #info, .camera #tools { background: #10171ccc; padding: 8px 12px; border-radius: 8px; }
  #info { text-align: right; font-variant-numeric: tabular-nums; }
  #health { color: #9db0ba; }
  #health.bad { color: #ff9b85; font-weight: 600; }
  #tools { display: grid; gap: 12px; justify-items: end; }
  .button {
    font: inherit; font-weight: 600; color: inherit; cursor: pointer;
    background: #1a252c; border: 1px solid #34464f; border-radius: 8px; padding: 9px 14px;
  }
  .button:hover { border-color: #ffb52e; }
  .button:focus-visible, .row:focus-visible { outline: 2px solid #ffb52e; outline-offset: 2px; }
  .button.on { background: #ffb52e; border-color: #ffb52e; color: #10171c; }
  #mode { display: none; }
  .has-emg #mode { display: block; }
  #emg { display: none; position: relative; z-index: 1; width: min(100%, 640px); }
  .muscle #pad { display: none; }
  .muscle dl { visibility: hidden; }  /* shows the joystick, not the gestures */
  .muscle #emg { display: block; }
  .camera #emg { position: fixed; left: 50%; bottom: 24px; transform: translateX(-50%); width: min(46vw, 640px); background: #10171ccc; padding: 12px; border-radius: 8px; }
  #emg-top { display: flex; justify-content: space-between; align-items: center; gap: 12px; margin-bottom: 8px; }
  #say { font-size: 20px; font-weight: 600; min-height: 28px; }
  #say.bad { color: #ff9b85; }
  .row {
    display: grid; grid-template-columns: 108px 1fr; align-items: center; gap: 8px; width: 100%;
    font: inherit; color: inherit; text-align: left; cursor: pointer; touch-action: none;
    background: #1a252c; border: 1px solid #34464f; border-radius: 8px; padding: 4px 10px; margin-top: 6px;
  }
  .row small { display: block; color: #9db0ba; font-size: 13px; }
  .row.want { border-color: #ffb52e; }
  .row.on { background: #ffb52e; border-color: #ffb52e; color: #10171c; }
  .row.on small { color: #10171c; }
  .row canvas { width: 100%; height: clamp(34px, 7vh, 58px); display: block; }
  #emg-note { color: #9db0ba; font-size: 14px; margin: 8px 0 0; }
  #bar { height: 4px; background: #2a3942; border-radius: 2px; margin-top: 8px; visibility: hidden; }
  #bar i { display: block; height: 100%; width: 0; background: #ffb52e; border-radius: 2px; }
  @media (max-width: 640px) {
    .camera #emg { width: calc(100% - 24px); bottom: 272px; }
    .camera #pad { bottom: 200px; }
    #health { font-size: 14px; }
  }
  footer { width: 100%; max-width: 640px; display: flex; justify-content: space-between; align-items: center; }
  dl { display: grid; grid-template-columns: auto 5ch; gap: 2px 14px; margin: 0; font-size: 18px; }
  dt { color: #9db0ba; }
  dd { margin: 0; text-align: right; font-variant-numeric: tabular-nums; }
  #keys { display: grid; grid-template-columns: repeat(3, 44px); gap: 6px; }
  #keys span {
    height: 44px; display: grid; place-items: center; border-radius: 8px;
    background: #1a252c; border: 1px solid #34464f; font-weight: 600;
  }
  #keys span.on { background: #ffb52e; border-color: #ffb52e; color: #10171c; }
  #keys [data-key=w] { grid-column: 2; }
  #keys [data-key=a] { grid-column: 1; }
</style>
</head>
<body>
<img id="view" alt="Live view from the rover">
<header><h1>Neurover</h1><div id="info"><div id="status">Connecting</div><div id="health"></div></div></header>
<div id="pad"><div id="knob"></div></div>
<div id="emg">
  <div id="emg-top"><div id="say"></div><button id="calibrate" class="button" type="button">Calibrate (C)</button></div>
  <div id="rows"></div>
  <div id="bar"><i></i></div>
  <p id="emg-note">Simulated muscle signals. Hold 1, 2, 3 or 4 to flex.</p>
</div>
<footer>
  <dl><dt>Forward</dt><dd id="f">0%</dd><dt>Turn</dt><dd id="t">0%</dd></dl>
  <div id="tools">
  <button id="mode" class="button" type="button">Muscle mode (M)</button>
  <button id="spin" class="button" type="button">Victory spin (V)</button>
  <div id="keys">
    <span data-key="w">W</span><span data-key="a">A</span><span data-key="s">S</span><span data-key="d">D</span>
  </div>
  </div>
</footer>
<script>
const $ = id => document.getElementById(id);
const pad = $("pad"), knob = $("knob"), status = $("status");
const key = new URLSearchParams(location.search).get("k");
const id = Math.random().toString(36).slice(2);
const DEADZONE = 0.08, SEND_MS = 40;
const LOW_VOLTS = 11;                // time to recharge a 12 V NiMH pack
const SPIN = [[350, -1], [350, 1], [2600, -1]];  // [milliseconds, turn]: wiggle, then spin
let spinTimer = null, spinTurn = 0;
let cameraOn = false;

let pointer = null, stick = {x: 0, y: 0};
const held = new Set();
let forward = 0, turn = 0, busy = false, dirty = false, lag = null;
let muscle = false, flex = 0, calibrate = false, seen = 0;

function shape(v) {                  // ignore tiny offsets, finer control near centre
  const m = Math.abs(v);
  if (m < DEADZONE) return 0;
  const s = (m - DEADZONE) / (1 - DEADZONE);
  return Math.sign(v) * (0.5 * s + 0.5 * s * s);
}

function update() {
  let x = stick.x, y = stick.y;
  if (pointer === null) {
    x = held.has("d") - held.has("a");
    y = held.has("w") - held.has("s");
    if (y && x) x *= 0.5;            // W+A is a curve, not a spin
    if (spinTimer !== null) { x = spinTurn; y = 0; }
  }
  const f = shape(y), t = -shape(x) || 0;
  const live = pointer !== null || held.size > 0 || spinTimer !== null;
  $("spin").classList.toggle("on", spinTimer !== null);
  pad.classList.toggle("live", live);
  const r = pad.clientWidth * 0.35;
  knob.style.transform = `translate(${x * r}px, ${-y * r}px)`;
  $("f").textContent = Math.round(f * 100) + "%";
  $("t").textContent = Math.round(-t * 100) + "%";
  for (const k of $("keys").children) k.classList.toggle("on", held.has(k.dataset.key));
  if (f !== forward || t !== turn) { forward = f; turn = t; dirty = true; send(); }
}

// One request at a time, always with the newest position, so nothing queues up.
async function send() {
  if (busy) return;
  busy = true; dirty = false;
  const abort = new AbortController();
  const timer = setTimeout(() => abort.abort(), 1000);
  const start = performance.now(), asked = calibrate;
  try {
    const reply = await fetch("/", {
      method: "POST", signal: abort.signal,
      headers: {"Content-Type": "application/json", "X-Key": key},
      body: JSON.stringify({id, forward, turn, muscle, flex, calibrate, seen}),
    });
    const ms = performance.now() - start;
    lag = lag === null ? ms : lag * 0.9 + ms * 0.1;
    if (reply.status !== 403) {
      const data = await reply.json();
      if (reply.status === 200 && asked) calibrate = false;  // only once it was really sent
      health(data);
      showEmg(data.emg);
    }
    if (reply.status === 200) say(`Connected, ${Math.round(lag)} ms`);
    else if (reply.status === 409) say("Someone else is driving", true);
    else say("Reopen the link from the terminal", true);
  } catch { say("Disconnected, rover stopped", true); }
  clearTimeout(timer);
  busy = false;
  if (dirty) send();
}
function say(text, bad = false) { status.textContent = text; status.classList.toggle("bad", bad); }
setInterval(send, SEND_MS);

function health(h) {
  const parts = [];
  if (h.volts !== undefined) parts.push(`Battery ${h.volts.toFixed(1)} V`);
  if (h.left_amps !== undefined) parts.push(`Motors ${h.left_amps.toFixed(1)} A, ${h.right_amps.toFixed(1)} A`);
  const low = h.volts < LOW_VOLTS;
  $("health").textContent = (low ? "Low battery. " : "") + parts.join(" · ");
  $("health").classList.toggle("bad", low);
}

// ---- Muscle mode ----
const GESTURES = [["fist", "Fist", "forward"], ["open", "Open hand", "stop"],
                  ["wrist_left", "Wrist left", "turn left"], ["wrist_right", "Wrist right", "turn right"]];
const POINTS = 300;  // 1.5 seconds of signal
const waves = GESTURES.map(() => new Array(POINTS).fill(0));
const rows = GESTURES.map(([, name, action], i) => {
  const row = document.createElement("button");
  row.type = "button"; row.className = "row";
  row.innerHTML = `<span>${i + 1} ${name}<small>${action}</small></span><canvas></canvas>`;
  row.addEventListener("pointerdown", e => {
    e.preventDefault(); row.setPointerCapture(e.pointerId); setFlex(i + 1);
  });
  for (const type of ["pointerup", "pointercancel", "lostpointercapture"])
    row.addEventListener(type, () => { if (flex === i + 1) setFlex(0); });
  $("rows").append(row);
  return row;
});

function setFlex(n) {
  n = muscle ? n : 0;
  if (n !== flex) { flex = n; dirty = true; send(); }
}
function setMuscle(on) {
  muscle = on;
  if (!on) { flex = 0; calibrate = false; }
  document.body.classList.toggle("muscle", on);
  $("mode").classList.toggle("on", on);
  dirty = true; send();
}
$("mode").addEventListener("click", e => { setMuscle(!muscle); e.currentTarget.blur(); });
$("calibrate").addEventListener("click", e => { calibrate = true; e.currentTarget.blur(); });

function showEmg({count, views}) {
  seen = count;
  if (!views.length) return;
  document.body.classList.add("has-emg");
  for (const view of views)
    view.wave.forEach((wave, i) => { waves[i].push(...wave); waves[i].splice(0, waves[i].length - POINTS); });
  if (!muscle) return;
  const now = views[views.length - 1], step = now.step;
  const active = GESTURES.findIndex(g => g[0] === now.gesture);
  let text;
  if (step === 0) text = "Relax, press nothing";
  else if (step) text = `Now hold ${step}`;
  else if (now.problem) text = `Try again: ${now.problem}`;
  else if (!now.ready) text = "Calibrate to start";
  else text = active < 0 ? "Relaxed" : `${GESTURES[active][1]}: ${GESTURES[active][2]}`;
  $("say").textContent = text;
  $("say").classList.toggle("bad", !!now.problem && step === undefined);
  $("bar").style.visibility = step === undefined ? "hidden" : "visible";
  $("bar").firstElementChild.style.width = (now.progress || 0) * 100 + "%";
  rows.forEach((row, i) => {
    row.classList.toggle("on", i === active);
    row.classList.toggle("want", step === i + 1);
    drawWave(row.querySelector("canvas"), waves[i], i === active);
  });
}
function drawWave(canvas, wave, on) {
  const scale = devicePixelRatio || 1;
  const w = Math.round(canvas.clientWidth * scale), h = Math.round(canvas.clientHeight * scale);
  if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
  const g = canvas.getContext("2d");
  g.clearRect(0, 0, w, h);
  g.strokeStyle = on ? "#10171c" : "#6fd3ff";
  g.lineWidth = 1.3 * scale;
  g.beginPath();
  wave.forEach((v, i) => {
    const y = h / 2 - Math.max(-1, Math.min(1, v / 1200)) * h * 0.48;
    if (i) g.lineTo(i * w / (POINTS - 1), y); else g.moveTo(0, y);
  });
  g.stroke();
}

// Hide a lost picture at once, but don't move the joystick while it's in use.
function showCamera(on) {
  cameraOn = on;
  document.body.classList.toggle("lost", !on);
  if (pointer === null) document.body.classList.toggle("camera", on);
}

// Ask for one frame at a time, so a slow network means fewer frames, not old ones.
async function camera() {
  let wait = 0;
  const abort = new AbortController();
  const timer = setTimeout(() => abort.abort(), 1000);
  const start = performance.now();
  try {
    const reply = await fetch("/camera", {headers: {"X-Key": key}, signal: abort.signal});
    if (!reply.ok) throw 0;
    const url = URL.createObjectURL(await reply.blob());
    $("view").src = url;
    try { await $("view").decode(); } finally { URL.revokeObjectURL(url); }
    showCamera(true);
    wait = Math.max(0, 33 - (performance.now() - start));
  } catch {
    showCamera(false);
    wait = 1000;
  }
  clearTimeout(timer);
  setTimeout(camera, document.hidden ? 1000 : wait);
}
camera();

function spinStep(i) {
  if (i >= SPIN.length) return stopSpin();
  spinTurn = SPIN[i][1];
  spinTimer = setTimeout(() => spinStep(i + 1), SPIN[i][0]);
  update();
}
function stopSpin() { clearTimeout(spinTimer); spinTimer = null; spinTurn = 0; update(); }
function toggleSpin() {
  if (spinTimer !== null) stopSpin();
  else if (pointer === null && !held.size) spinStep(0);
}
$("spin").addEventListener("click", e => { toggleSpin(); e.currentTarget.blur(); });
// Any other press cancels the spin.
addEventListener("pointerdown", e => {
  if (spinTimer !== null && !e.target.closest("#spin")) stopSpin();
}, true);

function move(e) {
  const b = pad.getBoundingClientRect(), r = b.width * 0.35;
  let x = (e.clientX - b.left - b.width / 2) / r, y = (b.top + b.height / 2 - e.clientY) / r;
  const m = Math.hypot(x, y);
  if (m > 1) { x /= m; y /= m; }
  stick = {x, y};
  update();
}
function release() { pointer = null; stick = {x: 0, y: 0}; showCamera(cameraOn); update(); }

pad.addEventListener("pointerdown", e => {
  if (pointer !== null || e.button !== 0) return;
  e.preventDefault();
  pointer = e.pointerId; pad.setPointerCapture(pointer); held.clear(); move(e);
});
pad.addEventListener("pointermove", e => { if (e.pointerId === pointer) move(e); });
for (const type of ["pointerup", "pointercancel", "lostpointercapture"])
  pad.addEventListener(type, e => { if (e.pointerId === pointer) release(); });

addEventListener("keydown", e => {
  const k = e.key.toLowerCase();
  if (e.repeat && !"wasd".includes(k)) return;
  const plain = !e.ctrlKey && !e.metaKey && !e.altKey && !e.repeat;
  if (plain && k === "m" && document.body.classList.contains("has-emg")) return setMuscle(!muscle);
  if (plain && k === "c" && muscle) { calibrate = true; return; }
  if (plain && muscle && "1234".includes(k) && k.length === 1) { stopSpin(); return setFlex(+k); }
  if (k === "v" && !e.ctrlKey && !e.metaKey && !e.altKey) return toggleSpin();
  if (spinTimer !== null) { e.preventDefault(); stopSpin(); }
  if ("wasd".includes(k) && k.length === 1 && !e.ctrlKey && !e.metaKey && !e.altKey) { held.add(k); update(); }
});
addEventListener("keyup", e => {
  if (e.key === "Meta") held.clear();  // macOS hides other key releases while Cmd is down
  if (+e.key === flex) setFlex(0);
  held.delete(e.key.toLowerCase()); update();
});

function letGo() { setFlex(0); held.clear(); stopSpin(); release(); }
addEventListener("blur", letGo);
document.addEventListener("visibilitychange", () => { if (document.hidden) letGo(); });
addEventListener("contextmenu", e => e.preventDefault());
</script>
</body>
</html>
"""


if __name__ == "__main__":
    main()
