"""Drive the rover from a web page: mouse or touch joystick, or W/A/S/D.

Publishes:  /cmd_vel  (geometry_msgs/Twist)

Start it, then open the link it prints on any device on the same network.
The rover moves only while the mouse button or a key is held down.

Don't run keyboard_drive.py at the same time: both send to /cmd_vel.
"""

import json
import math
import os
import secrets
import signal
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import rclpy
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions

PORT = 8000
MAX_LINEAR = 0.375   # m/s with the stick fully forward
MAX_ANGULAR = 2.5    # rad/s with the stick fully sideways
PERIOD_S = 0.05
STALE_AFTER_S = 0.3  # stop if the page goes quiet (Wi-Fi drop, closed tab)

# Only someone with the printed link can drive.
KEY = secrets.token_hex(3)


class Stick:
    """Latest joystick position, shared between the web and ROS threads."""

    def __init__(self):
        self.changed = threading.Condition()
        self.forward = self.turn = 0.0
        self.driver = None
        self.updated = float("-inf")

    def set(self, driver, forward, turn):
        """Return False if somebody else is driving."""
        with self.changed:
            fresh = time.monotonic() - self.updated < STALE_AFTER_S
            moving = self.forward or self.turn
            if fresh and moving and driver != self.driver:
                return False
            if not (forward or turn) and driver != self.driver:
                return True  # an idle page has nothing to say
            self.driver, self.forward, self.turn = driver, forward, turn
            self.updated = time.monotonic()
            self.changed.notify()
            return True

    def wait(self, timeout):
        """Wait for a change, then return (forward, turn)."""
        with self.changed:
            self.changed.wait(timeout)
            if time.monotonic() - self.updated > STALE_AFTER_S:
                self.forward = self.turn = 0.0
            return self.forward, self.turn


stick = Stick()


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
        self.send_header("Content-Type", f"{kind}; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        url = urlparse(self.path)
        if url.path != "/":
            self.reply(404)
        elif parse_qs(url.query).get("k") != [KEY]:
            self.reply(403, b"Use the full link printed in the terminal.")
        else:
            self.reply(200, PAGE.encode(), "text/html")

    def do_POST(self):
        try:
            size = int(self.headers.get("Content-Length", 0))
            if not 0 < size < 1000:
                raise ValueError("bad size")
            data = json.loads(self.rfile.read(size))
            if self.headers.get("X-Key") != KEY:
                self.reply(403)
                return
            accepted = stick.set(
                str(data["id"]), clean(data["forward"]), clean(data["turn"])
            )
        except (ValueError, KeyError, TypeError):
            self.close_connection = True
            self.reply(400)
            return
        self.reply(204 if accepted else 409)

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
    try:
        server = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
        server.daemon_threads = True
        threading.Thread(target=server.serve_forever, daemon=True).start()
        print(f"\n  Open this to drive:  http://{my_address()}:{PORT}/?k={KEY}\n", flush=True)

        while True:
            forward, turn = stick.wait(PERIOD_S)
            command = Twist()
            command.linear.x = forward * MAX_LINEAR
            command.angular.z = turn * MAX_ANGULAR
            publisher.publish(command)
    except KeyboardInterrupt:
        pass
    finally:
        publisher.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


PAGE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
<title>Neurover</title>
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
    position: relative; width: min(74vw, 56vh); aspect-ratio: 1;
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
<header><h1>Neurover</h1><div id="status">Connecting</div></header>
<div id="pad"><div id="knob"></div></div>
<footer>
  <dl><dt>Forward</dt><dd id="f">0%</dd><dt>Turn</dt><dd id="t">0%</dd></dl>
  <div id="keys">
    <span data-key="w">W</span><span data-key="a">A</span><span data-key="s">S</span><span data-key="d">D</span>
  </div>
</footer>
<script>
const $ = id => document.getElementById(id);
const pad = $("pad"), knob = $("knob"), status = $("status");
const key = new URLSearchParams(location.search).get("k");
const id = Math.random().toString(36).slice(2);
const DEADZONE = 0.08, SEND_MS = 40;

let pointer = null, stick = {x: 0, y: 0};
const held = new Set();
let forward = 0, turn = 0, busy = false, dirty = false, lag = null;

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
  }
  const f = shape(y), t = -shape(x) || 0;
  const live = pointer !== null || held.size > 0;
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
  const start = performance.now();
  try {
    const reply = await fetch("/", {
      method: "POST", signal: abort.signal,
      headers: {"Content-Type": "application/json", "X-Key": key},
      body: JSON.stringify({id, forward, turn}),
    });
    const ms = performance.now() - start;
    lag = lag === null ? ms : lag * 0.9 + ms * 0.1;
    if (reply.status === 204) say(`Connected, ${Math.round(lag)} ms`);
    else if (reply.status === 409) say("Someone else is driving", true);
    else say("Reopen the link from the terminal", true);
  } catch { say("Disconnected, rover stopped", true); }
  clearTimeout(timer);
  busy = false;
  if (dirty) send();
}
function say(text, bad = false) { status.textContent = text; status.classList.toggle("bad", bad); }
setInterval(send, SEND_MS);

function move(e) {
  const b = pad.getBoundingClientRect(), r = b.width * 0.35;
  let x = (e.clientX - b.left - b.width / 2) / r, y = (b.top + b.height / 2 - e.clientY) / r;
  const m = Math.hypot(x, y);
  if (m > 1) { x /= m; y /= m; }
  stick = {x, y};
  update();
}
function release() { pointer = null; stick = {x: 0, y: 0}; update(); }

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
  if ("wasd".includes(k) && k.length === 1 && !e.ctrlKey && !e.metaKey && !e.altKey) { held.add(k); update(); }
});
addEventListener("keyup", e => {
  if (e.key === "Meta") held.clear();  // macOS hides other key releases while Cmd is down
  held.delete(e.key.toLowerCase()); update();
});

function letGo() { held.clear(); release(); }
addEventListener("blur", letGo);
document.addEventListener("visibilitychange", () => { if (document.hidden) letGo(); });
addEventListener("contextmenu", e => e.preventDefault());
</script>
</body>
</html>
"""


if __name__ == "__main__":
    main()
