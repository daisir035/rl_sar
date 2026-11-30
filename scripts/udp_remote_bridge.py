#!/usr/bin/env python3
"""
Flask HTTP -> UDP bridge for rl_sim_mujoco remote control.

Run this script on the same machine as rl_sim_mujoco:
    python3 scripts/udp_remote_bridge.py

Then open http://<machine-ip>:5000/ on your mobile browser.
"""

import socket
import math
import sys
from pathlib import Path

from flask import Flask, request, jsonify

app = Flask(__name__, static_folder=str(Path(__file__).parent))

UDP_HOST = "127.0.0.1"
UDP_PORT = 9876


def send_udp(data: str) -> str:
    """Send a UDP packet to rl_sim_mujoco and return the response."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.5)
    try:
        sock.sendto(data.encode(), (UDP_HOST, UDP_PORT))
        resp, _ = sock.recvfrom(256)
        return resp.decode()
    except socket.timeout:
        return "timeout"
    finally:
        sock.close()


HTML_PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, user-scalable=no">
<title>0315 Remote Control</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    background: #1a1a2e; color: #eee;
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    height: 100vh; display: flex; flex-direction: column;
    overflow: hidden; touch-action: none;
  }
  header {
    padding: 10px; text-align: center; background: #16213e;
    font-size: 1.1rem; font-weight: bold; border-bottom: 2px solid #0f3460;
  }
  .status {
    padding: 6px; text-align: center; font-size: 0.85rem;
    background: #0f3460;
  }
  .main {
    flex: 1; display: flex; flex-direction: column;
    padding: 10px; gap: 10px;
  }
  .joystick-area {
    flex: 1; display: flex; gap: 10px;
  }
  .pad {
    flex: 1; background: #16213e; border-radius: 12px;
    position: relative; touch-action: none;
    border: 2px solid #0f3460;
  }
  .pad-label {
    position: absolute; top: 8px; left: 0; right: 0;
    text-align: center; font-size: 0.75rem; color: #888;
    pointer-events: none;
  }
  .knob {
    position: absolute; width: 60px; height: 60px;
    background: #e94560; border-radius: 50%;
    left: 50%; top: 50%; transform: translate(-50%, -50%);
    box-shadow: 0 2px 8px rgba(0,0,0,0.4);
    pointer-events: none;
  }
  .states {
    display: grid; grid-template-columns: repeat(2, 1fr); gap: 8px;
  }
  .btn {
    padding: 14px; border: none; border-radius: 10px;
    font-size: 1rem; font-weight: bold; color: #fff;
    background: #0f3460; cursor: pointer;
    transition: background 0.15s;
  }
  .btn:active { background: #e94560; }
  .btn.primary { background: #533483; }
  .info {
    display: flex; justify-content: space-between;
    font-size: 0.8rem; color: #aaa; padding: 4px 2px;
  }
  .sliders {
    display: grid; grid-template-columns: 1fr 1fr; gap: 8px;
    background: #16213e; padding: 8px; border-radius: 10px;
  }
  .slider-row {
    display: flex; align-items: center; gap: 6px;
  }
  .slider-row label {
    font-size: 0.75rem; color: #888; min-width: 60px;
  }
  .slider-row input[type=range] {
    flex: 1;
  }
  .slider-row span {
    font-size: 0.75rem; color: #4ecca3; min-width: 28px; text-align: right;
  }
</style>
</head>
<body>
<header>rl_sar Remote Control</header>
<div class="status" id="status">Connecting...</div>
<div class="status" id="gamepad-status">Gamepad: press any button to connect</div>
<div class="main">
  <div class="info">
    <span id="vel-display">VEL: x=0.00 y=0.00 yaw=0.00</span>
    <span id="state-display">State: —</span>
  </div>
  <div class="sliders">
    <div class="slider-row">
      <label>Move</label>
      <input type="range" id="max-move" min="0.1" max="3.0" step="0.1" value="1.5">
      <span id="val-move">1.5</span>
    </div>
    <div class="slider-row">
      <label>Yaw</label>
      <input type="range" id="max-yaw" min="0.1" max="3.0" step="0.1" value="1.0">
      <span id="val-yaw">1.0</span>
    </div>
  </div>
  <div class="joystick-area">
    <div class="pad" id="pad-move">
      <div class="pad-label">Move (X / Y)</div>
      <div class="knob"></div>
    </div>
    <div class="pad" id="pad-rotate">
      <div class="pad-label">Rotate (Yaw)</div>
      <div class="knob"></div>
    </div>
  </div>
  <div class="states">
    <button class="btn primary" data-state="getup">GetUp (0)</button>
    <button class="btn primary" data-state="locomotion">RL Run (1)</button>
    <button class="btn" data-state="getdown">GetDown (9)</button>
    <button class="btn" data-state="passive">Passive (P)</button>
  </div>
</div>
<script>
const statusEl = document.getElementById('status');
const velEl = document.getElementById('vel-display');
const stateEl = document.getElementById('state-display');

let cmd = { x: 0.0, y: 0.0, yaw: 0.0 };
let sending = false;
let maxMove = 1.5;
let maxYaw = 1.0;

function sendCmd() {
  const payload = `x=${cmd.x.toFixed(2)}&y=${cmd.y.toFixed(2)}&yaw=${cmd.yaw.toFixed(2)}`;
  if (document.hidden || sending) return;
  sending = true;
  fetch('/cmd', {
    method: 'POST',
    headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
    body: payload
  }).then(async r => {
    if (!r.ok || (await r.json()).udp_response !== 'ok') throw new Error('No UDP acknowledgement');
    statusEl.textContent = 'Connected';
    statusEl.style.color = '#4ecca3';
  }).catch(e => {
    statusEl.textContent = 'Disconnected';
    statusEl.style.color = '#e94560';
  }).finally(() => { sending = false; });
}

function updateVelDisplay() {
  velEl.textContent = `VEL: x=${cmd.x.toFixed(2)} y=${cmd.y.toFixed(2)} yaw=${cmd.yaw.toFixed(2)}`;
}

setInterval(sendCmd, 50); // 20 Hz

const gamepadStatusEl = document.getElementById('gamepad-status');
let gamepadIndex = null;
let previousButtons = [];

function applyStickDeadzone(x, y) {
  const deadzone = 0.25;
  const magnitude = Math.hypot(x || 0, y || 0);
  if (magnitude <= deadzone) return [0, 0];
  const scale = Math.min((magnitude - deadzone) / (1 - deadzone), 1) / magnitude;
  return [x * scale, y * scale];
}

function sendState(state) {
  stateEl.textContent = 'State: ' + state;
  fetch('/cmd', {
    method: 'POST',
    headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
    body: `state=${state}`
  }).catch(() => {});
}

function resetGamepad() {
  gamepadIndex = null;
  previousButtons = [];
  cmd.x = 0;
  cmd.y = 0;
  cmd.yaw = 0;
  updateVelDisplay();
  gamepadStatusEl.textContent = 'Gamepad: disconnected — press any button to reconnect';
  gamepadStatusEl.style.color = '#e94560';
}

function pollGamepad() {
  if (!navigator.getGamepads) {
    gamepadStatusEl.textContent = 'Gamepad API is not supported by this browser';
    return;
  }
  const pads = navigator.getGamepads();
  let pad = gamepadIndex === null ? null : pads[gamepadIndex];
  if (!pad) {
    pad = Array.from(pads).find(candidate => candidate && candidate.connected);
    gamepadIndex = pad ? pad.index : null;
  }
  if (!pad) return;

  // Qt's older Chromium exposes this Bluetooth Xbox as raw HID, not standard.
  const rawXbox = pad.mapping === '' && /Vendor: 045e Product: 0b13/i.test(pad.id)
    && pad.axes.length === 8 && pad.buttons.length === 15;
  if (pad.mapping !== 'standard' && !rawXbox) {
    resetGamepad();
    gamepadStatusEl.textContent = `Unsupported gamepad mapping: ${pad.id}; use the on-screen controls`;
    return;
  }
  const buttonStates = rawXbox
    ? { 0: 'getup', 1: 'getdown', 3: 'locomotion', 4: 'passive' }
    : { 0: 'getup', 1: 'getdown', 2: 'locomotion', 3: 'passive' };
  // Both supported layouts use right-stick X/Y = 2/3.
  const rightAxisX = 2;
  gamepadStatusEl.textContent = `Gamepad: ${pad.id} | ${rawXbox ? 'Xbox Bluetooth raw' : 'standard'} | X=${rawXbox ? 3 : 2}, Y=${rawXbox ? 4 : 3} | Right stick axes ${rightAxisX}/${rightAxisX + 1} | A GetUp · B GetDown · X RL Run · Y Passive`;
  gamepadStatusEl.style.color = '#4ecca3';

  // A connected physical gamepad takes precedence over the on-screen pads.
  const [leftX, leftY] = applyStickDeadzone(pad.axes[0], pad.axes[1]);
  const [rightX] = applyStickDeadzone(pad.axes[rightAxisX], pad.axes[rightAxisX + 1]);
  cmd.x = -leftY * maxMove;
  cmd.y = tita ? 0 : -leftX * maxMove;
  cmd.yaw = -(tita ? leftX : rightX) * maxYaw;
  updateVelDisplay();

  Object.entries(buttonStates).forEach(([index, state]) => {
    const pressed = Boolean(pad.buttons[index] && pad.buttons[index].pressed);
    if (pressed && !previousButtons[index]) sendState(state);
    previousButtons[index] = pressed;
  });
}

window.addEventListener('gamepadconnected', event => {
  gamepadIndex = event.gamepad.index;
  previousButtons = [];
});
window.addEventListener('gamepaddisconnected', event => {
  if (event.gamepad.index === gamepadIndex) resetGamepad();
});
setInterval(pollGamepad, 50);

function setupPad(element, axisX, axisY, maxValGetter, maxYGetter = maxValGetter) {
  const knob = element.querySelector('.knob');
  const rect = () => element.getBoundingClientRect();
  let active = false;
  let cx, cy, radius;

  function start(e) {
    e.preventDefault();
    active = true;
    const r = rect();
    cx = r.left + r.width / 2;
    cy = r.top + r.height / 2;
    radius = Math.min(r.width, r.height) / 2 - 35;
    move(e);
  }
  function move(e) {
    if (!active) return;
    e.preventDefault();
    const touch = e.touches ? e.touches[0] : e;
    let dx = touch.clientX - cx;
    let dy = touch.clientY - cy;
    const dist = Math.sqrt(dx * dx + dy * dy);
    if (dist > radius) {
      dx = (dx / dist) * radius;
      dy = (dy / dist) * radius;
    }
    knob.style.transform = `translate(calc(-50% + ${dx}px), calc(-50% + ${dy}px))`;

    const nx = dx / radius;
    const ny = dy / radius;
    const mv = maxValGetter();
    if (axisX !== null) cmd[axisX] = parseFloat((-nx * mv).toFixed(2));
    if (axisY !== null) cmd[axisY] = parseFloat((-ny * maxYGetter()).toFixed(2)); // Y up is negative in screen coords
    updateVelDisplay();
  }
  function end(e) {
    if (!active) return;
    active = false;
    knob.style.transform = `translate(-50%, -50%)`;
    if (axisX !== null) cmd[axisX] = 0.0;
    if (axisY !== null) cmd[axisY] = 0.0;
    updateVelDisplay();
  }

  element.addEventListener('touchstart', start, { passive: false });
  element.addEventListener('touchmove', move, { passive: false });
  element.addEventListener('touchend', end);
  element.addEventListener('touchcancel', end);
  element.addEventListener('mousedown', start);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', end);
}

const moveSlider = document.getElementById('max-move');
const yawSlider = document.getElementById('max-yaw');
const moveVal = document.getElementById('val-move');
const yawVal = document.getElementById('val-yaw');

moveSlider.addEventListener('input', () => {
  maxMove = parseFloat(moveSlider.value);
  moveVal.textContent = maxMove.toFixed(1);
});
yawSlider.addEventListener('input', () => {
  maxYaw = parseFloat(yawSlider.value);
  yawVal.textContent = maxYaw.toFixed(1);
});

const tita = new URLSearchParams(window.location.search).get('robot') === 'tita';
if (tita) {
  document.querySelector('#pad-move .pad-label').textContent = 'Forward / Turn';
  document.getElementById('pad-rotate').hidden = true;
  setupPad(document.getElementById('pad-move'), 'yaw', 'x', () => maxYaw, () => maxMove);
} else {
  setupPad(document.getElementById('pad-move'), 'y', 'x', () => maxMove);
  setupPad(document.getElementById('pad-rotate'), 'yaw', null, () => maxYaw);
}

document.querySelectorAll('.btn[data-state]').forEach(btn => {
  btn.addEventListener('click', () => {
    const state = btn.dataset.state;
    stateEl.textContent = 'State: ' + state;
    fetch('/cmd', {
      method: 'POST',
      headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
      body: `state=${state}`
    }).catch(() => {});
  });
});
</script>
</body>
</html>
"""


@app.route("/")
def index():
    return HTML_PAGE


@app.route("/cmd", methods=["POST"])
def cmd():
    try:
        x, y, yaw = (float(request.form.get(axis, "0.0")) for axis in ("x", "y", "yaw"))
        if not all(math.isfinite(value) for value in (x, y, yaw)):
            raise ValueError("Nonfinite velocity")
    except ValueError:
        return jsonify({"error": "Velocities must be finite numbers"}), 400
    state = request.form.get("state", "")
    if state not in ("", "getup", "locomotion", "getdown", "passive"):
        return jsonify({"error": "Unknown controller state"}), 400

    parts = []
    if state:
        parts.append(f"state={state}")
    parts.append(f"x={x}")
    parts.append(f"y={y}")
    parts.append(f"yaw={yaw}")
    payload = "&".join(parts)

    resp = send_udp(payload)
    return jsonify({"udp_response": resp})


if __name__ == "__main__":
    # Allow overriding target via env
    UDP_HOST = sys.argv[1] if len(sys.argv) > 1 else UDP_HOST
    print(f"Bridge: HTTP 0.0.0.0:5000  ->  UDP {UDP_HOST}:{UDP_PORT}")
    print(f"Open http://<this-machine-ip>:5000/ on your phone")
    app.run(host="0.0.0.0", port=5000, debug=False)
