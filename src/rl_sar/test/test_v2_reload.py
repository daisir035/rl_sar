"""Explicit Xvfb-only check for native reload; requires python-xlib."""
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time
from Xlib import X, XK, display
from Xlib.ext import xtest

ROOT = Path(__file__).resolve().parents[3]
with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
    probe.bind(('0.0.0.0', 9876))
with tempfile.TemporaryFile(mode='w+') as log:
    proc = subprocess.Popen([str(ROOT / 'cmake_build/bin/rl_sim_mujoco'), '0315', 'scene'],
                            stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT)
    try:
        connection = display.Display()
        deadline = time.monotonic() + 10
        window = None
        while window is None and time.monotonic() < deadline:
            assert proc.poll() is None
            for candidate in connection.screen().root.query_tree().children:
                if 'MuJoCo' in (candidate.get_wm_name() or ''):
                    window = candidate
                    break
            time.sleep(.05)
        assert window is not None, 'No isolated simulator window'
        time.sleep(1)
        window.set_input_focus(X.RevertToParent, X.CurrentTime)
        control = connection.keysym_to_keycode(XK.string_to_keysym('Control_L'))
        key = connection.keysym_to_keycode(XK.string_to_keysym('l'))
        for event, code in [(X.KeyPress, control), (X.KeyPress, key), (X.KeyRelease, key), (X.KeyRelease, control)]:
            xtest.fake_input(connection, event, code)
        connection.sync()
        connection.close()
        assert proc.wait(timeout=5) == 0
        log.seek(0)
        assert 'Scene changed; restart the simulator' in log.read()
        print('Native reload exits cleanly before accessing stale robot model/data')
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill(); proc.wait()
