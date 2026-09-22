"""Small Qt selection check; does not launch a simulator or change configuration."""

import importlib.util
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Thread
from unittest.mock import mock_open, patch

from PyQt5.QtCore import QEventLoop, QTimer
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication


def javascript(page, source):
    loop, result = QEventLoop(), []
    page.runJavaScript(source, lambda value: (result.append(value), loop.quit()))
    QTimer.singleShot(5000, loop.quit)
    loop.exec_()
    assert result, "JavaScript evaluation timed out"
    return result[0]


def check_remote(window, module, root, app):
    spec = importlib.util.spec_from_file_location("udp_remote_bridge", root / "scripts/udp_remote_bridge.py")
    bridge = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(bridge)

    class Page(BaseHTTPRequestHandler):
        def do_GET(self):
            self.send_response(200)
            self.end_headers()
            self.wfile.write(bridge.HTML_PAGE.encode())

        def do_POST(self):
            self.rfile.read(int(self.headers.get("Content-Length", 0)))
            self.send_response(200)
            self.end_headers()
            self.wfile.write(b"ok")  # No UDP traffic to a user's simulator.

        def log_message(self, *args):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", 0), Page)
    thread = Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        with patch.object(module, "FLASK_PORT", server.server_port):
            window.tabs.setCurrentIndex(1)
            for robot, expected in (("tita", [.75, 0, .5, True]), ("go2", [.75, .75, 0, False])):
                window.robot_combo.setCurrentText(robot)
                loop, loaded = QEventLoop(), []
                callback = lambda ok: (loaded.append(ok), loop.quit())
                window.web_view.loadFinished.connect(callback)
                window._load_remote_view()
                QTimer.singleShot(5000, loop.quit)
                loop.exec_()
                window.web_view.loadFinished.disconnect(callback)
                assert loaded and loaded[-1], "Remote page failed to load"
                app.processEvents()
                values = javascript(window.web_view.page(), """
                    (() => {
                      const pad = document.getElementById('pad-move');
                      const r = pad.getBoundingClientRect();
                      const radius = Math.min(r.width, r.height) / 2 - 35;
                      pad.dispatchEvent(new MouseEvent('mousedown', {
                        bubbles: true, cancelable: true,
                        clientX: r.left + r.width/2 - radius/2,
                        clientY: r.top + r.height/2 - radius/2
                      }));
                      return [cmd.x, cmd.y, cmd.yaw, document.getElementById('pad-rotate').hidden];
                    })()
                """)
                assert values == expected, (robot, values)
                if robot == "tita":
                    QTest.qWait(300)
                    window.grab().save(str(root / "cmake_build/tita_left_stick.png"))
                stopped = javascript(window.web_view.page(), "window.dispatchEvent(new MouseEvent('mouseup')); [cmd.x, cmd.y, cmd.yaw]")
                assert stopped == [0, 0, 0], "Releasing the pad must stop all commanded motion"
    finally:
        window.web_view.setHtml("")
        server.shutdown()
        server.server_close()
        thread.join()


def main():
    root = Path(__file__).resolve().parents[3]
    spec = importlib.util.spec_from_file_location("sim2sim_gui_pro", root / "scripts/sim2sim_gui_pro.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    app = QApplication([])
    window = module.Sim2SimGUIPro()
    window.robot_combo.setCurrentText("tita")
    assert window.scene_combo.currentText() == "scene"
    assert window.policy_combo.currentText() == "mjlab"
    assert window.model_combo.currentText() == "policy.onnx"
    assert not window.btn_convert.isEnabled()
    assert "ONNX OK" in window.lbl_model_status.text()
    config = (root / "policy/tita/mjlab/config.yaml").read_text()
    with patch("builtins.open", mock_open(read_data=config)) as opened:
        assert window._apply_model_selection()
        assert 'model_name: "policy.onnx"' in opened().write.call_args.args[0]
    window.show()
    app.processEvents()
    window.grab().save(str(root / "cmake_build/tita_gui.png"))
    check_remote(window, module, root, app)
    window.close()
    app.processEvents()
    print("TITA GUI/left-pad mapping, zero lateral command, release-to-stop and legacy mapping passed")


if __name__ == "__main__":
    main()
