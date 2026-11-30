#!/usr/bin/env python3
"""rl_sar Sim2Sim launcher for the 0315: build, pick scene/Slot/model, run rl_sim_mujoco.

The MuJoCo viewer opens in its own window. With remote control enabled, the UDP bridge starts with the
simulation and its joystick page opens in the browser.
"""

import os
import random
import re
import signal
import subprocess
import sys
import webbrowser
import xml.etree.ElementTree as ET

from PyQt5.QtCore import QProcess, QTimer
from PyQt5.QtGui import QColor, QFont, QIcon, QTextCharFormat, QTextCursor
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QGroupBox, QHBoxLayout, QLabel, QMainWindow, QPushButton, QSpinBox,
    QStatusBar, QTextEdit, QVBoxLayout, QWidget,
)

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROBOT = "0315"
SLOTS = ("basic_walk", "dreamwaq")
FLASK_PORT = 5000
TERRAIN_PRESETS = ["flat", "stairs", "suspend_stairs", "slope", "rough_ground", "obstacles", "perlin_hfield",
                   "image_hfield", "mixed", "extreme"]

CYAN, GREEN, YELLOW, RED, MAGENTA = (QColor(17, 168, 205), QColor(35, 209, 139), QColor(245, 245, 67),
                                     QColor(241, 76, 76), QColor(188, 63, 188))


class LogPanel(QTextEdit):
    """Read-only log that renders ANSI SGR colours."""

    _ANSI_COLORS = {
        30: QColor(128, 128, 128), 31: QColor(205, 49, 49), 32: QColor(13, 188, 121), 33: QColor(229, 229, 16),
        34: QColor(36, 114, 200), 35: QColor(188, 63, 188), 36: QColor(17, 168, 205), 37: QColor(229, 229, 229),
        90: QColor(102, 102, 102), 91: RED, 92: GREEN, 93: YELLOW, 94: QColor(59, 142, 234),
        95: QColor(214, 112, 214), 96: QColor(41, 184, 219), 97: QColor(255, 255, 255),
    }
    _ANSI_RE = re.compile(r"\x1b\[([0-9;]*)m")

    def __init__(self):
        super().__init__()
        self.setReadOnly(True)
        self.setFont(QFont("Monospace", 9))
        self.setStyleSheet("QTextEdit { background-color: #000; color: #ddd; }")
        self._fmt = QTextCharFormat()

    def append_log(self, text):
        pos = 0
        for match in self._ANSI_RE.finditer(text):
            self._insert(text[pos:match.start()], self._fmt)
            for code in (int(c) for c in match.group(1).split(";") if c.isdigit()) if match.group(1) else [0]:
                if code == 0:
                    self._fmt = QTextCharFormat()
                elif code == 1:
                    self._fmt.setFontWeight(QFont.Bold)
                elif code in self._ANSI_COLORS:
                    self._fmt.setForeground(self._ANSI_COLORS[code])
            pos = match.end()
        self._insert(text[pos:], self._fmt)

    def append_log_colored(self, text, color):
        fmt = QTextCharFormat()
        fmt.setForeground(color)
        self._insert(text, fmt)

    def _insert(self, text, fmt):
        if text:
            self.moveCursor(QTextCursor.End)
            self.textCursor().insertText(text, fmt)
            self.moveCursor(QTextCursor.End)

    def clear_log(self):
        self.clear()
        self._fmt = QTextCharFormat()


class Sim2SimGUIPro(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("rl_sar Sim2Sim (0315)")
        self.setMinimumSize(820, 680)
        self.build_process = self.sim_process = self.bridge_process = None

        central = QWidget()
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)
        layout.addWidget(self._build_group())
        layout.addWidget(self._terrain_group())
        layout.addWidget(self._simulation_group())

        log_bar = QHBoxLayout()
        log_bar.addWidget(QLabel("Log"))
        log_bar.addStretch()
        btn_clear = QPushButton("Clear")
        btn_clear.clicked.connect(lambda: self.log.clear_log())
        log_bar.addWidget(btn_clear)
        layout.addLayout(log_bar)
        self.log = LogPanel()
        layout.addWidget(self.log, 1)

        self.status_bar = QStatusBar()
        self.setStatusBar(self.status_bar)
        self.status_bar.showMessage("Ready")

        self._check_binary()
        self.populate_scenes()
        self.populate_policies()

    def _build_group(self):
        group = QGroupBox("Build")
        row = QHBoxLayout(group)
        self.btn_build = QPushButton("Build")
        self.btn_build.setShortcut("Ctrl+B")
        self.btn_build.clicked.connect(self.start_build)
        row.addWidget(self.btn_build)
        self.btn_clean = QPushButton("Clean")
        self.btn_clean.clicked.connect(self.start_clean)
        row.addWidget(self.btn_clean)
        self.lbl_binary = QLabel()
        row.addWidget(self.lbl_binary)
        row.addStretch()
        return group

    def _terrain_group(self):
        group = QGroupBox("Terrain Generation")
        row = QHBoxLayout(group)
        row.addWidget(QLabel("Preset:"))
        self.terrain_preset_combo = QComboBox()
        self.terrain_preset_combo.addItems(TERRAIN_PRESETS)
        row.addWidget(self.terrain_preset_combo, 1)
        row.addWidget(QLabel("Seed:"))
        self.terrain_seed_spin = QSpinBox()
        self.terrain_seed_spin.setRange(0, 999999)
        self.terrain_seed_spin.setValue(42)
        self.terrain_seed_spin.setSpecialValueText("Random")
        row.addWidget(self.terrain_seed_spin)
        btn_generate = QPushButton("Generate")
        btn_generate.setShortcut("Ctrl+G")
        btn_generate.clicked.connect(self._generate_terrain)
        row.addWidget(btn_generate)
        return group

    def _simulation_group(self):
        group = QGroupBox("Simulation")
        column = QVBoxLayout(group)

        row = QHBoxLayout()
        row.addWidget(QLabel("Scene:"))
        self.scene_combo = QComboBox()
        row.addWidget(self.scene_combo, 2)
        row.addWidget(QLabel("Slot:"))
        self.policy_combo = QComboBox()
        self.policy_combo.currentTextChanged.connect(self.populate_models)
        row.addWidget(self.policy_combo, 1)
        row.addWidget(QLabel("Model:"))
        self.model_combo = QComboBox()
        row.addWidget(self.model_combo, 3)
        column.addLayout(row)

        row = QHBoxLayout()
        self.chk_bridge = QCheckBox("Remote control (UDP bridge)")
        self.chk_bridge.setChecked(True)
        row.addWidget(self.chk_bridge)
        row.addWidget(QLabel("Target:"))
        self.bridge_host_combo = QComboBox()
        self.bridge_host_combo.setEditable(True)
        self.bridge_host_combo.addItems(["127.0.0.1", "0.0.0.0"])
        row.addWidget(self.bridge_host_combo)
        btn_remote = QPushButton("Open Remote Page")
        btn_remote.clicked.connect(lambda: webbrowser.open(f"http://127.0.0.1:{FLASK_PORT}/"))
        row.addWidget(btn_remote)
        row.addStretch()
        column.addLayout(row)

        row = QHBoxLayout()
        self.btn_start_sim = QPushButton("Start Simulation")
        self.btn_start_sim.setShortcut("Ctrl+Return")
        self.btn_start_sim.setStyleSheet("QPushButton { background-color: #4CAF50; color: white; font-weight: bold;"
                                         " padding: 8px; } QPushButton:disabled { background-color: #666; }")
        self.btn_start_sim.clicked.connect(self.start_simulation)
        row.addWidget(self.btn_start_sim)
        self.btn_stop_sim = QPushButton("Stop Simulation")
        self.btn_stop_sim.setShortcut("Ctrl+Escape")
        self.btn_stop_sim.setStyleSheet("QPushButton { background-color: #f44336; color: white; font-weight: bold;"
                                        " padding: 8px; } QPushButton:disabled { background-color: #666; }")
        self.btn_stop_sim.clicked.connect(self.stop_simulation)
        self.btn_stop_sim.setEnabled(False)
        row.addWidget(self.btn_stop_sim)
        column.addLayout(row)
        return group

    # Scenes, Slots and models

    def _policy_dir(self, slot=""):
        return os.path.join(PROJECT_ROOT, "policy", ROBOT, slot)

    def populate_policies(self):
        self.policy_combo.clear()
        self.policy_combo.addItems([s for s in SLOTS if os.path.isfile(os.path.join(self._policy_dir(s), "config.yaml"))])

    def populate_models(self, slot):
        self.model_combo.clear()
        if not slot:
            return
        folder = self._policy_dir(slot)
        self.model_combo.addItems(sorted(f for f in os.listdir(folder) if f.endswith(".onnx")))
        with open(os.path.join(folder, "config.yaml")) as f:
            selected = re.search(r"model_name\s*:\s*[\"']?([^\"'\n]+)", f.read())
        if selected:
            self.model_combo.setCurrentText(selected.group(1).strip())

    def _apply_model_selection(self):
        try:
            from select_model import select_model
            select_model(self.policy_combo.currentText(), self.model_combo.currentText(), root=PROJECT_ROOT)
            return True
        except Exception as error:
            self.log.append_log_colored(f"Model rejected: {error}\n", RED)
            return False

    def populate_scenes(self):
        self.scene_combo.clear()
        mjcf_dir = os.path.join(PROJECT_ROOT, "src", "rl_sar_zoo", f"{ROBOT}_description", "mjcf")
        if not os.path.isdir(mjcf_dir):
            return
        scenes = [f[:-4] for f in sorted(os.listdir(mjcf_dir)) if f.endswith(".xml") and f[:-4] != ROBOT]
        for subdir in sorted(os.listdir(mjcf_dir)):
            if os.path.isdir(os.path.join(mjcf_dir, subdir)):
                scenes += [f"{subdir}/{f[:-4]}" for f in sorted(os.listdir(os.path.join(mjcf_dir, subdir)))
                           if f.endswith(".xml")]
        for scene in scenes:
            path = os.path.join(mjcf_dir, scene + ".xml")
            try:
                root = ET.parse(path).getroot()
                includes_robot = any(os.path.basename(node.get("file", "")) == f"{ROBOT}.xml"
                                     for node in root.findall("include"))
                if not includes_robot and root.find(".//joint[@name='FL_hip_joint']") is None:
                    raise ValueError("not a 0315 robot scene")
                if os.path.isfile(self._binary_path()):
                    result = subprocess.run([self._binary_path(), "--validate-scene", path],
                                            capture_output=True, text=True, timeout=15)
                    if result.returncode:
                        raise ValueError(result.stderr.strip() or result.stdout.strip())
                self.scene_combo.addItem(scene)
            except (ET.ParseError, OSError, ValueError, subprocess.TimeoutExpired) as error:
                self.log.append_log_colored(f"Scene skipped: {scene}: {error}\n", YELLOW)

    def _generate_terrain(self):
        import importlib.util
        preset = self.terrain_preset_combo.currentText()
        seed = self.terrain_seed_spin.value() or random.randint(1, 999999)
        self.log.append_log_colored(f">>> Generating terrain: {preset} (seed={seed})\n", CYAN)
        try:
            spec = importlib.util.spec_from_file_location(
                "terrain_generator", os.path.join(PROJECT_ROOT, "scripts", "terrain_generator.py"))
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            generator = module.TerrainGenerator(ROBOT)
            generator.generate(preset, seed=seed)
            name = f"scene_{preset}_s{seed}"
            self.log.append_log_colored(f">>> Terrain saved: {generator.save(name)}\n", GREEN)
            self.populate_scenes()
            self.scene_combo.setCurrentText(name)
            self.status_bar.showMessage(f"Terrain generated: {name}")
        except Exception as error:
            self.log.append_log_colored(f">>> Terrain generation failed: {error}\n", RED)
            self.status_bar.showMessage("Terrain generation failed")

    def _binary_path(self):
        return os.path.join(PROJECT_ROOT, "cmake_build", "bin", "rl_sim_mujoco")

    def _check_binary(self):
        found = os.path.isfile(self._binary_path())
        self.lbl_binary.setText("rl_sim_mujoco: found" if found else "rl_sim_mujoco: not built")
        self.lbl_binary.setStyleSheet(f"color: {'#4CAF50' if found else '#f44336'};")

    # Build

    def _run_build(self, message, program, args, on_finished):
        if self.build_process and self.build_process.state() != QProcess.NotRunning:
            return
        self.log.append_log_colored(f">>> {message}...\n", CYAN)
        self.status_bar.showMessage(f"{message}...")
        self.btn_build.setEnabled(False)
        self.btn_clean.setEnabled(False)
        self.build_process = self._process(lambda data: self.log.append_log(data))
        self.build_process.finished.connect(on_finished)
        self.build_process.start(program, args)

    def start_build(self):
        self._run_build("Building", "bash", ["-c", "cmake -S src/rl_sar -B cmake_build -DUSE_CMAKE=ON -DUSE_MUJOCO=ON"
                                                   " && cmake --build cmake_build -j2"],
                        lambda code, status: self._on_build_finished("Build", code, status))

    def start_clean(self):
        self._run_build("Cleaning", "cmake", ["--build", "cmake_build", "--target", "clean"],
                        lambda code, status: self._on_build_finished("Clean", code, status))

    def _on_build_finished(self, what, exit_code, exit_status):
        self.btn_build.setEnabled(True)
        self.btn_clean.setEnabled(True)
        self._check_binary()
        if exit_code == 0 and exit_status == QProcess.NormalExit:
            self.log.append_log_colored(f">>> {what} done\n", GREEN)
            self.status_bar.showMessage(f"{what} done")
            if what == "Build":
                self.populate_scenes()
        else:
            self.log.append_log_colored(f">>> {what} failed (exit code {exit_code})\n", RED)
            self.status_bar.showMessage(f"{what} failed")

    # Simulation and bridge

    def _process(self, on_output):
        process = QProcess(self)
        process.setWorkingDirectory(PROJECT_ROOT)
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(
            lambda: on_output(process.readAllStandardOutput().data().decode(errors="replace")))
        return process

    def start_simulation(self):
        if self.sim_process and self.sim_process.state() != QProcess.NotRunning:
            return
        scene, slot = self.scene_combo.currentText(), self.policy_combo.currentText()
        if not scene or not os.path.isfile(self._binary_path()):
            self.log.append_log_colored("Build first (Ctrl+B) and pick a scene\n", RED)
            return
        if not self._apply_model_selection():
            return

        self.log.append_log_colored(f">>> Starting: {scene} / {slot} / {self.model_combo.currentText()}\n", GREEN)
        self.status_bar.showMessage(f"Running: {scene} / {slot}")
        self.btn_start_sim.setEnabled(False)
        self.btn_stop_sim.setEnabled(True)
        if self.chk_bridge.isChecked():
            self._start_bridge()
        self.sim_process = self._process(lambda data: self.log.append_log(data))
        self.sim_process.finished.connect(self._on_sim_finished)
        self.sim_process.start(self._binary_path(), [ROBOT, scene, slot])

    def _on_sim_finished(self, exit_code, exit_status):
        self.btn_start_sim.setEnabled(True)
        self.btn_stop_sim.setEnabled(False)
        self.log.append_log_colored(f">>> Simulation exited (code {exit_code})\n", CYAN)
        self.status_bar.showMessage("Simulation ended")
        self._stop_bridge()

    def stop_simulation(self):
        if self.sim_process and self.sim_process.state() != QProcess.NotRunning:
            self.sim_process.kill()
            self.sim_process.waitForFinished(3000)
        self._stop_bridge()

    def _start_bridge(self):
        if self.bridge_process and self.bridge_process.state() != QProcess.NotRunning:
            return
        host = self.bridge_host_combo.currentText().strip()
        self.bridge_process = self._process(lambda data: self.log.append_log(f"[bridge] {data}"))
        self.bridge_process.start(sys.executable, [os.path.join(PROJECT_ROOT, "scripts", "udp_remote_bridge.py"), host])
        self.log.append_log_colored(f">>> UDP bridge started (target {host}:9876), page http://127.0.0.1:{FLASK_PORT}/\n",
                                    MAGENTA)
        QTimer.singleShot(1500, lambda: webbrowser.open(f"http://127.0.0.1:{FLASK_PORT}/"))

    def _stop_bridge(self):
        if self.bridge_process and self.bridge_process.state() != QProcess.NotRunning:
            self.bridge_process.kill()
            self.bridge_process.waitForFinished(2000)

    def closeEvent(self, event):
        self.stop_simulation()
        if self.build_process and self.build_process.state() != QProcess.NotRunning:
            self.build_process.kill()
            self.build_process.waitForFinished(3000)
        event.accept()


def main():
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    app = QApplication(sys.argv)
    icon_path = os.path.join(PROJECT_ROOT, "scripts", "app_icon.png")
    if os.path.isfile(icon_path):
        app.setWindowIcon(QIcon(icon_path))
    app.setStyle("Fusion")
    window = Sim2SimGUIPro()
    window.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
