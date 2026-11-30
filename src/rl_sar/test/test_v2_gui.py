"""Qt discovery and clean checks against an isolated project, without robot commands."""
from pathlib import Path
import subprocess
import sys
import tempfile
from unittest.mock import patch

from PyQt5.QtWidgets import QApplication

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
import sim2sim_gui_pro as gui

app = QApplication([])
with tempfile.TemporaryDirectory() as directory:
    root = Path(directory)
    for policy, model in [('basic_walk', 'walk.onnx'), ('dreamwaq', 'dream.onnx')]:
        folder = root / 'policy/0315' / policy
        folder.mkdir(parents=True)
        (folder / 'config.yaml').write_text(f'0315/{policy}:\n  model_name: {model}\n')
        (folder / model).touch()
        (folder / 'ignored.pt').touch()
    gui.PROJECT_ROOT = str(root)
    window = gui.Sim2SimGUIPro()
    assert [window.robot_combo.itemText(i) for i in range(window.robot_combo.count())] == ['0315']
    assert [window.policy_combo.itemText(i) for i in range(window.policy_combo.count())] == ['basic_walk', 'dreamwaq']
    assert window.model_combo.currentText() == 'walk.onnx'
    assert window.model_combo.count() == 1
    assert not window.btn_convert.isEnabled()
    window.policy_combo.setCurrentText('dreamwaq')
    assert window.model_combo.currentText() == 'dream.onnx'
    with patch('import_basic_walk.import_model', side_effect=ValueError('incompatible')):
        assert not window._apply_model_selection()

    (root / 'CMakeLists.txt').write_text('cmake_minimum_required(VERSION 3.16)\nproject(clean_test NONE)\nset_property(DIRECTORY APPEND PROPERTY ADDITIONAL_CLEAN_FILES "${CMAKE_BINARY_DIR}/marker")\n')
    subprocess.run(['cmake', '-S', str(root), '-B', str(root / 'cmake_build')], check=True, capture_output=True)
    marker = root / 'cmake_build/marker'
    marker.touch()
    window.start_clean()
    assert window.build_process.waitForFinished(10000)
    app.processEvents()
    assert not marker.exists(), 'Clean button did not run the CMake clean target'
    assert window.status_bar.currentMessage() == 'Clean done'
    (root / 'missing').mkdir()
    gui.PROJECT_ROOT = str(root / 'missing')
    window.start_clean()
    assert window.build_process.waitForFinished(10000)
    app.processEvents()
    assert 'failed' in window.status_bar.currentMessage().lower(), 'Failed clean reported success'
    window.close()
    app.processEvents()
print('GUI discovers custom policies and runs/reports the real CMake clean target')
