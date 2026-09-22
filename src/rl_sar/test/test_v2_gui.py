"""Qt entrypoint check without launching physics or sending robot commands."""

from pathlib import Path
import sys
from unittest.mock import patch

from PyQt5.QtWidgets import QApplication

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts"))
import sim2sim_gui_pro as gui
from import_basic_walk import validate_model

app = QApplication([])
window = gui.Sim2SimGUIPro()
assert [window.robot_combo.itemText(i) for i in range(window.robot_combo.count())] == ["0315"]
assert [window.policy_combo.itemText(i) for i in range(window.policy_combo.count())] == ["basic_walk", "dreamwaq"]
assert window.model_combo.currentText().endswith(".onnx")
assert not window.btn_convert.isEnabled()
assert window._get_build_args() == ["-mj"]
validate_model(ROOT / "policy/0315/basic_walk" / window.model_combo.currentText())
window.policy_combo.setCurrentText("dreamwaq")
assert window.model_combo.currentText() == "policy_0913-dwq-795.onnx"
validate_model(ROOT / "policy/0315/dreamwaq" / window.model_combo.currentText(), "dreamwaq")
window.policy_combo.setCurrentText("basic_walk")
with patch("import_basic_walk.import_model", side_effect=ValueError("incompatible")):
    assert not window._apply_model_selection()
window.close()
app.processEvents()
print("GUI exposes both V2 policies, validates their distinct interfaces and rejects invalid selection")
