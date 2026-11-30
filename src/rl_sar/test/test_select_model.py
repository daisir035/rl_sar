"""select_model.py changes only model_name, and refuses a model that is not in the folder."""

import importlib.util
import shutil
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location("select_model", ROOT / "scripts/select_model.py")
selector = importlib.util.module_from_spec(spec)
spec.loader.exec_module(selector)

with tempfile.TemporaryDirectory() as directory:
    folder = Path(directory) / "policy/0315/basic_walk"
    folder.mkdir(parents=True)
    config = folder / "config.yaml"
    config.write_text("0315/basic_walk:\n  deployment_profile: remote_v2_basic_walk_v1\n  model_name: old.onnx\n")
    (folder / "candidate.onnx").touch()

    selector.select_model("basic_walk", "candidate.onnx", directory)
    assert config.read_text() == "0315/basic_walk:\n  deployment_profile: remote_v2_basic_walk_v1\n  model_name: candidate.onnx\n"
    try:
        selector.select_model("basic_walk", "missing.onnx", directory)
    except FileNotFoundError:
        pass
    else:
        raise AssertionError("selected a model that is not in the folder")
print("select_model: sets model_name; missing models rejected")
