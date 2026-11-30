"""select_model.py switches between recorded models of a Policy folder and leaves config.yaml alone on failure."""

import importlib.util
import shutil
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location("select_model", ROOT / "scripts/select_model.py")
selector = importlib.util.module_from_spec(spec)
spec.loader.exec_module(selector)
REFERENCE = ROOT / "policy/0315/basic_walk/policy_20260602_basic_move.onnx"
DREAMWAQ = ROOT / "policy/0315/dreamwaq/policy_0913-dwq-795.onnx"


def expect(error, *args):
    try:
        selector.select_model(*args)
    except error:
        return
    raise AssertionError(f"select_model{args[:2]} did not raise {error.__name__}")


with tempfile.TemporaryDirectory() as directory:
    root = Path(directory)
    folder = root / "policy/0315/basic_walk"
    folder.mkdir(parents=True)
    config = folder / "config.yaml"
    shutil.copy(REFERENCE.parent / "config.yaml", config)
    config.write_text(config.read_text().replace(
        selector.MODEL_NAME.search(config.read_text()).group(0), f"  model_name: {REFERENCE.name}"))
    for name, source in [("candidate.onnx", REFERENCE), ("unrecorded.onnx", REFERENCE), ("dreamwaq.onnx", DREAMWAQ)]:
        shutil.copy(source, folder / name)
    for name in ["candidate.onnx", "dreamwaq.onnx"]:
        (folder / f"{name}.source.json").write_text("{}\n")
    original = config.read_text()

    assert selector.select_model("basic_walk", "candidate.onnx", root) == folder / "candidate.onnx"
    selected = config.read_text()
    assert "model_name: candidate.onnx" in selected
    assert selected.replace("candidate.onnx", REFERENCE.name) == original, "only model_name changes"

    expect(ValueError, "basic_walk", "unrecorded.onnx", root)
    expect(ValueError, "basic_walk", "dreamwaq.onnx", root)
    expect(FileNotFoundError, "basic_walk", "missing.onnx", root)
    expect(ValueError, "basic_walk", "../dreamwaq/model.onnx", root)
    expect(ValueError, "basic_walk", "legacy.pt", root)
    expect(ValueError, "dwq_rough_v3", "candidate.onnx", root)
    assert config.read_text() == selected, "a rejected selection leaves config.yaml unchanged"
print("select_model: recorded models switch; unrecorded, wrong-slot, missing and escaping models are rejected")
