"""Import installs any ONNX model and selects it in config.yaml."""

import importlib.util
from pathlib import Path
import tempfile

import yaml

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location("import_basic_walk", ROOT / "scripts/import_basic_walk.py")
importer = importlib.util.module_from_spec(spec)
spec.loader.exec_module(importer)
source = ROOT / "policy/0315/basic_walk/policy_20260602_basic_move.onnx"

with tempfile.TemporaryDirectory() as directory:
    root = Path(directory)
    target = root / "policy/0315/basic_walk"
    target.mkdir(parents=True)
    config = target / "config.yaml"
    config.write_text((source.parent / "config.yaml").read_text())

    candidate = root / "candidate.onnx"
    candidate.write_bytes(source.read_bytes())

    installed = importer.import_model(candidate, root)
    assert installed == target / "candidate.onnx"
    assert installed.read_bytes() == candidate.read_bytes()
    assert yaml.safe_load(config.read_text())["0315/basic_walk"]["model_name"] == "candidate.onnx"

    again = importer.import_model(installed, root)
    assert again == installed
    assert yaml.safe_load(config.read_text())["0315/basic_walk"]["model_name"] == "candidate.onnx"

    try:
        importer.import_model(root / "legacy.pt", root)
    except ValueError:
        pass
    else:
        raise AssertionError("Accepted non-ONNX model")
    assert yaml.safe_load(config.read_text())["0315/basic_walk"]["model_name"] == "candidate.onnx"
print("Arbitrary ONNX model imports and becomes the selected model; non-ONNX rejected")


# Failed imports must preserve the selected bytes, not just model_name.
with tempfile.TemporaryDirectory() as directory:
    root = Path(directory)
    target = root / 'policy/0315/basic_walk'
    target.mkdir(parents=True)
    config = target / 'config.yaml'
    config.write_text('0315/basic_walk:\n  model_name: candidate.onnx\n')
    installed = target / 'candidate.onnx'
    installed.write_bytes(b'original model')
    candidate = root / 'candidate.onnx'
    candidate.write_bytes(b'different model')
    before = config.read_bytes()
    try:
        importer.import_model(candidate, root)
    except FileExistsError:
        pass
    else:
        raise AssertionError('Silently replaced an existing model with different bytes')
    assert installed.read_bytes() == b'original model'
    assert config.read_bytes() == before

    config.write_text('invalid: [')
    fresh = root / 'fresh.onnx'
    fresh.write_bytes(b'new model')
    try:
        importer.import_model(fresh, root)
    except yaml.YAMLError:
        pass
    else:
        raise AssertionError('Invalid configuration accepted')
    assert not (target / 'fresh.onnx').exists(), 'Model installed before config was parsed'

    config.write_bytes(before)
    try:
        importer.import_model(target / 'missing.onnx', root)
    except FileNotFoundError:
        pass
    else:
        raise AssertionError('Selected a missing in-place model')
    assert config.read_bytes() == before
    outside = root / 'outside'
    outside.mkdir()
    (outside / 'config.yaml').write_text('0315/../outside:\n  model_name: old.onnx\n')
    try:
        importer.import_model(fresh, root, policy=str(outside))
    except ValueError:
        pass
    else:
        raise AssertionError('Accepted policy path outside policy/0315')
print('Failed imports preserve existing models/config; missing and escaping paths rejected')

with tempfile.TemporaryDirectory() as directory:
    root = Path(directory)
    target = root / 'policy/0315/basic_walk'
    target.mkdir(parents=True)
    config = target / 'config.yaml'
    config.write_text('0315/basic_walk:\n  model_name: old.onnx\n')
    before = config.read_bytes()
    wrong_slot = ROOT / 'policy/0315/dreamwaq/policy_0913-dwq-795.onnx'
    try:
        importer.import_model(wrong_slot, root)
    except ValueError:
        pass
    else:
        raise AssertionError('Selected dual-input DreamWaQ as single-input basic_walk')
    assert config.read_bytes() == before
    assert not (target / wrong_slot.name).exists()
print('Incompatible policy interface rejected before any installation or selection')
