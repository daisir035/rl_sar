"""Run with an ONNX-capable Python; validation itself uses the local C++ runtime."""

import importlib.util
import hashlib
import json
from pathlib import Path
import tempfile

import onnx
import yaml

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location("import_basic_walk", ROOT / "scripts/import_basic_walk.py")
importer = importlib.util.module_from_spec(spec)
spec.loader.exec_module(importer)
source = ROOT / "policy/0315/basic_walk/policy_20260602_basic_move.onnx"
digest = importer.validate_model(source)
assert len(digest) == 64


def write_manifests(path):
    sha = hashlib.sha256(path.read_bytes()).hexdigest()
    canonical = hashlib.sha256((source.parent / "v2_basic_walk.json").read_bytes()).hexdigest()
    common = {"deployment_profile": importer.PROFILE, "canonical_profile_sha256": canonical}
    deployment = dict(common, schema_version=2, policy_dir="0315/basic_walk", model_name=path.name,
                      policy_hz=50, onnx={"sha256": sha})
    validation = dict(common, contract_io="passed", onnx={"sha256": sha, "status": "passed"})
    (path.parent / "deployment.json").write_text(json.dumps(deployment))
    (path.parent / "validation.json").write_text(json.dumps(validation))


with tempfile.TemporaryDirectory() as directory:
    root = Path(directory)
    target = root / "policy/0315/basic_walk"
    target.mkdir(parents=True)
    config = target / "config.yaml"
    config.write_text((source.parent / "config.yaml").read_text())
    installed = importer.import_model(source, root)
    assert importer.validate_model(installed) == digest
    assert yaml.safe_load(config.read_text())["0315/basic_walk"]["model_name"] == installed.name
    model = onnx.load(source)
    for case in ("metadata", "shape", "name", "dtype", "pt"):
        wrong = onnx.ModelProto()
        wrong.CopyFrom(model)
        if case == "metadata":
            del wrong.metadata_props[:]
        elif case == "shape":
            wrong.graph.input[0].type.tensor_type.shape.dim[1].dim_value = 9
        elif case == "name":
            wrong.graph.input[0].name = "wrong"
        elif case == "dtype":
            wrong.graph.input[0].type.tensor_type.elem_type = onnx.TensorProto.DOUBLE
        path = root / ("wrong.pt" if case == "pt" else "wrong.onnx")
        onnx.save(wrong, path)
        write_manifests(path)
        before = config.read_bytes()
        try:
            importer.import_model(path, root)
        except ValueError:
            pass
        else:
            raise AssertionError(f"Accepted invalid {case}")
        assert config.read_bytes() == before
        assert not (target / path.name).exists()
    candidate = root / "candidate.onnx"
    tagged = onnx.ModelProto()
    tagged.CopyFrom(model)
    tagged.metadata_props.add(key="test_bundle", value="not the pinned reference")
    onnx.save(tagged, candidate)
    write_manifests(candidate)
    importer.validate_model(candidate)
    for filename, key, value in (
        ("deployment.json", "deployment_profile", "other"),
        ("deployment.json", "canonical_profile_sha256", "0" * 64),
        ("deployment.json", "policy_hz", 100),
        ("deployment.json", "error", "export failed"),
        ("validation.json", "contract_io", "failed"),
        ("validation.json", "onnx", {"status": "failed", "sha256": hashlib.sha256(candidate.read_bytes()).hexdigest()}),
        ("validation.json", "onnx", {"status": "passed", "sha256": "0" * 64}),
    ):
        write_manifests(candidate)
        metadata = root / filename
        document = json.loads(metadata.read_text())
        document[key] = value
        metadata.write_text(json.dumps(document))
        try:
            importer.validate_model(candidate)
        except ValueError:
            pass
        else:
            raise AssertionError(f"Accepted incompatible manifest {filename}:{key}")
    for filename in ("deployment.json", "validation.json"):
        write_manifests(candidate)
        (root / filename).unlink()
        try:
            importer.validate_model(candidate)
        except ValueError:
            pass
        else:
            raise AssertionError(f"Accepted missing {filename}")
    write_manifests(candidate)
    result = importer.import_model(candidate, root)
    importer.validate_model(result)
    assert (target / "deployment.json").exists() and (target / "validation.json").exists()
print("Pinned baseline and valid bundle imports pass; malformed IO, missing/wrong manifests, hash/profile/hz/error failures reject")
