"""Select which model of a Policy folder runs: validate it, then set model_name in its config.yaml.

    python scripts/select_model.py basic_walk mjlab_871d4be9_himloco_posture_model_5999.onnx

Only models already in the folder with a Source record can be selected; doglab_mjlab's scripts/import_rlsar.py
puts them there. The selection is a local change; the committed config.yaml selects the Reference model.
"""

import argparse
import os
import re
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SLOTS = ("basic_walk", "dreamwaq")
MODEL_NAME = re.compile(r"^(\s+model_name:\s*).*$", re.MULTILINE)


def validate_model(path, slot):
    binary = ROOT / "cmake_build/bin/rl_sim_mujoco"
    if not binary.is_file():
        raise ValueError("Build rl_sim_mujoco (bash build.sh) before selecting a model")
    result = subprocess.run([str(binary), "--validate-model", str(path), slot],
                            capture_output=True, text=True, timeout=30)
    if result.returncode:
        raise ValueError(result.stderr.strip() or result.stdout.strip() or "Invalid policy interface")


def select_model(slot, model, root=ROOT):
    if slot not in SLOTS:
        raise ValueError(f"Slot must be one of {', '.join(SLOTS)}")
    folder = Path(root) / "policy/0315" / slot
    path = folder / model
    if Path(model).name != model or path.suffix != ".onnx":
        raise ValueError("Give the file name of an .onnx model in the Policy folder")
    if not path.is_file():
        raise FileNotFoundError(path)
    if not path.with_name(model + ".source.json").is_file():
        raise ValueError(f"{model} has no Source record; import it with doglab_mjlab's scripts/import_rlsar.py")
    config_path = folder / "config.yaml"
    config, count = MODEL_NAME.subn(lambda match: match.group(1) + model, config_path.read_text())
    if count != 1:
        raise ValueError(f"{config_path} must contain exactly one model_name")
    validate_model(path, slot)
    with tempfile.NamedTemporaryFile(mode="w", dir=folder, delete=False) as temporary:
        temporary.write(config)
    os.replace(temporary.name, config_path)
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("slot", choices=SLOTS)
    parser.add_argument("model", help="file name of a model in policy/0315/<slot>/")
    args = parser.parse_args()
    print(select_model(args.slot, args.model))


if __name__ == "__main__":
    main()
