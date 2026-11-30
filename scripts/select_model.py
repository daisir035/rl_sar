"""Import a V2 ONNX model into a policy directory and select it in config.yaml."""

import argparse
import filecmp
import os
import shutil
import subprocess
import tempfile
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]


def validate_model(source, policy):
    binary = ROOT / "cmake_build/bin/rl_sim_mujoco"
    if not binary.is_file():
        raise ValueError("Build rl_sim_mujoco before selecting or importing a policy")
    result = subprocess.run([str(binary), "--validate-model", str(source), policy],
                            capture_output=True, text=True, timeout=30)
    if result.returncode:
        raise ValueError(result.stderr.strip() or result.stdout.strip() or "Invalid policy interface")


def import_model(source, root=ROOT, policy="basic_walk"):
    if policy not in ("basic_walk", "dreamwaq"):
        raise ValueError("Policy must be basic_walk or dreamwaq")
    source = Path(source).resolve()
    if source.suffix != ".onnx":
        raise ValueError("Only .onnx models are supported")
    if not source.is_file():
        raise FileNotFoundError(source)
    destination = Path(root) / "policy/0315" / policy
    if not destination.is_dir():
        raise ValueError(f"Unknown policy directory: {destination}")
    config_path = destination / "config.yaml"
    config = yaml.safe_load(config_path.read_text())
    config[f"0315/{policy}"]["model_name"] = source.name
    config_text = yaml.safe_dump(config, sort_keys=False)
    target = destination / source.name
    if source != target.resolve():
        if target.exists() and not filecmp.cmp(source, target, shallow=False):
            raise FileExistsError(f"Model already exists with different contents; rename the import: {target}")
        with tempfile.TemporaryDirectory(dir=destination) as staging_directory:
            candidate = Path(staging_directory) / source.name
            shutil.copyfile(source, candidate)
            validate_model(candidate, policy)
            os.replace(candidate, target)
    else:
        validate_model(source, policy)
    with tempfile.NamedTemporaryFile(mode="w", dir=destination, delete=False) as temporary:
        temporary.write(config_text)
        temporary_path = Path(temporary.name)
    try:
        os.replace(temporary_path, config_path)
    finally:
        temporary_path.unlink(missing_ok=True)
    return target


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path, help="ONNX model to install and select")
    parser.add_argument("--policy", default="basic_walk", choices=("basic_walk", "dreamwaq"))
    args = parser.parse_args()
    print(import_model(args.model, policy=args.policy))


if __name__ == "__main__":
    main()
