"""Validate and import a V2 ONNX bundle; checkpoints are not deployable."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

import yaml

PROFILE = "remote_v2_basic_walk_v1"
ROOT = Path(__file__).resolve().parents[1]
REFERENCE_HASHES = {
    "87bdbb1186caf5ae34772cbd4fb7331820cc45099582cd3a6d3dacfbe6ffd80c",
    "a947e35cb356df85e589e7570d7b146b51eefae31926e0982f107a51ea74d47b",
}


def validate_model(path, policy="basic_walk"):
    if policy not in ("basic_walk", "dreamwaq"):
        raise ValueError("Unsupported V2 policy")
    path = Path(path)
    if path.suffix != ".onnx":
        raise ValueError("Only a V2 ONNX bundle is supported; .pt is not accepted")
    binary = ROOT / "cmake_build/bin/rl_sim_mujoco"
    if not binary.is_file():
        raise ValueError("Build the V2 MuJoCo target before importing models")
    result = subprocess.run([str(binary), "--validate-model", str(path), policy],
                            capture_output=True, text=True, timeout=30)
    if result.returncode:
        raise ValueError(result.stderr.strip() or result.stdout.strip() or "Policy validation failed")
    return hashlib.sha256(path.read_bytes()).hexdigest()


def import_model(source, root=ROOT, policy="basic_walk"):
    source = Path(source).resolve()
    digest = validate_model(source, policy)
    destination = Path(root) / "policy/0315" / policy
    config_path = destination / "config.yaml"
    config = yaml.safe_load(config_path.read_text())
    target = destination / source.name
    if source != target.resolve():
        with tempfile.TemporaryDirectory(dir=destination) as staging_directory:
            staging = Path(staging_directory)
            candidate = staging / source.name
            shutil.copyfile(source, candidate)
            metadata_files = ([] if policy == "dreamwaq" else
                              ["source.json"] if digest in REFERENCE_HASHES else ["deployment.json", "validation.json"])
            for name in metadata_files:
                shutil.copyfile(source.parent / name, staging / name)
            if validate_model(candidate, policy) != digest:
                raise ValueError("Policy bundle changed during import")
            if policy == "basic_walk" and digest not in REFERENCE_HASHES:
                provenance = {
                    "deployment_profile": PROFILE, "source": str(source), "local_sha256": digest,
                    "canonical_profile_sha256": json.loads((staging / "deployment.json").read_text())["canonical_profile_sha256"],
                    "hardware_validation": "unverified; import validates local inference and export manifests only",
                }
                (staging / "source.json").write_text(json.dumps(provenance, indent=2) + "\n")
                metadata_files.append("source.json")
            # Stage and validate the complete bundle before replacing any live file.
            for name in metadata_files:
                os.replace(staging / name, destination / name)
            os.replace(candidate, target)
    config[f"0315/{policy}"]["model_name"] = target.name
    with tempfile.NamedTemporaryFile(mode="w", dir=destination, delete=False) as temporary:
        yaml.safe_dump(config, temporary, sort_keys=False)
        temporary_path = Path(temporary.name)
    try:
        os.replace(temporary_path, config_path)
    finally:
        temporary_path.unlink(missing_ok=True)
    return target


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path, help="ONNX with adjacent deployment.json and validation.json")
    parser.add_argument("--policy", choices=("basic_walk", "dreamwaq"), default="basic_walk")
    parser.add_argument("--check-only", "--validate-only", dest="validate_only", action="store_true",
                        help="Run the same full bundle checks without installing anything")
    args = parser.parse_args()
    print(validate_model(args.model, args.policy) if args.validate_only else import_model(args.model, policy=args.policy))


if __name__ == "__main__":
    main()
