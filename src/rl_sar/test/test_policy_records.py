"""Every model in a Policy folder is tracked by git and has a <model>.source.json whose hash matches it."""
import hashlib
import json
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
FOLDERS = ["basic_walk", "dreamwaq"]

assert sorted(p.name for p in (ROOT / "policy/0315").iterdir() if p.is_dir()) == FOLDERS, "one Policy folder per Slot"
tracked = set(subprocess.run(["git", "ls-files", "policy"], cwd=ROOT, capture_output=True, text=True,
                             check=True).stdout.split())
for folder in FOLDERS:
    for model in sorted((ROOT / "policy/0315" / folder).glob("*.onnx")):
        relative = model.relative_to(ROOT).as_posix()
        record = model.with_name(model.name + ".source.json")
        assert record.is_file(), f"{relative} has no source record"
        assert {relative, record.relative_to(ROOT).as_posix()} <= tracked, f"{relative} or its record is untracked"
        assert json.loads(record.read_text())["local_sha256"] == hashlib.sha256(model.read_bytes()).hexdigest(), \
            f"{relative} differs from its source record"
print("policy records passed")
