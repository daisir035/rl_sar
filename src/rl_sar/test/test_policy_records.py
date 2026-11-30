"""Each committed model in a Policy folder has a <model>.source.json whose hash matches it."""
import hashlib
import json
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]

assert sorted(p.name for p in (ROOT / "policy/0315").iterdir() if p.is_dir()) == ["basic_walk", "dreamwaq"]
tracked = subprocess.run(["git", "ls-files", "policy/0315/*.onnx"], cwd=ROOT, capture_output=True, text=True,
                         check=True).stdout.split()
for relative in tracked:
    model = ROOT / relative
    record = model.with_name(model.name + ".source.json")
    assert record.is_file(), f"{relative} has no source record"
    assert json.loads(record.read_text())["local_sha256"] == hashlib.sha256(model.read_bytes()).hexdigest(), \
        f"{relative} differs from its source record"
print(f"policy records passed ({len(tracked)} committed models)")
