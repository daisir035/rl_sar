"""Select which model of a Policy folder runs by setting model_name in its config.yaml.

    python scripts/select_model.py basic_walk mjlab_871d4be9_himloco_posture_model_5999.onnx

rl_sim_mujoco checks the model's interface when it loads it. Models come in through doglab_mjlab's
scripts/import_rlsar.py, which also selects them.
"""

import argparse
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SLOTS = ("basic_walk", "dreamwaq")


def select_model(slot, model, root=ROOT):
    path = Path(root) / "policy/0315" / slot / model
    if slot not in SLOTS or not path.is_file():
        raise FileNotFoundError(path)
    config = path.parent / "config.yaml"
    config.write_text(re.sub(r"(model_name:\s*).*", rf"\g<1>{model}", config.read_text(), count=1))
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("slot", choices=SLOTS)
    parser.add_argument("model", help="file name of a model in policy/0315/<slot>/")
    args = parser.parse_args()
    print(select_model(args.slot, args.model))


if __name__ == "__main__":
    main()
