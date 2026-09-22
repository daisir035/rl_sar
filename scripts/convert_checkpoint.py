#!/usr/bin/env python3
"""V2 accepts validated ONNX exports, never guessed checkpoint architectures."""

import sys


def convert(checkpoint_path, output_path=None):
    raise ValueError(
        "Checkpoint conversion is unsupported. Export remote_v2_basic_walk_v1 from "
        "doglab_mjlab and import its ONNX with scripts/import_basic_walk.py."
    )


if __name__ == "__main__":
    print("Use scripts/import_basic_walk.py with a validated V2 basic_walk ONNX.", file=sys.stderr)
    sys.exit(2)
