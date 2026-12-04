#!/usr/bin/env python3
"""Validate model paths referenced by the active vision configuration.

This is a static deployment-asset check. It does not load models or verify
their numeric compatibility with a detector backend.
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

PATH_KEYS = {
    "model_path",
    "engine_path",
    "classifier_model_path",
    "label_path",
}

PURPOSE = {
    "classifier_model_path": "shared armor-digit classifier (ONNX Runtime)",
    "engine_path": "TensorRT engine; sm87 file only matches Orin/Ampere sm87",
    "model_path": "backend-specific detector: ONNX / TensorRT source / Axera NPU",
    "label_path": "optional class-label metadata",
}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("config", type=Path, nargs="?", default=Path("config/vision_base.toml"))
    parser.add_argument("--root", type=Path, default=Path("."))
    args = parser.parse_args()

    root = args.root.resolve()
    config = args.config if args.config.is_absolute() else root / args.config
    if not config.is_file():
        print(f"FAIL: configuration not found: {config}")
        return 1

    text = config.read_text(encoding="utf-8")
    references: list[tuple[int, str, str]] = []
    for line_number, line in enumerate(text.splitlines(), 1):
        stripped = line.split("#", 1)[0].strip()
        match = re.match(r"([A-Za-z_][A-Za-z0-9_]*)\s*=\s*[\"']([^\"']+)[\"']", stripped)
        if match and match.group(1) in PATH_KEYS:
            references.append((line_number, match.group(1), match.group(2)))

    failures = 0
    print(f"Model asset references in {config}:")
    for line_number, key, raw_path in references:
        path = Path(raw_path)
        resolved = path if path.is_absolute() else root / path
        state = "OK" if resolved.is_file() else "MISSING"
        print(f"  {state:7} L{line_number:<4} {key}={raw_path}")
        print(f"          {PURPOSE.get(key, 'model asset')}")
        if state == "MISSING":
            failures += 1

    if not references:
        print("FAIL: no model path references found; parser keys may be stale")
        return 1
    if failures:
        print(f"FAIL: {failures} referenced model asset(s) missing")
        return 1

    print(f"PASS: {len(references)} referenced assets exist")
    print("NOTE: existence only; backend/model shape and numeric behavior require runtime validation")
    return 0


if __name__ == "__main__":
    sys.exit(main())
