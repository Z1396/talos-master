#!/usr/bin/env python3
"""检查 FCS 分层 include 方向；历史例外必须显式登记。"""

from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
FCS = ROOT / "src" / "fcs"

# 这些依赖涉及尚未迁移的 DTO/配置，登记后允许；新增条目需在评审中说明。
EXCEPTIONS = {
    ("L3_estimation", "L2_perception"): {
        "energy_meter/energy_meter_systems.cpp": "RuneObservation DTO",
        "ldm_naive/ldm_naive_systems.cpp": "LdmMeasurement DTO",
    },
    ("L5_weapon", "L4_planning"): {
        "enhanced/trajectory_optimizer.hpp": "TrackCommand/ReferenceTrajectory",
        "enhanced/weapon_systems.hpp": "ControlIntent/L4Config",
        "enhanced/weapon_systems.cpp": "TF helper/ControlIntent",
        "enhanced/trajectory_optimizer.cpp": "L4 trajectory contract",
    },
    ("L4_planning", "L2_perception"): {
        "aimer/aimer_systems.cpp": "readback ROI feedback",
    },
}

RULES = [
    ("L1_sensor", "L5_weapon", set()),
    ("L3_estimation", "L2_perception", EXCEPTIONS[("L3_estimation", "L2_perception")]),
    ("L4_planning", "L2_perception", EXCEPTIONS[("L4_planning", "L2_perception")]),
    ("L5_weapon", "L4_planning", EXCEPTIONS[("L5_weapon", "L4_planning")]),
]

include_re = re.compile(r'^\s*#include\s*[<"]([^>"]+)[>"]', re.MULTILINE)
errors = []
allowed = []

for source in FCS.rglob("*"):
    if source.suffix not in {".hpp", ".cpp", ".h", ".cu", ".cuh"}:
        continue
    text = source.read_text(errors="ignore")
    includes = include_re.findall(text)
    for src_layer, dst_layer, exceptions in RULES:
        if src_layer not in source.relative_to(FCS).parts:
            continue
        for include in includes:
            if not include.startswith(f"{dst_layer}/"):
                continue
            rel = source.relative_to(FCS / src_layer).as_posix()
            if rel in exceptions:
                allowed.append(f"{src_layer}->{dst_layer}: {rel} ({exceptions[rel]})")
            else:
                errors.append(f"{source.relative_to(ROOT)}: forbidden {src_layer} -> {dst_layer}: {include}")

for item in sorted(set(allowed)):
    print(f"ALLOWED {item}")
if errors:
    print("\nArchitecture violations:")
    print("\n".join(sorted(set(errors))))
    sys.exit(1)
print(f"Architecture check passed ({len(set(allowed))} registered legacy exceptions).")
