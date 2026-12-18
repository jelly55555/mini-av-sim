#!/usr/bin/env python3
"""检查自建 AWSIM 链路日志里的目标级感知证据。"""

from __future__ import annotations

import re
import sys
from pathlib import Path


def main() -> int:
    if len(sys.argv) != 2:
        print("usage: check_perception.py CHAIN_LOG", file=sys.stderr)
        return 2
    text = Path(sys.argv[1]).read_text(encoding="utf-8", errors="replace")
    track_lines = re.findall(r"perception tracks: ([^\n]+)", text)
    problems: list[str] = []
    if "target-level perception enabled" not in text:
        problems.append("缺少目标级感知初始化日志")
    for ped in ("signal_crosswalk_ped", "midblock_crosswalk_ped"):
        if not any(ped in line for line in track_lines):
            problems.append(f"没有感知到 {ped}")
    if "behavior -> YIELD_PEDESTRIAN" not in text:
        problems.append("没有产生行人让行行为")
    if problems:
        print("PERCEPTION_CHECK: FAIL (" + "; ".join(problems) + ")")
        return 1
    print(
        "PERCEPTION_CHECK: PASS "
        f"(track_updates={len(track_lines)}, peds=[signal_crosswalk_ped, "
        "midblock_crosswalk_ped], yield_pedestrian=true)"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
