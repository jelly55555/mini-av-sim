#!/usr/bin/env python3
"""核对自研日志和 AWSIM Unity 桥日志是否严格同步。

检查项：
  - 路线信号在 chain.log 中的状态变化序列，与 AwsimChainBridge 对每个
    路线 signal ID 实际应用到 3D 灯头的状态序列完全一致；
  - chain.log 触发的 actor 集合，与 Unity 侧实际 spawn 的 actor 集合一致；
  - Unity 侧 removed actor 与 spawned actor 一致（本场景 actor 在到达终点前
    都应结束）；
  - Unity 侧确实加载了桥、收到第一帧状态，并且每个路线信号都映射到了
    3D 灯头。
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

import yaml

ACTOR_TRIGGERED = re.compile(r"actor (\S+) triggered")
ACTOR_SKIPPED = re.compile(r"actor (\S+) skipped")
ACTOR_FINISHED = re.compile(r"actor (\S+) finished its crossing event")
CHAIN_SIGNAL = re.compile(r"traffic signal state -> (red|yellow|green)")
ROUTE_SIGNALS = re.compile(r"traffic signals on route: (.*)")
SIGNAL_ID = re.compile(r"id=(\d+)@")
BRIDGE_SIGNAL = re.compile(
    r"\[AwsimChainBridge\] signal (\d+) -> (red|yellow|green) on (\d+) 3D heads"
)
BRIDGE_SPAWNED = re.compile(r"\[AwsimChainBridge\] spawned actor (\S+)")
BRIDGE_REMOVED = re.compile(r"\[AwsimChainBridge\] removed actor (\S+)")


def read_lines(path: Path) -> list[str]:
    return path.read_text(encoding="utf-8", errors="replace").splitlines()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("chain_log", type=Path)
    parser.add_argument("unity_log", type=Path)
    parser.add_argument("config", type=Path)
    args = parser.parse_args()

    config = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    bridge_enabled = bool(
        (config.get("visual_bridge") or {}).get("enabled", True)
    )
    if not bridge_enabled:
        print("VISUAL_BRIDGE_CHECK: SKIP (visual_bridge.enabled=false)")
        return 0

    chain_lines = read_lines(args.chain_log)
    unity_lines = read_lines(args.unity_log)

    route_signal_ids: list[int] = []
    for line in chain_lines:
        match = ROUTE_SIGNALS.search(line)
        if match:
            route_signal_ids = [int(value) for value in SIGNAL_ID.findall(match.group(1))]
            break
    if not route_signal_ids:
        print("VISUAL_BRIDGE_CHECK: FAIL (chain.log 没有路线信号)")
        return 1

    chain_signal_sequence = [
        match.group(1) for match in map(CHAIN_SIGNAL.search, chain_lines) if match
    ]
    if not chain_signal_sequence:
        print("VISUAL_BRIDGE_CHECK: FAIL (chain.log 没有信号状态变化)")
        return 1

    staged = unity_lines
    bridge_ready = any(
        "[AwsimChainBridge] bootstrap loaded" in line for line in staged
    )
    first_state = any(
        "[AwsimChainBridge] first state received" in line for line in staged
    )
    bridge_signals: dict[int, list[str]] = {signal_id: [] for signal_id in route_signal_ids}
    head_counts: dict[int, set[int]] = {signal_id: set() for signal_id in route_signal_ids}
    for line in staged:
        match = BRIDGE_SIGNAL.search(line)
        if not match:
            continue
        signal_id = int(match.group(1))
        if signal_id in bridge_signals:
            bridge_signals[signal_id].append(match.group(2))
            head_counts[signal_id].add(int(match.group(3)))

    errors: list[str] = []
    if not bridge_ready:
        errors.append("Unity 日志没有 AwsimChainBridge bootstrap loaded")
    if not first_state:
        errors.append("Unity 桥没有收到第一帧视觉状态")
    for signal_id in route_signal_ids:
        if bridge_signals[signal_id] != chain_signal_sequence:
            errors.append(
                f"signal {signal_id} 状态序列不一致: "
                f"chain={chain_signal_sequence}, unity={bridge_signals[signal_id]}"
            )
        if not head_counts[signal_id]:
            errors.append(f"signal {signal_id} 没有映射到 3D 灯头")
        elif any(count <= 0 for count in head_counts[signal_id]):
            errors.append(f"signal {signal_id} 映射到非法数量的灯头: {head_counts[signal_id]}")

    chain_triggered = {
        match.group(1)
        for match in map(ACTOR_TRIGGERED.search, chain_lines)
        if match
    }
    chain_skipped = {
        match.group(1) for match in map(ACTOR_SKIPPED.search, chain_lines) if match
    }
    chain_finished = {
        match.group(1)
        for match in map(ACTOR_FINISHED.search, chain_lines)
        if match
    }
    bridge_spawned = {
        match.group(1)
        for match in map(BRIDGE_SPAWNED.search, staged)
        if match
    }
    bridge_removed = {
        match.group(1)
        for match in map(BRIDGE_REMOVED.search, staged)
        if match
    }
    expected_spawned = chain_triggered - chain_skipped
    if bridge_spawned != expected_spawned:
        errors.append(
            "actor spawn 集合不一致: "
            f"chain_triggered={sorted(expected_spawned)}, "
            f"bridge_spawned={sorted(bridge_spawned)}"
        )
    if bridge_removed != bridge_spawned:
        errors.append(
            "actor removal 集合不一致: "
            f"spawned={sorted(bridge_spawned)}, removed={sorted(bridge_removed)}"
        )
    if chain_finished != bridge_spawned:
        errors.append(
            "actor 结束事件与 spawn 集合不一致: "
            f"chain_finished={sorted(chain_finished)}, "
            f"bridge_spawned={sorted(bridge_spawned)}"
        )

    if errors:
        print("VISUAL_BRIDGE_CHECK: FAIL")
        for error in errors:
            print("  - " + error)
        return 1

    print(
        "VISUAL_BRIDGE_CHECK: PASS "
        f"(signals={route_signal_ids}, transitions={len(chain_signal_sequence)}, "
        f"heads={ {sid: sorted(head_counts[sid]) for sid in route_signal_ids} }, "
        f"actors={sorted(bridge_spawned)})"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
