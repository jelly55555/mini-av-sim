#!/usr/bin/env python3
"""运行城市路网富场景的离线闭环并写出数据。"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SCENARIO = (
    PROJECT_ROOT / "src" / "sim_core" / "config" / "scenario_urban_network.yaml"
)
DEFAULT_VEHICLE = (
    PROJECT_ROOT / "src" / "sim_core" / "config" / "vehicle_info.param.yaml"
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="mini_av_sim urban network runner")
    parser.add_argument("--scenario", type=Path, default=DEFAULT_SCENARIO)
    parser.add_argument("--vehicle", type=Path, default=DEFAULT_VEHICLE)
    parser.add_argument(
        "--output", type=Path, default=PROJECT_ROOT / "results" / "urban_network"
    )
    parser.add_argument("--quiet", action="store_true")
    return parser.parse_args()


def write_timeline_csv(path: Path, timeline: list[dict]) -> None:
    if not timeline:
        return
    fieldnames = list(timeline[0].keys())
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(timeline)


def summary_text(result) -> str:
    m = result.metrics
    lines = [
        "mini_av_sim / urban network closed-loop run",
        f"phase                  : {result.phase}",
        f"success                : {m['success']}",
        f"simulation time        : {result.sim_time:.2f} s",
        f"route                  : {m['route_lane_ids']}",
        f"blocked lanes          : {m['blocked_lanes']}",
        f"route length           : {m['route_length_m']:.2f} m",
        f"A* expansions          : {m['astar_expansions']}",
        f"goal position error    : {m['goal_position_error_m']:.3f} m",
        f"collision              : {m['collision']}",
        f"red-light violation    : {m['red_light_violation']}",
        f"crosswalk violation    : {m['crosswalk_violation']}",
        f"signal stopped time    : {m['signal_stopped_time_s']:.2f} s",
        f"unsignalized stop time : {m['unsignalized_stopped_time_s']:.2f} s",
        f"pedestrian stop time   : {m['pedestrian_stopped_time_s']:.2f} s",
        f"min vehicle clearance  : {m['min_clearance_vehicle_m']:.3f} m",
        f"min pedestrian clear.  : {m['min_clearance_pedestrian_m']:.3f} m",
        f"uses bypass route      : {m['route_uses_bypass']}",
        f"behavior durations     : {m['behavior_durations_s']}",
        "",
        "events:",
    ]
    for event in result.events:
        lines.append(f"  t={event['t']:6.2f}s  {event['type']:<32} {event['message']}")
    return "\n".join(lines) + "\n"


def main() -> int:
    args = parse_args()
    from sim_core.types import VehicleParams
    from sim_core.urban.scenario import build_urban_scene, load_urban_scenario
    from sim_core.urban.simulator import UrbanClosedLoopSimulator

    scenario = load_urban_scenario(args.scenario)
    vehicle = VehicleParams.from_yaml(args.vehicle)
    scene = build_urban_scene(scenario, vehicle)
    result = UrbanClosedLoopSimulator(scene, vehicle).run()

    output = args.output
    output.mkdir(parents=True, exist_ok=True)
    (output / "metrics.json").write_text(
        json.dumps(result.metrics, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    (output / "events.json").write_text(
        json.dumps(result.events, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    (output / "replay.json").write_text(
        json.dumps(
            {"meta": result.meta, "frames": result.frames},
            ensure_ascii=False,
            separators=(",", ":"),
        ),
        encoding="utf-8",
    )
    write_timeline_csv(output / "timeline.csv", result.timeline)
    text = summary_text(result)
    (output / "summary.txt").write_text(text, encoding="utf-8")
    if not args.quiet:
        print(text)
        print(f"wrote: {output / 'metrics.json'}")
        print(f"wrote: {output / 'replay.json'}")
        print(f"wrote: {output / 'timeline.csv'}")
    return 0 if result.metrics["success"] else 1


if __name__ == "__main__":
    sys.exit(main())
