"""自研场景到 AWSIM Unity 侧的视觉状态桥。

自研规划节点按规划 tick 把“同一份 RViz 状态”原子写入 JSON；AWSIM 内的
AwsimChainBridge.dll 读取该文件后用实际 3D 交通灯和车辆/行人模型重放，
从而不依赖 DummyObject/RVIZNPCSpawner 的近似生命周期。
"""

from __future__ import annotations

import json
import os
import time
from pathlib import Path


class VisualBridgeWriter:
    def __init__(self, path: str | Path) -> None:
        self.path = Path(path).expanduser()
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.sequence = 0

    def write(
        self,
        sim_time: float,
        signals: tuple,
        signal_state: str | None,
        actor_states: list[dict],
    ) -> None:
        self.sequence += 1
        signal_payload = []
        for signal in signals:
            signal_payload.append(
                {
                    "id": int(signal.signal_id),
                    "lanelet_id": int(signal.lanelet_id),
                    "state": signal_state if signal_state is not None else "unknown",
                    "light_positions": [
                        {"x": float(x), "y": float(y)}
                        for x, y in signal.light_positions
                    ],
                }
            )
        payload = {
            "version": 1,
            "sequence": self.sequence,
            "wall_time": time.time(),
            "sim_time": float(sim_time),
            "signals": signal_payload,
            "actors": actor_states,
        }
        temp_path = self.path.with_name(self.path.name + ".tmp")
        with temp_path.open("w", encoding="utf-8") as handle:
            json.dump(
                payload,
                handle,
                ensure_ascii=True,
                separators=(",", ":"),
            )
            handle.flush()
        os.replace(temp_path, self.path)

    def remove(self) -> None:
        try:
            self.path.unlink()
        except FileNotFoundError:
            pass
