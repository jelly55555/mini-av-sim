"""规划节点 → 独立 actor 可视化节点的轻量触发时间表。

规划、约束和触发仍在 10Hz 的 awsim_planning 中完成；高频的可视化不再
占用同一个 Python 进程/GIL。这里只传递 actor id 和实际 spawn_time，
独立可视化进程据此从同一 ActorManager 路径上取高频率位姿。
"""

from __future__ import annotations

import json
import os
from pathlib import Path


class ActorScheduleWriter:
    """原子写入已触发 actor 的累计时间表。"""

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path).expanduser()
        self.path.parent.mkdir(parents=True, exist_ok=True)

    def write(self, entries: list[tuple[str, float]]) -> None:
        payload = {
            "version": 1,
            "actors": [
                {"id": str(actor_id), "spawn_time": float(spawn_time)}
                for actor_id, spawn_time in entries
            ],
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


def read_actor_schedule(path: str | Path) -> list[tuple[str, float]]:
    """读取触发时间表；文件尚未创建或暂不可读时返回空列表。"""
    try:
        payload = json.loads(Path(path).expanduser().read_text(encoding="utf-8"))
    except (FileNotFoundError, json.JSONDecodeError, OSError):
        return []
    entries: list[tuple[str, float]] = []
    for item in payload.get("actors", []):
        try:
            actor_id = str(item["id"])
            spawn_time = float(item["spawn_time"])
        except (KeyError, TypeError, ValueError):
            continue
        entries.append((actor_id, spawn_time))
    return entries
