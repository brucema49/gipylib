"""路网快照缓存。

按覆盖范围和快照版本查找地图，校验来源、过滤规则和完整性，负责 SQLite 图数据的原子保存与离线加载。
"""
from __future__ import annotations

from pathlib import Path

from .road_types import BoundingBox, MapArtifact, RoadGraph


class RoadCache:
    def __init__(self, cache_dir: Path):
        self.cache_dir = cache_dir

    def find(self, bbox: BoundingBox) -> MapArtifact | None:
        raise NotImplementedError("待实现地图覆盖查询")

    def save_graph(self, graph: RoadGraph) -> None:
        raise NotImplementedError("待实现路网缓存写入")

    def load_graph(self, snapshot_id: str) -> RoadGraph:
        raise NotImplementedError("待实现路网快照读取")
