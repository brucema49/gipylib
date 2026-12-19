"""地图服务与快照发布。

协调缓存、查询、导入和后台预取。在历元边界发布同一版本的路网、坐标基准、空间索引和路由器，避免 IMU 解算等待网络。
"""
from __future__ import annotations

from .road_config import RoadConfig
from .road_types import BoundingBox, RoadMapSnapshot


class RoadMapService:
    def __init__(self, config: RoadConfig):
        self.config = config

    def open(self) -> None:
        raise NotImplementedError("待实现地图服务初始化")

    def request_coverage(self, bbox: BoundingBox) -> None:
        raise NotImplementedError("待实现地图覆盖预取")

    def snapshot(self) -> RoadMapSnapshot | None:
        raise NotImplementedError("待实现只读快照发布")

    def close(self) -> None:
        raise NotImplementedError("待实现地图后台任务关闭")
