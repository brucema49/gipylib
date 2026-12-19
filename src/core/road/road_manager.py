"""道路观测调度与生命周期。

从传播后的历元上下文生成匹配输入，管理地图服务、匹配连续性和各行时间及行程门限。仅对滤波实际接受的行提交使用记录。
"""
from __future__ import annotations

from .road_config import RoadConfig
from .road_types import RoadEpochContext, RoadMeasurement, RoadRow


class RoadConstraintManager:
    def __init__(self, config: RoadConfig):
        self.config = config

    def open(self) -> None:
        raise NotImplementedError("待实现道路观测资源初始化")

    def sample(self, context: RoadEpochContext) -> RoadMeasurement | None:
        """未到期返回 None，到期但无有效行时返回带原因的空行包。"""
        raise NotImplementedError("待实现匹配采样和分行时距门控")

    def commit(
        self, measurement: RoadMeasurement, accepted_rows: tuple[RoadRow, ...]
    ) -> None:
        raise NotImplementedError("待实现道路量测接受记录")

    def reset(self, reason: str) -> None:
        raise NotImplementedError("待实现切图、断档和重新初始化处理")

    def close(self) -> None:
        raise NotImplementedError("待实现道路观测资源释放")
