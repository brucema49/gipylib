"""路网匹配与滤波诊断。

关联地图版本、候选分数、拒绝原因、分行新息和耗时，分别统计匹配、各行接受和实际滤波注入次数。
"""
from __future__ import annotations

from .road_config import RoadConfig
from .road_types import RoadConstraintResult, RoadMeasurement, RoadRow


class RoadDiagnostics:
    def __init__(self, config: RoadConfig):
        self.config = config

    def record(
        self,
        measurement: RoadMeasurement,
        result: RoadConstraintResult | None,
        accepted_rows: tuple[RoadRow, ...],
        elapsed_s: float,
    ) -> None:
        raise NotImplementedError("待实现道路观测诊断记录")

    def close(self) -> None:
        raise NotImplementedError("待实现诊断文件关闭")
