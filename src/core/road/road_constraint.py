"""道路伪量测线性化。

按 ECEF 误差状态和 FRD 安装参数构造横向、航向 Z/H/R，检查边界死区与 NIS。使用当前 si.dim 分配列，Joseph 更新及反馈由调用方执行。
"""

from __future__ import annotations

from typing import TYPE_CHECKING

from .road_config import RoadConfig
from .road_types import RoadConstraintResult, RoadMeasurement

if TYPE_CHECKING:
    from src.core.ins.lc_estimator import LcEstimator


class RoadConstraint:
    def __init__(self, config: RoadConfig):
        self.config = config

    def build(
        self, estimator: LcEstimator, measurement: RoadMeasurement
    ) -> RoadConstraintResult:
        """按预测减观测构造 Z，门控使用 Z - H @ x。"""
        raise NotImplementedError("待实现道路伪量测与新息门控")
