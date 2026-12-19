"""同步道路观测适配器。

由 LC/TC 解算线程在传播成功后调用，委托道路管理器采样并封装为 SensorData 的 road 载荷。与当前历元同步消费，无独立读文件线程或 EOF。
"""
from __future__ import annotations

from src.core.data_types import SensorData
from src.core.road.road_manager import RoadConstraintManager
from src.core.road.road_types import RoadEpochContext, RoadMeasurement, RoadRow


class RoadObservationGenerator:
    def __init__(self, manager: RoadConstraintManager):
        self.manager = manager

    def open(self) -> None:
        self.manager.open()

    def generate(self, context: RoadEpochContext) -> SensorData | None:
        """接入 SensorData.road 后，在这里封装本历元的 RoadMeasurement。"""
        raise NotImplementedError("待接入 SensorData.road 和同步道路采样")

    def commit(
        self, measurement: RoadMeasurement, accepted_rows: tuple[RoadRow, ...]
    ) -> None:
        self.manager.commit(measurement, accepted_rows)

    def reset(self, reason: str) -> None:
        self.manager.reset(reason)

    def close(self) -> None:
        self.manager.close()
