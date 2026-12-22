"""同步道路观测适配器。

由 LC/TC 解算线程在传播成功后调用，委托道路管理器采样并封装为 SensorData 的 road 载荷。与当前历元同步消费，无独立读文件线程或 EOF。
"""
from __future__ import annotations

import math

import numpy as np

from src.core.data_types import ImuMeasurement, SensorData
from src.core.road.road_manager import RoadConstraintManager
from src.core.road.road_geometry import uses_vehicle_extrinsics, vehicle_geometry
from src.core.road.road_types import RoadEpochContext, RoadMeasurement, RoadRow


def _snapshot(values: np.ndarray) -> np.ndarray:
    result = np.array(values, dtype=np.float64, copy=True)
    result.setflags(write=False)
    return result


class RoadObservationGenerator:
    def __init__(self, manager: RoadConstraintManager):
        self.manager = manager
        self._generation = 0

    def open(self) -> None:
        self.manager.open()

    def generate(self, context: RoadEpochContext) -> SensorData | None:
        """未采样返回 None。已采样的空行包仍携带匹配状态及原因。"""
        measurement = self.manager.sample(context)
        if measurement is None:
            return None
        if (measurement.generation != context.generation
                or measurement.timestamp != context.timestamp):
            raise ValueError("road measurement does not belong to this epoch")
        return SensorData(tag="road", road=measurement)

    def generate_from_imu(
        self, estimator, imu: ImuMeasurement, *, is_static: bool,
        meas_count: int, last_gnss_update_time: float | None = None,
    ) -> SensorData | None:
        """LC/TC 在真实传播完成后、运动量测更新前调用一次。"""
        state = estimator.state
        if (not estimator.ins_update.last_update_accepted
                or not math.isclose(state.timestamp, imu.timestamp, rel_tol=0, abs_tol=1e-6)):
            return None

        # 仅截取所需的 6 或 9 维子块，保留位置、姿态和杆臂间的互协方差。
        si = estimator.si
        offsets = [si.pos, si.att]
        use_extrinsics = uses_vehicle_extrinsics(si)
        if use_extrinsics and si.has_vehicle_translation():
            offsets.append(si.vehicle_translation)
        elif not use_extrinsics and si.has_imu_leverarm():
            offsets.append(si.imu_leverarm)
        indices = [i for start in offsets for i in range(start, start + 3)]
        covariance = estimator.P[np.ix_(indices, indices)]
        covariance.setflags(write=False)
        rotation, leverarm = vehicle_geometry(state, si)
        return self.generate(RoadEpochContext(
            generation=self._generation,
            timestamp=float(state.timestamp),
            pos_e=_snapshot(state.pos_e),
            vel_e=_snapshot(state.vel_e),
            C_b_e=_snapshot(state.C_b_e),
            imu_angle=_snapshot(state.imu_angle),
            imu_leverarm=_snapshot(leverarm),
            covariance=covariance,
            gyro_rad_s=_snapshot((imu.rate_view().gyro - state.gyro_bias) / (1 + state.gyro_scale)),
            is_static=is_static,
            meas_count=meas_count,
            last_gnss_update_time=last_gnss_update_time,
            vehicle_rotation_b_v=_snapshot(rotation) if use_extrinsics else None,
        ))

    def commit(
        self, measurement: RoadMeasurement, accepted_rows: tuple[RoadRow, ...]
    ) -> None:
        self.manager.commit(measurement, accepted_rows)

    def reset(self, reason: str) -> None:
        self.manager.reset(reason)
        self._generation += 1

    def close(self) -> None:
        self.manager.close()
