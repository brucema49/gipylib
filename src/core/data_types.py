"""GInsStream 核心数据类型定义。"""
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Optional, List

import numpy as np
from src.core.time_utils import unix_to_gpst

if TYPE_CHECKING:
    from src.core.road.road_types import RoadMeasurement


@dataclass(frozen=True)
class RateImuData:
    """速率式 IMU payload。"""
    gyro: np.ndarray          # [3] rad/s 机体坐标系
    accel: np.ndarray         # [3] m/s² 机体坐标系


@dataclass(frozen=True)
class IncrementImuData:
    """增量式 IMU payload，保留来源文件的精确采样区间。"""
    dtheta: np.ndarray        # [3] rad，采样区间角增量
    dvel: np.ndarray          # [3] m/s，采样区间速度增量
    dt: float                 # s，来源文件相邻样本的时间差
    sow: float                # s，当前样本的 GPS 周内秒

    def __post_init__(self) -> None:
        dtheta = np.asarray(self.dtheta, dtype=np.float64)
        dvel = np.asarray(self.dvel, dtype=np.float64)
        if dtheta.shape != (3,) or dvel.shape != (3,):
            raise ValueError("IMU increments must contain three axes")
        if not np.all(np.isfinite(dtheta)) or not np.all(np.isfinite(dvel)):
            raise ValueError("IMU increments must be finite")
        if not np.isfinite(self.dt) or self.dt <= 0.0:
            raise ValueError("IMU increment dt must be finite and positive")
        if not np.isfinite(self.sow):
            raise ValueError("IMU increment SOW must be finite")
        object.__setattr__(self, "dtheta", dtheta)
        object.__setattr__(self, "dvel", dvel)
        object.__setattr__(self, "dt", float(self.dt))
        object.__setattr__(self, "sow", float(self.sow))


@dataclass(frozen=True, init=False)
class ImuMeasurement:
    """IMU 样本公共时间外壳，payload 明确区分速率和增量。"""
    timestamp: float          # Unix 时间戳（秒，与 rtklib-py gtime_t 一致）
    week: int                 # GPS 周号（由 timestamp 派生，便利字段）
    payload: RateImuData | IncrementImuData

    def __init__(self, timestamp: float, week: int,
                 accel: np.ndarray | None = None,
                 gyro: np.ndarray | None = None,
                 payload: RateImuData | IncrementImuData | None = None):
        # Keep the historical positional (timestamp, week, accel, gyro)
        # constructor for rate samples while making the representation explicit
        # for all new parser and mechanization code.
        if payload is None:
            if accel is None or gyro is None:
                raise TypeError("rate IMU samples require accel and gyro")
            payload = RateImuData(
                gyro=np.asarray(gyro, dtype=np.float64),
                accel=np.asarray(accel, dtype=np.float64),
            )
        if not isinstance(payload, (RateImuData, IncrementImuData)):
            raise TypeError("payload must be RateImuData or IncrementImuData")
        object.__setattr__(self, "timestamp", float(timestamp))
        object.__setattr__(self, "week", int(week))
        object.__setattr__(self, "payload", payload)

    def is_rate(self) -> bool:
        return isinstance(self.payload, RateImuData)

    def is_increment(self) -> bool:
        return isinstance(self.payload, IncrementImuData)

    def rate_view(self, fallback_dt: float | None = None) -> RateImuData:
        """Return rate values for constraints/diagnostics without changing payload."""
        if isinstance(self.payload, RateImuData):
            return self.payload
        return RateImuData(
            gyro=self.payload.dtheta / self.payload.dt,
            accel=self.payload.dvel / self.payload.dt,
        )

    def increment_view(self, propagation_dt: float | None = None) -> IncrementImuData:
        """Return raw increments, deriving them from a rate only with explicit dt."""
        if isinstance(self.payload, IncrementImuData):
            return self.payload
        if propagation_dt is None:
            raise ValueError("rate IMU increment_view requires propagation_dt")
        if not np.isfinite(propagation_dt) or propagation_dt <= 0.0:
            raise ValueError("propagation_dt must be finite and positive")
        _, sow = unix_to_gpst(self.timestamp)
        return IncrementImuData(
            dtheta=self.payload.gyro * propagation_dt,
            dvel=self.payload.accel * propagation_dt,
            dt=float(propagation_dt),
            sow=sow,
        )

    @property
    def gyro(self) -> np.ndarray:
        """Compatibility access for rate samples; increments must use rate_view()."""
        if not isinstance(self.payload, RateImuData):
            raise TypeError("increment IMU has no gyro rate; use rate_view()")
        return self.payload.gyro

    @property
    def accel(self) -> np.ndarray:
        """Compatibility access for rate samples; increments must use rate_view()."""
        if not isinstance(self.payload, RateImuData):
            raise TypeError("increment IMU has no accel rate; use rate_view()")
        return self.payload.accel


@dataclass
class GnssSolution:
    """外部 GNSS 结果。"""
    timestamp: float          # Unix 时间戳（秒，与 rtklib-py gtime_t 一致）
    week: int                 # GPS 周号（由 timestamp 派生，便利字段）
    position: np.ndarray      # [3] ECEF (m)
    quality: int              # 1=SPP, 2=RTD, 5=LC
    num_sv: int
    sd: np.ndarray            # [3] 位置标准差 (sdx, sdy, sdz)
    cov: Optional[np.ndarray] = None  # [3,3] ECEF 协方差矩阵（可选，含非对角项）
    velocity: Optional[np.ndarray] = None  # [3] ECEF 速度 (m/s)（多普勒测速，可选）
    vel_sd: Optional[np.ndarray] = None    # [3] 速度标准差 (m/s)
    source_sow: Optional[float] = None     # 原始 GPS 周内秒（可选，避免 Unix 浮点回算）


@dataclass
class InsState:
    """INS 初始化状态（E 系 ECEF）。"""
    timestamp: float              # Unix 时间戳 (s)
    pos_e: np.ndarray             # [3] ECEF 位置 (m)
    vel_e: np.ndarray             # [3] ECEF 速度 (m/s)
    C_b_e: np.ndarray             # [3,3] 旋转矩阵 b→e
    q_b_e: np.ndarray             # [4] 四元数 b→e [w,x,y,z]
    att_rpy: np.ndarray           # [3] 欧拉角 [roll,pitch,yaw] (rad)
    gyro_bias: np.ndarray         # [3] 陀螺零偏 (rad/s)
    accel_bias: np.ndarray        # [3] 加计零偏 (m/s²)
    imu_angle: np.ndarray         # [2] IMU 安装角 [pitch,yaw] (rad)
    imu_leverarm: np.ndarray      # [3] IMU 杆臂 b→v (m)
    leverarm: np.ndarray          # [3] GNSS 天线杆臂 (b 系, m)
    time_sync: float = 0.0        # IMU-GNSS 时间对齐误差 (s)
    # 可选 IMU 比例因子 (无量纲；1.0e-6 = 1 ppm)。默认零以保持
    # 既有 15 状态路径及所有非 KF-GINS 配置的行为不变。
    gyro_scale: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    accel_scale: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    # 可选 IMU(b) → 车辆 FRD(v) 安装旋转 R_b_v。单位阵只是先验，
    # 不代表车辆安装已完成标定；仅 vehicle_extrinsics.enabled 时使用。
    vehicle_rotation_b_v: np.ndarray = field(default_factory=lambda: np.eye(3, dtype=np.float64))
    vehicle_rotation_reference_b_v: np.ndarray = field(
        default_factory=lambda: np.eye(3, dtype=np.float64))
    # pitch_yaw 兼容路径的局部残差角 [pitch, yaw] (rad)；SO(3) 路径不使用。
    vehicle_mounting_residual_rad: np.ndarray = field(
        default_factory=lambda: np.zeros(2, dtype=np.float64))
    # IMU 原点到车辆约束参考点的固定杆臂 (b 系, m)。
    vehicle_leverarm_b: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    # 固定安装 roll 的 Schmidt consider 不确定性 (仅 pitch_yaw + 对准流程使用)。
    vehicle_mounting_uncertainty: object = None


@dataclass(frozen=True)
class OdometerMeasurement:
    """里程计速度观测（v 系, FRD：前-右-下）。

    里程计只测车体前向速度（轮速/虚拟里程计），故 ``velocity[0]`` 是唯一
    参与量测更新的分量；``velocity[1:]`` 由支持三列的输入格式填写，仅作
    记录，不进入约束（侧向/垂向仍由 NHC 负责）。

    Attributes:
        timestamp: Unix 时间戳（秒，与 ImuMeasurement 同一时间系）
        week: GPS 周号（便利字段）
        velocity: [3] 车体 v 系速度 (m/s)
        sow: 原始 GPS 周内秒（可选，避免 Unix 浮点回算）
    """

    timestamp: float
    week: int
    velocity: np.ndarray
    sow: Optional[float] = None

    def __post_init__(self) -> None:
        velocity = np.asarray(self.velocity, dtype=np.float64)
        if velocity.shape != (3,):
            raise ValueError("odometer velocity must contain three axes")
        if not np.all(np.isfinite(velocity)):
            raise ValueError("odometer velocity must be finite")
        if not np.isfinite(self.timestamp):
            raise ValueError("odometer timestamp must be finite")
        object.__setattr__(self, "timestamp", float(self.timestamp))
        object.__setattr__(self, "week", int(self.week))
        object.__setattr__(self, "velocity", velocity)
        if self.sow is not None:
            if not np.isfinite(self.sow):
                raise ValueError("odometer SOW must be finite")
            object.__setattr__(self, "sow", float(self.sow))

    @property
    def forward_speed(self) -> float:
        """车体前向速度 (m/s)。"""
        return float(self.velocity[0])


@dataclass
class AlignedBlock:
    """对齐后的块数据：1 个 GNSS + N 个 IMU。"""
    gnss: GnssSolution
    imu_list: List[ImuMeasurement]


@dataclass
class SensorData:
    """传感器数据统一容器（一次只承载一种类型）。"""
    tag: str                                  # imu / gnss_solution / gnss_raw / odometer / road
    imu: Optional[ImuMeasurement] = None
    gnss_solution: Optional[GnssSolution] = None
    gnss_raw: Optional[tuple] = None          # (obsr, obsb, nav) 原始观测 (TC 模式)
    odometer: Optional[OdometerMeasurement] = None
    road: Optional["RoadMeasurement"] = None  # 同历元道路观测，允许仅含匹配诊断

    def __post_init__(self) -> None:
        if self.tag == "road" or self.road is not None:
            from src.core.road.road_types import RoadMeasurement

            other = (self.imu, self.gnss_solution, self.gnss_raw, self.odometer)
            if (self.tag != "road" or not isinstance(self.road, RoadMeasurement)
                    or any(value is not None for value in other)):
                raise ValueError("road requires exactly one RoadMeasurement payload")


@dataclass(frozen=True)
class GnssEpochEvent:
    """GNSS scheduler event; a masked event carries its time but no observation."""
    timestamp: float
    masked: bool
    payload: Optional[SensorData]

    def __post_init__(self) -> None:
        timestamp = float(self.timestamp)
        if not np.isfinite(timestamp):
            raise ValueError("GNSS epoch event timestamp must be finite")
        if not isinstance(self.masked, bool):
            raise TypeError("GNSS epoch event masked must be a boolean")
        if self.masked and self.payload is not None:
            raise ValueError("a masked GNSS epoch event cannot carry a payload")
        if self.payload is not None and not isinstance(self.payload, SensorData):
            raise TypeError("GNSS epoch event payload must be SensorData or None")
        object.__setattr__(self, "timestamp", timestamp)
