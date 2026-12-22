"""状态参数块索引管理。

固定 15 维基础状态 + 可选参数块, 根据配置动态构建索引。
状态顺序:
  固定: pos(3), vel(3), att(3), gyro_bias(3), accel_bias(3)
  可选: gyro_scale(3), accel_scale(3), lever_arm(3), imu_angle(2), imu_leverarm(3), time_sync(1)
"""
from dataclasses import dataclass


@dataclass
class StateIndex:
    """状态参数块索引管理。

    未启用的可选块索引为 -1。
    """

    # 固定 15 维 (始终存在)
    pos: int = 0
    vel: int = 3
    att: int = 6
    gyro_bias: int = 9
    accel_bias: int = 12

    # 可选参数块 (-1 表示未启用)
    gyro_scale: int = -1     # 3 维, 陀螺比例因子 (无量纲)
    accel_scale: int = -1    # 3 维, 加计比例因子 (无量纲)
    lever_arm: int = -1      # 3 维, GNSS 天线杆臂 (b 系)
    imu_angle: int = -1      # 2 维, IMU 安装角 [pitch, yaw]
    imu_leverarm: int = -1   # 3 维, IMU 杆臂 (b→v, NHC 用)
    time_sync: int = -1      # 1 维, 时间对齐误差
    vehicle_rotation: int = -1       # 3 维, 左乘 SO(3) 误差 (b→v)
    vehicle_rotation_dim: int = 3    # 3=SO(3) / 2=pitch_yaw 局部残差
    vehicle_rotation_model: str = "so3"
    vehicle_translation: int = -1    # 3 维, 车辆参考点杆臂误差 (b 系)

    # 总维数
    dim: int = 15
    vehicle_extrinsics_enabled: bool = False

    @classmethod
    def from_config(cls, config: dict) -> "StateIndex":
        """根据配置构建状态索引。"""
        si = cls()
        ins_cfg = config.get("ins", {}) if config else {}
        idx = 15

        # KF-GINS 对齐路径: 6 个 IMU 比例因子状态，使基础 INS 块扩展为
        # [pos, vel, att, bg, ba, sg, sa] 共 21 维。默认关闭。
        if ins_cfg.get("estimate_imu_scale", 0):
            si.gyro_scale = idx
            idx += 3
            si.accel_scale = idx
            idx += 3

        if ins_cfg.get("estimate_leverarm", 0):
            si.lever_arm = idx
            idx += 3

        if ins_cfg.get("estimate_mounting_angle", 0):
            si.imu_angle = idx
            idx += 2
            if ins_cfg.get("estimate_imu_leverarm", 0):
                si.imu_leverarm = idx
                idx += 3

        if ins_cfg.get("estimate_time_sync", 0):
            si.time_sync = idx
            idx += 1

        # 车辆安装外参块: 仅在显式启用 vehicle_extrinsics 时分配。
        # 位于 INS 可选块之后、GNSS 钟差/模糊度之前。
        ext_cfg = config.get("vehicle_extrinsics", {}) if config else {}
        si.vehicle_extrinsics_enabled = bool(ext_cfg.get("enabled", False))
        si.vehicle_rotation_model = str(
            ext_cfg.get("rotation_model", "so3")).strip().lower()
        if si.vehicle_rotation_model not in {"so3", "pitch_yaw"}:
            raise ValueError(
                "vehicle_extrinsics.rotation_model must be 'so3' or 'pitch_yaw'")
        si.vehicle_rotation_dim = (
            2 if si.vehicle_rotation_model == "pitch_yaw" else 3)
        if (ins_cfg.get("enabled") in {"lc", "tc"}
                and ext_cfg.get("enabled", False)):
            if ext_cfg.get("estimate_rotation", False):
                si.vehicle_rotation = idx
                idx += si.vehicle_rotation_dim
            if ext_cfg.get("estimate_leverarm", False):
                si.vehicle_translation = idx
                idx += 3

        si.dim = idx
        return si

    def has_lever_arm(self) -> bool:
        return self.lever_arm >= 0

    def has_imu_scale(self) -> bool:
        return self.gyro_scale >= 0 and self.accel_scale >= 0

    def has_imu_angle(self) -> bool:
        return self.imu_angle >= 0

    def has_imu_leverarm(self) -> bool:
        return self.imu_leverarm >= 0

    def has_time_sync(self) -> bool:
        return self.time_sync >= 0

    def has_vehicle_rotation(self) -> bool:
        return self.vehicle_rotation >= 0

    def has_vehicle_translation(self) -> bool:
        return self.vehicle_translation >= 0
