"""传感器工厂。"""
from queue import Queue
from typing import TYPE_CHECKING, List

from src.core.thread_control import ThreadControl
from src.stream.base import BaseSensor
from src.stream.imu_sensor import ImuSensor
from src.stream.gnss_sol_sensor import GnssSolSensor
from src.stream.awesome_sensor import AwesomeGnssSensor, AwesomeImuSensor
from src.stream.gnss_time_mask import GnssMaskPolicy
from src.stream.odometer_sensor import OdometerSensor

if TYPE_CHECKING:
    from src.core.road.road_manager import MatchProvider
    from src.stream.road_sensor import RoadObservationGenerator


class SensorFactory:
    """根据配置创建传感器实例列表。"""

    @staticmethod
    def create_road_generator(
        config: dict, *, match_provider: "MatchProvider | None" = None
    ) -> "RoadObservationGenerator | None":
        """每个导航解算实例独享一个同步生成器，单独于文件读取线程。"""
        if "road" not in config:
            return None
        from src.core.road.road_config import RoadConfig

        road = RoadConfig.from_config(config)
        if not road.enabled:
            return None
        mode = config.get("ins", {}).get("enabled")
        source = config.get("gnss", {}).get("gnss_source")
        if (mode, source) not in (
            ("lc", "internal"), ("lc", "awesome_external"), ("tc", "internal")
        ):
            raise ValueError("road.enabled requires internal LC/TC or awesome_external LC")

        from src.core.road.road_manager import RoadConstraintManager
        from src.stream.road_sensor import RoadObservationGenerator

        manager = RoadConstraintManager(road, mode=mode, match_provider=match_provider)
        return RoadObservationGenerator(manager)

    @staticmethod
    def create_sensors(config: dict,
                       imu_queue: Queue,
                       gnss_queue: Queue,
                       control: ThreadControl,
                       odometer_queue: Queue | None = None) -> List[BaseSensor]:
        sensors: List[BaseSensor] = []
        gnss_source = config["gnss"]["gnss_source"]
        ins_enabled = config["ins"]["enabled"]
        mask_policy = GnssMaskPolicy.from_config(config)
        if not mask_policy.enabled:
            mask_policy = None

        imu_cfg = config.get("ins", {})
        if gnss_source == "external" and int(imu_cfg.get("odometer_enable", 0)):
            raise ValueError(
                "ins.odometer_enable is unsupported with gnss_source='external': "
                "the aligned-output pipeline has no navigation consumer; "
                "use internal or awesome_external")
        imu_coord = imu_cfg.get("imu_coordinate_system", "FRD")
        imu_format = imu_cfg.get("imu_format", "gpst")
        week = int(config.get("gnss", {}).get("week", 0))
        start_sow = imu_cfg.get("start_sow")
        end_sow = imu_cfg.get("end_sow")
        # GREAT 七列速率格式的轴序/单位来源, 仅该格式使用
        imu_options = {
            "week": week,
            "axis_order": imu_cfg.get("axis_order", "garfu"),
            "gyro_unit": imu_cfg.get("gyro_unit", "DPS"),
            "accel_unit": imu_cfg.get("accel_unit", "MPS2"),
        }

        if gnss_source == "awesome_external":
            imu_path = config["ins"]["imu_data_path"]
            sensors.append(AwesomeImuSensor(
                imu_path, imu_queue, control, week, start_sow, end_sow))
            gnss_path = config["gnss"]["external_sol_path"]
            sensors.append(AwesomeGnssSensor(
                gnss_path, gnss_queue, control, week, start_sow, end_sow,
                mask_policy=mask_policy))
        elif gnss_source == "external":
            # external + ins.enabled=lc: IMU + 外部 GNSS 结果
            imu_path = config["ins"]["imu_data_path"]
            sensors.append(ImuSensor(
                imu_path, imu_queue, control, imu_coord, imu_format, imu_options))
            gnss_path = config["gnss"]["external_sol_path"]
            sensors.append(GnssSolSensor(gnss_path, gnss_queue, control))
        elif gnss_source == "internal" and ins_enabled == "off":
            # internal + off: 纯 GNSS，仅 InternalGnssSensor，无 IMU
            from src.stream.internal_gnss_sensor import InternalGnssSensor
            sensors.append(InternalGnssSensor(
                config, gnss_queue, control, mask_policy=mask_policy))
        elif gnss_source == "internal" and ins_enabled == "lc":
            # internal + lc: IMU 流式 + 内部 GNSS 实时解算 → 对齐输出
            imu_path = config["ins"]["imu_data_path"]
            sensors.append(ImuSensor(
                imu_path, imu_queue, control, imu_coord, imu_format, imu_options))
            from src.stream.internal_gnss_sensor import InternalGnssSensor
            sensors.append(InternalGnssSensor(
                config, gnss_queue, control, mask_policy=mask_policy))
        elif gnss_source == "internal" and ins_enabled == "tc":
            # internal + tc: IMU 流式 + TcGnssSensor (原始观测, 不做 GNSS 解算)
            # native increment 输入必须走 AwesomeImuSensor (它保留 dtheta/dvel 与
            # 来源 SOW); 七列速率输入走 ImuSensor 的 great_msf_7col_rate 解码器;
            # 其余 rate 文本格式沿用 gpst/euroc。
            imu_path = config["ins"]["imu_data_path"]
            if imu_format == "awesome_increment":
                sensors.append(AwesomeImuSensor(
                    imu_path, imu_queue, control, week, start_sow, end_sow))
            else:
                sensors.append(ImuSensor(
                    imu_path, imu_queue, control, imu_coord, imu_format,
                    imu_options))
            from src.stream.tc_gnss_sensor import TcGnssSensor
            sensors.append(TcGnssSensor(
                config, gnss_queue, control, mask_policy=mask_policy))

        # 里程计: 松/紧组合共用的速度辅助观测 (ins.enabled=off 时不参与)
        if ins_enabled in ("lc", "tc") and int(imu_cfg.get("odometer_enable", 0)):
            odometer_path = str(imu_cfg.get("odometer_data_path", "") or "")
            if not odometer_path:
                raise ValueError(
                    "ins.odometer_data_path is required when "
                    "ins.odometer_enable=1"
                )
            sensors.append(OdometerSensor(
                odometer_path,
                # 输入校验路径会以空队列构造传感器 (只做逐行可解析性检查)
                odometer_queue if odometer_queue is not None else Queue(maxsize=200),
                control,
                week=int(imu_cfg.get("odometer_week", week)),
                odometer_format=str(imu_cfg.get("odometer_format", "gpst")),
                time_offset_s=float(imu_cfg.get("odometer_time_offset_s", 0.0)),
            ))

        return sensors
