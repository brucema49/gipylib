"""里程计输入流 + 前向速度约束测试。

覆盖:
  1. 文本解码 (gpst/sow/unix、表头、三列、乱序/非数值拒绝)
  2. 量测构造 (Z/H/R 解析式) 与反馈方向 (Z>0 时前向速度被拉向观测)
  3. 残差线性一致性 r(new) ≈ Z - H·ξ (约束模块的通用约定)
  4. 调度与频率无关 (10 Hz 里程计 + 100 Hz IMU; 同历元多条的"最新一条"规则)
  5. 静态历元跳过里程计 (与 ZUPT 不重复约束)
  6. LcIntegration 接线 (add_odometer → 下一个 IMU 历元生效)
  7. 配置校验 (开关/路径/格式)
  8. 真值 → 前向速度工具 (NED/ECEF、姿态旋转、重采样)
  9. LC/TC 流式调度：背压、慢速读取、EOF 尾段、取消及不支持的输入路径
"""
import importlib.util
import math
from collections import deque
from pathlib import Path
from queue import Queue
from threading import Event, Thread
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from src.core.data_types import (
    GnssSolution,
    ImuMeasurement,
    InsState,
    OdometerMeasurement,
    RateImuData,
)
from src.core.ins.attitude import dcm2quat, euler2dcm
from src.core.ins.constraints import Constraints
from src.core.ins.lc_estimator import LcEstimator
from src.core.ins.lc_integration import LcIntegration
from src.core.ins.state_index import StateIndex
from src.core.motion.motion_manager import MotionConstraintManager
from src.core.time_utils import gpst_to_unix
from src.stream.formators import OdometerFormator
from src.utility.config_loader import _validate_odometer
from src.core.thread_control import ThreadControl
from src.log.aligner import Aligner
from src.log.logger import Logger, TcLogger

_REPO_ROOT = Path(__file__).resolve().parents[1]
_POS_E = np.array([-2.408694e6, 4.698106e6, 3.566698e6])  # 任意有效 ECEF


# ---------------------------------------------------------------- helpers

def make_state(vel_e=(0.0, 0.0, 0.0), C_b_e=None, timestamp=0.0,
               gyro_bias=None) -> InsState:
    C = np.eye(3) if C_b_e is None else np.asarray(C_b_e, dtype=np.float64)
    return InsState(
        timestamp=timestamp,
        pos_e=_POS_E.copy(),
        vel_e=np.asarray(vel_e, dtype=np.float64),
        C_b_e=C,
        q_b_e=dcm2quat(C),
        att_rpy=np.zeros(3),
        gyro_bias=(np.zeros(3) if gyro_bias is None
                   else np.asarray(gyro_bias, dtype=np.float64)),
        accel_bias=np.zeros(3),
        imu_angle=np.zeros(2),
        imu_leverarm=np.zeros(3),
        leverarm=np.zeros(3),
    )


def make_estimator(state, pos_var=1e-4, vel_var=1.0, att_var=1e-8):
    """构造只用于约束模块的真实 LcEstimator (对角 P, 便于解析核对)。"""
    config = {"ins": {}}
    si = StateIndex.from_config(config)
    P = np.zeros((si.dim, si.dim), dtype=np.float64)
    for k in range(3):
        P[si.pos + k, si.pos + k] = pos_var
        P[si.vel + k, si.vel + k] = vel_var
        P[si.att + k, si.att + k] = att_var
        P[si.gyro_bias + k, si.gyro_bias + k] = 1e-10
        P[si.accel_bias + k, si.accel_bias + k] = 1e-8
    return LcEstimator(state, P, config)


def make_imu(timestamp=0.0, gyro=(0.0, 0.0, 0.0), accel=(0.0, 0.0, 9.8)):
    return ImuMeasurement(
        timestamp=timestamp,
        week=0,
        payload=RateImuData(
            gyro=np.asarray(gyro, dtype=np.float64),
            accel=np.asarray(accel, dtype=np.float64),
        ),
    )


def make_odometer(timestamp, forward_speed=0.0):
    return OdometerMeasurement(
        timestamp=timestamp,
        week=0,
        velocity=np.array([forward_speed, 0.0, 0.0], dtype=np.float64),
    )


# ------------------------------------------------------- 1. 文本解码

def test_formator_decodes_gpst_forward_speed():
    formator = OdometerFormator()
    data = formator.decode("2046,357453.000,5.250")

    assert data.tag == "odometer"
    odometer = data.odometer
    assert odometer.timestamp == pytest.approx(gpst_to_unix(2046, 357453.0))
    assert odometer.week == 2046
    assert odometer.forward_speed == pytest.approx(5.25)
    # 只给一列时侧向/垂向为 0
    np.testing.assert_allclose(odometer.velocity, [5.25, 0.0, 0.0])


def test_formator_skips_csv_header_and_accepts_three_columns():
    formator = OdometerFormator(week=2046, time_format="sow")
    header = "time,v_forward_pred,v_lateral_pred,v_vertical_pred"
    assert formator.decode(header) is None

    data = formator.decode("357453.000,5.25,0.12,-0.03")
    assert data.odometer.timestamp == pytest.approx(gpst_to_unix(2046, 357453.0))
    np.testing.assert_allclose(data.odometer.velocity, [5.25, 0.12, -0.03])


def test_formator_ignores_columns_beyond_three():
    # 额外列 (真值/误差) 不参与解算, 保持与 gipylib-plus 读取器一致的裁剪策略
    data = OdometerFormator().decode("2046,357453.000,5.0,0,0,9.9,123.0")
    np.testing.assert_allclose(data.odometer.velocity, [5.0, 0.0, 0.0])


def test_formator_rejects_decreasing_timestamp_and_bad_numbers():
    formator = OdometerFormator()
    formator.decode("2046,357453.000,5.0")
    with pytest.raises(ValueError, match="strictly increase"):
        formator.decode("2046,357452.000,5.0")

    other = OdometerFormator()
    other.decode("2046,357453.000,5.0")
    with pytest.raises(ValueError, match="non-numeric"):
        other.decode("2046,357454.000,abc")


def test_formator_unix_time_records_week_from_timestamp():
    timestamp = gpst_to_unix(2290, 123456.0)
    data = OdometerFormator(time_format="unix").decode(f"{timestamp:.3f},3.0")
    assert data.odometer.timestamp == pytest.approx(timestamp)
    assert data.odometer.sow is None


# --------------------------------------------------- 2. 量测构造与反馈

def test_odometer_meas_forward_residual_and_jacobian():
    state = make_state(vel_e=[5.0, 0.0, 0.0])
    estimator = make_estimator(state)
    constraints = Constraints({"ins": {"odometer_std": 0.2,
                                       "odometer_scale_std": 0.1}})
    imu = make_imu()

    Z, H, R = constraints.build_odometer(
        estimator, imu, make_odometer(0.0, forward_speed=4.0))

    assert Z.shape == (1,)
    assert Z[0] == pytest.approx(1.0)          # h - z = 5 - 4
    assert H.shape == (1, estimator.si.dim)
    # 单位姿态/零安装角下, 前向速度对 ECEF 速度的雅可比是 e0ᵀ
    np.testing.assert_allclose(H[0, estimator.si.vel:estimator.si.vel + 3],
                               [1.0, 0.0, 0.0])
    # R = std² + (scale_std·|z|)²
    assert R[0, 0] == pytest.approx(0.2 ** 2 + (0.1 * 4.0) ** 2)


def test_odometer_update_pulls_forward_speed_towards_measurement():
    state = make_state(vel_e=[5.0, 0.0, 0.0])
    estimator = make_estimator(state)
    constraints = Constraints({"ins": {"odometer_std": 0.2,
                                       "odometer_scale_std": 0.0}})

    assert constraints.odometer(estimator, make_imu(),
                                make_odometer(0.0, forward_speed=4.0))
    estimator.feedback()

    speed = float(np.linalg.norm(estimator.state.vel_e))
    assert 4.0 < speed < 4.5      # 大幅减小但仍被 EKF 权重约束
    assert estimator.state.vel_e[0] == pytest.approx(speed)


def test_odometer_residual_linearity_holds_after_feedback():
    """通用约定: 反馈后 r(new) = h(new) - z ≈ Z - H·ξ。"""
    state = make_state(vel_e=[6.0, 0.5, -0.2])
    estimator = make_estimator(state, vel_var=0.25, att_var=1e-6)
    constraints = Constraints({"ins": {"odometer_std": 0.5}})
    imu = make_imu(gyro=(0.01, -0.02, 0.03))
    odometer = make_odometer(0.0, forward_speed=5.5)

    Z, H, _ = constraints.build_odometer(estimator, imu, odometer)
    estimator.joseph_update(Z, H, np.array([[0.25]]))
    estimator.feedback()

    xi = estimator.last_feedback_x
    Z_new, _, _ = constraints.build_odometer(estimator, imu, odometer)
    assert Z_new[0] == pytest.approx(Z[0] - float((H @ xi)[0]), abs=1e-6)


def test_odometer_guard_rejects_large_innovation_and_turn():
    state = make_state(vel_e=[5.0, 0.0, 0.0])
    estimator = make_estimator(state)
    constraints = Constraints({"ins": {"odometer_max_innov": 2.0,
                                       "odometer_max_gyro": 30.0}})

    # 创新 5-0=5 m/s 超过 max_innov=2
    assert constraints.build_odometer(
        estimator, make_imu(), make_odometer(0.0, 0.0)) is None
    # 角速率 40°/s 超过 max_gyro=30°/s
    fast_turn = make_imu(gyro=(math.radians(40.0), 0.0, 0.0))
    assert constraints.build_odometer(
        estimator, fast_turn, make_odometer(0.0, 5.0)) is None


# ------------------------------------------------------- 3. 调度

def test_manager_consumes_odometer_at_first_imu_epoch_at_or_after_it():
    """10 Hz 里程计 + 100 Hz IMU: 每个观测在最近的后续 IMU 历元被消费。"""
    config = {"ins": {"odometer_enable": 1, "odometer_std": 0.2,
                      "odometer_warmup": 0}}
    manager = MotionConstraintManager(config)
    estimator = make_estimator(make_state(vel_e=[5.0, 0.0, 0.0]))

    # 里程计 0.00, 0.10, ..., 0.90 (10 条); IMU 0.00 ~ 0.99 (100 条)
    for k in range(10):
        manager.push_odometer(make_odometer(k * 0.1, 5.0))
    for k in range(100):
        imu = make_imu(k * 0.01)
        manager.push_imu(imu)
        manager.apply_constraints(imu, estimator, meas_count=10)

    assert manager.applied_counts["odometer"] == 10
    assert len(manager.pending_odometers) == 0


def test_manager_keeps_only_latest_odometer_within_one_epoch():
    config = {"ins": {"odometer_enable": 1, "odometer_warmup": 0}}
    manager = MotionConstraintManager(config)
    estimator = make_estimator(make_state(vel_e=[5.0, 0.0, 0.0]))

    manager.push_odometer(make_odometer(0.010, 4.0))
    manager.push_odometer(make_odometer(0.020, 5.0))
    imu = make_imu(0.05)
    manager.push_imu(imu)
    manager.apply_constraints(imu, estimator, meas_count=10)

    assert manager.applied_counts["odometer"] == 1
    assert len(manager.pending_odometers) == 0


def test_manager_skips_odometer_when_static():
    """静止历元由 ZUPT 覆盖, 里程计观测被丢弃而不积压。"""
    config = {"ins": {"odometer_enable": 1, "odometer_warmup": 0,
                      "zupt_enable": 0}}
    manager = MotionConstraintManager(config)
    estimator = make_estimator(make_state(vel_e=[0.0, 0.0, 0.0]))

    for k in range(manager.detector.window_size):
        stationary = make_imu(k * 0.01)
        manager.push_imu(stationary)
        manager.apply_constraints(stationary, estimator, meas_count=10)

    assert manager.detector.detect(_POS_E, estimator.state.vel_e) is True
    manager.push_odometer(make_odometer(1.0, 0.0))
    imu = make_imu(1.0)
    manager.push_imu(imu)
    manager.apply_constraints(imu, estimator, meas_count=10)

    assert manager.applied_counts["odometer"] == 0
    assert len(manager.pending_odometers) == 0


def test_manager_disabled_ignores_odometer():
    manager = MotionConstraintManager({"ins": {}})
    manager.push_odometer(make_odometer(0.0, 5.0))
    assert len(manager.pending_odometers) == 0
    assert manager.odometer_enable == 0


def test_manager_drops_odometer_older_than_max_age():
    """里程计文件早于 IMU 起点时不能把过期车速当观测。"""
    config = {"ins": {"odometer_enable": 1, "odometer_warmup": 0,
                      "odometer_max_age_s": 1.0}}
    manager = MotionConstraintManager(config)
    estimator = make_estimator(make_state(vel_e=[5.0, 0.0, 0.0]))

    manager.push_odometer(make_odometer(10.0, 5.0))
    imu = make_imu(20.0)               # 10 s 之后才走到这个 IMU 历元
    manager.push_imu(imu)
    manager.apply_constraints(imu, estimator, meas_count=10)

    assert manager.applied_counts["odometer"] == 0
    assert len(manager.pending_odometers) == 0


def test_manager_accepts_one_hz_odometer_at_default_max_age():
    """默认 2 s 时延上限兼容 1 Hz 里程计。"""
    config = {"ins": {"odometer_enable": 1, "odometer_warmup": 0}}
    manager = MotionConstraintManager(config)
    estimator = make_estimator(make_state(vel_e=[5.0, 0.0, 0.0]))

    manager.push_odometer(make_odometer(10.0, 5.0))
    imu = make_imu(10.9)               # 观测滞后 0.9 s < 2 s
    manager.push_imu(imu)
    manager.apply_constraints(imu, estimator, meas_count=10)

    assert manager.applied_counts["odometer"] == 1


# ------------------------------------------------ 4. LcIntegration 接线

def test_lc_integration_applies_odometer_at_next_epoch():
    state = make_state(vel_e=[5.0, 0.0, 0.0])
    estimator = make_estimator(state)
    config = {"ins": {"odometer_enable": 1, "odometer_std": 0.2,
                      "odometer_warmup": 0}}
    integ = LcIntegration(estimator, config)

    integ.add_imu(make_imu(0.00))
    integ.add_imu(make_imu(0.01))
    integ.add_odometer(make_odometer(0.015, 4.0))
    integ.add_imu(make_imu(0.02))

    assert integ.motion.applied_counts["odometer"] == 1
    assert integ.last_qins == 3          # 约束量测更新标记
    assert len(integ.motion.pending_odometers) == 0


def test_lc_consumes_gnss_at_exact_previous_imu_timestamp_once():
    """An exact left-endpoint GNSS epoch must update and leave the queue."""
    class SingleHeadReadDeque(deque):
        """Fail fast if one GNSS epoch is reread without being consumed."""
        def __init__(self):
            super().__init__()
            self.head_reads = 0

        def __getitem__(self, index):
            if index == 0:
                self.head_reads += 1
                assert self.head_reads <= 1, "GNSS queue head was not consumed"
            return super().__getitem__(index)

        def popleft(self):
            value = super().popleft()
            self.head_reads = 0
            return value

    integ = LcIntegration.__new__(LcIntegration)
    integ.imupre = None
    integ.imucur = None
    integ.pending_gnss = SingleHeadReadDeque()
    integ._imu_data_process_form = "rate"
    integ.motion = SimpleNamespace(push_imu=Mock())
    integ.est = SimpleNamespace(time_update=Mock())
    integ._apply_constraints = Mock()
    integ._apply_gnss_update = Mock()
    integ._emit_output = Mock()
    integ.last_qins = 2

    timestamp = 1_000.0
    integ.add_imu(make_imu(timestamp))
    gnss = GnssSolution(
        timestamp=timestamp, week=0, position=np.zeros(3), quality=2,
        num_sv=8, sd=np.ones(3),
    )
    integ.add_gnss(gnss)

    integ.add_imu(make_imu(timestamp + 0.01))
    assert len(integ.pending_gnss) == 0
    integ._apply_gnss_update.assert_called_once_with(gnss)
    integ._emit_output.assert_called_once_with(3)

    # Subsequent IMU epochs must not replay the already-consumed GNSS sample.
    integ.add_imu(make_imu(timestamp + 0.02))
    assert integ._apply_gnss_update.call_count == 1
    assert integ._emit_output.call_count == 1


# ------------------------------------------------------ 5. 输入流装配

def test_odometer_sensor_streams_records(tmp_path):
    from queue import Empty, Queue

    from src.core.thread_control import ThreadControl
    from src.stream.odometer_sensor import OdometerSensor

    path = tmp_path / "odometer.csv"
    path.write_text(
        "2046,357453.000,1.5\n"
        "2046,357453.100,2.5\n"
        "2046,357453.200,3.5\n",
        encoding="utf-8",
    )
    queue = Queue()
    control = ThreadControl()
    sensor = OdometerSensor(str(path), queue, control, week=2046,
                            odometer_format="gpst")
    sensor.start()
    sensor.join(timeout=5)
    control.raise_if_failed()

    speeds = []
    while True:
        try:
            item = queue.get_nowait()
        except Empty:
            break
        if item is None:
            break
        speeds.append(item.odometer.forward_speed)
    assert speeds == pytest.approx([1.5, 2.5, 3.5])


def test_factory_adds_odometer_sensor_when_enabled():
    from queue import Queue

    from src.core.thread_control import ThreadControl
    from src.stream.factory import SensorFactory

    config = {
        "gnss": {"gnss_source": "internal", "positioning_mode": "spp"},
        "ins": {
            "enabled": "lc",
            "imu_data_path": "imu.csv",
            "imu_format": "gpst",
            "odometer_enable": 1,
            "odometer_data_path": "odo.csv",
            "odometer_format": "gpst",
        },
    }
    sensors = SensorFactory.create_sensors(
        config, Queue(), Queue(), ThreadControl(), odometer_queue=Queue())
    tags = [getattr(sensor, "tag", sensor.name) for sensor in sensors]

    assert "odometer" in tags
    odometer = sensors[tags.index("odometer")]
    assert odometer.file_path == "odo.csv"


class OdometerReplayStream:
    """Observe what the real logger and constraint queue deliver at each IMU."""

    last_gnss_update_time = None

    def __init__(self):
        self.motion = MotionConstraintManager({"ins": {"odometer_enable": 1}})
        self.samples = []

    def open(self):
        pass

    def close(self):
        pass

    def finalize(self):
        pass

    def feed_odometer(self, measurement):
        self.motion.push_odometer(measurement)

    def feed_imu(self, imu):
        measurement = self.motion._pop_odometer(imu.timestamp)
        self.samples.append((imu.timestamp,
                             None if measurement is None else measurement.timestamp))


def make_replay_logger(kind, queue):
    control = ThreadControl()
    stream = OdometerReplayStream()
    if kind == "lc":
        writer = SimpleNamespace(open=lambda: None, close=lambda: None)
        log = Logger(Queue(), Queue(), writer, Aligner(imu_dt=0.01), control,
                     lc_stream=stream, odometer_queue=queue)
        feed = log._feed_lc_imu
    else:
        log = TcLogger(Queue(), Queue(), stream, control, odometer_queue=queue)
        feed = log._feed_tc_imu
    return log, stream, control, feed


@pytest.mark.parametrize("kind", ["lc", "tc"])
def test_loggers_consume_more_than_500_due_records_before_imu(kind):
    queue = Queue()
    for i in range(700):
        queue.put(make_odometer(i / 1000.0, 5.0))
    queue.put(None)
    log, stream, control, feed = make_replay_logger(kind, queue)
    for timestamp in (0.25, 0.5, 0.699):
        feed(make_imu(timestamp))
    assert stream.samples == [(0.25, 0.25), (0.5, 0.5), (0.699, 0.699)]


@pytest.mark.parametrize("kind", ["lc", "tc"])
def test_loggers_wait_for_slow_odometer_and_keep_future_sample(kind):
    queue = Queue(maxsize=2)
    log, stream, control, feed = make_replay_logger(kind, queue)
    completed = Event()

    def consume():
        feed(make_imu(1.0))
        completed.set()

    consumer = Thread(target=consume, daemon=True)
    consumer.start()
    try:
        assert not completed.wait(0.1), "IMU advanced before its odometer coverage"
        queue.put(make_odometer(0.5, 5.0), timeout=1)
        queue.put(make_odometer(2.0, 5.0), timeout=1)
        assert completed.wait(1)
        assert stream.samples == [(1.0, 0.5)]
        queue.put(None, timeout=1)
        feed(make_imu(2.0))
        feed(make_imu(3.0))
        assert stream.samples == [(1.0, 0.5), (2.0, 2.0), (3.0, None)]
    finally:
        control.shutdown()
        consumer.join(timeout=1)
    assert not consumer.is_alive()


@pytest.mark.parametrize("kind", ["lc", "tc"])
def test_odometer_wait_stops_on_pipeline_cancellation(kind):
    log, stream, control, feed = make_replay_logger(kind, Queue())
    consumer = Thread(target=lambda: feed(make_imu(1.0)), daemon=True)
    consumer.start()
    control.shutdown()
    consumer.join(timeout=1)
    assert not consumer.is_alive()
    assert stream.samples == []


@pytest.mark.parametrize("kind", ["lc", "tc"])
def test_gnss_eof_replays_long_imu_odometer_tail_without_queue_loss(kind, tmp_path):
    from src.stream.odometer_sensor import OdometerSensor

    path = tmp_path / "tail.csv"
    path.write_text("".join(f"{i / 100.0:.2f},5.0\n" for i in range(3000)),
                    encoding="utf-8")
    queue = Queue(maxsize=200)
    log, stream, control, feed = make_replay_logger(kind, queue)
    sensor = OdometerSensor(str(path), queue, control, odometer_format="unix")
    for i in range(3000):
        log.imu_queue.put(make_imu(i / 100.0))
    log.imu_queue.put(None)
    log.gnss_queue.put(None)
    sensor.start()
    log.start()
    try:
        log.join(timeout=5)
        assert not log.is_alive(), "EOF replay did not finish"
        control.raise_if_failed()
        assert len(stream.samples) == 3000
        assert all(imu_time == odo_time for imu_time, odo_time in stream.samples)
    finally:
        control.shutdown()
        sensor.join(timeout=1)
        log.join(timeout=1)
    assert not sensor.is_alive()


@pytest.mark.parametrize("kind", ["lc", "tc"])
def test_gnss_eof_waits_for_slow_imu_producer_with_odometer(kind):
    queue = Queue()
    queue.put(make_odometer(1.0, 5.0))
    queue.put(None)
    log, stream, control, feed = make_replay_logger(kind, queue)
    log.gnss_queue.put(None)
    log.start()
    try:
        log.join(timeout=0.1)
        assert log.is_alive(), "GNSS EOF discarded the IMU producer's unfinished tail"
        log.imu_queue.put(make_imu(1.0))
        log.imu_queue.put(None)
        log.join(timeout=1)
        assert not log.is_alive()
        assert stream.samples == [(1.0, 1.0)]
    finally:
        control.shutdown()
        log.join(timeout=1)


def test_logger_odometer_file_updates_real_lc_filter(tmp_path):
    from src.stream.odometer_sensor import OdometerSensor
    from src.core.ins.earth_param import (
        EARTH_ROTATION_RATE, cal_Cn2e, ecef2llh, gravity_ecef_normal,
    )

    config = {"ins": {"odometer_enable": 1, "odometer_warmup": 0,
                       "odometer_std": 0.2, "odometer_scale_std": 0.0}}
    lat, lon, _ = ecef2llh(_POS_E)
    rotation = cal_Cn2e(lat, lon)
    estimator = make_estimator(make_state(vel_e=rotation[:, 0] * 5.0,
                                           C_b_e=rotation))
    accel = -rotation.T @ gravity_ecef_normal(_POS_E)
    gyro = rotation.T @ np.array([0.0, 0.0, EARTH_ROTATION_RATE])
    integration = LcIntegration(estimator, config)
    path = tmp_path / "speeds.csv"
    path.write_text("".join(f"{i / 100.0:.2f},4.0\n" for i in range(100)),
                    encoding="utf-8")
    queue = Queue(maxsize=2)
    log, stream, control, feed = make_replay_logger("lc", queue)
    log.lc_stream = SimpleNamespace(
        open=lambda: None, close=lambda: None, finalize=lambda: None,
        feed_imu=integration.add_imu, feed_odometer=integration.add_odometer)
    sensor = OdometerSensor(str(path), queue, control, odometer_format="unix")
    for i in range(100):
        log.imu_queue.put(make_imu(i / 100.0, gyro=gyro, accel=accel))
    log.imu_queue.put(None)
    log.gnss_queue.put(None)
    sensor.start()
    log.start()
    try:
        log.join(timeout=5)
        assert not log.is_alive()
        control.raise_if_failed()
        assert integration.motion.applied_counts["odometer"] == 99
        forward_speed = (estimator.state.C_b_e.T @ estimator.state.vel_e)[0]
        assert forward_speed == pytest.approx(4.0, abs=0.05)
    finally:
        control.shutdown()
        sensor.join(timeout=1)
        log.join(timeout=1)


def test_external_pipeline_rejects_odometer_without_consumer(tmp_path):
    from src.main import _assemble_pipeline

    config = {
        "gnss": {"gnss_source": "external", "external_sol_path": "sol.pos"},
        "ins": {"enabled": "lc", "data_rate": 100, "imu_data_path": "imu.csv",
                "odometer_enable": 1, "odometer_data_path": "odo.csv"},
        "output": {"output_dir": str(tmp_path)},
    }
    with pytest.raises(ValueError, match="odometer.*external"):
        _assemble_pipeline(config, ThreadControl(), Queue(), Queue())


def test_config_rejects_external_odometer_before_input_read(tmp_path):
    import yaml
    from src.utility.config_loader import load_config

    config = yaml.safe_load((_REPO_ROOT / "phone1515/rtdtc.yaml").read_text(encoding="utf-8"))
    config["gnss"]["gnss_source"] = "external"
    config["ins"].update(enabled="lc", odometer_enable=1,
                         odometer_data_path="odo.csv")
    path = tmp_path / "config.yaml"
    path.write_text(yaml.safe_dump(config), encoding="utf-8")
    with pytest.raises(ValueError, match="odometer.*external"):
        load_config(str(path))


def test_disabled_odometer_pipeline_does_not_wait_for_nonexistent_sensor(tmp_path):
    import yaml
    from src.main import _assemble_pipeline

    config = yaml.safe_load((_REPO_ROOT / "phone1515/rtdtc.yaml").read_text(encoding="utf-8"))
    config["output"]["output_dir"] = str(tmp_path)
    config["ins"]["odometer_enable"] = 0
    control = ThreadControl()
    imus, gnss = Queue(), Queue()
    sensors, log = _assemble_pipeline(config, control, imus, gnss)
    stream = OdometerReplayStream()
    log.tc_stream = stream
    imus.put(make_imu(1.0))
    imus.put(None)
    gnss.put(None)
    log.start()
    try:
        log.join(timeout=0.5)
        assert not log.is_alive(), "disabled odometer waited for a nonexistent producer"
        assert stream.samples == [(1.0, None)]
    finally:
        control.shutdown()
        log.join(timeout=1)


# ------------------------------------------------------ 6. 配置校验
def test_config_validation_accepts_enabled_odometer_and_fills_defaults():
    ins_cfg = {"odometer_enable": 1, "odometer_data_path": "odo.csv"}
    _validate_odometer(ins_cfg, "lc")

    assert ins_cfg["odometer_enable"] == 1
    assert ins_cfg["odometer_format"] == "gpst"
    assert ins_cfg["odometer_std"] == pytest.approx(0.2)
    assert ins_cfg["odometer_decimation"] == 1
    assert ins_cfg["odometer_warmup"] == 1


def test_config_validation_rejects_bad_odometer_settings():
    with pytest.raises(ValueError, match="odometer_data_path"):
        _validate_odometer({"odometer_enable": 1}, "lc")
    with pytest.raises(ValueError, match="requires ins.enabled"):
        _validate_odometer(
            {"odometer_enable": 1, "odometer_data_path": "odo.csv"}, "off")
    with pytest.raises(ValueError, match="odometer_format"):
        _validate_odometer(
            {"odometer_enable": 0, "odometer_format": "gps"}, "lc")
    with pytest.raises(ValueError, match="odometer_std"):
        _validate_odometer({"odometer_enable": 0, "odometer_std": 0.0}, "lc")
    with pytest.raises(ValueError, match="odometer_decimation"):
        _validate_odometer({"odometer_enable": 0, "odometer_decimation": 0}, "lc")


# ------------------------------------- 6. 真值 → 前向速度工具

def _load_truth_tool():
    path = _REPO_ROOT / "tools" / "make_odometer_from_truth.py"
    spec = importlib.util.spec_from_file_location("make_odometer_from_truth", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def test_truth_tool_rotates_ned_velocity_into_body_forward(tmp_path):
    tool = _load_truth_tool()
    truth = tmp_path / "truth.csv"
    truth.write_text(
        "week,sow,lat_deg,lon_deg,vn,ve,vd,"
        "att_roll,att_pitch,att_yaw\n"
        # 车头朝北 (yaw=0): 北向 5 m/s → 前向 5
        "2046,357453.0,30.0,114.0,5.0,0.0,0.0,0.0,0.0,0.0\n"
        # 车头朝东 (yaw=90°): 东向 5 m/s → 前向 5
        "2046,357454.0,30.0,114.0,0.0,5.0,0.0,0.0,0.0,90.0\n"
        # 车头朝东但只向北 5 m/s → 前向 0
        "2046,357455.0,30.0,114.0,5.0,0.0,0.0,0.0,0.0,90.0\n",
        encoding="utf-8",
    )

    records = tool.read_truth_csv(truth)
    speeds = [tool.forward_speed(record) for record in records]
    np.testing.assert_allclose(speeds, [5.0, 5.0, 0.0], atol=1e-9)


def test_truth_tool_handles_ecef_velocity_and_resampling(tmp_path):
    tool = _load_truth_tool()
    lat, lon = math.radians(30.0), math.radians(114.0)
    v_ned = np.array([3.0, 4.0, 0.0])
    v_ecef = tool.ce2n(lat, lon).T @ v_ned          # NED → ECEF

    truth = tmp_path / "truth_ecef.csv"
    rows = ["week,sow,lat_deg,lon_deg,vel_x,vel_y,vel_z,"
            "att_roll,att_pitch,att_yaw"]
    for k in range(3):
        rows.append(f"2046,{357453.0 + k},30.0,114.0,"
                    f"{v_ecef[0]:.9f},{v_ecef[1]:.9f},{v_ecef[2]:.9f},"
                    f"0.0,0.0,0.0")
    truth.write_text("\n".join(rows) + "\n", encoding="utf-8")

    records = tool.read_truth_csv(truth, vel_frame="ecef")
    speeds = [tool.forward_speed(record, "ecef") for record in records]
    # v_ned = [3,4,0] (北3 东4) → 20 m/s? 不, 模长 5; 车头朝北 → 前向 = 北向 = 3
    np.testing.assert_allclose(speeds, [3.0, 3.0, 3.0], atol=1e-6)

    times, resampled = tool.build_series(records, "ecef", resample_hz=10.0)
    assert len(times) == 21                          # 0.0 ~ 2.0 s @10 Hz (含端点)
    np.testing.assert_allclose(resampled, 3.0, atol=1e-6)

    out = tmp_path / "odometer.csv"
    count = tool.write_odometer(out, times, resampled)
    assert count == 21
    lines = out.read_text(encoding="utf-8").splitlines()
    week, sow, speed = lines[0].split(",")
    assert int(week) == 2046 and float(sow) == pytest.approx(357453.0, abs=1e-6)
    assert float(speed) == pytest.approx(3.0, abs=1e-6)


def test_truth_tool_reads_hm4ref_pos_reference(tmp_path):
    """phone1515/hm4ref.pos 风格: ECEF 速度 + roll/pitch/heading, 带表头与告警行。"""
    tool = _load_truth_tool()
    lat, lon = math.radians(30.5), math.radians(114.3)
    v_ned = np.array([6.0, 0.0, 0.0])          # 正北 6 m/s
    v_ecef = tool.ce2n(lat, lon).T @ v_ned
    path = tmp_path / "hm4ref.pos"
    path.write_text(
        "Week   GPSTime       Latitude      Longitude        H-Ell   "
        "VX-ECEF   VY-ECEF   VZ-ECEF Q          Roll         Pitch       Heading\n"
        "   (weeks)     (sec)          (deg)          (deg)          (m)     "
        "(m/s)     (m/s)     (m/s)           (deg)         (deg)         (deg)\n"
        f"2381.00000 371761.00  30.5  114.3        8.498     "
        f"{v_ecef[0]:.6f}    {v_ecef[1]:.6f}    {v_ecef[2]:.6f} 1  "
        f"0.0  0.0  0.0\n"
        f"2381.00000 371762.00  30.5  114.3        8.498     "
        f"{v_ecef[0]:.6f}    {v_ecef[1]:.6f}    {v_ecef[2]:.6f} 1  "
        f"0.0  0.0  90.0\n"
        "W102: Number of numerical digits larger than allowed width (2 occurances)\n",
        encoding="utf-8",
    )

    records = tool.read_truth_pos(path)
    assert len(records) == 2
    # 车头朝北 (heading=0): 前向 = 北向 6 m/s
    assert tool.forward_speed(records[0], "ecef") == pytest.approx(6.0, abs=1e-6)
    # 车头朝东 (heading=90°): 北向速度在侧向, 前向为 0
    assert tool.forward_speed(records[1], "ecef") == pytest.approx(0.0, abs=1e-6)


def test_truth_tool_drops_duplicate_epochs_keeping_last():
    tool = _load_truth_tool()
    record = tool.TruthRecord(
        timestamp=100.0, week=2046, sow=1.0,
        velocity=np.array([1.0, 0.0, 0.0]), rpy=np.zeros(3))
    newer = tool.TruthRecord(
        timestamp=100.0, week=2046, sow=1.0,
        velocity=np.array([2.0, 0.0, 0.0]), rpy=np.zeros(3))
    third = tool.TruthRecord(
        timestamp=101.0, week=2046, sow=2.0,
        velocity=np.array([3.0, 0.0, 0.0]), rpy=np.zeros(3))

    times, speeds = tool.build_series([record, newer, third])
    np.testing.assert_allclose(times, [100.0, 101.0])
    np.testing.assert_allclose(speeds, [2.0, 3.0])   # 重复历元保留最后一条
