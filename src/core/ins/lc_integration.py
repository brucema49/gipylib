"""松组合导航集成 (GVINS 风格 IMU 消费 + 主循环)。

参考:
- tools/GVINS/estimator/src/estimator_node.cpp process() (IMU 跨 GNSS 时刻线性插值)
- KF-GINS newImuProcess (imupre/imucur/pending_gnss 结构)
- ignav postpos.cc (NHC/ZUPT/ZARU per-IMU 触发 + decimation)

主循环 (每个新 IMU 到来时):
  1. 检查 pending_gnss 队头:
     - 若 gnss.t < cur.t: 防御性直接量测更新 (过期 GNSS)
     - rate payload: 若 cur.t <= gnss.t <= imu.t，线性插值到 gnss.t
     - increment payload: 按 KF-GINS 规则切分当前原始增量或在端点更新
       time_update(head), 触发 GNSS 量测更新 + 反馈, 再推进 tail
     - 若 gnss.t > imu.t: 留给后续 IMU, 跳出循环
  2. 推进当前 IMU: imupre←cur, imucur←imu, time_update(imu)
  3. 约束更新: NHC/ZUPT/ZARU/里程计 (per-IMU, decimation 控制, 互斥)

GNSS 由 add_gnss 入队, 不直接触发更新 (等 IMU 跨越 gnss.t 时触发)。
NHC/ZUPT/ZARU/里程计 由 IMU 触发 (decimation), 不依赖 GNSS。
里程计由 add_odometer 入队, 由约束管理器按时间戳在最近 IMU 历元消费,
因此里程计频率不需要等于 IMU 频率。
"""
import collections
import dataclasses
import logging
import math
from typing import Optional

import numpy as np

from src.core.data_types import (
    GnssSolution,
    ImuMeasurement,
    IncrementImuData,
    OdometerMeasurement,
)
from src.core.ins.interpolator import (
    imu_interpolate_linear,
    split_increment_at_gnss,
)
from src.core.motion.decimation_counter import DecimationCounter
from src.core.motion.motion_manager import MotionConstraintManager
from src.core.time_utils import unix_to_gpst

logger = logging.getLogger(__name__)

# 兼容旧导入路径: 计数器实现已迁到 src/core/motion/decimation_counter.py
_DecimationCounter = DecimationCounter


class LcIntegration:
    """松组合导航集成 (GVINS 风格 IMU 消费 + 单滤波 EKF 主循环)。

    NHC/ZUPT/ZARU 作为可选约束, per-IMU 触发 (decimation 控制):
      - 静态 (StaticDetect): ZUPT + ZARU (互斥于 NHC)
      - 运动: NHC (需非剧烈转弯)
    """

    def __init__(self, estimator, config: dict, output_callback=None):
        self.est = estimator
        self._output_callback = output_callback
        ins_cfg = config.get("ins", {})
        # NHC/ZUPT/ZARU 的使能开关、decimation、静态检测、互斥调度、残差输出、
        # 抗差接入全部收敛到 MotionConstraintManager（与紧组合共用同一份实现）。
        self.motion = MotionConstraintManager(
            config, nhc_warmup=int(ins_cfg.get("nhc_warmup", 1)))
        self.motion.open()
        self.motion.initialize_estimator(estimator)
        ext_cfg = (config or {}).get("vehicle_extrinsics", {}) or {}
        self._gnss_health_window_s = float(
            ext_cfg.get("gnss_health_window_s", 2.0))
        # 兼容旧命名的只读视图
        self.nhc_enable = self.motion.nhc_enable
        self.zupt_enable = self.motion.zupt_enable
        self.zaru_enable = self.motion.zaru_enable
        self._static_detect = self.motion.detector
        self._constraints = self.motion.constraints

        self.imupre: Optional[ImuMeasurement] = None
        self.imucur: Optional[ImuMeasurement] = None
        self.pending_gnss: collections.deque = collections.deque()
        # 位置差分速度: 当 GNSS 无速度输出 (如 RTK) 时, 用相邻位置差分计算速度
        # vel = (pos_cur - pos_prev) / dt, vel_sd = sqrt(2) * pos_sigma / dt
        self._prev_gnss_pos: Optional[np.ndarray] = None
        self._prev_gnss_ts: Optional[float] = None
        self._prev_gnss_sow: Optional[float] = None
        self._pos_diff_vel_std = float(ins_cfg.get("pos_diff_vel_std", 0.5))
        self._position_diff_velocity_update = bool(
            ins_cfg.get("position_diff_velocity_update", True))
        # Qins 跟踪 (与 ignav outins 一致):
        #   2 = mech + propagate (time_update only)
        #   3 = LC update (GNSS meas_update 或约束触发)
        # add_imu 开始时置 2, _apply_gnss_update / _apply_constraints 触发后置 3,
        # 末尾 time_update(imu) 不重置 (保留本历元量测更新标记)
        self.last_qins: int = 2
        # Updated only when an EKF GNSS measurement actually reaches Joseph.
        self.last_gnss_update_time: float | None = None
        self._last_gnss_update_accepted = False
        # NHC warmup: 动态初始化后需等待首次 GNSS 量测更新修正 yaw, 再启用 NHC
        # (与 TcIntegration._nhc_warmup 一致, 默认 1 = 至少 1 次 GNSS 更新后启用)
        self._meas_count: int = 0
        self.last_split_action: str | None = None
        self.last_split_ratio: float | None = None
        # 输入数据形式与机械编排处理形式独立：目前 LC 可将 rate 输入
        # 逐区间转为增量处理；TC 的同一接口由配置加载器保留给后续分支。
        self._imu_data_process_form = str(
            ins_cfg.get("imu_data_process_form", "rate")
        ).lower()

    def close(self) -> None:
        """Release motion, road-map and residual resources for this run."""
        self.motion.close()

    def _emit_output(self, qins: int) -> None:
        """Emit a state at an exact fusion boundary when a stream is attached."""
        if self._output_callback is not None:
            self._output_callback(self.est.state, self.est.P, qins)
        else:
            self._step_road_display(
                gnss_updated=bool(getattr(
                    self, "_last_gnss_update_accepted", False)))
        self._last_gnss_update_accepted = False

    def _step_road_display(self, *, gnss_updated: bool) -> None:
        """Run the read-only final-state matcher after output publication."""
        display = getattr(getattr(self, "motion", None), "road_display", None)
        if display is None or getattr(self, "est", None) is None:
            return
        step = getattr(display, "step", None)
        if step is None:
            return
        try:
            step(
                self.est.state,
                self.est.P,
                getattr(self.est, "si", None),
                gnss_updated=bool(gnss_updated),
            )
        except Exception as exc:
            logger.warning("LC road display step skipped: %s", exc)

    def add_imu(self, imu: ImuMeasurement) -> None:
        """按 payload 类型消费 IMU，并检查 GNSS 队头时间戳。

        - imu.t < gnss.t: 直接机械编排 (无 GNSS 触发)
        - imu.t >= gnss.t 且 cur.t <= gnss.t:
          1) 线性插值到 gnss.t
          2) time_update(interp) 推进 dt_1 = gnss.t - cur.t
          3) meas_update_pos/vel(gnss) + feedback 触发融合
          4) 弹出 gnss, 循环处理后续 GNSS (多 GNSS 同区间)
          5) cur ← interp, 继续用当前 imu 推进 dt_2 = imu.t - gnss.t

        参考: tools/GVINS/estimator/src/estimator_node.cpp process() lines 338-378
        """
        if imu.is_increment():
            self._add_increment_imu(imu)
            return
        if self._imu_data_process_form == "increment":
            self._add_rate_as_increment_imu(imu)
            return

        if self.imucur is None:
            self.imucur = imu
            self.motion.push_imu(imu)
            self.last_qins = 2
            return

        self.last_qins = 2  # 默认: 仅机械编排 + 协方差传播

        cur = self.imucur  # 当前已推进到的 IMU

        # 1. 处理所有落入 [cur.t, imu.t] 区间的 GNSS (GVINS 风格插值触发)
        while self.pending_gnss:
            gnss = self.pending_gnss[0]
            t_gnss = gnss.timestamp

            if t_gnss < cur.timestamp:
                # GNSS 已过期 (比 cur 还早): 防御性直接量测更新
                # (Logger 按时间顺序喂入, 理论上不应发生)
                logger.debug(
                    f"过期 GNSS t={t_gnss:.6f} < cur.t={cur.timestamp:.6f}, "
                    f"直接量测更新"
                )
                self._apply_gnss_update(gnss)
                self._emit_output(3)
                self.last_qins = 2
                self.pending_gnss.popleft()
                continue

            if t_gnss > imu.timestamp:
                # GNSS 在当前 IMU 之后: 留给后续 IMU 处理
                break

            # cur.t <= t_gnss <= imu.t: GVINS 风格插值触发
            if t_gnss == cur.timestamp:
                # GNSS 恰好对齐 cur: 无需插值, 直接触发
                interp = cur
            else:
                # 线性插值到 t_gnss
                interp = imu_interpolate_linear(cur, imu, t_gnss)
                if interp is None:
                    break
                # 推进 dt_1 = t_gnss - cur.t
                self.imupre = cur
                self.imucur = interp
                self.est.time_update(interp)
                self.motion.push_imu(interp)
                self._apply_constraints(interp)

                # 触发 GNSS 量测更新 + 反馈
                self._apply_gnss_update(gnss)
                self._emit_output(3)
                self.last_qins = 2
                self.pending_gnss.popleft()
                cur = interp  # 后续 GNSS 从 interp 时刻继续

        # 2. 推进当前 IMU (dt = imu.t - cur.t)
        self.imupre = cur
        self.imucur = imu
        self.est.time_update(imu)
        self.motion.push_imu(imu)
        self._apply_constraints(imu)

    def _add_rate_as_increment_imu(self, imu: ImuMeasurement) -> None:
        """Process a rate input as a current-sample increment for LC only.

        The rate parser remains lossless.  At the LC propagation boundary, the
        current rate is integrated over ``current.t - previous.t`` so the
        native-increment path can apply the same KF-GINS head/update/tail
        splitting rule.  A rate input is never written back as a mutated
        payload, and native increments never enter the rate path.
        """
        if not imu.is_rate():
            raise TypeError("rate-to-increment processing requires rate IMU input")
        if self.imucur is None:
            self.imucur = imu
            self.motion.push_imu(imu)
            self.last_qins = 2
            self.last_split_action = "none"
            self.last_split_ratio = None
            return

        previous = self.imucur
        dt = imu.timestamp - previous.timestamp
        if dt <= 0.0:
            raise ValueError("rate IMU timestamps must be strictly increasing")
        if previous.is_increment():
            previous_sow = previous.increment_view().sow
        elif previous.is_rate():
            _, previous_sow = unix_to_gpst(previous.timestamp)
            # The first rate sample is only a time boundary.  Its dummy
            # payload is never mechanically propagated.
            previous = ImuMeasurement(
                timestamp=previous.timestamp,
                week=previous.week,
                payload=IncrementImuData(
                    dtheta=np.zeros(3), dvel=np.zeros(3), dt=dt,
                    sow=previous_sow,
                ),
            )
        else:
            raise TypeError("unsupported previous IMU payload")

        rate = imu.rate_view()
        current = ImuMeasurement(
            timestamp=imu.timestamp,
            week=imu.week,
            payload=IncrementImuData(
                dtheta=rate.gyro * dt,
                dvel=rate.accel * dt,
                dt=dt,
                # Build from the previous boundary so span and propagation dt
                # remain exactly identical despite Unix timestamp round-off.
                sow=previous_sow + dt,
            ),
        )
        self.imucur = previous
        self._add_increment_imu(current, allow_derived_gnss_sow=True)

    def _add_increment_imu(
            self,
            imu: ImuMeasurement,
            *,
            allow_derived_gnss_sow: bool = False,
    ) -> None:
        """Consume a native increment sample with KF-GINS boundary handling."""
        if self.imucur is None:
            self.imucur = imu
            self.motion.push_imu(imu)
            self.last_qins = 2
            self.last_split_action = "none"
            self.last_split_ratio = None
            return
        if not self.imucur.is_increment():
            raise TypeError("rate and increment IMU samples cannot be mixed")

        self.last_qins = 2
        self.last_split_action = "none"
        self.last_split_ratio = None
        cur = self.imucur
        segment_current = imu
        current_propagated = False

        while self.pending_gnss:
            gnss = self.pending_gnss[0]
            if gnss.source_sow is None:
                if not allow_derived_gnss_sow:
                    raise ValueError("increment LC requires GNSS source_sow")
                _, gnss_sow = unix_to_gpst(gnss.timestamp)
            else:
                gnss_sow = float(gnss.source_sow)
            prev_sow = cur.increment_view().sow
            current_sow = segment_current.increment_view().sow

            if gnss_sow < prev_sow:
                logger.debug(
                    "过期增量 GNSS sow=%.9f < cur.sow=%.9f, 直接量测更新",
                    gnss_sow, prev_sow,
                )
                self._apply_gnss_update(gnss)
                self._emit_output(3)
                self.last_qins = 2
                self.pending_gnss.popleft()
                continue
            if gnss_sow > current_sow:
                break

            action, head, tail = split_increment_at_gnss(
                cur, segment_current, gnss_sow
            )
            self.last_split_action = action
            if action == "previous":
                self._apply_gnss_update(gnss)
                self._emit_output(3)
                self.last_qins = 2
                self.pending_gnss.popleft()
                continue

            if action == "current":
                self.imupre = cur
                self.imucur = segment_current
                self.est.time_update(segment_current)
                self.motion.push_imu(segment_current)
                self._apply_constraints(segment_current)
                self._apply_gnss_update(gnss)
                self._emit_output(3)
                self.last_qins = 2
                self.pending_gnss.popleft()
                cur = segment_current
                current_propagated = True
                continue

            if action == "split":
                self.last_split_ratio = float(
                    head.increment_view().dt
                    / segment_current.increment_view().dt
                )
                self.imupre = cur
                self.imucur = head
                self.est.time_update(head)
                self.motion.push_imu(head)
                self._apply_constraints(head)
                self._apply_gnss_update(gnss)
                self._emit_output(3)
                self.last_qins = 2
                self.pending_gnss.popleft()
                cur = head
                segment_current = tail
                continue

            # ``outside`` is handled by the endpoint checks above; keep the
            # queue intact if a malformed ordering reaches this point.
            break

        if not current_propagated and segment_current.timestamp > cur.timestamp:
            self.imupre = cur
            self.imucur = segment_current
            self.est.time_update(segment_current)
            self.motion.push_imu(segment_current)
            self._apply_constraints(segment_current)

    def add_gnss(self, gnss: GnssSolution) -> None:
        """添加 GNSS: append 到 pending_gnss deque。"""
        self.pending_gnss.append(gnss)

    def add_odometer(self, odometer: OdometerMeasurement) -> None:
        """添加里程计观测: 交给约束管理器按时间戳消费。

        里程计与 IMU 频率无关，不需要像 GNSS 那样插值到历元边界：
        观测进入 ``MotionConstraintManager`` 的队列后，由后续第一个
        ``imu.timestamp >= odometer.timestamp`` 的 IMU 历元（含 GVINS 插值
        历元）取用——车载里程计的速度在 10~100 ms 内变化远小于其噪声。
        """
        self.motion.push_odometer(odometer)

    def _apply_gnss_update(self, gnss: GnssSolution) -> None:
        """应用 GNSS 位置/速度量测更新 + 反馈。

        当 GNSS 无速度输出 (如 RTK) 时, 用位置差分计算速度:
          vel = (pos_cur - pos_prev) / dt
        位置差分速度噪声: sqrt(2) * pos_sigma / dt, 不小于 pos_diff_vel_std。
        """
        previous_update = getattr(self.est, "last_meas_update_diag", None)
        self.est.meas_update_pos(gnss)

        # 速度量测更新: 优先使用 GNSS 速度, 但 RTK 的 vel_sd 可能极大 (20+ m/s)
        # 导致 K≈0。当 vel_sd 过大时, 用位置差分速度替代 (sigma 更可靠)。
        vel_for_update = gnss.velocity
        vel_sd_for_update = gnss.vel_sd
        use_pos_diff = False
        if vel_for_update is not None and vel_sd_for_update is not None:
            max_sd = float(np.max(vel_sd_for_update))
            if max_sd > 2.0:  # RTK vel_sd 不可靠, 用位置差分替代
                use_pos_diff = True

        if (self._position_diff_velocity_update
                and (vel_for_update is None or use_pos_diff)
                and self._prev_gnss_pos is not None):
            if (gnss.source_sow is not None
                    and self._prev_gnss_sow is not None):
                dt = gnss.source_sow - self._prev_gnss_sow
            else:
                dt = gnss.timestamp - self._prev_gnss_ts
            if dt > 0.5:  # 仅在合理时间间隔内计算 (避免 GNSS 中断后差分)
                vel_diff = (gnss.position - self._prev_gnss_pos) / dt
                vel_for_update = vel_diff
                # 位置差分速度 sigma (per-axis): sqrt(2) * pos_sd[i] / dt
                if gnss.sd is not None:
                    pos_sd = gnss.sd
                else:
                    pos_sd = np.full(3, 1.0)
                vel_sd_arr = np.maximum(
                    math.sqrt(2) * pos_sd / dt,
                    self._pos_diff_vel_std)
                vel_sd_for_update = vel_sd_arr

        if vel_for_update is not None:
            # 构造带速度的 GnssSolution 副本 (避免修改原对象)
            gnss_with_vel = dataclasses.replace(gnss)
            gnss_with_vel.velocity = vel_for_update
            gnss_with_vel.vel_sd = vel_sd_for_update
            self.est.meas_update_vel(gnss_with_vel)

        self.est.feedback()
        has_update_diag = hasattr(self.est, "last_meas_update_diag")
        gnss_updated = (
            not has_update_diag
            or getattr(self.est, "last_meas_update_diag", None)
            is not previous_update
        )
        self._last_gnss_update_accepted = bool(gnss_updated)
        if gnss_updated:
            self.last_gnss_update_time = float(gnss.timestamp)
            setter = getattr(
                getattr(self, "motion", None),
                "set_last_gnss_update_time", None)
            if setter is not None:
                setter(self.last_gnss_update_time)
        self.last_qins = 3  # LC 量测更新完成
        self._meas_count += 1  # NHC warmup: 计数 GNSS 量测更新

        # 缓存当前 GNSS 位置供下次位置差分
        self._prev_gnss_pos = gnss.position.copy()
        self._prev_gnss_ts = gnss.timestamp
        self._prev_gnss_sow = gnss.source_sow

    def _apply_constraints(self, imu: ImuMeasurement) -> None:
        """NHC/ZUPT/ZARU 约束更新 (per-IMU, decimation, 互斥)。

        调度逻辑已抽出到 ``MotionConstraintManager``（与紧组合 ``TcIntegration``
        共用同一份实现），这里只负责调用后的反馈与状态标记。
        """
        last_gnss = getattr(self, "last_gnss_update_time", None)
        gnss_health = (last_gnss is not None
                       and 0.0 <= float(imu.timestamp) - last_gnss
                       <= self._gnss_health_window_s)
        applied = self.motion.apply_constraints(
            imu, self.est, meas_count=self._meas_count,
            gnss_health=gnss_health)

        if applied:
            self.est.feedback()
            self.last_qins = 3  # 约束量测更新完成

        apply_road = getattr(self.motion, "apply_road_constraints", None)
        road_applied = False
        if apply_road is not None:
            road_applied = bool(apply_road(
                imu, self.est, meas_count=self._meas_count))
        if road_applied:
            self.est.feedback()
            self.last_qins = 3  # 道路约束独立反馈
