"""运动约束管理器（松紧组合共用）。

把原先在 ``LcIntegration._apply_constraints`` 与 ``TcIntegration._apply_constraints``
里**逐字重复两份**的调度逻辑抽到一处：使能开关、decimation、静态检测、互斥选择、
NHC warmup、残差记录、抗差接入、里程计时间戳队列。

约束算法本身仍在 ``src/core/ins/constraints.py``（``Constraints``），
零速检测仍在 ``src/core/ins/static_detect.py``（``StaticDetect``），本模块只负责编排。

里程计与 IMU **频率解耦**：``push_odometer`` 只把观测放进按时间戳排序的队列，
每个 IMU 历元（含 GVINS 插值出来的历元）消费"不晚于该历元的最新一条"。
因此 100 Hz 与 IMU 同频、10 Hz、1 Hz 的里程计走同一条路径，不需要重采样。

用法::

    self.motion = MotionConstraintManager(config, nhc_warmup=30)
    ...
    self.motion.push_imu(imu)
    self.motion.push_odometer(odo)
    if self.motion.apply_constraints(imu, self.est, meas_count=self._meas_count):
        self.est.feedback()
        self.last_qins = 3
"""
from __future__ import annotations

import collections
import logging

import numpy as np

from src.core.data_types import ImuMeasurement, OdometerMeasurement
from src.core.ins.constraints import Constraints
from src.core.ins.static_detect import StaticDetect
from src.core.motion.decimation_counter import DecimationCounter
from src.core.motion.motion_residuals import (
    ConstraintResidualLog,
    ConstraintResidualSnapshot,
    standardized_residual,
)
from src.core.robust.robust_estimator import build_robust_estimator

logger = logging.getLogger(__name__)

# 里程计队列上限：里程计文件远长于 IMU（或 IMU 提前结束时）防止无界增长。
# 超限时丢弃最旧的样本——最旧样本本来也会被"最新一条"规则out掉。
_ODOMETER_QUEUE_LIMIT = 2000


class MotionConstraintManager:
    """运动约束管理器（松紧组合共用）。

    互斥逻辑 (参考 ignav postpos.cc, skills/NHC_ZUPT.md §3):
        静态 → ZUPT (+ ZARU)
        运动 → NHC + 里程计

    NHC 与里程计不互斥: 两者约束同一条 v^v 的不同分量（NHC 取侧向/垂向，
    里程计取前向），同时施加不会互相压制。静态时跳过里程计——零速已由
    ZUPT 以更小的 σ 覆盖，重复约束只会让同一条信息被计两次。

    Args:
        config: 完整配置字典（读 ``ins`` 段与 ``robust`` 段）
        nhc_warmup: 至少经过多少次 GNSS 量测更新后才施加 NHC
            （LC 默认 1，TC 默认 30；等待航向收敛）
    """

    def __init__(self, config: dict, *, nhc_warmup: int = 1):
        ins_cfg = (config or {}).get("ins", {}) or {}
        self.nhc_enable = int(ins_cfg.get("nhc_enable", 0))
        self.zupt_enable = int(ins_cfg.get("zupt_enable", 0))
        self.zaru_enable = int(ins_cfg.get("zaru_enable", 0))
        self.odometer_enable = int(ins_cfg.get("odometer_enable", 0))
        # 里程计预热: 默认 1 次 GNSS 更新后才施加 (与 NHC 一致), 避免用
        # 未收敛的初始速度场把里程计观测"吸收"进错误的状态
        self.odometer_warmup = int(ins_cfg.get("odometer_warmup", 1))
        # 里程计观测的最大可用时延: 超过即丢弃。里程计文件可能早于 IMU
        # (或 IMU 中断后突然追赶), 若把几百秒前保存的车速当成当前观测,
        # 会以很小的 R 污染速度状态。默认 2 s 兼容 1 Hz 里程计。
        self.odometer_max_age_s = float(ins_cfg.get("odometer_max_age_s", 2.0))
        self.nhc_warmup = int(nhc_warmup)

        self._nhc_counter = DecimationCounter(
            int(ins_cfg.get("nhc_decimation", 1)))
        self._zupt_counter = DecimationCounter(
            int(ins_cfg.get("zupt_min_count", 15)))
        self._zaru_counter = DecimationCounter(
            int(ins_cfg.get("zaru_min_count", 100)))
        self._odometer_counter = DecimationCounter(
            # 里程计用"周期"语义: odometer_decimation=1 表示每个 IMU 历元都施加。
            # DecimationCounter 复刻 ignav 的 `nc++ > n` 判据 (n=0 时每历元触发),
            # 因此这里减 1; NHC/ZUPT/ZARU 保持各自既有语义不变。
            int(ins_cfg.get("odometer_decimation", 1)) - 1)

        # 算法层（本模块只编排，不含公式）
        self.detector = StaticDetect(config)
        self.constraints = Constraints(config)

        # 残差输出（默认关闭）+ 抗差估计（默认关闭）
        self.residuals = ConstraintResidualLog(config)
        self.robust = build_robust_estimator(config)

        # 里程计待消费队列（按时间戳升序；由 formator 保证输入有序）
        self.pending_odometers: collections.deque = collections.deque()

        self.applied_counts = {"nhc": 0, "zupt": 0, "zaru": 0, "odometer": 0}
        self.static_count = 0
        self.detect_count = 0

    # ---- 状态查询 ----

    @property
    def enabled(self) -> bool:
        return bool(self.nhc_enable or self.zupt_enable or self.zaru_enable
                    or self.odometer_enable)

    def open(self) -> None:
        """打开可选的残差转储文件。"""
        self.residuals.open()

    def close(self) -> None:
        self.residuals.close()

    # ---- IMU 侧 ----

    def push_imu(self, imu: ImuMeasurement) -> None:
        """把 IMU 样本喂给零速检测滑动窗口。"""
        self.detector.push(imu)

    def push_odometer(self, odometer: OdometerMeasurement | None) -> None:
        """把一条里程计观测放入待消费队列（不做时间对齐、不做重采样）。"""
        if odometer is None or not self.odometer_enable:
            return
        self.pending_odometers.append(odometer)
        while len(self.pending_odometers) > _ODOMETER_QUEUE_LIMIT:
            self.pending_odometers.popleft()

    def _pop_odometer(self, timestamp: float) -> OdometerMeasurement | None:
        """取出不晚于 ``timestamp`` 的最新一条里程计观测，丢弃更旧的。

        里程计频率高于 IMU 时，同一 IMU 历元内会积压多条；只保留最新的
        一条（最接近该历元的车速），旧样本不再有信息增量。

        若最新一条仍然比 ``timestamp`` 早得超过 ``odometer_max_age_s``，
        说明输入流已远离当前解算时刻（例如里程计文件起点远早于 IMU 起点，
        或 IMU 中断后追赶），此时返回 None，避免把过期车速当成观测。
        """
        latest = None
        while (self.pending_odometers
               and self.pending_odometers[0].timestamp <= timestamp):
            latest = self.pending_odometers.popleft()
        if (latest is None
                or latest.timestamp < timestamp - self.odometer_max_age_s):
            return None
        return latest

    def apply_constraints(self, imu: ImuMeasurement, estimator,
                          *, meas_count: int = 0) -> bool:
        """对当前 IMU 历元应用约束，返回是否执行了更新。

        返回 True 时调用方负责 ``estimator.feedback()``（约束层不做反馈，
        与 skills/NHC_ZUPT.md §7.3 一致）。
        """
        if not self.enabled:
            return False

        state = estimator.state
        timestamp = float(getattr(imu, "timestamp", 0.0) or 0.0)

        # 静止判据 = IMU 窗口检验 AND 速度判据 (NHC_ZUPT.md §2.4)
        is_static = bool(self.detector.detect(state.pos_e, state.vel_e))
        self.detect_count += 1
        self.static_count += 1 if is_static else 0

        # 里程计按时间戳消费: 静态历元的观测直接丢弃 (零速已由 ZUPT 覆盖),
        # 避免它们在队列里积压到下一个运动历元被"过期使用"。
        odometer = None
        if self.odometer_enable:
            odometer = self._pop_odometer(timestamp)
            if is_static:
                odometer = None

        applied = False
        if is_static:
            if self.zupt_enable and self._zupt_counter.should_trigger():
                applied |= self._inject(
                    "zupt", estimator, timestamp,
                    lambda est: self.constraints.build_zupt(est))
            if self.zaru_enable and self._zaru_counter.should_trigger():
                applied |= self._inject(
                    "zaru", estimator, timestamp,
                    lambda est: self.constraints.build_zaru(est, imu))
        else:
            if (odometer is not None
                    and meas_count >= self.odometer_warmup
                    and self._odometer_counter.should_trigger()):
                applied |= self._inject(
                    "odometer", estimator, timestamp,
                    lambda est: self.constraints.build_odometer(
                        est, imu, odometer))
            if (self.nhc_enable and self._nhc_counter.should_trigger()
                    and meas_count >= self.nhc_warmup):
                applied |= self._inject(
                    "nhc", estimator, timestamp,
                    lambda est: self.constraints.build_nhc(est, imu))
        return applied

    # ---- 内部: 单次伪量测注入 ----

    def _inject(self, source: str, estimator, timestamp: float, build) -> bool:
        """构造 → (抗差) → joseph_update → 残差记录。"""
        built = build(estimator)
        if built is None:
            return False
        Z, H, R = built
        Z = np.asarray(Z, dtype=np.float64)
        if Z.size == 0:
            return False

        x_prior = estimator.x.copy()
        P_prior = estimator.P.copy()
        innov = Z - H @ x_prior

        R_used = R
        std_res = None
        if self.robust is not None and self.robust.applies_to(source):
            R_used = self.robust.adjust_R(innov, H, R, P_prior, source)
            std_res = standardized_residual(innov, H, R, P_prior)
        elif self.residuals.enabled:
            std_res = standardized_residual(innov, H, R, P_prior)

        estimator.joseph_update(Z, H, R_used, update_kind=source,
                                update_timestamp=timestamp)

        self.applied_counts[source] = self.applied_counts.get(source, 0) + 1
        if self.residuals.enabled:
            dx = estimator.x - x_prior
            self.residuals.record(ConstraintResidualSnapshot(
                timestamp=timestamp,
                source=source,
                v_prior=innov,
                H=np.asarray(H).copy(),
                R=np.asarray(R).copy(),
                P_prior=P_prior,
                x_prior=x_prior,
                v_posterior=innov - H @ dx,
                P_posterior=estimator.P.copy(),
                x_posterior=estimator.x.copy(),
                R_used=None if R_used is R else np.asarray(R_used).copy(),
                std_res=std_res,
                info={"n_obs": int(Z.size)},
            ))
        return True
