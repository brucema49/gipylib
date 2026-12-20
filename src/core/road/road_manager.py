"""道路观测采样与提交。每个 LC/TC 解算实例独享一套导航时钟。

匹配提供方在采样到期时同步返回当前 MatchResult 及同版本 RoadGraph。
这里生成物理观测，消费方执行滤波后用 commit 确认实际接受的行。
"""
from __future__ import annotations

from collections import deque
import math
from typing import Callable, Literal, Optional

import numpy as np

from src.core.ins.constraints import _build_R_b_v
from src.core.ins.earth_param import cal_Ce2n, ecef2llh, llh2ecef
from .road_config import RoadConfig
from .road_geometry import RoadFrame
from .road_types import (
    MatchResult, RoadEpochContext, RoadGraph, RoadMeasurement, RoadRow,
)

MatchProvider = Callable[[RoadEpochContext], Optional[tuple[MatchResult, RoadGraph]]]
_TIME_EPS = 1e-6
_ESTIMATED_WIDTH_REASON = "lateral:estimated_width"


def _positive_width(value: float | None) -> float | None:
    if value is None or not math.isfinite(value) or value <= 0:
        return None
    return float(value)


def _allows_conservative_width_estimate(tags: object) -> bool:
    if not hasattr(tags, "get"):
        return False
    highway = str(tags.get("highway", "")).strip().lower()
    oneway = str(tags.get("oneway", "")).strip().lower()
    return highway in {"unclassified", "residential"} and oneway == "no"


class RoadConstraintManager:
    def __init__(
        self, config: RoadConfig, *, mode: Literal["lc", "tc"] = "lc",
        match_provider: MatchProvider | None = None,
    ):
        self.config = config
        self.warmup = config.warmup_tc if mode == "tc" else config.warmup_lc
        self.match_provider = match_provider
        self._closed = False
        self.reset("init")

    def open(self) -> None:
        self._closed = False

    def reset(self, reason: str) -> None:
        """新解算或回放重启。普通断档与切图只中断连续匹配。"""
        self._generation: int | None = None
        self._last_epoch: float | None = None
        self._last_sample: float | None = None
        self._distance = 0.0
        self._last_speed = 0.0
        self._last_motion_valid = False
        self._used: dict[RoadRow, tuple[float, float]] = {}
        self._pending: RoadMeasurement | None = None
        self._snapshot_id: str | None = None
        self._turn_history: deque[tuple[float, float, float]] = deque()
        self._turn_window_start: float | None = None
        self._turn_window_ready = False
        self._turn_angle_deg = 0.0
        self._yaw_rate_deg_s: float | None = None
        self._heading_diff_deg: float | None = None
        self._heading_blocked = False
        self._heading_block_reasons: set[str] = set()
        self._straight_samples = 0
        self._clear_streaks()

    def _clear_streaks(self) -> None:
        self._road_streak = 0
        self._direction_streak = 0
        self._straight_samples = 0

    def _reset_turn_window(self, timestamp: float | None = None) -> None:
        """清空机械转角历史；反馈后的名义航向不会进入该历史。"""
        self._turn_history.clear()
        self._turn_window_start = timestamp
        self._turn_window_ready = False
        self._turn_angle_deg = 0.0
        self._yaw_rate_deg_s = None
        self._heading_diff_deg = None
        self._heading_blocked = False
        self._heading_block_reasons.clear()
        self._straight_samples = 0

    def _advance_turn_window(
        self, context: RoadEpochContext, speed: float, dt: float | None,
        *, moving_forward: bool,
    ) -> None:
        """按真实传播时间积分补偿后的车体偏航速率。

        这里故意不比较相邻 ``C_b_e``：该矩阵可能已经包含道路/GNSS/普通
        运动约束反馈，直接相减会把反馈跳变伪装成车辆转角。每个成功传播
        历元只消费一次，``dt`` 由导航时间给出，因此拆分 IMU 段不会重复
        积分。
        """
        rotation = _build_R_b_v(*context.imu_angle)
        raw_yaw_rate = float(rotation[2] @ context.gyro_rad_s)
        self._yaw_rate_deg_s = (
            math.degrees(raw_yaw_rate) if math.isfinite(raw_yaw_rate) else None
        )
        if not moving_forward or context.is_static or speed < self.config.min_speed_mps:
            self._reset_turn_window(context.timestamp)
            return

        if self._turn_window_start is None:
            self._turn_window_start = context.timestamp
        if dt is not None and dt > 0 and self._yaw_rate_deg_s is not None:
            delta_deg = abs(self._yaw_rate_deg_s) * dt
            if math.isfinite(delta_deg):
                self._turn_history.append(
                    (context.timestamp - dt, context.timestamp, delta_deg)
                )

        cutoff = context.timestamp - self.config.turn_window_s
        retained: deque[tuple[float, float, float]] = deque()
        for start, end, delta_deg in self._turn_history:
            if end <= cutoff:
                continue
            if start < cutoff < end:
                fraction = (end - cutoff) / (end - start)
                retained.append((cutoff, end, delta_deg * fraction))
            else:
                retained.append((start, end, delta_deg))
        self._turn_history = retained
        self._turn_angle_deg = sum(delta for _, _, delta in self._turn_history)
        self._turn_window_ready = (
            context.timestamp - self._turn_window_start + _TIME_EPS
            >= self.config.turn_window_s
        )

        if self.config.heading_enable:
            trigger_reasons: set[str] = set()
            if (self._yaw_rate_deg_s is None
                    or abs(self._yaw_rate_deg_s) >= self.config.max_yaw_rate_deg_s):
                trigger_reasons.add("heading:yaw_rate")
            if self._turn_angle_deg >= self.config.max_turn_angle_deg:
                trigger_reasons.add("heading:turn_angle")
            if trigger_reasons:
                self._heading_blocked = True
                self._heading_block_reasons.update(trigger_reasons)
                self._straight_samples = 0

    def close(self) -> None:
        self.reset("close")
        self._closed = True

    def sample(self, context: RoadEpochContext) -> RoadMeasurement | None:
        """按传播时间采样。迟到、重复和未到期的历元不调用匹配器。"""
        if self._closed or not self.config.enabled:
            return None
        t = context.timestamp
        if not math.isfinite(t):
            raise ValueError("road epoch timestamp must be finite")
        if self._generation is not None and context.generation < self._generation:
            return None
        if self._generation != context.generation:
            self.reset("generation")
            self._generation = context.generation
        if self._last_epoch is not None and t <= self._last_epoch:
            return None

        self._pending = None
        lat, lon, _ = ecef2llh(context.pos_e)
        ned = cal_Ce2n(lat, lon)
        speed = float(np.linalg.norm(ned[:2] @ context.vel_e))
        if not math.isfinite(speed):
            raise ValueError("road epoch speed must be finite")
        rotation = _build_R_b_v(*context.imu_angle)
        forward_e = context.C_b_e @ rotation[0]
        moving_forward = (
            not context.is_static
            and speed >= self.config.min_speed_mps
            and float(forward_e @ context.vel_e) > 0
        )
        previous_epoch = self._last_epoch
        dt = None if previous_epoch is None else t - previous_epoch
        if dt is not None:
            if dt > self.config.max_gap_s:
                self._clear_streaks()
                self._reset_turn_window(t)
                dt = None
            elif self._last_motion_valid and moving_forward:
                self._distance += 0.5 * (self._last_speed + speed) * dt
        turn_dt = dt
        if moving_forward and not self._last_motion_valid and dt is not None:
            self._reset_turn_window(t)
            turn_dt = None
        elif not moving_forward:
            turn_dt = None
        self._advance_turn_window(
            context, speed, turn_dt, moving_forward=moving_forward
        )
        self._last_speed = speed if moving_forward else 0.0
        self._last_motion_valid = moving_forward
        self._last_epoch = t
        if context.is_static or speed < self.config.min_speed_mps:
            self._clear_streaks()
            self._reset_turn_window(t)
        if (self._last_sample is not None
                and t - self._last_sample + _TIME_EPS < self.config.match_interval_s):
            return None
        self._last_sample = t
        if context.is_static:
            return self._empty(context, "static")
        provided = self.match_provider(context) if self.match_provider else None
        if provided is None:
            return self._empty(context, "no_map")
        match, graph = provided
        if match.timestamp != t:
            return self._empty(context, "epoch_mismatch")
        if not match.snapshot_id or match.snapshot_id != graph.snapshot_id or (
            self.config.snapshot_id and match.snapshot_id != self.config.snapshot_id
        ):
            return self._empty(context, "snapshot_mismatch")
        if match.snapshot_id != self._snapshot_id:
            previous_snapshot = self._snapshot_id
            self._clear_streaks()
            if previous_snapshot is not None:
                self._reset_turn_window(t)
                self._advance_turn_window(
                    context, speed, None, moving_forward=moving_forward
                )
            self._snapshot_id = match.snapshot_id
        if match.status not in ("matched", "ambiguous") or match.candidate is None:
            return self._empty(context, match.reason or match.status, match)
        if speed < self.config.min_speed_mps:
            return self._empty(context, "low_speed", match)

        if float(forward_e @ context.vel_e) <= 0:
            self._reset_turn_window(t)
            return self._empty(context, "reverse", match)

        packet = self._build(context, match, graph, forward_e)
        if packet.eligible_rows:
            self._pending = packet
        return packet

    def _empty(
        self, context: RoadEpochContext, reason: str, match: MatchResult | None = None,
    ) -> RoadMeasurement:
        self._clear_streaks()
        if match is None:
            match = MatchResult(
                timestamp=context.timestamp, snapshot_id=None,
                status="no_map" if reason == "no_map" else "unmatched",
                candidate=None, candidate_count=0, log_score=None, score_gap=None,
                direction_gap=None, streak=0, path_edge_ids=(), reason=reason,
            )
        return RoadMeasurement(
            generation=context.generation, match=match, eligible_rows=(), targets=(),
            variances=(), reasons=(reason,), segment_lonlat=None, frame=None,
            normal_en=None, half_width_m=None, lateral_mode=self.config.lateral_mode,
            turn_angle_deg=self._turn_angle_deg,
            yaw_rate_deg_s=self._yaw_rate_deg_s,
            heading_diff_deg=self._heading_diff_deg,
            heading_blocked=self._heading_blocked,
            straight_samples=self._straight_samples,
        )

    def _due(self, row: RoadRow, timestamp: float) -> bool:
        if row not in self._used:
            return True
        last_time, last_distance = self._used[row]
        if row == "heading":
            interval = self.config.heading_interval_s
            distance = self.config.heading_min_distance_m
        else:
            interval = self.config.lateral_interval_s
            distance = self.config.lateral_min_distance_m
        return (timestamp - last_time + _TIME_EPS >= interval
                and self._distance - last_distance + 1e-8 >= distance)

    def _build(
        self, context: RoadEpochContext, match: MatchResult, graph: RoadGraph,
        forward_e: np.ndarray,
    ) -> RoadMeasurement:
        cfg = self.config
        candidate = match.candidate
        edge = graph.edges.get(candidate.edge_id)
        index = candidate.projection.segment_index
        if edge is None or not 0 <= index < len(edge.geometry_lonlat) - 1:
            return self._empty(context, "missing_segment", match)
        if not 0 <= candidate.projection.alpha_raw <= 1:
            return self._empty(context, "outside_segment", match)
        if not 0 <= candidate.projection.distance_m <= cfg.max_radius_m:
            return self._empty(context, "outside_radius", match)
        junction = candidate.junction_distance_m
        near_junction = junction is not None and junction < cfg.junction_guard_m

        # 在投影点重建真北基准，避免将分块坐标系的切线直接当作真航向。
        segment = edge.geometry_lonlat[index:index + 2]
        lon, lat = candidate.q_lonlat
        if not all(-180 <= x <= 180 and -90 <= y <= 90 for x, y in (*segment, candidate.q_lonlat)):
            return self._empty(context, "invalid_geometry", match)
        frame = RoadFrame.from_llh(math.radians(lat), math.radians(lon), 0.0)
        horizontal = frame.ecef_to_enu[:2]
        a, b = (llh2ecef(math.radians(y), math.radians(x), 0.0) for x, y in segment)
        delta = horizontal @ (b - a)
        length = float(np.linalg.norm(delta))
        if not math.isfinite(length) or length < 1e-6:
            return self._empty(context, "invalid_geometry", match)
        east, north = delta / length
        normal = (-float(north), float(east))
        heading = math.atan2(east, north)
        front = horizontal @ forward_e
        front_norm = float(np.linalg.norm(front))
        direction_ok = False
        diff: float | None = None
        if front_norm >= 1e-3:
            candidate_heading = math.atan2(float(front[0]), float(front[1]))
            diff = math.remainder(candidate_heading - heading, 2 * math.pi)
            if math.isfinite(diff):
                self._heading_diff_deg = math.degrees(diff)
                direction_ok = abs(self._heading_diff_deg) <= cfg.max_heading_diff_deg
            else:
                self._heading_diff_deg = None
        else:
            self._heading_diff_deg = None

        # 平行道路的方向可能已确定，但横向约束仍需等待具体路段消歧。
        road_clear = (match.status == "matched" and match.score_gap is not None
                      and match.score_gap >= cfg.min_log_score_gap)
        direction_clear = (match.direction_gap is not None
                           and match.direction_gap >= cfg.min_log_score_gap)
        self._road_streak = self._road_streak + 1 if road_clear else 0
        self._direction_streak = self._direction_streak + 1 if direction_clear else 0
        width = _positive_width(candidate.width_m)
        if width is None:
            width = _positive_width(edge.width_m)
        estimated_width = False
        if (width is None and cfg.estimate_missing_width
                and _allows_conservative_width_estimate(edge.tags)):
            width = 2.0 * cfg.default_lane_width_m
            estimated_width = True
        half_width = width / 2 if width is not None else None
        rows: list[RoadRow] = []
        targets = []
        variances = []
        reasons = []
        heading_due = self._due("heading", match.timestamp)
        if self._heading_blocked:
            recoverable = (
                self._turn_window_ready
                and self._turn_angle_deg < cfg.resume_turn_angle_deg
                and self._yaw_rate_deg_s is not None
                and abs(self._yaw_rate_deg_s) < cfg.resume_yaw_rate_deg_s
                and direction_ok
                and direction_clear
                and self._direction_streak >= cfg.min_match_streak
                and match.streak >= cfg.min_match_streak
                and length >= cfg.min_straight_length_m
            )
            if recoverable:
                if heading_due:
                    self._straight_samples += 1
                if self._straight_samples >= cfg.resume_straight_samples:
                    self._heading_blocked = False
                    self._heading_block_reasons.clear()
            else:
                self._straight_samples = 0
        else:
            self._straight_samples = 0
        if not cfg.heading_enable and not cfg.lateral_enable:
            reasons.append("match_only")
        elif context.meas_count < self.warmup:
            reasons.append("warmup")
        else:
            if cfg.lateral_enable:
                if estimated_width:
                    reasons.append(_ESTIMATED_WIDTH_REASON)
                point = context.pos_e + context.C_b_e @ context.imu_leverarm
                lateral = float(normal @ (horizontal @ (point - a)))
                if near_junction:
                    reasons.append("lateral:junction")
                elif not road_clear:
                    reasons.append("lateral:ambiguous")
                elif min(self._road_streak, match.streak) < cfg.min_match_streak:
                    reasons.append("lateral:unstable")
                elif not math.isfinite(lateral) or abs(lateral) > cfg.max_radius_m:
                    reasons.append("lateral:outside_radius")
                elif half_width is None:
                    reasons.append("lateral:unknown_width")
                elif cfg.lateral_mode == "boundary" and abs(lateral) <= half_width:
                    reasons.append("lateral:inside")
                elif not self._due("lateral", match.timestamp):
                    reasons.append("lateral:interval")
                else:
                    rows.append("lateral")
                    if cfg.lateral_mode == "boundary":
                        targets.append(math.copysign(half_width, lateral))
                        variance = cfg.map_position_std_m**2 + cfg.width_std_m**2
                        if estimated_width:
                            variance += cfg.default_lane_width_m**2
                        variances.append(variance)
                    else:
                        targets.append(0.0)
                        variance = cfg.map_position_std_m**2 + half_width**2 / 3
                        if estimated_width:
                            variance += cfg.default_lane_width_m**2
                        variances.append(variance)
            if cfg.heading_enable:
                if self._heading_blocked:
                    reasons.extend(sorted(self._heading_block_reasons) or ["heading:turn"])
                elif not self._turn_window_ready:
                    reasons.append("heading:warmup")
                elif not direction_clear:
                    reasons.append("heading:ambiguous")
                elif not direction_ok:
                    reasons.append("heading:direction_mismatch")
                elif self._direction_streak < cfg.min_match_streak:
                    reasons.append("heading:unstable")
                elif length < cfg.min_straight_length_m:
                    reasons.append("heading:short_segment")
                elif not heading_due:
                    reasons.append("heading:interval")
                else:
                    rows.append("heading")
                    targets.append(heading)
                    sigma = (cfg.weak_heading_std_deg if match.status == "ambiguous"
                             else cfg.heading_std_deg)
                    variances.append(math.radians(sigma)**2)

        return RoadMeasurement(
            generation=context.generation, match=match, eligible_rows=tuple(rows),
            targets=tuple(targets), variances=tuple(variances), reasons=tuple(reasons),
            segment_lonlat=segment, frame=frame, normal_en=normal,
            half_width_m=half_width, lateral_mode=cfg.lateral_mode,
            turn_angle_deg=self._turn_angle_deg,
            yaw_rate_deg_s=self._yaw_rate_deg_s,
            heading_diff_deg=self._heading_diff_deg,
            heading_blocked=self._heading_blocked,
            straight_samples=self._straight_samples,
        )

    def commit(
        self, measurement: RoadMeasurement, accepted_rows: tuple[RoadRow, ...]
    ) -> None:
        """仅允许确认当前历元的原包一次，拒绝的行不推进时距门限。"""
        if measurement is not self._pending:
            raise ValueError("stale or already committed road observation")
        if (len(set(accepted_rows)) != len(accepted_rows)
                or not set(accepted_rows).issubset(measurement.eligible_rows)):
            raise ValueError("accepted road rows must be a unique subset of eligible_rows")
        for row in accepted_rows:
            self._used[row] = (measurement.timestamp, self._distance)
        self._pending = None
