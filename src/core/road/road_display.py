"""GNSS 定稿后的只读道路显示匹配。

显示匹配与 GNSS 前的 ``RoadConstraintManager`` 保持独立：它拥有自己的
``RoadMatchProvider``、Viterbi 窗口和时间去重状态，只读取地图快照，不生成
道路伪量测，也不调用 ``commit``。显示失败时返回原始导航坐标或 ``None``，
绝不影响 EKF 传播、反馈和既有结果写出。
"""
from __future__ import annotations

import csv
from dataclasses import dataclass, replace
import json
import logging
import math
from pathlib import Path
from typing import Any, Literal

import numpy as np

from src.core.ins.earth_param import ecef2llh

from .road_config import RoadConfig
from .road_diagnostics import (
    _append_jsonl, _close_jsonl, _diagnostics_enabled, _open_jsonl,
    _same_output_path, _validate_output_paths,
)
from .road_geometry import RoadFrame, project_polyline, uses_vehicle_extrinsics, vehicle_geometry
from .road_matcher import RoadMatchProvider
from .road_types import RoadEpochContext


_LOGGER = logging.getLogger(__name__)
_TIME_EPS = 1e-6
_LANE_CONFIDENCE_MIN = 0.8


@dataclass(frozen=True)
class DisplayMatch:
    """一个最终导航解对应的显示结果。

    ``raw_lonlat`` 永远是滤波器输出的 WGS84 坐标；``display_lonlat`` 只有
    在匹配可靠时才替换为道路/车道投影。普通 OSM 中心线没有车道几何时，
    ``lane_id`` 保持为空并使用 ``display_level='road'``。
    """

    timestamp: float
    snapshot_id: str | None
    raw_lonlat: tuple[float, float]
    display_lonlat: tuple[float, float]
    edge_id: str | None
    lane_id: str | int | None
    display_level: Literal["lane", "road", "raw"]
    confidence: float
    source: str
    gnss_updated: bool
    degradation_reason: str = ""
    status: str = "unmatched"
    runner_up_edge_id: str | None = None
    runner_up_offset_m: float | None = None
    runner_up_distance_m: float | None = None
    runner_up_reachable: bool | None = None
    search_radius_m: float | None = None
    restart_reason: str = ""

    @property
    def raw_coordinate(self) -> tuple[float, float]:
        """兼容调用方使用 coordinate 命名的别名。"""

        return self.raw_lonlat

    @property
    def display_coordinate(self) -> tuple[float, float]:
        return self.display_lonlat


class _ReadOnlyMapService:
    """只暴露快照读取，防止显示 provider 触发地图预取或写入。"""

    def __init__(self, service: Any):
        self._service = service

    def snapshot(self):
        snapshot = getattr(self._service, "snapshot", None)
        return snapshot() if callable(snapshot) else None


def _finite(value: Any) -> float | None:
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def _valid_lonlat(value: Any) -> tuple[float, float] | None:
    try:
        lon, lat = value
        lon = float(lon)
        lat = float(lat)
    except (TypeError, ValueError):
        return None
    if not (math.isfinite(lon) and math.isfinite(lat)):
        return None
    if not (-180.0 <= lon <= 180.0 and -90.0 <= lat <= 90.0):
        return None
    return lon, lat


def _json_safe(value: Any) -> Any:
    if value is None or isinstance(value, (str, bool, int)):
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, np.generic):
        return _json_safe(value.item())
    if isinstance(value, dict):
        return {str(key): _json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(item) for item in value]
    return str(value)


def _get_attr(*objects: Any, name: str, default: Any = None) -> Any:
    for obj in objects:
        if obj is None:
            continue
        value = getattr(obj, name, None)
        if value is not None:
            return value
    return default


def _confidence(match: Any) -> float:
    status = str(getattr(match, "status", "unmatched") or "unmatched")
    gap = _finite(getattr(match, "score_gap", None))
    if gap is not None:
        value = 1.0 - math.exp(-max(0.0, gap) / 2.0)
    elif status == "matched":
        value = 0.5
    else:
        value = 0.0
    if status == "ambiguous":
        value = min(value, 0.49)
    return float(min(1.0, max(0.0, value)))


def _as_geometry(value: Any) -> list[tuple[float, float]] | None:
    """Normalize an explicit lane centerline to WGS84 lon/lat pairs."""

    if isinstance(value, str):
        try:
            value = json.loads(value)
        except (TypeError, ValueError, json.JSONDecodeError):
            return None
    if isinstance(value, dict):
        value = value.get("coordinates", value.get("geometry"))
    if value is None:
        return None
    try:
        points = [_valid_lonlat(point) for point in value]
    except (TypeError, ValueError):
        return None
    if len(points) < 2 or any(point is None for point in points):
        return None
    return [point for point in points if point is not None]


def _lane_geometry(candidate: Any, edge: Any, lane_id: Any) -> list[tuple[float, float]] | None:
    names = (
        "lane_geometry", "lane_centerline", "lane_polyline",
        "lane_geometry_lonlat", "lane_centerline_lonlat",
    )
    for obj in (candidate, edge):
        for name in names:
            geometry = getattr(obj, name, None)
            if isinstance(geometry, dict) and lane_id is not None:
                geometry = geometry.get(str(lane_id), geometry.get(lane_id))
            normalized = _as_geometry(geometry)
            if normalized is not None:
                return normalized

        tags = getattr(obj, "tags", None)
        if hasattr(tags, "get"):
            for name in names:
                geometry = tags.get(name)
                if isinstance(geometry, dict) and lane_id is not None:
                    geometry = geometry.get(str(lane_id), geometry.get(lane_id))
                normalized = _as_geometry(geometry)
                if normalized is not None:
                    return normalized
    return None


def _lane_assignment(candidate: Any, edge: Any) -> tuple[Any, bool]:
    """Return an explicit lane id and whether its attribution is reliable.

    ``lanes`` and ``width`` are intentionally ignored.  They describe road
    capacity, not the vehicle's observed lane.  A provider may mark an
    assignment explicitly, or the presence of a concrete ``lane_id`` is
    accepted as an already-resolved assignment; an explicit false/low score
    always vetoes the display.
    """

    lane_id = _get_attr(candidate, edge, name="lane_id")
    if lane_id is None:
        lane_id = _get_attr(candidate, edge, name="assigned_lane_id")
    if lane_id is None or str(lane_id).strip() == "":
        return None, False

    flags = []
    scores = []
    for obj in (candidate, edge):
        if obj is None:
            continue
        for name in ("lane_reliable", "lane_assignment_reliable"):
            value = getattr(obj, name, None)
            if value is not None:
                flags.append(bool(value))
        for name in ("lane_confidence", "lane_assignment_confidence"):
            value = _finite(getattr(obj, name, None))
            if value is not None:
                scores.append(value)
    if flags and not all(flags):
        return None, False
    if scores and min(scores) < _LANE_CONFIDENCE_MIN:
        return None, False
    return lane_id, True


class RoadDisplayMatcher:
    """独立的最终解道路显示匹配器。"""

    def __init__(self, road_config: RoadConfig | dict, service: Any):
        if isinstance(road_config, dict):
            road_config = RoadConfig.from_config(road_config)
        _validate_output_paths(road_config)
        self.config = road_config
        self.service = service
        self.enabled = bool(
            getattr(road_config, "enabled", True)
            and getattr(road_config, "display_match_enable", True)
        )
        # Do not reuse the constraint provider: its matcher window and last
        # input belong to the pre-GNSS causal association.
        self.provider = RoadMatchProvider(
            road_config, _ReadOnlyMapService(service))
        # A private alias is useful to callers that inspect the independent
        # provider without relying on the implementation attribute name.
        self.match_provider = self.provider
        self._closed = False
        self._generation = 0
        self._last_generation: int | None = None
        self._last_timestamp: float | None = None
        self._last_sample_timestamp: float | None = None
        self._track_file = None
        self._track_writer = None
        self._diagnostics_file = None
        self._diagnostics_key = None
        self._open_outputs()

    def _open_outputs(self) -> None:
        if not self.enabled:
            return
        track_value = str(getattr(self.config, "matched_track_path", "") or "").strip()
        if track_value:
            try:
                path = Path(track_value)
                path.parent.mkdir(parents=True, exist_ok=True)
                self._track_file = path.open("w", newline="", encoding="utf-8")
                self._track_writer = csv.writer(self._track_file, lineterminator="\n")
                self._track_writer.writerow((
                    "timestamp", "status", "snapshot_id", "edge_id", "lane_id",
                    "raw_lon", "raw_lat", "display_lon", "display_lat",
                    "display_level", "confidence", "source", "gnss_updated",
                    "degradation_reason",
                ))
                self._track_file.flush()
            except Exception:
                _LOGGER.debug("road display track output unavailable", exc_info=True)
                self._track_file = None
                self._track_writer = None

        diagnostics_value = str(
            getattr(self.config, "diagnostics_path", "") or "").strip()
        if _diagnostics_enabled(self.config, diagnostics_value):
            try:
                road_path = Path(diagnostics_value)
                path = road_path.parent / "display.jsonl"
                if self._track_file is not None:
                    if _same_output_path(path, track_value):
                        path = road_path.with_name("display_diagnostics.jsonl")
                path.parent.mkdir(parents=True, exist_ok=True)
                self._diagnostics_file, self._diagnostics_key = _open_jsonl(path)
            except Exception:
                _LOGGER.debug("road display diagnostics unavailable", exc_info=True)
                self._diagnostics_file = None
                self._diagnostics_key = None

    def open(self) -> None:
        """Compatibility lifecycle hook; construction opens output files."""

        self._closed = False

    def reset(self, reason: str | None = None) -> None:
        del reason
        try:
            reset = getattr(self.provider, "reset", None)
            if callable(reset):
                reset()
        except Exception:
            _LOGGER.debug("road display provider reset failed", exc_info=True)
        self._generation += 1
        self._last_generation = None
        self._last_timestamp = None
        self._last_sample_timestamp = None
        self._closed = False

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        if self._diagnostics_file is not None:
            try:
                _close_jsonl(self._diagnostics_file, self._diagnostics_key)
            except Exception:
                _LOGGER.debug("road display output close failed", exc_info=True)
            self._diagnostics_file = None
            self._diagnostics_key = None
        if self._track_file is not None:
            try:
                self._track_file.close()
            except Exception:
                _LOGGER.debug("road display output close failed", exc_info=True)
            self._track_file = None
        self._track_writer = None

    @staticmethod
    def _raw_lonlat(state: Any) -> tuple[float, float] | None:
        position = np.asarray(getattr(state, "pos_e", None), dtype=np.float64)
        if position.shape != (3,) or not np.all(np.isfinite(position)):
            return None
        lat, lon, _ = ecef2llh(position)
        return _valid_lonlat((math.degrees(lon), math.degrees(lat)))

    @staticmethod
    def _compact_covariance(P: Any, si: Any) -> np.ndarray | None:
        covariance = np.asarray(P, dtype=np.float64)
        if (covariance.ndim != 2 or covariance.shape[0] != covariance.shape[1]
                or not np.all(np.isfinite(covariance))):
            return None
        try:
            pos = int(getattr(si, "pos", 0))
            att = int(getattr(si, "att", 6))
            indices = list(range(pos, pos + 3)) + list(range(att, att + 3))
            use_extrinsics = uses_vehicle_extrinsics(si)
            has_leverarm = bool(getattr(si, "has_vehicle_translation" if use_extrinsics
                                        else "has_imu_leverarm", lambda: False)())
            if has_leverarm:
                leverarm = int(getattr(si, "vehicle_translation" if use_extrinsics else "imu_leverarm"))
                indices.extend(range(leverarm, leverarm + 3))
            if not indices or max(indices) >= covariance.shape[0] or min(indices) < 0:
                return None
            result = covariance[np.ix_(indices, indices)].copy()
        except (AttributeError, TypeError, ValueError):
            return None
        result.setflags(write=False)
        return result

    def _context(
        self, state: Any, P: Any, si: Any, *, generation: int,
        gnss_updated: bool,
    ) -> RoadEpochContext | None:
        position = np.asarray(getattr(state, "pos_e", None), dtype=np.float64)
        velocity = np.asarray(getattr(state, "vel_e", None), dtype=np.float64)
        rotation = np.asarray(getattr(state, "C_b_e", None), dtype=np.float64)
        if (position.shape != (3,) or velocity.shape != (3,)
                or rotation.shape != (3, 3)
                or not np.all(np.isfinite(position))
                or not np.all(np.isfinite(velocity))
                or not np.all(np.isfinite(rotation))):
            return None
        imu_angle = np.asarray(
            getattr(state, "imu_angle", np.zeros(2)), dtype=np.float64).reshape(-1)
        if imu_angle.size < 2 or not np.all(np.isfinite(imu_angle[:2])):
            imu_angle = np.zeros(2, dtype=np.float64)
        else:
            imu_angle = imu_angle[:2].copy()
        leverarm = np.asarray(
            getattr(state, "imu_leverarm", np.zeros(3)), dtype=np.float64).reshape(-1)
        if leverarm.size < 3 or not np.all(np.isfinite(leverarm[:3])):
            leverarm = np.zeros(3, dtype=np.float64)
        else:
            leverarm = leverarm[:3].copy()
        vehicle_rotation = None
        if uses_vehicle_extrinsics(si):
            vehicle_rotation, leverarm = vehicle_geometry(state, si)
            vehicle_rotation = vehicle_rotation.copy()
            leverarm = leverarm.copy()
        gyro = None
        for name in ("gyro_rad_s", "gyro_rate", "angular_rate"):
            value = getattr(state, name, None)
            if value is not None:
                candidate = np.asarray(value, dtype=np.float64).reshape(-1)
                if candidate.size >= 3 and np.all(np.isfinite(candidate[:3])):
                    gyro = candidate[:3].copy()
                    break
        if gyro is None:
            gyro = np.zeros(3, dtype=np.float64)
        speed = float(np.linalg.norm(velocity))
        if not math.isfinite(speed):
            return None
        timestamp = _finite(getattr(state, "timestamp", None))
        if timestamp is None:
            return None
        covariance = self._compact_covariance(P, si)
        if covariance is None:
            return None
        return RoadEpochContext(
            generation=generation,
            timestamp=timestamp,
            pos_e=position.copy(),
            vel_e=velocity.copy(),
            C_b_e=rotation.copy(),
            imu_angle=imu_angle,
            imu_leverarm=leverarm,
            covariance=covariance,
            gyro_rad_s=gyro,
            is_static=speed < float(getattr(self.config, "min_speed_mps", 0.0)),
            meas_count=int(getattr(state, "meas_count", 0) or 0),
            last_gnss_update_time=timestamp if gnss_updated else None,
            vehicle_rotation_b_v=vehicle_rotation,
        )

    @staticmethod
    def _lane_display_lonlat(
        raw_lonlat: tuple[float, float], geometry: list[tuple[float, float]]
    ) -> tuple[float, float] | None:
        try:
            frame = RoadFrame.from_llh(
                math.radians(raw_lonlat[1]), math.radians(raw_lonlat[0]), 0.0)
            vertices = [frame.to_enu(lon, lat)[:2] for lon, lat in geometry]
            projection = project_polyline((0.0, 0.0), vertices)
            return _valid_lonlat(frame.to_lonlat(projection.q_en))
        except (TypeError, ValueError, OverflowError, np.linalg.LinAlgError):
            return None

    def _build_result(
        self, state: Any, raw_lonlat: tuple[float, float], match: Any,
        graph: Any, *, gnss_updated: bool,
    ) -> DisplayMatch:
        timestamp = float(state.timestamp)
        status = str(getattr(match, "status", "unmatched") or "unmatched")
        snapshot_id = getattr(match, "snapshot_id", None)
        confidence = _confidence(match)
        candidate = getattr(match, "candidate", None)
        reason = str(getattr(match, "reason", "") or "")
        if candidate is None or status != "matched":
            return DisplayMatch(
                timestamp, snapshot_id, raw_lonlat, raw_lonlat, None, None,
                "raw", confidence, "raw", bool(gnss_updated),
                reason or status, status,
            )

        matched_lonlat = _valid_lonlat(getattr(candidate, "q_lonlat", None))
        edge_id = getattr(candidate, "edge_id", None)
        edge = getattr(graph, "edges", {}).get(edge_id) if graph is not None else None
        if matched_lonlat is None or edge is None:
            return DisplayMatch(
                timestamp, snapshot_id, raw_lonlat, raw_lonlat, edge_id, None,
                "raw", confidence, "raw", bool(gnss_updated),
                "invalid_match_geometry", status,
            )

        lane_id, lane_reliable = _lane_assignment(candidate, edge)
        lane_geometry = (
            _lane_geometry(candidate, edge, lane_id) if lane_reliable else None
        )
        lane_lonlat = (
            self._lane_display_lonlat(raw_lonlat, lane_geometry)
            if lane_geometry is not None else None
        )
        if lane_id is not None and lane_lonlat is not None:
            return DisplayMatch(
                timestamp, snapshot_id, raw_lonlat, lane_lonlat, edge_id, lane_id,
                "lane", confidence, "road", bool(gnss_updated), reason, status,
            )
        return DisplayMatch(
            timestamp, snapshot_id, raw_lonlat, matched_lonlat, edge_id, None,
            "road", confidence, "road", bool(gnss_updated), reason, status,
        )

    def _write(self, result: DisplayMatch) -> None:
        record = {
            "phase": "final_display",
            "timestamp": result.timestamp,
            "status": result.status,
            "snapshot_id": result.snapshot_id,
            "edge_id": result.edge_id,
            "lane_id": result.lane_id,
            "raw_lon": result.raw_lonlat[0],
            "raw_lat": result.raw_lonlat[1],
            "display_lon": result.display_lonlat[0],
            "display_lat": result.display_lonlat[1],
            "display_level": result.display_level,
            "confidence": result.confidence,
            "source": result.source,
            "gnss_updated": result.gnss_updated,
            "degradation_reason": result.degradation_reason,
            "runner_up_edge_id": result.runner_up_edge_id,
            "runner_up_offset_m": result.runner_up_offset_m,
            "runner_up_distance_m": result.runner_up_distance_m,
            "runner_up_reachable": result.runner_up_reachable,
            "search_radius_m": result.search_radius_m,
            "restart_reason": result.restart_reason,
        }
        if self._diagnostics_file is not None:
            try:
                _append_jsonl(self._diagnostics_file, json.dumps(
                    _json_safe(record), ensure_ascii=False,
                    allow_nan=False) + "\n")
            except Exception:
                _LOGGER.debug("road display diagnostics write failed", exc_info=True)
        if self._track_writer is not None and self._track_file is not None:
            try:
                self._track_writer.writerow(tuple(record[name] for name in (
                    "timestamp", "status", "snapshot_id", "edge_id", "lane_id",
                    "raw_lon", "raw_lat", "display_lon", "display_lat",
                    "display_level", "confidence", "source", "gnss_updated",
                    "degradation_reason",
                )))
                self._track_file.flush()
            except Exception:
                _LOGGER.debug("road display track write failed", exc_info=True)

    def step(
        self, state: Any, P: Any, si: Any, *, gnss_updated: bool,
    ) -> DisplayMatch | None:
        """在最终导航解出口按显示周期匹配一次。

        同一代次的时间戳只消费一次；延迟、重复或异常输入仅返回 ``None``。
        所有地图、几何和输出异常均被隔离在显示端。
        """

        if self._closed or not self.enabled:
            return None
        try:
            timestamp = _finite(getattr(state, "timestamp", None))
            if timestamp is None:
                return None
            generation_value = getattr(state, "generation", self._generation)
            try:
                generation = int(generation_value)
            except (TypeError, ValueError):
                generation = self._generation
            if (self._last_generation is not None
                    and generation != self._last_generation):
                reset = getattr(self.provider, "reset", None)
                if callable(reset):
                    reset()
                self._last_timestamp = None
                self._last_sample_timestamp = None
            self._last_generation = generation
            if (self._last_timestamp is not None
                    and timestamp <= self._last_timestamp + _TIME_EPS):
                return None
            self._last_timestamp = timestamp
            interval = _finite(getattr(self.config, "display_interval_s", 0.5))
            interval = 0.5 if interval is None or interval <= 0 else interval
            if (self._last_sample_timestamp is not None
                    and timestamp - self._last_sample_timestamp + _TIME_EPS < interval):
                return None
            self._last_sample_timestamp = timestamp

            raw_lonlat = self._raw_lonlat(state)
            if raw_lonlat is None:
                return None
            context = self._context(
                state, P, si, generation=generation,
                gnss_updated=bool(gnss_updated),
            )
            match = None
            graph = None
            if context is not None:
                try:
                    provided = self.provider(context)
                    if provided is not None:
                        match, graph = provided
                except Exception as exc:
                    _LOGGER.debug(
                        "road display provider failed; using raw output",
                        exc_info=True,
                    )
                    reason = f"provider_error:{type(exc).__name__}"
                    detail = str(exc).strip()
                    if detail:
                        reason = f"{reason}: {detail}"
                    match = type("ProviderError", (), {
                        "timestamp": timestamp,
                        "snapshot_id": None,
                        "status": "unmatched",
                        "candidate": None,
                        "score_gap": None,
                        "reason": reason,
                    })()
            if match is None:
                match = type("Unmatched", (), {
                    "timestamp": timestamp,
                    "snapshot_id": None,
                    "status": "no_map",
                    "candidate": None,
                    "score_gap": None,
                    "reason": "no_map",
                })()
            result = self._build_result(
                state, raw_lonlat, match, graph,
                gnss_updated=bool(gnss_updated),
            )
            diagnostics = {
                "runner_up_edge_id": _get_attr(match, name="runner_up_edge_id"),
                "runner_up_offset_m": _finite(
                    _get_attr(match, name="runner_up_offset_m")),
                "runner_up_distance_m": _finite(
                    _get_attr(match, name="runner_up_distance_m")),
                "runner_up_reachable": _get_attr(
                    match, name="runner_up_reachable"),
                "search_radius_m": _finite(_get_attr(match, name="search_radius_m")),
                "restart_reason": str(
                    _get_attr(match, name="restart_reason", default="") or ""),
            }
            result = replace(result, **diagnostics)
            self._write(result)
            return result
        except Exception:
            _LOGGER.debug("road display step failed", exc_info=True)
            return None


__all__ = ["DisplayMatch", "RoadDisplayMatcher"]
