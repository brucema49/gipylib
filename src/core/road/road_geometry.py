"""道路局部几何。

复用 INS 地球参数完成 WGS84、ECEF 与局部 ENU 转换。计算折线投影、沿边里程、带符号横距、切线、曲率和有效宽度。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

import numpy as np

from src.core.ins.earth_param import cal_Ce2n, llh2ecef
from src.core.ins.constraints import _build_R_b_v

from .road_types import EastNorth, Projection


def uses_vehicle_extrinsics(si) -> bool:
    """Use the same selected mounting model as the motion constraints."""
    return bool(getattr(si, "vehicle_extrinsics_enabled", False)
                or getattr(si, "has_vehicle_rotation", lambda: False)()
                or getattr(si, "has_vehicle_translation", lambda: False)())


def vehicle_geometry(state, si):
    """Return vehicle rotation and reference-point lever arm in the body frame."""
    if uses_vehicle_extrinsics(si):
        return (np.asarray(state.vehicle_rotation_b_v, dtype=np.float64),
                np.asarray(state.vehicle_leverarm_b, dtype=np.float64))
    angles = np.asarray(getattr(state, "imu_angle", np.zeros(2)), dtype=np.float64)
    return (_build_R_b_v(*angles),
            np.asarray(getattr(state, "imu_leverarm", np.zeros(3)), dtype=np.float64))


def context_vehicle_rotation(context):
    if context.vehicle_rotation_b_v is not None:
        return context.vehicle_rotation_b_v
    return _build_R_b_v(*context.imu_angle)


@dataclass(frozen=True)
class RoadFrame:
    origin_e: np.ndarray
    ecef_to_enu: np.ndarray

    @classmethod
    def from_llh(cls, lat_rad: float, lon_rad: float, h_m: float) -> RoadFrame:
        if not all(math.isfinite(value) for value in (lat_rad, lon_rad, h_m)):
            raise ValueError("road frame coordinates must be finite")
        if not -math.pi / 2 <= lat_rad <= math.pi / 2:
            raise ValueError("road frame latitude is out of range")
        origin = llh2ecef(lat_rad, lon_rad, h_m)
        ned = cal_Ce2n(lat_rad, lon_rad)
        enu = np.stack((ned[1], ned[0], -ned[2]))
        origin.setflags(write=False)
        enu.setflags(write=False)
        return cls(origin, enu)

    def to_enu(self, lon_deg: float, lat_deg: float, h_m: float = 0.0) -> np.ndarray:
        """Convert one WGS84 point to this frame's E/N/U coordinates."""
        point = llh2ecef(math.radians(lat_deg), math.radians(lon_deg), h_m)
        return self.ecef_to_enu @ (point - self.origin_e)

    def to_lonlat(self, point_en: Sequence[float]) -> tuple[float, float]:
        """Convert a local EN point back to degrees for a projected point."""
        point = np.asarray(point_en, dtype=np.float64)
        if point.shape != (2,) or not np.all(np.isfinite(point)):
            raise ValueError("point_en must be a finite two-vector")
        ecef = self.origin_e + self.ecef_to_enu.T @ np.array(
            [point[0], point[1], 0.0], dtype=np.float64)
        from src.core.ins.earth_param import ecef2llh

        lat, lon, _ = ecef2llh(ecef)
        return math.degrees(lon), math.degrees(lat)


def project_polyline(p_en: EastNorth, vertices_en: Sequence[EastNorth]) -> Projection:
    point = np.asarray(p_en, dtype=np.float64)
    if point.shape != (2,) or not np.all(np.isfinite(point)):
        raise ValueError("p_en must be a finite two-vector")
    vertices = np.asarray(vertices_en, dtype=np.float64)
    if vertices.ndim != 2 or vertices.shape[1] != 2 or vertices.shape[0] < 2:
        raise ValueError("vertices_en must contain at least two E/N points")
    if not np.all(np.isfinite(vertices)):
        raise ValueError("vertices_en must be finite")

    prefix = 0.0
    best: Projection | None = None
    for index in range(vertices.shape[0] - 1):
        start = vertices[index]
        delta = vertices[index + 1] - start
        length = float(np.linalg.norm(delta))
        if length <= 1e-12:
            continue
        tangent = delta / length
        alpha_raw = float(np.dot(point - start, delta) / (length * length))
        alpha = min(1.0, max(0.0, alpha_raw))
        projected = start + alpha * delta
        difference = point - projected
        distance = float(np.linalg.norm(difference))
        normal = np.array((-tangent[1], tangent[0]), dtype=np.float64)
        candidate = Projection(
            segment_index=index,
            q_en=(float(projected[0]), float(projected[1])),
            alpha_raw=alpha_raw,
            offset_m=prefix + alpha * length,
            distance_m=distance,
            signed_lateral_m=float(np.dot(normal, point - start)),
            tangent_en=(float(tangent[0]), float(tangent[1])),
            normal_en=(float(normal[0]), float(normal[1])),
        )
        if best is None or candidate.distance_m < best.distance_m - 1e-12:
            best = candidate
        prefix += length

    if best is None:
        raise ValueError("polyline has no non-zero segment")
    return best
