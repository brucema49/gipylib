"""道路候选搜索。

在局部米制坐标中建立 STRtree，以位置协方差确定搜索半径，按精确投影和方向筛选 Top-K 有向候选。
"""

from __future__ import annotations

import math
from collections import defaultdict

import numpy as np

from src.core.ins.earth_param import llh2ecef
from .road_config import RoadConfig
from .road_geometry import RoadFrame, project_polyline
from .road_types import RoadCandidate, RoadGraph, RoadMatchInput


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _heading(tangent_en: tuple[float, float]) -> float:
    return math.atan2(tangent_en[0], tangent_en[1])


class CandidateSearch:
    def __init__(self, graph: RoadGraph, frame: RoadFrame, config: RoadConfig):
        self.graph = graph
        self.frame = frame
        self.config = config

        # The normal production dependency is optional.  A uniform grid over
        # segment bounding boxes is deterministic and is also the fallback used
        # when Shapely is not installed on the replay machine.
        self._cell_size = max(
            25.0,
            min(100.0, float(getattr(config, "max_radius_m", 100.0) or 100.0)),
        )
        self._geometry_en: dict[str, tuple[tuple[float, float], ...]] = {}
        self._grid: dict[tuple[int, int], set[str]] = defaultdict(set)
        self._long_edges: set[str] = set()
        for edge_id, edge in graph.edges.items():
            converted: list[tuple[float, float]] = []
            try:
                for lon, lat in edge.geometry_lonlat:
                    point = llh2ecef(math.radians(float(lat)), math.radians(float(lon)), 0.0)
                    en = frame.ecef_to_enu[:2] @ (point - frame.origin_e)
                    if not np.all(np.isfinite(en)):
                        raise ValueError
                    converted.append((float(en[0]), float(en[1])))
            except (TypeError, ValueError, OverflowError):
                continue
            if len(converted) < 2:
                continue
            self._geometry_en[edge_id] = tuple(converted)
            min_e = min(point[0] for point in converted)
            max_e = max(point[0] for point in converted)
            min_n = min(point[1] for point in converted)
            max_n = max(point[1] for point in converted)
            lo_x, hi_x = self._cell(min_e), self._cell(max_e)
            lo_y, hi_y = self._cell(min_n), self._cell(max_n)
            cells = (hi_x - lo_x + 1) * (hi_y - lo_y + 1)
            if cells > 4096:
                self._long_edges.add(edge_id)
                continue
            for cell_x in range(lo_x, hi_x + 1):
                for cell_y in range(lo_y, hi_y + 1):
                    self._grid[(cell_x, cell_y)].add(edge_id)

    def _cell(self, value: float) -> int:
        return math.floor(value / self._cell_size)

    def _radius(self, obs: RoadMatchInput) -> float:
        largest_variance = 0.0
        if obs.covariance_en is not None:
            try:
                covariance = np.asarray(obs.covariance_en, dtype=np.float64)
                if covariance.shape == (2, 2) and np.all(np.isfinite(covariance)):
                    covariance = 0.5 * (covariance + covariance.T)
                    largest_variance = max(0.0, float(np.linalg.eigvalsh(covariance)[-1]))
            except (TypeError, ValueError, np.linalg.LinAlgError):
                largest_variance = 0.0
        base = 3.0 * math.sqrt(largest_variance) + float(
            getattr(self.config, "map_position_std_m", 2.0))
        lower = float(getattr(self.config, "min_radius_m", 15.0))
        upper = float(getattr(self.config, "max_radius_m", 100.0))
        if upper < lower:
            lower, upper = upper, lower
        return min(upper, max(lower, base))

    def _curvature(self, vertices: tuple[tuple[float, float], ...], index: int) -> float | None:
        directions: list[tuple[int, float, float]] = []
        for segment in range(max(0, index - 1), min(len(vertices) - 1, index + 2)):
            delta = np.subtract(vertices[segment + 1], vertices[segment])
            length = float(np.linalg.norm(delta))
            if length > 1e-12:
                directions.append((segment, _heading((float(delta[0] / length), float(delta[1] / length))), length))
        if len(directions) < 2:
            return None
        first = directions[0]
        last = directions[-1]
        arc = 0.5 * (first[2] + last[2])
        if arc <= 1e-12:
            return None
        return _wrap_angle(last[1] - first[1]) / arc

    def _select_topk(
        self, candidates: list[tuple[RoadCandidate, float | None]] , k: int,
    ) -> list[RoadCandidate]:
        candidates.sort(key=lambda item: (
            item[0].projection.distance_m,
            abs(item[1]) if item[1] is not None else math.inf,
            item[0].edge_id,
        ))
        if k <= 0:
            return []
        selected: list[RoadCandidate] = []
        if candidates:
            selected.append(candidates[0][0])
        if k > 1 and candidates and candidates[0][1] is not None:
            opposite = [
                item[0] for item in candidates[1:]
                if item[1] is not None and abs(item[1]) >= math.pi / 2
            ]
            if opposite:
                selected.append(opposite[0])
        for candidate, _ in candidates:
            if len(selected) >= k:
                break
            if candidate not in selected:
                selected.append(candidate)
        return selected

    def query(self, obs: RoadMatchInput) -> list[RoadCandidate]:
        point = np.asarray(obs.position_en, dtype=np.float64)
        if point.shape != (2,) or not np.all(np.isfinite(point)):
            return []
        radius = self._radius(obs)
        min_x, max_x = self._cell(float(point[0] - radius)), self._cell(float(point[0] + radius))
        min_y, max_y = self._cell(float(point[1] - radius)), self._cell(float(point[1] + radius))
        edge_ids = set(self._long_edges)
        for cell_x in range(min_x, max_x + 1):
            for cell_y in range(min_y, max_y + 1):
                edge_ids.update(self._grid.get((cell_x, cell_y), ()))

        heading_diff_available = (
            obs.heading_rad is not None and math.isfinite(float(obs.heading_rad))
            and float(obs.speed_mps) >= float(getattr(self.config, "min_speed_mps", 0.0))
        )
        ranked: list[tuple[RoadCandidate, float | None]] = []
        for edge_id in edge_ids:
            vertices_en = self._geometry_en.get(edge_id)
            edge = self.graph.edges.get(edge_id)
            if vertices_en is None or edge is None:
                continue
            try:
                projection = project_polyline((float(point[0]), float(point[1])), vertices_en)
            except ValueError:
                continue
            if projection.distance_m > radius + 1e-9:
                continue
            segment = projection.segment_index
            lon_a, lat_a = edge.geometry_lonlat[segment]
            lon_b, lat_b = edge.geometry_lonlat[segment + 1]
            alpha = min(1.0, max(0.0, projection.alpha_raw))
            q_lonlat = (
                float(lon_a + alpha * (lon_b - lon_a)),
                float(lat_a + alpha * (lat_b - lat_a)),
            )
            edge_heading = _heading(projection.tangent_en)
            direction_diff = (
                _wrap_angle(float(obs.heading_rad) - edge_heading)
                if heading_diff_available else None
            )
            width = edge.width_m if edge.width_m is None or math.isfinite(edge.width_m) else None
            length = float(edge.length_m) if math.isfinite(float(edge.length_m)) else 0.0
            junction_distance = min(projection.offset_m, max(0.0, length - projection.offset_m))
            ranked.append((RoadCandidate(
                edge_id=edge_id,
                projection=projection,
                q_lonlat=q_lonlat,
                heading_rad=edge_heading,
                width_m=width,
                curvature_per_m=self._curvature(vertices_en, segment),
                junction_distance_m=junction_distance,
            ), direction_diff))

        return self._select_topk(ranked, int(getattr(self.config, "candidate_k", 8)))
