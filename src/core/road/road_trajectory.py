"""匹配轨迹重建与导出。

沿有向边序列按投影里程截取首尾折线，保留无匹配断点，输出匹配点和路径供离线对比。导航状态由滤波器独立维护。
"""

from __future__ import annotations

import csv
import math
from pathlib import Path
from typing import Iterable

from .road_types import MatchedTrackPoint, MatchResult, RoadEdge, RoadGraph


def _segment_length(a: tuple[float, float], b: tuple[float, float]) -> float:
    lon_a, lat_a = map(math.radians, a)
    lon_b, lat_b = map(math.radians, b)
    mean_lat = 0.5 * (lat_a + lat_b)
    east = (lon_b - lon_a) * math.cos(mean_lat) * 6378137.0
    north = (lat_b - lat_a) * 6356752.314245
    return math.hypot(east, north)


def _offsets(edge: RoadEdge) -> list[float]:
    result = [0.0]
    for start, end in zip(edge.geometry_lonlat, edge.geometry_lonlat[1:]):
        result.append(result[-1] + _segment_length(start, end))
    return result


def _point_at_offset(
    edge: RoadEdge, offsets: list[float], offset_m: float,
) -> tuple[float, float]:
    if not edge.geometry_lonlat:
        return (math.nan, math.nan)
    if len(edge.geometry_lonlat) == 1 or offsets[-1] <= 1e-12:
        return edge.geometry_lonlat[0]
    target = min(offsets[-1], max(0.0, float(offset_m)))
    for index, (start, end) in enumerate(zip(offsets, offsets[1:])):
        if target <= end + 1e-9:
            fraction = 0.0 if end <= start else (target - start) / (end - start)
            lon_a, lat_a = edge.geometry_lonlat[index]
            lon_b, lat_b = edge.geometry_lonlat[index + 1]
            return (
                float(lon_a + fraction * (lon_b - lon_a)),
                float(lat_a + fraction * (lat_b - lat_a)),
            )
    return edge.geometry_lonlat[-1]


def _append_point(
    points: list[MatchedTrackPoint], point: MatchedTrackPoint,
) -> None:
    if points:
        previous = points[-1]
        if (
            previous.edge_id == point.edge_id
            and previous.lonlat == point.lonlat
            and previous.status == point.status
            and (
                (not math.isfinite(previous.timestamp) and not math.isfinite(point.timestamp))
                or previous.timestamp == point.timestamp
            )
        ):
            return
    points.append(point)


def _shape_point(
    edge_id: str, offset_m: float, lonlat: tuple[float, float],
) -> MatchedTrackPoint:
    # NaN timestamps mark inserted road geometry.  They are deliberately not
    # presented as a fabricated vehicle observation time in the CSV export.
    return MatchedTrackPoint(math.nan, "matched", edge_id, lonlat, float(offset_m))


def _path_between(previous: MatchResult, current: MatchResult) -> tuple[str, ...] | None:
    if previous.candidate is None or current.candidate is None:
        return None
    previous_edge = previous.candidate.edge_id
    current_edge = current.candidate.edge_id
    if previous_edge == current_edge:
        if current.candidate.projection.offset_m + 2.0 >= previous.candidate.projection.offset_m:
            return (previous_edge,)
        return None
    path = tuple(current.path_edge_ids)
    try:
        start = path.index(previous_edge)
        end = len(path) - 1 - path[::-1].index(current_edge)
    except ValueError:
        return None
    if start > end:
        return None
    return path[start:end + 1]


def _append_route_geometry(
    points: list[MatchedTrackPoint], previous: MatchResult, current: MatchResult,
    graph: RoadGraph, path: tuple[str, ...],
) -> None:
    previous_candidate = previous.candidate
    current_candidate = current.candidate
    if previous_candidate is None or current_candidate is None or not path:
        return
    for position, edge_id in enumerate(path):
        edge = graph.edges.get(edge_id)
        if edge is None or len(edge.geometry_lonlat) < 2:
            continue
        offsets = _offsets(edge)
        start_offset = (
            previous_candidate.projection.offset_m if position == 0 else 0.0
        )
        end_offset = (
            current_candidate.projection.offset_m
            if position == len(path) - 1 else offsets[-1]
        )
        start_offset = min(offsets[-1], max(0.0, float(start_offset)))
        end_offset = min(offsets[-1], max(0.0, float(end_offset)))
        if end_offset + 1e-9 < start_offset:
            return
        for vertex_index in range(1, len(edge.geometry_lonlat) - 1):
            vertex_offset = offsets[vertex_index]
            if start_offset + 1e-9 < vertex_offset < end_offset - 1e-9:
                _append_point(
                    points,
                    _shape_point(edge_id, vertex_offset, edge.geometry_lonlat[vertex_index]),
                )
        end_point = _point_at_offset(edge, offsets, end_offset)
        if position != len(path) - 1 or (
            current_candidate.projection.offset_m < offsets[-1] - 1e-9
        ):
            _append_point(points, _shape_point(edge_id, end_offset, end_point))


def _observation_point(match: MatchResult) -> MatchedTrackPoint:
    candidate = match.candidate
    if candidate is None:
        return MatchedTrackPoint(match.timestamp, match.status, None, None, None)
    return MatchedTrackPoint(
        timestamp=match.timestamp,
        status=match.status,
        edge_id=candidate.edge_id,
        lonlat=candidate.q_lonlat,
        offset_m=float(candidate.projection.offset_m),
    )


def reconstruct_path(
    matches: Iterable[MatchResult], graph: RoadGraph
) -> list[MatchedTrackPoint]:
    points: list[MatchedTrackPoint] = []
    previous: MatchResult | None = None
    for match in matches:
        if match.candidate is None or match.status not in ("matched", "ambiguous"):
            _append_point(points, _observation_point(match))
            previous = None
            continue
        current_point = _observation_point(match)
        if previous is None:
            _append_point(points, current_point)
        else:
            path = _path_between(previous, match)
            if path is None:
                # Preserve the new observation, but do not manufacture a road
                # segment across a disconnected or reverse-directed gap.
                _append_point(points, current_point)
            else:
                _append_route_geometry(points, previous, match, graph, path)
                _append_point(points, current_point)
        previous = match
    return points


def _csv_value(value) -> str:
    if value is None:
        return ""
    if isinstance(value, float) and not math.isfinite(value):
        return ""
    return str(value)


def write_matched_track(path: Path, points: Iterable[MatchedTrackPoint]) -> None:
    output = Path(path)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(("timestamp", "status", "edge_id", "lon", "lat", "offset_m"))
        for point in points:
            lon = lat = None
            if point.lonlat is not None:
                lon, lat = point.lonlat
            writer.writerow((
                _csv_value(point.timestamp),
                point.status,
                _csv_value(point.edge_id),
                _csv_value(lon),
                _csv_value(lat),
                _csv_value(point.offset_m),
            ))
