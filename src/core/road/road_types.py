"""路网数据契约。

定义地图快照、匹配输入、候选和道路观测包。经纬度按经、纬排列，局部坐标按东、北排列，时间沿用项目 IMU 时间轴。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from functools import cached_property
import math
from pathlib import Path
from typing import TYPE_CHECKING, Literal, Mapping

import numpy as np

if TYPE_CHECKING:
    from .candidate_search import CandidateSearch
    from .road_geometry import RoadFrame
    from .road_routing import RoadRouter

LonLat = tuple[float, float]
EastNorth = tuple[float, float]
RoadRow = Literal["lateral", "heading"]
MatchStatus = Literal["matched", "unmatched", "ambiguous", "outside", "no_map"]


@dataclass(frozen=True)
class BoundingBox:
    west: float
    south: float
    east: float
    north: float


@dataclass(frozen=True)
class MapArtifact:
    path: Path
    format: str
    bbox: BoundingBox
    metadata: Mapping[str, str]


@dataclass(frozen=True)
class RoadNode:
    node_id: int
    lon_deg: float
    lat_deg: float
    tags: Mapping[str, str]


@dataclass(frozen=True)
class RoadEdge:
    """几何按行驶方向存储，edge_id 区分同一 way 的分段和方向。"""

    edge_id: str
    osm_way_ids: tuple[int, ...]
    source_id: int
    target_id: int
    geometry_lonlat: tuple[LonLat, ...]
    length_m: float
    width_m: float | None
    tags: Mapping[str, str]


@dataclass(frozen=True)
class TurnRestriction:
    relation_id: int
    from_edge: str
    via_node: int
    to_edge: str
    restriction: str
    via_edges: tuple[str, ...] = ()

    @property
    def is_only(self) -> bool:
        return self.restriction.lower().startswith("only_")

    @property
    def is_prohibitory(self) -> bool:
        return self.restriction.lower().startswith("no_")


@dataclass(frozen=True)
class RoadGraph:
    snapshot_id: str
    bbox: BoundingBox
    nodes: Mapping[int, RoadNode]
    edges: Mapping[str, RoadEdge]
    restrictions: tuple[TurnRestriction, ...]
    outgoing_ids: Mapping[int, tuple[str, ...]]
    metadata: Mapping[str, str] = field(default_factory=dict)

    def outgoing(self, node_id: int) -> tuple[RoadEdge, ...]:
        return tuple(self.edges[key] for key in self.outgoing_ids.get(node_id, ()))

    def allows_turn(self, from_edge: str, to_edge: str) -> bool:
        incoming = self.edges.get(from_edge)
        outgoing = self.edges.get(to_edge)
        if incoming is None or outgoing is None or incoming.target_id != outgoing.source_id:
            return False

        via_node = incoming.target_id
        matching = tuple(
            item for item in self.restrictions
            if not item.via_edges and item.from_edge == from_edge and item.via_node == via_node
        )
        if any(item.is_prohibitory and item.to_edge == to_edge for item in matching):
            return False

        only = tuple(item for item in matching if item.is_only)
        if only and not any(item.to_edge == to_edge for item in only):
            return False

        # Unknown restriction kinds are not safe to treat as an allowed turn.
        if any(not item.is_prohibitory and not item.is_only for item in matching):
            return False
        return True

    @cached_property
    def restriction_history_size(self) -> int:
        return max((len(r.via_edges) + 1 for r in self.restrictions if r.via_edges), default=1)

    @cached_property
    def via_restricted_edges(self) -> frozenset[str]:
        return frozenset(edge for r in self.restrictions if r.via_edges
                         for edge in (r.from_edge, *r.via_edges, r.to_edge))

    def allows_history_turn(self, history: tuple[str, ...], outgoing: str) -> bool:
        if not history or not self.allows_turn(history[-1], outgoing):
            return False
        if self.restriction_history_size == 1:
            return True
        only = {}
        for restriction in self.restrictions:
            if not restriction.via_edges:
                continue
            prefix = (restriction.from_edge, *restriction.via_edges)
            if restriction.is_prohibitory:
                if history[-len(prefix):] == prefix and outgoing == restriction.to_edge:
                    return False
            elif restriction.is_only:
                # A relation may resolve to multiple legal directed paths.
                # Any matching prefix may permit the next edge.
                path = (*prefix, restriction.to_edge)
                for size in range(1, len(path)):
                    if history[-size:] == path[:size]:
                        only.setdefault(restriction.relation_id, set()).add(path[size])
        return all(outgoing in alternatives for alternatives in only.values())

    @property
    def edge_projection_index(self) -> Mapping[str, tuple[LonLat, ...]]:
        """Stable geometry lookup used by later projection/index builders."""

        return {edge_id: self.edges[edge_id].geometry_lonlat for edge_id in self.edges}

    @property
    def projection_index(self) -> Mapping[str, tuple[LonLat, ...]]:
        """Backward-compatible alias for the edge projection lookup."""

        return self.edge_projection_index


@dataclass(frozen=True)
class RoadMapSnapshot:
    graph: RoadGraph
    frame: RoadFrame
    search: CandidateSearch
    router: RoadRouter


@dataclass(frozen=True)
class Projection:
    segment_index: int
    q_en: EastNorth
    alpha_raw: float
    offset_m: float
    distance_m: float
    signed_lateral_m: float
    tangent_en: EastNorth
    normal_en: EastNorth


@dataclass(frozen=True)
class RouteResult:
    length_m: float
    path_edge_ids: tuple[str, ...]


@dataclass(frozen=True)
class RoadEpochContext:
    """传播后的只读输入。构造方负责复制数组或提供只读视图。

    covariance 按 ECEF 位置、ECEF 姿态误差、可选 FRD 杆臂排列，
    提取时保留交叉项。角速度为已经过零偏和比例因子补偿的机体系速率。
    """

    generation: int
    timestamp: float
    pos_e: np.ndarray
    vel_e: np.ndarray
    C_b_e: np.ndarray
    imu_angle: np.ndarray
    imu_leverarm: np.ndarray
    covariance: np.ndarray
    gyro_rad_s: np.ndarray
    is_static: bool
    meas_count: int
    last_gnss_update_time: float | None
    vehicle_rotation_b_v: np.ndarray | None = None


@dataclass(frozen=True)
class RoadMatchInput:
    timestamp: float
    position_e: np.ndarray
    position_en: EastNorth
    covariance_en: np.ndarray | None
    heading_rad: float | None
    speed_mps: float
    displacement_m: float | None


@dataclass(frozen=True)
class RoadCandidate:
    edge_id: str
    projection: Projection
    q_lonlat: LonLat
    heading_rad: float
    width_m: float | None
    curvature_per_m: float | None
    junction_distance_m: float | None


@dataclass(frozen=True)
class MatchResult:
    timestamp: float
    snapshot_id: str | None
    status: MatchStatus
    candidate: RoadCandidate | None
    candidate_count: int
    log_score: float | None
    score_gap: float | None
    direction_gap: float | None
    streak: int
    path_edge_ids: tuple[str, ...]
    reason: str
    runner_up_edge_id: str | None = None
    runner_up_offset_m: float | None = None
    runner_up_distance_m: float | None = None
    runner_up_reachable: bool | None = None
    search_radius_m: float | None = None
    restart_reason: str = ""


@dataclass(frozen=True)
class RoadMeasurement:
    """冻结匹配几何和物理目标，行顺序为横向、航向，允许空行包。

    行标签、目标值、方差一一对应。横向单位为 m，航向单位为 rad。
    时间戳和地图版本直接取自 match，避免复制时发生不一致。
    转角诊断字段使用度；``heading_blocked`` 只表示航向行被转角滞回锁定，
    不表示横向行被拒绝。
    """

    generation: int
    match: MatchResult
    eligible_rows: tuple[RoadRow, ...]
    targets: tuple[float, ...]
    variances: tuple[float, ...]
    reasons: tuple[str, ...]
    segment_lonlat: tuple[LonLat, LonLat] | None
    frame: RoadFrame | None
    normal_en: EastNorth | None
    half_width_m: float | None
    lateral_mode: Literal["boundary", "centerline"]
    turn_angle_deg: float | None = None
    yaw_rate_deg_s: float | None = None
    heading_diff_deg: float | None = None
    heading_blocked: bool = False
    straight_samples: int = 0

    def __post_init__(self) -> None:
        if not math.isfinite(self.timestamp):
            raise ValueError("road timestamp must be finite")
        if self.eligible_rows not in ((), ("lateral",), ("heading",), ("lateral", "heading")):
            raise ValueError("invalid road row order")
        if len(self.targets) != len(self.eligible_rows) or len(self.variances) != len(self.targets):
            raise ValueError("road rows, targets and variances must have equal lengths")
        if not all(math.isfinite(value) for value in self.targets):
            raise ValueError("road targets must be finite")
        if not all(math.isfinite(value) and value > 0 for value in self.variances):
            raise ValueError("road variances must be finite and positive")
        if self.turn_angle_deg is not None and (
            not math.isfinite(self.turn_angle_deg) or self.turn_angle_deg < 0
        ):
            raise ValueError("road turn_angle_deg must be finite and nonnegative")
        for name, value in (
            ("yaw_rate_deg_s", self.yaw_rate_deg_s),
            ("heading_diff_deg", self.heading_diff_deg),
        ):
            if value is not None and not math.isfinite(value):
                raise ValueError(f"road {name} must be finite when provided")
        if not isinstance(self.heading_blocked, bool):
            raise ValueError("road heading_blocked must be bool")
        if type(self.straight_samples) is not int or self.straight_samples < 0:
            raise ValueError("road straight_samples must be a nonnegative integer")
        if self.eligible_rows:
            if (not self.snapshot_id or self.match.candidate is None
                    or self.segment_lonlat is None or self.frame is None or self.normal_en is None):
                raise ValueError("road rows require a matched segment and local frame")
            if self.match.status != "matched" and not (
                self.match.status == "ambiguous" and self.eligible_rows == ("heading",)
            ):
                raise ValueError("road rows incompatible with match status")

    @property
    def timestamp(self) -> float:
        return self.match.timestamp

    @property
    def snapshot_id(self) -> str | None:
        return self.match.snapshot_id


@dataclass(frozen=True)
class RoadConstraintResult:
    """measurement 按项目 Z、H、R 顺序排列。无有效行时使用 None。"""

    measurement: tuple[np.ndarray, np.ndarray, np.ndarray] | None
    row_labels: tuple[RoadRow, ...]
    nis: float | None
    reasons: tuple[str, ...]


@dataclass(frozen=True)
class MatchedTrackPoint:
    timestamp: float
    status: MatchStatus
    edge_id: str | None
    lonlat: LonLat | None
    offset_m: float | None
