"""增量和离线路网匹配。

结合候选投影、运动信息和路由距离进行 HMM 评分与 Viterbi 回溯。在线只使用已到达历元，离线可恢复完整路径。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable

import numpy as np

from src.core.ins.earth_param import llh2ecef

from .road_config import RoadConfig
from .road_geometry import context_vehicle_rotation
from .road_routing import RoadRouter
from .road_types import (
    MatchResult,
    RoadCandidate,
    RoadEpochContext,
    RoadMapSnapshot,
    RoadMatchInput,
    RouteResult,
)


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _join_path(*parts: tuple[str, ...]) -> tuple[str, ...]:
    result: list[str] = []
    for part in parts:
        for edge_id in part:
            if not result or result[-1] != edge_id:
                result.append(edge_id)
    return tuple(result)


def _normalize_scores(scores: list[float]) -> None:
    finite = [score for score in scores if math.isfinite(score)]
    if not finite:
        return
    maximum = max(finite)
    for index, score in enumerate(scores):
        if math.isfinite(score):
            scores[index] = score - maximum


@dataclass
class _HistoryHypothesis:
    score: float
    previous_index: int | None
    previous_history: tuple[str, ...]
    route: RouteResult | None


@dataclass
class _ViterbiFrame:
    obs: RoadMatchInput
    candidates: list[RoadCandidate]
    emissions: list[float]
    scores: list[float]
    previous: list[int | None]
    routes: list[RouteResult | None]
    snapshot: RoadMapSnapshot
    reinitialized: bool = False
    continuation_groups: list[list[int]] | None = None
    route_histories: list[tuple[str, ...]] | None = None
    route_hypotheses: list[dict[tuple[str, ...], _HistoryHypothesis]] | None = None


class RoadMatcher:
    def __init__(self, config: RoadConfig):
        self.config = config
        self.reset()

    def reset(self) -> None:
        self._frames: list[_ViterbiFrame] = []
        self._snapshot_id: str | None = None
        self._last_timestamp: float | None = None

    def _position_sigma(self, obs: RoadMatchInput) -> float:
        base = float(getattr(self.config, "match_position_sigma_m", 10.0))
        map_std = float(getattr(self.config, "map_position_std_m", 2.0))
        variance = 0.0
        if obs.covariance_en is not None:
            try:
                covariance = np.asarray(obs.covariance_en, dtype=np.float64)
                if covariance.shape == (2, 2) and np.all(np.isfinite(covariance)):
                    covariance = 0.5 * (covariance + covariance.T)
                    variance = max(0.0, float(np.linalg.eigvalsh(covariance)[-1]))
            except (TypeError, ValueError, np.linalg.LinAlgError):
                variance = 0.0
        return math.sqrt(base * base + map_std * map_std + variance)

    def _heading_reliable(self, obs: RoadMatchInput) -> bool:
        return bool(
            obs.heading_rad is not None
            and math.isfinite(float(obs.heading_rad))
            and math.isfinite(float(obs.speed_mps))
            and float(obs.speed_mps) >= float(getattr(self.config, "min_speed_mps", 0.0))
        )

    def _emission(self, obs: RoadMatchInput, candidate: RoadCandidate) -> float:
        sigma_distance = self._position_sigma(obs)
        score = -0.5 * (candidate.projection.distance_m / sigma_distance) ** 2
        if self._heading_reliable(obs):
            sigma_heading = math.radians(float(getattr(self.config, "match_heading_sigma_deg", 20.0)))
            if sigma_heading > 0.0:
                difference = _wrap_angle(float(obs.heading_rad) - candidate.heading_rad)
                score -= 0.5 * (difference / sigma_heading) ** 2
        return float(score)

    def _observed_distance(self, previous: RoadMatchInput, current: RoadMatchInput) -> float:
        if current.displacement_m is not None:
            try:
                distance = float(current.displacement_m)
                if math.isfinite(distance) and distance >= 0.0:
                    return distance
            except (TypeError, ValueError):
                pass
        try:
            difference = np.asarray(current.position_en, dtype=np.float64) - np.asarray(
                previous.position_en, dtype=np.float64
            )
            distance = float(np.linalg.norm(difference))
            return distance if math.isfinite(distance) else 0.0
        except (TypeError, ValueError):
            return 0.0

    def _max_transition_distance(self, previous: RoadMatchInput, current: RoadMatchInput) -> float:
        dt = max(0.0, float(current.timestamp - previous.timestamp))
        speed_limit = float(getattr(self.config, "max_speed_mps", 55.0))
        position_sigma = self._position_sigma(current)
        margin = max(float(getattr(self.config, "transition_beta_m", 20.0)), 3.0 * position_sigma)
        bound = max(0.0, speed_limit * dt + margin)
        configured = float(getattr(self.config, "routing_bound_m", bound))
        if math.isfinite(configured) and configured > 0.0:
            bound = min(bound, configured)
        return bound

    def _transition_score(
        self, previous: RoadMatchInput, current: RoadMatchInput, route: RouteResult,
    ) -> float:
        observed = self._observed_distance(previous, current)
        model = str(getattr(self.config, "transition_model", "distance_diff"))
        if model == "fmm_ratio":
            if route.length_m <= 1e-9:
                return 0.0 if observed <= 1e-9 else -math.inf
            ratio = min(1.0, max(1e-12, observed / route.length_m))
            return float(math.log(ratio))
        beta = max(1e-9, float(getattr(self.config, "transition_beta_m", 20.0)))
        return -abs(route.length_m - observed) / beta

    def _make_frame(self, obs: RoadMatchInput, snapshot: RoadMapSnapshot) -> _ViterbiFrame:
        candidates = list(snapshot.search.query(obs))
        emissions = [self._emission(obs, candidate) for candidate in candidates]
        return _ViterbiFrame(
            obs=obs,
            candidates=candidates,
            emissions=emissions,
            scores=list(emissions),
            previous=[None] * len(candidates),
            routes=[None] * len(candidates),
            snapshot=snapshot,
        )

    def _recompute(self, frames: list[_ViterbiFrame], start_index: int = 0) -> bool:
        if not frames:
            return False
        start_index = max(0, min(int(start_index), len(frames) - 1))
        last_has_score = False
        for index in range(start_index, len(frames)):
            frame = frames[index]
            frame.previous = [None] * len(frame.candidates)
            frame.routes = [None] * len(frame.candidates)
            history_size = getattr(frame.snapshot.graph, "restriction_history_size", 1)
            frame.route_histories = [(candidate.edge_id,) for candidate in frame.candidates]
            if index == 0 or not frame.candidates or not frames[index - 1].candidates:
                frame.scores = list(frame.emissions)
                _normalize_scores(frame.scores)
                frame.reinitialized = index == 0
                last_has_score = any(math.isfinite(score) for score in frame.scores)
                if history_size > 1:
                    frame.route_hypotheses = [
                        {(candidate.edge_id,): _HistoryHypothesis(score, None, (), None)}
                        if math.isfinite(score) else {}
                        for candidate, score in zip(frame.candidates, frame.scores)
                    ]
                continue

            previous_frame = frames[index - 1]
            if history_size > 1:
                last_has_score = self._recompute_history_frame(previous_frame, frame, history_size)
                continue
            bound = self._max_transition_distance(previous_frame.obs, frame.obs)
            frame.scores = [-math.inf] * len(frame.candidates)
            any_transition = False
            for current_index, current_candidate in enumerate(frame.candidates):
                best_score = -math.inf
                best_previous: int | None = None
                best_route: RouteResult | None = None
                best_history = (current_candidate.edge_id,)
                for previous_index, previous_candidate in enumerate(previous_frame.candidates):
                    if not math.isfinite(previous_frame.scores[previous_index]):
                        continue
                    if (self._is_opposite_switch(previous_candidate, current_candidate)
                            and not self._has_opposite_motion_evidence(
                                previous_frame.obs, frame.obs)):
                        continue
                    reverse_tolerance = self._reverse_tolerance_for(
                        previous_candidate, current_candidate, frame.obs)
                    history = previous_frame.route_histories[previous_index] if previous_frame.route_histories else (previous_candidate.edge_id,)
                    route = self._transition_route(
                        frame.snapshot.router, previous_candidate,
                        current_candidate, bound, reverse_tolerance, history)
                    if route is None:
                        continue
                    score = previous_frame.scores[previous_index] + self._transition_score(
                        previous_frame.obs, frame.obs, route
                    )
                    if score > best_score:
                        best_score = score
                        best_previous = previous_index
                        best_route = route
                        best_history = _join_path(history, route.path_edge_ids)[-history_size:]
                if best_previous is not None and math.isfinite(best_score):
                    frame.scores[current_index] = frame.emissions[current_index] + best_score
                    frame.previous[current_index] = best_previous
                    frame.routes[current_index] = best_route
                    frame.route_histories[current_index] = best_history
                    any_transition = True
            _normalize_scores(frame.scores)
            frame.reinitialized = not any_transition
            last_has_score = any(math.isfinite(score) for score in frame.scores)
        return last_has_score

    def _recompute_history_frame(self, previous, frame, history_size):
        """Viterbi over (directed candidate, restriction context).

        Two routes reaching the same edge may have different legal exits.
        Keep those states separately even if their position scores differ.
        """
        bound = self._max_transition_distance(previous.obs, frame.obs)
        frame.route_hypotheses = [{} for _ in frame.candidates]
        frame.scores = [-math.inf] * len(frame.candidates)
        for j, current in enumerate(frame.candidates):
            destination = frame.route_hypotheses[j]
            for i, prior in enumerate(previous.candidates):
                if (self._is_opposite_switch(prior, current)
                        and not self._has_opposite_motion_evidence(previous.obs, frame.obs)):
                    continue
                tolerance = self._reverse_tolerance_for(prior, current, frame.obs)
                for history, hypothesis in previous.route_hypotheses[i].items():
                    if not math.isfinite(hypothesis.score):
                        continue
                    route = self._transition_route(frame.snapshot.router, prior, current,
                                                   bound, tolerance, history)
                    if route is None:
                        continue
                    context = _join_path(history, route.path_edge_ids)[-history_size:]
                    score = (hypothesis.score + self._transition_score(previous.obs, frame.obs, route)
                             + frame.emissions[j])
                    existing = destination.get(context)
                    if math.isfinite(score) and (existing is None or score > existing.score):
                        destination[context] = _HistoryHypothesis(score, i, history, route)
            if destination:
                context, best = max(destination.items(), key=lambda item: item[1].score)
                frame.scores[j] = best.score
                frame.routes[j] = best.route
                frame.previous[j] = best.previous_index
                frame.route_histories[j] = context
        finite = [score for score in frame.scores if math.isfinite(score)]
        frame.reinitialized = not finite
        if finite:
            maximum = max(finite)
            _normalize_scores(frame.scores)
            for contexts in frame.route_hypotheses:
                for hypothesis in contexts.values():
                    hypothesis.score -= maximum
        return bool(finite)

    def _segment_length_en(self, frame: _ViterbiFrame, edge, segment: int) -> float | None:
        road_frame = getattr(frame.snapshot, "frame", None)
        if road_frame is None:
            return None
        geometry = getattr(edge, "geometry_lonlat", None)
        if geometry is None or segment < 0 or segment + 1 >= len(geometry):
            return None
        try:
            points = []
            for lon, lat in (geometry[segment], geometry[segment + 1]):
                point = llh2ecef(math.radians(float(lat)), math.radians(float(lon)), 0.0)
                points.append(road_frame.ecef_to_enu[:2] @ (point - road_frame.origin_e))
            return float(np.linalg.norm(points[1] - points[0]))
        except (TypeError, ValueError, IndexError, OverflowError):
            return None

    def _unclamped_offset(self, frame: _ViterbiFrame, candidate: RoadCandidate) -> float | None:
        edges = getattr(frame.snapshot.graph, "edges", None)
        if not isinstance(edges, dict):
            return None
        edge = edges.get(candidate.edge_id)
        if edge is None:
            return None
        projection = candidate.projection
        segment = int(getattr(projection, "segment_index", 0))
        segment_length = self._segment_length_en(frame, edge, segment)
        if segment_length is None:
            return None
        try:
            alpha_raw = float(projection.alpha_raw)
            offset = float(projection.offset_m)
        except (TypeError, ValueError):
            return None
        if not (math.isfinite(alpha_raw) and math.isfinite(offset)):
            return None
        alpha = min(1.0, max(0.0, alpha_raw))
        return offset + (alpha_raw - alpha) * segment_length

    def _is_continuation(
        self, frame: _ViterbiFrame, first: RoadCandidate, second: RoadCandidate,
    ) -> bool:
        """判断两条相邻候选边是否属于同一连续道路方向。"""
        edges = getattr(frame.snapshot.graph, "edges", None)
        if not isinstance(edges, dict) or first.edge_id == second.edge_id:
            return False
        edge_first = edges.get(first.edge_id)
        edge_second = edges.get(second.edge_id)
        if edge_first is None or edge_second is None:
            return False
        restricted = getattr(frame.snapshot.graph, "via_restricted_edges", ())
        if first.edge_id in restricted or second.edge_id in restricted:
            return False
        if edge_first.target_id == edge_second.source_id:
            previous, current = first, second
            previous_edge, current_edge = edge_first, edge_second
        elif edge_second.target_id == edge_first.source_id:
            previous, current = second, first
            previous_edge, current_edge = edge_second, edge_first
        else:
            return False
        allows_turn = getattr(frame.snapshot.graph, "allows_turn", None)
        if callable(allows_turn) and not allows_turn(previous.edge_id, current.edge_id):
            return False
        max_angle = math.radians(float(
            getattr(self.config, "continuation_max_angle_deg", 15.0)))
        if abs(_wrap_angle(previous.heading_rad - current.heading_rad)) > max_angle:
            return False
        # Check alternatives in the graph too: top-K may temporarily omit
        # an otherwise legal shallow fork at this shared node.
        outgoing = getattr(frame.snapshot.graph, "outgoing", None)
        if callable(outgoing) and callable(allows_turn):
            for alternative in outgoing(previous_edge.target_id):
                if alternative.edge_id == current.edge_id or not allows_turn(previous.edge_id, alternative.edge_id):
                    continue
                geometry = alternative.geometry_lonlat
                if len(geometry) < 2:
                    continue
                lon0, lat0 = geometry[0]
                lon1, lat1 = geometry[1]
                east = (lon1 - lon0) * math.cos(math.radians(lat0))
                north = lat1 - lat0
                if math.hypot(east, north) > 0 and abs(_wrap_angle(
                        math.atan2(east, north) - previous.heading_rad)) <= max_angle:
                    return False
        gap = float(getattr(self.config, "continuation_max_position_gap_m", 5.0))
        try:
            previous_length = float(previous_edge.length_m)
            previous_offset = float(previous.projection.offset_m)
            current_offset = float(current.projection.offset_m)
        except (TypeError, ValueError):
            return False
        if not (math.isfinite(previous_length) and previous_length >= 0.0
                and math.isfinite(previous_offset) and math.isfinite(current_offset)):
            return False
        # 相邻接续段投影位置连续: 至少一个投影落在共享节点附近。
        # 允许短路段或候选截断在端点时, 另一投影沿连续道路延伸至搜索半径内。
        previous_to_node = max(0.0, previous_length - previous_offset)
        current_to_node = max(0.0, current_offset)
        if min(previous_to_node, current_to_node) > gap:
            return False
        return True

    def _continuation_groups(self, frame: _ViterbiFrame) -> list[list[int]]:
        if frame.continuation_groups is not None:
            return frame.continuation_groups
        count = len(frame.candidates)
        parent = list(range(count))

        def find(index: int) -> int:
            while parent[index] != index:
                parent[index] = parent[parent[index]]
                index = parent[index]
            return index

        # Only merge a non-branching directed chain. A shared predecessor
        # must not transitively collapse two shallow-angle fork hypotheses.
        edges = getattr(frame.snapshot.graph, "edges", None)
        if not isinstance(edges, dict):
            return [[i] for i in range(count)]
        successors = [[] for _ in range(count)]
        predecessors = [[] for _ in range(count)]
        for first in range(count):
            for second in range(count):
                if first == second:
                    continue
                a, b = frame.candidates[first], frame.candidates[second]
                if (edges.get(a.edge_id) is not None and edges.get(b.edge_id) is not None
                        and edges[a.edge_id].target_id == edges[b.edge_id].source_id
                        and self._is_continuation(frame, a, b)):
                    successors[first].append(second)
                    predecessors[second].append(first)
        for first, options in enumerate(successors):
            if len(options) != 1:
                continue
            second = options[0]
            if len(predecessors[second]) != 1:
                continue
            root_first, root_second = find(first), find(second)
            if root_first != root_second:
                parent[root_second] = root_first
        groups: dict[int, list[int]] = {}
        for index in range(count):
            groups.setdefault(find(index), []).append(index)
        frame.continuation_groups = list(groups.values())
        return frame.continuation_groups

    @staticmethod
    def _group_of(groups: list[list[int]], index: int) -> list[int]:
        for group in groups:
            if index in group:
                return group
        return [index]

    def _preferred_in_group(self, frame: _ViterbiFrame, index: int) -> int:
        """组内按沿程位置选边: 优先投影落在边内 (未截断) 的候选。"""
        groups = self._continuation_groups(frame)
        group = self._group_of(groups, index)
        if len(group) <= 1:
            return index
        edges = getattr(frame.snapshot.graph, "edges", None)
        finite_members = [
            member for member in group if math.isfinite(frame.scores[member])
        ]
        members = finite_members or group
        ranked: list[tuple[float, float, float, str, int]] = []
        for member in members:
            candidate = frame.candidates[member]
            unclamped = self._unclamped_offset(frame, candidate)
            edge = edges.get(candidate.edge_id) if isinstance(edges, dict) else None
            if unclamped is not None and edge is not None:
                try:
                    length = float(edge.length_m)
                except (TypeError, ValueError):
                    length = 0.0
                outside = max(0.0, -unclamped, unclamped - max(0.0, length))
            else:
                outside = 0.0
            score = frame.scores[member]
            ranked.append((
                outside,
                float(candidate.projection.distance_m),
                -score if math.isfinite(score) else math.inf,
                candidate.edge_id,
                member,
            ))
        return min(ranked)[-1] if ranked else index

    def _score_gap(self, frame: _ViterbiFrame, index: int) -> float | None:
        groups = self._continuation_groups(frame)
        group_scores: list[float] = []
        for group in groups:
            finite = [frame.scores[member] for member in group
                      if math.isfinite(frame.scores[member])]
            if finite:
                group_scores.append(max(finite))
        if not group_scores:
            return None
        group_scores.sort(reverse=True)
        if len(group_scores) == 1:
            return math.inf
        return max(0.0, float(group_scores[0] - group_scores[1]))

    def _geometry_conflict(self, frame: _ViterbiFrame, index: int) -> bool:
        """唯一可达候选几何明显恶化时回退 (如停车抖动/误锁对向车道)。"""
        finite = [i for i, score in enumerate(frame.scores) if math.isfinite(score)]
        if len(finite) != 1 or finite[0] != index:
            return False
        groups = self._continuation_groups(frame)
        own_group = set(self._group_of(groups, index))
        best_distance = float(frame.candidates[index].projection.distance_m)
        margin = float(getattr(self.config, "geometry_conflict_margin_m", 5.0))
        heading_reliable = self._heading_reliable(frame.obs)
        for other_index, other in enumerate(frame.candidates):
            if other_index in own_group:
                continue
            if heading_reliable:
                try:
                    difference = abs(_wrap_angle(
                        float(other.heading_rad) - float(frame.obs.heading_rad)))
                except (TypeError, ValueError):
                    difference = 0.0
                # 航向可靠时, 对向候选不构成几何更优的合理备选。
                if difference >= math.radians(120.0):
                    continue
            other_distance = float(other.projection.distance_m)
            if other_distance + margin < best_distance:
                return True
        return False

    def _runner_up(self, frame: _ViterbiFrame, index: int):
        groups = self._continuation_groups(frame)
        own_group = set(self._group_of(groups, index))
        best = None
        best_key = None
        for other_index, other in enumerate(frame.candidates):
            if other_index in own_group:
                continue
            score = frame.scores[other_index]
            reachable = math.isfinite(score)
            key = (
                0 if reachable else 1,
                -score if reachable else float(other.projection.distance_m),
                other.edge_id,
            )
            if best_key is None or key < best_key:
                best_key = key
                best = (other, reachable)
        return best

    def _search_radius(self, frame: _ViterbiFrame) -> float | None:
        radius_method = getattr(frame.snapshot.search, "_radius", None)
        if not callable(radius_method):
            return None
        try:
            value = float(radius_method(frame.obs))
            return value if math.isfinite(value) else None
        except Exception:
            return None

    def _position_along_std(self, obs: RoadMatchInput, candidate: RoadCandidate) -> float:
        if obs.covariance_en is None:
            return 0.0
        try:
            covariance = np.asarray(obs.covariance_en, dtype=np.float64)
            if covariance.shape != (2, 2) or not np.all(np.isfinite(covariance)):
                return 0.0
            tangent = np.asarray(candidate.projection.tangent_en, dtype=np.float64)
            variance = float(tangent @ covariance @ tangent)
            return math.sqrt(max(0.0, variance))
        except (TypeError, ValueError, np.linalg.LinAlgError):
            return 0.0

    def _reverse_tolerance_for(
        self, previous: RoadCandidate, current: RoadCandidate,
        current_obs: RoadMatchInput,
    ) -> float:
        base = float(getattr(self.config, "reverse_tolerance_m", 2.0))
        stop = float(getattr(self.config, "stop_reverse_tolerance_m", base))
        if stop <= base:
            return base
        threshold = float(getattr(self.config, "min_speed_mps", 3.0))
        speed = float(current_obs.speed_mps)
        if not math.isfinite(speed) or speed >= threshold:
            return base
        if abs(_wrap_angle(current.heading_rad - previous.heading_rad)) >= math.pi / 2.0:
            return base
        along_std = self._position_along_std(current_obs, current)
        return float(min(stop, base + 3.0 * max(along_std, 0.25)))

    def _is_opposite_switch(self, previous: RoadCandidate, current: RoadCandidate) -> bool:
        return abs(_wrap_angle(current.heading_rad - previous.heading_rad)) >= math.radians(120.0)

    def _has_opposite_motion_evidence(
        self, previous_obs: RoadMatchInput, current_obs: RoadMatchInput,
    ) -> bool:
        if not self._heading_reliable(current_obs):
            return False
        minimum = float(getattr(self.config, "opposite_switch_min_displacement_m", 2.0))
        return self._observed_distance(previous_obs, current_obs) >= minimum

    def _transition_route(
        self, router, previous: RoadCandidate, current: RoadCandidate,
        bound: float, reverse_tolerance: float, history: tuple[str, ...] = (),
    ):
        base = float(getattr(self.config, "reverse_tolerance_m", 2.0))
        if isinstance(router, RoadRouter) and router.graph.restriction_history_size > 1:
            return router.transition(previous, current, bound,
                                     reverse_tolerance_m=reverse_tolerance, history=history)
        if reverse_tolerance > base + 1e-12 and isinstance(router, RoadRouter):
            return router.transition(
                previous, current, bound, reverse_tolerance_m=reverse_tolerance)
        return router.transition(previous, current, bound)

    def _direction_gap(self, frame: _ViterbiFrame, index: int) -> float | None:
        if not self._heading_reliable(frame.obs) or not frame.candidates:
            return 0.0
        best_heading = frame.candidates[index].heading_rad
        max_heading_diff = math.radians(
            float(getattr(self.config, "max_heading_diff_deg", 20.0))
        )
        alternatives = [
            score for candidate_index, (candidate, score) in enumerate(
                zip(frame.candidates, frame.scores)
            )
            if candidate_index != index
            if math.isfinite(score)
            and abs(_wrap_angle(candidate.heading_rad - best_heading)) >= max_heading_diff
        ]
        if not alternatives:
            return math.inf
        best = frame.scores[index]
        return max(0.0, float(best - max(alternatives)))

    def _nearest_result(self, frame: _ViterbiFrame) -> MatchResult:
        sigma_distance = self._position_sigma(frame.obs)
        frame.scores = [
            -0.5 * (candidate.projection.distance_m / sigma_distance) ** 2
            for candidate in frame.candidates
        ]
        frame.previous = [None] * len(frame.candidates)
        frame.routes = [None] * len(frame.candidates)
        _normalize_scores(frame.scores)
        index = min(
            range(len(frame.candidates)),
            key=lambda candidate_index: (
                frame.candidates[candidate_index].projection.distance_m,
                frame.candidates[candidate_index].edge_id,
            ),
        )
        return self._result_for(
            [frame], 0, index, trace=[(0, index)], restart_reason="initial")

    def _trace(self, frames: list[_ViterbiFrame], frame_index: int, candidate_index: int):
        if frames[frame_index].route_hypotheses is not None:
            history = frames[frame_index].route_histories[candidate_index]
            result = []
            for i in range(frame_index, -1, -1):
                hypothesis = frames[i].route_hypotheses[candidate_index].get(history)
                if hypothesis is None:
                    break
                result.append((i, candidate_index, history))
                if hypothesis.previous_index is None:
                    break
                candidate_index, history = hypothesis.previous_index, hypothesis.previous_history
            return list(reversed(result))
        trace: list[tuple[int, int]] = []
        current_frame = frame_index
        current_index: int | None = candidate_index
        while current_index is not None and current_frame >= 0:
            trace.append((current_frame, current_index))
            previous = frames[current_frame].previous[current_index]
            current_frame -= 1
            current_index = previous
        trace.reverse()
        return trace

    def _path_from_trace(
        self, frames: list[_ViterbiFrame], trace: list[tuple[int, int]]
    ) -> tuple[str, ...]:
        if not trace:
            return ()
        first_frame, first_index = trace[0][:2]
        path = (frames[first_frame].candidates[first_index].edge_id,)
        for entry in trace[1:]:
            frame_index, candidate_index = entry[:2]
            frame = frames[frame_index]
            route = (frame.route_hypotheses[candidate_index][entry[2]].route
                     if len(entry) == 3 else frame.routes[candidate_index])
            current_edge = frames[frame_index].candidates[candidate_index].edge_id
            path = _join_path(path, route.path_edge_ids if route else (), (current_edge,))
        return path

    def _result_for(
        self, frames: list[_ViterbiFrame], frame_index: int, candidate_index: int,
        trace: list[tuple[int, int]] | None = None,
        restart_reason: str = "",
    ) -> MatchResult:
        frame = frames[frame_index]
        candidate_index = self._preferred_in_group(frame, candidate_index)
        candidate = frame.candidates[candidate_index]
        gap = self._score_gap(frame, candidate_index)
        direction_gap = self._direction_gap(frame, candidate_index)
        ambiguous = gap is not None and gap < float(getattr(self.config, "min_log_score_gap", 2.0))
        conflict = not ambiguous and self._geometry_conflict(frame, candidate_index)
        runner_up = self._runner_up(frame, candidate_index)
        runner_up_candidate, runner_up_reachable = (
            runner_up if runner_up is not None else (None, None))
        if trace is None:
            trace = self._trace(frames, frame_index, candidate_index)
        path = self._path_from_trace(frames, trace)
        if trace and trace[-1][1] != candidate_index and path:
            path = _join_path(path, (candidate.edge_id,))
        status: MatchStatus = (
            "unmatched" if conflict else ("ambiguous" if ambiguous else "matched"))
        reason = ("geometry_degraded" if conflict
                  else ("ambiguous" if ambiguous else ""))
        return MatchResult(
            timestamp=frame.obs.timestamp,
            snapshot_id=frame.snapshot.graph.snapshot_id,
            status=status,
            candidate=candidate,
            candidate_count=len(frame.candidates),
            log_score=float(frame.scores[candidate_index]),
            score_gap=gap,
            direction_gap=direction_gap,
            streak=0 if conflict else len(trace),
            path_edge_ids=() if conflict else path,
            reason=reason,
            runner_up_edge_id=(runner_up_candidate.edge_id
                               if runner_up_candidate is not None else None),
            runner_up_offset_m=(float(runner_up_candidate.projection.offset_m)
                                if runner_up_candidate is not None else None),
            runner_up_distance_m=(float(runner_up_candidate.projection.distance_m)
                                  if runner_up_candidate is not None else None),
            runner_up_reachable=runner_up_reachable,
            search_radius_m=self._search_radius(frame),
            restart_reason=restart_reason,
        )

    def _empty_result(self, obs: RoadMatchInput, snapshot: RoadMapSnapshot, reason: str) -> MatchResult:
        status = "outside" if reason == "no_candidate" else "unmatched"
        radius = None
        radius_method = getattr(getattr(snapshot, "search", None), "_radius", None)
        if callable(radius_method):
            try:
                radius = float(radius_method(obs))
            except Exception:
                radius = None
        return MatchResult(
            timestamp=obs.timestamp,
            snapshot_id=snapshot.graph.snapshot_id,
            status=status,
            candidate=None,
            candidate_count=0,
            log_score=None,
            score_gap=None,
            direction_gap=None,
            streak=0,
            path_edge_ids=(),
            reason=reason,
            search_radius_m=radius,
            restart_reason=reason,
        )

    def step(self, obs: RoadMatchInput, snapshot: RoadMapSnapshot) -> MatchResult:
        if not math.isfinite(float(obs.timestamp)):
            raise ValueError("road observation timestamp must be finite")
        snapshot_id = snapshot.graph.snapshot_id
        restart_reason = ""
        if self._snapshot_id != snapshot_id:
            self._frames.clear()
            self._snapshot_id = snapshot_id
            restart_reason = "snapshot_changed"
        if self._last_timestamp is not None and obs.timestamp <= self._last_timestamp:
            self._frames.clear()
            self._last_timestamp = obs.timestamp
            return self._empty_result(obs, snapshot, "non_monotonic_time")
        gap = None if self._last_timestamp is None else obs.timestamp - self._last_timestamp
        self._last_timestamp = obs.timestamp
        if gap is not None and gap > float(getattr(self.config, "max_gap_s", 5.0)):
            self._frames.clear()
            restart_reason = "gap"
        if self._frames and getattr(snapshot.graph, "restriction_history_size", 1) > 1:
            if obs.timestamp - self._frames[-1].obs.timestamp > float(getattr(self.config, "max_gap_s", 5.0)):
                self._frames.clear()
                restart_reason = "gap"

        frame = self._make_frame(obs, snapshot)
        if not frame.candidates:
            if getattr(snapshot.graph, "restriction_history_size", 1) <= 1:
                self._frames.clear()
            return self._empty_result(obs, snapshot, "no_candidate")

        if str(getattr(self.config, "matcher", "hmm")) == "nearest":
            self._frames.clear()
            return self._nearest_result(frame)

        if not self._frames:
            restart_reason = restart_reason or "initial"
        self._frames.append(frame)
        window_size = max(1, int(getattr(self.config, "window_size", 16)))
        if len(self._frames) > window_size:
            del self._frames[:-window_size]
            if len(self._frames) > 1:
                first = self._frames[0]
                first.previous = [None] * len(first.candidates)
                first.routes = [None] * len(first.candidates)
                first.reinitialized = True
        start_index = 0 if len(self._frames) == 1 else len(self._frames) - 1
        if not self._recompute(self._frames, start_index):
            # A rejected transition must not immediately erase a known
            # approach to a via-way restriction and allow the same exit
            # on the very next sample.
            if getattr(snapshot.graph, "restriction_history_size", 1) > 1 and len(self._frames) > 1:
                self._frames.pop()
                if obs.timestamp - self._frames[-1].obs.timestamp > float(getattr(self.config, "max_gap_s", 5.0)):
                    self._frames.clear()
            else:
                self._frames.clear()
            return self._empty_result(obs, snapshot, "no_transition")
        current = self._frames[-1]
        index = max(range(len(current.scores)), key=current.scores.__getitem__)
        result = self._result_for(
            self._frames, len(self._frames) - 1, index,
            restart_reason=restart_reason)
        if result.reason == "geometry_degraded":
            self._frames.clear()
        return result

    def _decode_segment(self, frames: list[_ViterbiFrame]) -> list[MatchResult]:
        if not frames:
            return []
        results: list[MatchResult] = []
        start = 0
        for index in range(1, len(frames) + 1):
            if index == len(frames) or frames[index].reinitialized:
                part = frames[start:index]
                best_index = max(range(len(part[-1].scores)), key=part[-1].scores.__getitem__)
                selected: list[int | None] = [None] * len(part)
                histories = {}
                for entry in self._trace(part, len(part)-1, best_index):
                    part_index, candidate_index = entry[:2]
                    selected[part_index] = candidate_index
                    if len(entry) == 3:
                        histories[part_index] = entry[2]
                path: tuple[str, ...] = ()
                streak = 0
                for part_index, candidate_index in enumerate(selected):
                    if candidate_index is None:
                        continue
                    frame = part[part_index]
                    original_index = candidate_index
                    candidate_index = self._preferred_in_group(frame, candidate_index)
                    candidate = frame.candidates[candidate_index]
                    route = (frame.route_hypotheses[original_index][histories[part_index]].route
                             if part_index in histories else frame.routes[original_index])
                    if not path:
                        path = (candidate.edge_id,)
                        streak = 1
                    elif route is not None and selected[part_index - 1] is not None:
                        path = _join_path(path, route.path_edge_ids, (candidate.edge_id,))
                        streak += 1
                    else:
                        path = (candidate.edge_id,)
                        streak = 1
                    gap = self._score_gap(frame, candidate_index)
                    ambiguous = gap is not None and gap < float(getattr(self.config, "min_log_score_gap", 2.0))
                    conflict = (not ambiguous
                                and self._geometry_conflict(frame, candidate_index))
                    runner_up = self._runner_up(frame, candidate_index)
                    runner_up_candidate, runner_up_reachable = (
                        runner_up if runner_up is not None else (None, None))
                    restart_reason = ("initial" if part_index == 0 and start == 0
                                      else "no_transition")
                    results.append(MatchResult(
                        timestamp=frame.obs.timestamp,
                        snapshot_id=frame.snapshot.graph.snapshot_id,
                        status=("unmatched" if conflict
                                else ("ambiguous" if ambiguous else "matched")),
                        candidate=candidate,
                        candidate_count=len(frame.candidates),
                        log_score=float(frame.scores[candidate_index]),
                        score_gap=gap,
                        direction_gap=self._direction_gap(frame, candidate_index),
                        streak=0 if conflict else streak,
                        path_edge_ids=() if conflict else path,
                        reason=("geometry_degraded" if conflict
                                else ("ambiguous" if ambiguous else "")),
                        runner_up_edge_id=(
                            runner_up_candidate.edge_id
                            if runner_up_candidate is not None else None),
                        runner_up_offset_m=(
                            float(runner_up_candidate.projection.offset_m)
                            if runner_up_candidate is not None else None),
                        runner_up_distance_m=(
                            float(runner_up_candidate.projection.distance_m)
                            if runner_up_candidate is not None else None),
                        runner_up_reachable=runner_up_reachable,
                        search_radius_m=self._search_radius(frame),
                        restart_reason=restart_reason,
                    ))
                start = index
        return results

    def match_trajectory(
        self, observations: Iterable[RoadMatchInput], snapshot: RoadMapSnapshot
    ) -> list[MatchResult]:
        """Run full-trajectory Viterbi, while preserving gaps as unmatched rows."""
        self.reset()
        if getattr(snapshot.graph, "restriction_history_size", 1) > 1:
            # Preserve known turn histories across short failed associations;
            # the causal path is safer than segment-local offline resets.
            results = [self.step(obs, snapshot) for obs in observations]
            self.reset()
            return results
        if str(getattr(self.config, "matcher", "hmm")) == "nearest":
            results: list[MatchResult] = []
            last_timestamp: float | None = None
            for obs in observations:
                if not math.isfinite(float(obs.timestamp)):
                    raise ValueError("road observation timestamp must be finite")
                if last_timestamp is not None and obs.timestamp <= last_timestamp:
                    results.append(self._empty_result(obs, snapshot, "non_monotonic_time"))
                    last_timestamp = obs.timestamp
                    continue
                last_timestamp = obs.timestamp
                frame = self._make_frame(obs, snapshot)
                if not frame.candidates:
                    results.append(self._empty_result(obs, snapshot, "no_candidate"))
                    continue
                results.append(self._nearest_result(frame))
            self.reset()
            return results

        frames: list[_ViterbiFrame] = []
        results: list[MatchResult] = []
        last_timestamp: float | None = None
        for obs in observations:
            if not math.isfinite(float(obs.timestamp)):
                raise ValueError("road observation timestamp must be finite")
            if last_timestamp is not None and obs.timestamp <= last_timestamp:
                results.extend(self._decode_segment(frames))
                frames = []
                results.append(self._empty_result(obs, snapshot, "non_monotonic_time"))
                last_timestamp = obs.timestamp
                continue
            if (
                last_timestamp is not None
                and obs.timestamp - last_timestamp > float(getattr(self.config, "max_gap_s", 5.0))
            ):
                results.extend(self._decode_segment(frames))
                frames = []
            last_timestamp = obs.timestamp
            frame = self._make_frame(obs, snapshot)
            if not frame.candidates:
                results.extend(self._decode_segment(frames))
                frames = []
                results.append(self._empty_result(obs, snapshot, "no_candidate"))
                continue
            frames.append(frame)
            if not self._recompute(frames, len(frames) - 1):
                results.extend(self._decode_segment(frames[:-1]))
                frames = []
                results.append(self._empty_result(obs, snapshot, "no_transition"))
        results.extend(self._decode_segment(frames))
        self.reset()
        return results


class RoadMatchProvider:
    """Build native matcher input from a propagated epoch and a map service."""

    def __init__(self, config: RoadConfig, service):
        if isinstance(config, dict):
            config = RoadConfig.from_config(config)
        self.config = config
        self.service = service
        self.matcher = RoadMatcher(config)
        self._last_input: RoadMatchInput | None = None

    @staticmethod
    def _skew(vector: np.ndarray) -> np.ndarray:
        x, y, z = map(float, vector)
        return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]], dtype=np.float64)

    def _project_covariance(
        self, context: RoadEpochContext, snapshot: RoadMapSnapshot, lever_e: np.ndarray
    ) -> np.ndarray | None:
        covariance = np.asarray(context.covariance, dtype=np.float64)
        if covariance.ndim != 2 or covariance.shape[0] != covariance.shape[1] or covariance.shape[0] < 6:
            return None
        size = covariance.shape[0]
        if not np.all(np.isfinite(covariance)):
            return None
        jacobian = np.zeros((3, size), dtype=np.float64)
        jacobian[:, :3] = np.eye(3)
        jacobian[:, 3:6] = -self._skew(lever_e)
        if size >= 9:
            jacobian[:, 6:9] = context.C_b_e
        point_covariance = jacobian @ covariance @ jacobian.T
        horizontal = snapshot.frame.ecef_to_enu[:2]
        result = horizontal @ point_covariance @ horizontal.T
        result = 0.5 * (result + result.T)
        if not np.all(np.isfinite(result)):
            return None
        diagonal = np.diag(result).copy()
        for index, value in enumerate(diagonal):
            if value < 1e-9:
                result[index, index] = 1e-9
        return result

    def __call__(self, context: RoadEpochContext):
        ensure_coverage = getattr(self.service, "ensure_coverage", None)
        if callable(ensure_coverage):
            ensure_coverage(context.pos_e)
        snapshot = self.service.snapshot()
        if snapshot is None:
            return None
        if not math.isfinite(float(context.timestamp)):
            return None
        position_e = np.asarray(context.pos_e, dtype=np.float64)
        velocity_e = np.asarray(context.vel_e, dtype=np.float64)
        rotation = np.asarray(context.C_b_e, dtype=np.float64)
        if position_e.shape != (3,) or velocity_e.shape != (3,) or rotation.shape != (3, 3):
            return None
        lever_b = np.asarray(context.imu_leverarm, dtype=np.float64)
        if lever_b.shape != (3,) or not np.all(np.isfinite(lever_b)):
            lever_b = np.zeros(3, dtype=np.float64)
        lever_e = rotation @ lever_b
        constraint_e = position_e + lever_e
        horizontal = snapshot.frame.ecef_to_enu[:2]
        position_en_vector = snapshot.frame.ecef_to_enu @ (
            constraint_e - snapshot.frame.origin_e
        )
        velocity_en = horizontal @ velocity_e
        speed = float(np.linalg.norm(velocity_en))

        try:
            vehicle_rotation = context_vehicle_rotation(context)
            if vehicle_rotation.shape != (3, 3) or not np.all(np.isfinite(vehicle_rotation)):
                raise ValueError("invalid vehicle rotation")
            forward_b = vehicle_rotation[0]
        except (TypeError, ValueError):
            forward_b = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        forward_en = horizontal @ (rotation @ forward_b)
        if float(np.linalg.norm(forward_en)) > 1e-9:
            heading = math.atan2(float(forward_en[0]), float(forward_en[1]))
        else:
            heading = None

        previous = self._last_input
        displacement = None
        if previous is not None and context.timestamp > previous.timestamp:
            delta = np.asarray(position_en_vector[:2]) - np.asarray(previous.position_en)
            value = float(np.linalg.norm(delta))
            if math.isfinite(value):
                displacement = value
        road_input = RoadMatchInput(
            timestamp=float(context.timestamp),
            position_e=np.array(constraint_e, dtype=np.float64, copy=True),
            position_en=(float(position_en_vector[0]), float(position_en_vector[1])),
            covariance_en=self._project_covariance(context, snapshot, lever_e),
            heading_rad=heading,
            speed_mps=speed,
            displacement_m=displacement,
        )
        self._last_input = road_input
        match = self.matcher.step(road_input, snapshot)
        return match, snapshot.graph

    def reset(self) -> None:
        self.matcher.reset()
        self._last_input = None
