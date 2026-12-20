"""增量和离线路网匹配。

结合候选投影、运动信息和路由距离进行 HMM 评分与 Viterbi 回溯。在线只使用已到达历元，离线可恢复完整路径。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable

import numpy as np

from src.core.ins.constraints import _build_R_b_v

from .road_config import RoadConfig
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
class _ViterbiFrame:
    obs: RoadMatchInput
    candidates: list[RoadCandidate]
    emissions: list[float]
    scores: list[float]
    previous: list[int | None]
    routes: list[RouteResult | None]
    snapshot: RoadMapSnapshot
    reinitialized: bool = False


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
            if index == 0 or not frame.candidates or not frames[index - 1].candidates:
                frame.scores = list(frame.emissions)
                _normalize_scores(frame.scores)
                frame.reinitialized = index == 0
                last_has_score = any(math.isfinite(score) for score in frame.scores)
                continue

            previous_frame = frames[index - 1]
            bound = self._max_transition_distance(previous_frame.obs, frame.obs)
            frame.scores = [-math.inf] * len(frame.candidates)
            any_transition = False
            for current_index, current_candidate in enumerate(frame.candidates):
                best_score = -math.inf
                best_previous: int | None = None
                best_route: RouteResult | None = None
                for previous_index, previous_candidate in enumerate(previous_frame.candidates):
                    if not math.isfinite(previous_frame.scores[previous_index]):
                        continue
                    route = frame.snapshot.router.transition(
                        previous_candidate, current_candidate, bound
                    )
                    if route is None:
                        continue
                    score = previous_frame.scores[previous_index] + self._transition_score(
                        previous_frame.obs, frame.obs, route
                    )
                    if score > best_score:
                        best_score = score
                        best_previous = previous_index
                        best_route = route
                if best_previous is not None and math.isfinite(best_score):
                    frame.scores[current_index] = frame.emissions[current_index] + best_score
                    frame.previous[current_index] = best_previous
                    frame.routes[current_index] = best_route
                    any_transition = True
            _normalize_scores(frame.scores)
            frame.reinitialized = not any_transition
            last_has_score = any(math.isfinite(score) for score in frame.scores)
        return last_has_score

    def _score_gap(self, frame: _ViterbiFrame, index: int) -> float | None:
        values = sorted(
            (score for score in frame.scores if math.isfinite(score)), reverse=True
        )
        if not values:
            return None
        if len(values) == 1:
            return math.inf
        return max(0.0, float(values[0] - values[1]))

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
        return self._result_for([frame], 0, index, trace=[(0, index)])

    def _trace(self, frames: list[_ViterbiFrame], frame_index: int, candidate_index: int):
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
        first_frame, first_index = trace[0]
        path = (frames[first_frame].candidates[first_index].edge_id,)
        for frame_index, candidate_index in trace[1:]:
            route = frames[frame_index].routes[candidate_index]
            current_edge = frames[frame_index].candidates[candidate_index].edge_id
            path = _join_path(path, route.path_edge_ids if route else (), (current_edge,))
        return path

    def _result_for(
        self, frames: list[_ViterbiFrame], frame_index: int, candidate_index: int,
        trace: list[tuple[int, int]] | None = None,
    ) -> MatchResult:
        frame = frames[frame_index]
        candidate = frame.candidates[candidate_index]
        gap = self._score_gap(frame, candidate_index)
        direction_gap = self._direction_gap(frame, candidate_index)
        ambiguous = gap is not None and gap < float(getattr(self.config, "min_log_score_gap", 2.0))
        if trace is None:
            trace = self._trace(frames, frame_index, candidate_index)
        path = self._path_from_trace(frames, trace)
        return MatchResult(
            timestamp=frame.obs.timestamp,
            snapshot_id=frame.snapshot.graph.snapshot_id,
            status="ambiguous" if ambiguous else "matched",
            candidate=candidate,
            candidate_count=len(frame.candidates),
            log_score=float(frame.scores[candidate_index]),
            score_gap=gap,
            direction_gap=direction_gap,
            streak=len(trace),
            path_edge_ids=path,
            reason="ambiguous" if ambiguous else "",
        )

    def _empty_result(self, obs: RoadMatchInput, snapshot: RoadMapSnapshot, reason: str) -> MatchResult:
        status = "outside" if reason == "no_candidate" else "unmatched"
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
        )

    def step(self, obs: RoadMatchInput, snapshot: RoadMapSnapshot) -> MatchResult:
        if not math.isfinite(float(obs.timestamp)):
            raise ValueError("road observation timestamp must be finite")
        snapshot_id = snapshot.graph.snapshot_id
        if self._snapshot_id != snapshot_id:
            self._frames.clear()
            self._snapshot_id = snapshot_id
        if self._last_timestamp is not None and obs.timestamp <= self._last_timestamp:
            self._frames.clear()
            self._last_timestamp = obs.timestamp
            return self._empty_result(obs, snapshot, "non_monotonic_time")
        gap = None if self._last_timestamp is None else obs.timestamp - self._last_timestamp
        self._last_timestamp = obs.timestamp
        if gap is not None and gap > float(getattr(self.config, "max_gap_s", 5.0)):
            self._frames.clear()

        frame = self._make_frame(obs, snapshot)
        if not frame.candidates:
            self._frames.clear()
            return self._empty_result(obs, snapshot, "no_candidate")

        if str(getattr(self.config, "matcher", "hmm")) == "nearest":
            self._frames.clear()
            return self._nearest_result(frame)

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
            self._frames.clear()
            return self._empty_result(obs, snapshot, "no_transition")
        current = self._frames[-1]
        index = max(range(len(current.scores)), key=current.scores.__getitem__)
        return self._result_for(self._frames, len(self._frames) - 1, index)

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
                current: int | None = best_index
                for part_index in range(len(part) - 1, -1, -1):
                    selected[part_index] = current
                    if current is None:
                        break
                    current = part[part_index].previous[current]
                path: tuple[str, ...] = ()
                streak = 0
                for part_index, candidate_index in enumerate(selected):
                    if candidate_index is None:
                        continue
                    frame = part[part_index]
                    candidate = frame.candidates[candidate_index]
                    route = frame.routes[candidate_index]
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
                    results.append(MatchResult(
                        timestamp=frame.obs.timestamp,
                        snapshot_id=frame.snapshot.graph.snapshot_id,
                        status="ambiguous" if ambiguous else "matched",
                        candidate=candidate,
                        candidate_count=len(frame.candidates),
                        log_score=float(frame.scores[candidate_index]),
                        score_gap=gap,
                        direction_gap=self._direction_gap(frame, candidate_index),
                        streak=streak,
                        path_edge_ids=path,
                        reason="ambiguous" if ambiguous else "",
                    ))
                start = index
        return results

    def match_trajectory(
        self, observations: Iterable[RoadMatchInput], snapshot: RoadMapSnapshot
    ) -> list[MatchResult]:
        """Run full-trajectory Viterbi, while preserving gaps as unmatched rows."""
        self.reset()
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
            imu_angle = np.asarray(context.imu_angle, dtype=np.float64).reshape(-1)
            if imu_angle.size >= 2 and np.all(np.isfinite(imu_angle[:2])):
                forward_b = _build_R_b_v(float(imu_angle[0]), float(imu_angle[1]))[0]
            else:
                forward_b = np.array([1.0, 0.0, 0.0], dtype=np.float64)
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
