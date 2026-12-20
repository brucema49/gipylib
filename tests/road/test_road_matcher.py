import math
from types import SimpleNamespace

import numpy as np
import pytest

from src.core.road.candidate_search import CandidateSearch
from src.core.road.road_config import RoadConfig
from src.core.road.road_geometry import RoadFrame
from src.core.road.road_matcher import RoadMatcher
import src.core.road.road_matcher as road_matcher_module
from src.core.road.road_routing import RoadRouter
from src.core.road.road_types import (
    BoundingBox,
    Projection,
    RoadEdge,
    RoadEpochContext,
    RoadGraph,
    RoadMatchInput,
    RoadNode,
    RoadMapSnapshot,
    RoadCandidate,
    RouteResult,
)


def _graph():
    edges = {
        "left": RoadEdge("left", (1,), 1, 2, ((0.0, 0.0), (0.0, 0.004)), 442.3, 8.0, {}),
        "right": RoadEdge("right", (2,), 3, 4, ((0.00015, 0.0), (0.00015, 0.004)), 442.3, 8.0, {}),
    }
    nodes = {
        1: RoadNode(1, 0.0, 0.0, {}), 2: RoadNode(2, 0.0, 0.004, {}),
        3: RoadNode(3, 0.00015, 0.0, {}), 4: RoadNode(4, 0.00015, 0.004, {}),
    }
    return RoadGraph("match", BoundingBox(-1, -1, 1, 1), nodes, edges, (), {
        1: ("left",), 3: ("right",),
    })


def _snapshot(config):
    graph = _graph()
    frame = RoadFrame.from_llh(0.0, 0.0, 0.0)
    return RoadMapSnapshot(graph, frame, CandidateSearch(graph, frame, config), RoadRouter(graph))


def _obs(t, east, north, *, displacement=None):
    return RoadMatchInput(t, np.zeros(3), (east, north), np.diag([1.0, 1.0]), 0.0, 12.0, displacement)


def _scripted_candidate(edge_id, distance_m, heading_rad=0.0):
    projection = Projection(
        0, (0.0, 0.0), 0.0, 0.0, distance_m, 0.0,
        (1.0, 0.0), (0.0, 1.0),
    )
    return RoadCandidate(
        edge_id, projection, (0.0, 0.0), heading_rad, 8.0, None, None,
    )


class _ScriptedSearch:
    def __init__(self, layers):
        self.layers = layers

    def query(self, obs):
        return list(self.layers[obs.timestamp])


class _ScriptedRouter:
    def __init__(self, allowed, *, length_m=0.0):
        self.allowed = set(allowed)
        self.length_m = length_m
        self.calls = 0

    def transition(self, previous, current, _bound):
        self.calls += 1
        if (previous.edge_id, current.edge_id) not in self.allowed:
            return None
        return RouteResult(self.length_m, ())


def _scripted_snapshot(layers, allowed=(), *, route_length_m=0.0):
    graph = SimpleNamespace(snapshot_id="scripted")
    return RoadMapSnapshot(
        graph, None, _ScriptedSearch(layers),
        _ScriptedRouter(allowed, length_m=route_length_m),
    )


def _matcher_config(**overrides):
    values = {
        "enabled": True,
        "candidate_k": 8,
        "min_radius_m": 1.0,
        "max_radius_m": 100.0,
        "window_size": 8,
        "min_match_streak": 1,
    }
    values.update(overrides)
    return RoadConfig.from_config({"road": values})


def test_matcher_uses_incremental_viterbi_without_future_observations():
    config = RoadConfig.from_config({"road": {
        "enabled": True, "candidate_k": 2, "min_radius_m": 5.0, "max_radius_m": 50.0,
        "window_size": 4, "min_match_streak": 1,
    }})
    snapshot = _snapshot(config)
    matcher = RoadMatcher(config)

    first = matcher.step(_obs(0.0, 0.0, 20.0), snapshot)
    second = matcher.step(_obs(0.5, 0.0, 27.5, displacement=7.5), snapshot)

    assert first.status == "matched"
    assert first.candidate is not None and first.candidate.edge_id == "left"
    assert second.status == "matched"
    assert second.path_edge_ids == ("left",)
    assert second.streak >= 2
    assert second.score_gap is not None


def test_matcher_reports_outside_and_restarts_after_a_time_gap():
    config = RoadConfig.from_config({"road": {
        "enabled": True, "min_radius_m": 5.0, "max_radius_m": 30.0,
        "min_match_streak": 1, "max_gap_s": 2.0,
    }})
    snapshot = _snapshot(config)
    matcher = RoadMatcher(config)

    outside = matcher.step(_obs(0.0, 100.0, 20.0), snapshot)
    after_gap = matcher.step(_obs(3.0, 0.0, 20.0), snapshot)

    assert outside.status == "outside"
    assert after_gap.status == "matched"
    assert after_gap.streak == 1


def test_road_match_provider_builds_projection_covariance_and_heading():
    config = RoadConfig.from_config({"road": {
        "enabled": True, "candidate_k": 1, "min_radius_m": 5.0, "max_radius_m": 50.0,
        "min_match_streak": 1,
    }})
    snapshot = _snapshot(config)
    coverage_calls = []
    service = SimpleNamespace(
        snapshot=lambda: snapshot,
        ensure_coverage=lambda position: coverage_calls.append(position),
    )
    provider_class = getattr(road_matcher_module, "RoadMatchProvider", None)
    assert provider_class is not None
    provider = provider_class(config, service)
    frame = snapshot.frame
    pos = frame.origin_e + frame.ecef_to_enu.T @ np.array([0.0, 20.0, 0.0])
    body_to_enu = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    c_b_e = frame.ecef_to_enu.T @ body_to_enu
    context = RoadEpochContext(
        generation=0, timestamp=1.0, pos_e=pos, vel_e=frame.ecef_to_enu.T @ np.array([0.0, 12.0, 0.0]),
        C_b_e=c_b_e, imu_angle=np.zeros(2), imu_leverarm=np.array([2.0, 0.0, 0.0]),
        covariance=np.diag([1.0] * 9), gyro_rad_s=np.zeros(3), is_static=False,
        meas_count=10, last_gnss_update_time=None,
    )

    result = provider(context)

    assert result is not None
    match, graph = result
    assert graph is snapshot.graph
    assert match.status == "matched"
    assert provider._last_input is not None
    assert provider._last_input.covariance_en is not None
    assert np.all(np.isfinite(provider._last_input.covariance_en))
    assert provider._last_input.heading_rad == pytest.approx(0.0)
    assert len(coverage_calls) == 1
    assert np.array_equal(coverage_calls[0], pos)
    provider.reset()
    assert provider._last_input is None


def test_recompute_sets_unreachable_candidates_to_negative_infinity():
    config = _matcher_config()
    snapshot = _scripted_snapshot(
        {
            0.0: [_scripted_candidate("start", 0.0)],
            1.0: [
                _scripted_candidate("reachable", 5.0),
                _scripted_candidate("unreachable", 0.0),
            ],
        },
        allowed={("start", "reachable")},
    )
    matcher = RoadMatcher(config)

    matcher.step(_obs(0.0, 0.0, 0.0), snapshot)
    result = matcher.step(_obs(1.0, 0.0, 0.0), snapshot)

    assert result.candidate is not None
    assert result.candidate.edge_id == "reachable"
    assert matcher._frames[-1].scores[1] == -math.inf


def test_full_transition_break_returns_unmatched_and_next_observation_recaptures():
    config = _matcher_config()
    snapshot = _scripted_snapshot(
        {
            0.0: [_scripted_candidate("start", 0.0)],
            1.0: [_scripted_candidate("broken", 0.0)],
            2.0: [_scripted_candidate("recaptured", 0.0)],
        },
    )
    matcher = RoadMatcher(config)

    first = matcher.step(_obs(0.0, 0.0, 0.0), snapshot)
    broken = matcher.step(_obs(1.0, 0.0, 0.0), snapshot)
    recaptured = matcher.step(_obs(2.0, 0.0, 0.0), snapshot)

    assert first.status == "matched"
    assert broken.status == "unmatched"
    assert broken.reason == "no_transition"
    assert recaptured.status == "matched"
    assert recaptured.candidate is not None
    assert recaptured.candidate.edge_id == "recaptured"
    assert recaptured.streak == 1


def test_step_updates_only_new_layer_and_normalizes_scores():
    config = _matcher_config()
    layers = {
        0.0: [_scripted_candidate("a0", 0.0), _scripted_candidate("b0", 1.0)],
        1.0: [_scripted_candidate("a1", 0.0), _scripted_candidate("b1", 1.0)],
        2.0: [_scripted_candidate("a2", 0.0), _scripted_candidate("b2", 1.0)],
    }
    allowed = {
        (previous, current)
        for previous in ("a0", "b0", "a1", "b1")
        for current in ("a1", "b1", "a2", "b2")
    }
    snapshot = _scripted_snapshot(layers, allowed, route_length_m=0.0)
    matcher = RoadMatcher(config)

    matcher.step(_obs(0.0, 0.0, 0.0), snapshot)
    matcher.step(_obs(1.0, 0.0, 0.0), snapshot)
    calls_after_second = snapshot.router.calls
    matcher.step(_obs(2.0, 0.0, 0.0), snapshot)

    assert calls_after_second == 4
    assert snapshot.router.calls == 8
    for frame in matcher._frames:
        finite = [score for score in frame.scores if math.isfinite(score)]
        assert finite
        assert max(finite) == pytest.approx(0.0)


def test_direction_gap_uses_configured_heading_difference():
    config = _matcher_config(max_heading_diff_deg=20.0)
    snapshot = _scripted_snapshot({
        0.0: [
            _scripted_candidate("same_direction", 0.0, 0.0),
            _scripted_candidate("different_direction", 0.0, math.radians(30.0)),
        ],
    })
    matcher = RoadMatcher(config)

    result = matcher.step(_obs(0.0, 0.0, 0.0), snapshot)

    assert result.candidate is not None
    assert result.candidate.edge_id == "same_direction"
    assert result.direction_gap is not None
    assert math.isfinite(result.direction_gap)


def test_nearest_matcher_selects_geometrically_nearest_candidate():
    config = _matcher_config(matcher="nearest")
    snapshot = _scripted_snapshot({
        0.0: [
            _scripted_candidate("heading_aligned_but_far", 5.0, 0.0),
            _scripted_candidate("nearest", 1.0, math.pi),
        ],
    })
    matcher = RoadMatcher(config)

    result = matcher.step(_obs(0.0, 0.0, 0.0), snapshot)

    assert result.candidate is not None
    assert result.candidate.edge_id == "nearest"


def test_projection_covariance_uses_negative_attitude_skew_jacobian():
    config = _matcher_config()
    snapshot = _snapshot(config)
    provider = road_matcher_module.RoadMatchProvider(config, SimpleNamespace(snapshot=lambda: snapshot))
    cross = np.array(
        [[0.2, 0.0, -0.1], [0.3, -0.2, 0.0], [0.0, 0.4, 0.1]],
        dtype=np.float64,
    )
    covariance = np.zeros((6, 6), dtype=np.float64)
    covariance[:3, 3:6] = cross
    covariance[3:6, :3] = cross.T
    context = RoadEpochContext(
        generation=0, timestamp=1.0, pos_e=np.zeros(3), vel_e=np.zeros(3),
        C_b_e=np.eye(3), imu_angle=np.zeros(2), imu_leverarm=np.zeros(3),
        covariance=covariance, gyro_rad_s=np.zeros(3), is_static=False,
        meas_count=0, last_gnss_update_time=None,
    )
    lever_e = np.array([1.0, 2.0, 3.0])

    actual = provider._project_covariance(context, snapshot, lever_e)
    jacobian = np.zeros((3, 6), dtype=np.float64)
    jacobian[:, :3] = np.eye(3)
    jacobian[:, 3:6] = -provider._skew(lever_e)
    expected = snapshot.frame.ecef_to_enu[:2] @ (
        jacobian @ covariance @ jacobian.T
    ) @ snapshot.frame.ecef_to_enu[:2].T
    expected = 0.5 * (expected + expected.T)
    for index in range(expected.shape[0]):
        expected[index, index] = max(expected[index, index], 1e-9)

    assert actual is not None
    assert np.allclose(actual, expected)
