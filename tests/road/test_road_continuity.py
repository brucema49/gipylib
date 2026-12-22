"""路网匹配连续性与中断问题回归测试 (issue/12-19路网信息.md §5)。"""
import math

import numpy as np

from src.core.road.road_config import RoadConfig
from src.core.road.road_geometry import RoadFrame
from src.core.road.road_matcher import RoadMatcher
from src.core.road.road_routing import RoadRouter
from src.core.road.road_types import (
    BoundingBox,
    Projection,
    RoadCandidate,
    RoadEdge,
    RoadGraph,
    RoadMapSnapshot,
    RoadMatchInput,
    RoadNode,
    RouteResult,
    TurnRestriction,
)


def _graph():
    edges = {
        # 南北向道路, 在 node2 处由 A0/A1 分段接续
        "A:0": RoadEdge("A:0", (100,), 1, 2,
                        ((0.0, 0.0), (0.0, 0.001)), 111.319, 8.0, {}),
        "A:1": RoadEdge("A:1", (100,), 2, 3,
                        ((0.0, 0.001), (0.0, 0.002)), 111.319, 8.0, {}),
        # 对向车道 (node3 -> node2 -> node1), 与 A 在 node2 可合法转移
        "B:0": RoadEdge("B:0", (101,), 3, 2,
                        ((0.0001, 0.002), (0.0001, 0.001)), 111.319, 8.0, {}),
        "B:1": RoadEdge("B:1", (101,), 2, 1,
                        ((0.0001, 0.001), (0.0001, 0.0)), 111.319, 8.0, {}),
        # 真实分叉: 与 A 在 node2 共享节点但切线夹角 68°
        "F:0": RoadEdge("F:0", (102,), 2, 4,
                        ((0.0, 0.001), (0.001, 0.0014)), 119.7, 8.0, {}),
    }
    nodes = {
        1: RoadNode(1, 0.0, 0.0, {}),
        2: RoadNode(2, 0.0, 0.001, {}),
        3: RoadNode(3, 0.0, 0.002, {}),
        4: RoadNode(4, 0.001, 0.0014, {}),
    }
    outgoing = {1: ("A:0",), 2: ("A:1", "F:0", "B:1"), 3: ("B:0",)}
    return RoadGraph("continuity", BoundingBox(-1, -1, 1, 1), nodes, edges, (),
                     outgoing)


def test_shallow_fork_keeps_independent_hypotheses():
    from dataclasses import replace
    graph = _graph()
    edges = dict(graph.edges)
    edges["F:0"] = replace(edges["F:0"], geometry_lonlat=((0., .001), (.00014, .002)))
    graph = replace(graph, edges=edges)
    snapshot = _snapshot({0.: [
        _candidate("A:0", 111.319, 0., .5),
        _candidate("A:1", .7, 0., .4),
        _candidate("F:0", .7, math.radians(8), .4),
    ]}, graph=graph)
    result = RoadMatcher(_config()).step(_obs(0., 0., 112., speed=1.), snapshot)
    assert result.status == "ambiguous"
    assert math.isfinite(result.score_gap)


def test_via_way_history_hypotheses_survive_window_trimming():
    from dataclasses import replace
    graph = _graph()
    edges = dict(graph.edges)
    edges["X:0"] = RoadEdge("X:0", (110,), 6, 2, ((.0001, 0.), (0., .001)), 111.319, 8., {})
    edges["C:0"] = RoadEdge("C:0", (120,), 3, 7, ((0., .002), (0., .003)), 111.319, 8., {})
    graph = replace(graph, edges=edges,
                    outgoing_ids={**graph.outgoing_ids, 6: ("X:0",), 3: ("B:0", "C:0")},
                    restrictions=(TurnRestriction(90, "A:0", 2, "C:0", "no_straight_on", ("A:1",)),))
    layers = {
        0.: [_candidate("A:0", 110., 0., .1), _candidate("X:0", 110., 0., 4.)],
        1.: [_candidate("A:1", 2., 0., .1)],
        2.: [_candidate("A:1", 54., 0., .1)],
        3.: [_candidate("A:1", 109., 0., .1)],
        4.: [_candidate("C:0", 2., 0., .1)],
    }
    snapshot = _snapshot(layers, graph=graph, use_real_router=True)
    matcher = RoadMatcher(_config(window_size=2))
    for time in range(5):
        result = matcher.step(_obs(float(time), 0., [110.,113.,165.,220.,224.][time]), snapshot)
    assert result.status == "matched"
    assert result.candidate.edge_id == "C:0"
    # The more likely forbidden approach must not erase the weaker legal one.
    assert len(matcher._frames[-2].route_hypotheses[0]) == 2

    layers[0.] = layers[0.][:1]
    matcher = RoadMatcher(_config(window_size=2))
    for time in range(5):
        result = matcher.step(_obs(float(time), 0., [110.,113.,165.,220.,224.][time]), snapshot)
    assert result.status == "unmatched"


class _ScriptedSearch:
    def __init__(self, layers):
        self.layers = layers

    def query(self, obs):
        return list(self.layers[obs.timestamp])

    def _radius(self, obs):
        return 20.0


class _ScriptedRouter:
    def __init__(self, allowed):
        self.allowed = set(allowed)

    def transition(self, previous, current, bound):
        if (previous.edge_id, current.edge_id) not in self.allowed:
            return None
        return RouteResult(0.0, (current.edge_id,))


def _candidate(edge_id, offset, heading, distance, *,
               alpha_raw=None, q_en=(0.0, 0.0)):
    if alpha_raw is None:
        alpha_raw = offset / 111.319
    projection = Projection(
        0, q_en, alpha_raw, offset, distance, 0.0,
        (math.sin(heading), math.cos(heading)),
        (math.cos(heading), -math.sin(heading)),
    )
    return RoadCandidate(edge_id, projection, (0.0, 0.0), heading, 8.0, None, None)


def _obs(t, east, north, *, speed=12.0, heading=0.0, displacement=None,
         covariance=None):
    return RoadMatchInput(
        t, np.zeros(3), (east, north),
        np.diag([1.0, 1.0]) if covariance is None else covariance,
        heading, speed, displacement,
    )


def _config(**overrides):
    values = {
        "enabled": True, "candidate_k": 8, "min_radius_m": 1.0,
        "max_radius_m": 100.0, "window_size": 8, "min_match_streak": 1,
        "min_speed_mps": 3.0, "reverse_tolerance_m": 2.0,
        "stop_reverse_tolerance_m": 5.0,
        "continuation_max_angle_deg": 15.0,
        "continuation_max_position_gap_m": 5.0,
        "geometry_conflict_margin_m": 5.0,
        "opposite_switch_min_displacement_m": 2.0,
        "min_log_score_gap": 2.0,
    }
    values.update(overrides)
    return RoadConfig.from_config({"road": values})


def _snapshot(layers, allowed=(), *, use_real_router=False, graph=None,
              router=None):
    graph = graph or _graph()
    frame = RoadFrame.from_llh(0.0, 0.0, 0.0)
    if router is None:
        router = (RoadRouter(graph) if use_real_router
                  else _ScriptedRouter(allowed))
    return RoadMapSnapshot(graph, frame, _ScriptedSearch(layers), router)


def test_continuation_segments_grouped_and_selected_by_along_track():
    config = _config()
    frame = RoadFrame.from_llh(0.0, 0.0, 0.0)
    # 投影点位于 node2 以北 0.18 m: A:1 未截断 offset=0.18, A:0 截断在末端
    snap1 = _snapshot({
        0.0: [
            _candidate("A:0", 111.319, 0.0, 0.5, alpha_raw=1.0016,
                       q_en=frame.to_enu(0.0, 0.001)[:2]),
            _candidate("A:1", 0.18, 0.0, 0.52, alpha_raw=0.0016,
                       q_en=frame.to_enu(0.0, 0.001)[:2]),
            _candidate("B:1", 50.0, math.pi, 30.0),
        ],
    }, allowed={("A:0", "A:1"), ("A:1", "A:1"), ("A:0", "A:0")})
    matcher = RoadMatcher(config)
    first = matcher.step(_obs(0.0, 0.0, 111.5), snap1)
    assert first.status == "matched"
    assert first.score_gap > 2.0  # 组内竞争不再判为歧义
    assert first.candidate.edge_id == "A:1"  # 沿程选边: 已进入下一段

    # 仍在 node2 之前: 应选择 A:0
    snap0 = _snapshot({
        0.0: [
            _candidate("A:0", 111.10, 0.0, 0.5, alpha_raw=0.998,
                       q_en=frame.to_enu(0.0, 0.001)[:2]),
            _candidate("A:1", 0.0, 0.0, 0.52, alpha_raw=-0.0018,
                       q_en=frame.to_enu(0.0, 0.001)[:2]),
            _candidate("B:1", 50.0, math.pi, 30.0),
        ],
    }, allowed={("A:0", "A:0"), ("A:0", "A:1")})
    second = RoadMatcher(config).step(_obs(0.0, 0.0, 111.1), snap0)
    assert second.status == "matched"
    assert second.candidate.edge_id == "A:0"


def test_continuation_handles_endpoint_clamped_projection():
    config = _config()
    frame = RoadFrame.from_llh(0.0, 0.0, 0.0)
    node2 = frame.to_enu(0.0, 0.001)[:2]
    # 节点前 6 m: A:0 未截断, A:1 截断在起点
    before = _snapshot({
        0.0: [
            _candidate("A:0", 105.0, 0.0, 0.4,
                       q_en=frame.to_enu(0.0, 0.00094)[:2]),
            _candidate("A:1", 0.0, 0.0, 5.0, alpha_raw=-0.054, q_en=node2),
            _candidate("B:1", 50.0, math.pi, 30.0),
        ],
    }, allowed={("A:0", "A:0"), ("A:0", "A:1")})
    first = RoadMatcher(config).step(_obs(0.0, 0.0, 105.0), before)
    assert first.status == "matched"
    assert first.candidate.edge_id == "A:0"

    # 节点后 6 m: A:0 截断在末端, A:1 未截断 (两投影间距可超过位置门限)
    after = _snapshot({
        0.0: [
            _candidate("A:0", 111.319, 0.0, 5.0, alpha_raw=1.054,
                       q_en=node2),
            _candidate("A:1", 6.0, 0.0, 0.4,
                       q_en=frame.to_enu(0.0, 0.001054)[:2]),
            _candidate("B:1", 50.0, math.pi, 30.0),
        ],
    }, allowed={("A:0", "A:0"), ("A:0", "A:1")})
    second = RoadMatcher(config).step(_obs(0.0, 0.0, 117.319), after)
    assert second.status == "matched"
    assert second.candidate.edge_id == "A:1"


def test_true_fork_remains_ambiguous():
    config = _config()
    snap = _snapshot({
        0.0: [
            _candidate("A:1", 100.0, 0.0, 0.3),
            _candidate("F:0", 0.5, math.radians(68.0), 0.35),
        ],
    })
    # 低速无可靠航向 + 分叉两方向几何接近 -> 应判 ambiguous 而非锁死一条
    matcher = RoadMatcher(config)
    result = matcher.step(_obs(0.0, 0.0, 100.5, speed=1.0), snap)
    assert result.status == "ambiguous"
    assert result.reason == "ambiguous"
    assert result.candidate_count == 2


def test_stop_jitter_uses_adaptive_reverse_tolerance_without_chain_break():
    config = _config()
    # t0 高速直行锁定 A:0
    snap0 = _snapshot({
        0.0: [
            _candidate("A:0", 50.0, 0.0, 0.4),
            _candidate("B:1", 0.2, math.pi, 0.6),
        ],
    }, allowed={("A:0", "A:0")})
    matcher = RoadMatcher(config)
    first = matcher.step(_obs(0.0, 0.0, 50.0), snap0)
    assert first.candidate.edge_id == "A:0"
    # t1 低速 (<3 m/s) + 沿路回退 2.46 m (超过固定 reverse_tolerance=2m)
    snap1 = _snapshot({
        1.0: [
            _candidate("A:0", 47.54, 0.0, 0.5),
            _candidate("B:1", 0.1, math.pi, 0.05),
        ],
    }, use_real_router=True)
    second = matcher.step(_obs(
        1.0, 0.0, 47.54, speed=1.3, heading=0.1, displacement=0.2), snap1)
    assert second.status == "matched"
    assert second.candidate.edge_id == "A:0"
    assert second.streak >= 2

    # 同样回退但高速运动: 不放宽 reverse tolerance -> 断链
    high_matcher = RoadMatcher(config)
    high_snapshot = _snapshot({
        0.0: [_candidate("A:0", 50.0, 0.0, 0.4)],
        1.0: [_candidate("A:0", 45.0, 0.0, 0.5)],
    }, use_real_router=True)
    high_matcher.step(_obs(0.0, 0.0, 50.0), high_snapshot)
    third = high_matcher.step(_obs(
        1.0, 0.0, 45.0, speed=12.0, heading=0.0, displacement=5.0),
        high_snapshot)
    assert third.status == "unmatched"
    assert third.reason == "no_transition"
    assert third.restart_reason == "no_transition"


def test_opposite_switch_requires_legal_path_and_motion_evidence():
    config = _config()
    snap_prev = _snapshot({
        0.0: [
            _candidate("A:0", 111.0, 0.0, 0.4),
            _candidate("B:1", 0.5, math.pi, 0.8),
        ],
    }, allowed={("A:0", "A:0")})
    matcher = RoadMatcher(config)
    first = matcher.step(_obs(0.0, 0.0, 111.0), snap_prev)
    assert first.candidate.edge_id == "A:0"

    # 低速静止抖动: 即使 A:0 -> B:1 合法可达也不允许对向切换
    snap_low = _snapshot({
        1.0: [
            _candidate("A:0", 111.0, 0.0, 0.6),
            _candidate("B:1", 0.0, math.pi, 0.05),
        ],
    }, router=RoadRouter(_graph()))
    low = matcher.step(_obs(
        1.0, 0.0, 111.0, speed=1.2, heading=math.pi, displacement=0.1),
        snap_low)
    assert low.candidate.edge_id == "A:0"

    # 高速且有连续位移证据: 合法路径 + 明确掉头方向 -> 允许切换
    snap_turn = _snapshot({
        2.0: [
            _candidate("A:0", 111.0, 0.0, 0.4),
            _candidate("B:1", 0.0, math.pi, 0.3),
        ],
    }, router=_RouterAllowing({("A:0", "B:1")}))
    turned = matcher.step(_obs(
        2.0, 0.0, 111.0, speed=12.0, heading=math.pi, displacement=5.0),
        snap_turn)
    assert turned.status == "matched"
    assert turned.candidate.edge_id == "B:1"


class _RouterAllowing:
    def __init__(self, allowed):
        self.allowed = set(allowed)

    def transition(self, previous, current, bound):
        key = (previous.edge_id, current.edge_id)
        if key in self.allowed:
            return RouteResult(0.5, (current.edge_id,))
        return None


def test_single_reachable_candidate_with_bad_geometry_falls_back_and_recaptures():
    config = _config()

    def isolated_graph():
        edges = {
            "A": RoadEdge("A", (1,), 1, 2, ((0.0, 0.0), (0.0, 0.001)),
                          111.319, 8.0, {}),
            "B": RoadEdge("B", (2,), 3, 4,
                          ((0.001, 0.0), (0.001, 0.001)),
                          111.319, 8.0, {}),
        }
        nodes = {1: RoadNode(1, 0.0, 0.0, {}), 2: RoadNode(2, 0.0, 0.001, {}),
                 3: RoadNode(3, 0.001, 0.0, {}), 4: RoadNode(4, 0.001, 0.001, {})}
        return RoadGraph("isolated", BoundingBox(-1, -1, 1, 1), nodes, edges,
                         (), {1: ("A",), 3: ("B",)})

    graph = isolated_graph()
    router = _RouterAllowing({("A", "A"), ("B", "B")})
    layers = {
        0.0: [_candidate("B", 50.0, math.pi, 0.4)],
        1.0: [_candidate("B", 50.0, math.pi, 11.56),
              _candidate("A", 50.0, 0.0, 0.21)],
        2.0: [_candidate("A", 50.0, 0.0, 0.2),
              _candidate("B", 50.0, math.pi, 11.0)],
    }
    snapshot = _snapshot(layers, graph=graph, router=router)
    matcher = RoadMatcher(config)
    first = matcher.step(_obs(0.0, 0.0, 50.0, heading=math.pi), snapshot)
    assert first.candidate.edge_id == "B"

    second = matcher.step(
        _obs(1.0, 50.5, 50.0, speed=1.0, heading=math.pi, displacement=0.5),
        snapshot)
    assert second.status == "unmatched"
    assert second.reason == "geometry_degraded"
    assert second.runner_up_edge_id == "A"
    assert second.runner_up_reachable is False
    assert second.runner_up_distance_m == 0.21
    assert second.search_radius_m == 20.0

    # 回退清空窗口后, 下一历元重新捕获几何更优的 A
    third = matcher.step(_obs(2.0, 50.6, 50.0, displacement=0.5), snapshot)
    assert third.status == "matched"
    assert third.candidate.edge_id == "A"
    assert third.restart_reason == "initial"
