import pytest

from src.core.road.road_routing import RoadRouter
from src.core.road.road_types import (
    BoundingBox,
    Projection,
    RoadCandidate,
    RoadEdge,
    RoadGraph,
    RoadNode,
    TurnRestriction,
)


def _projection(offset):
    return Projection(0, (offset, 0.0), offset, offset, 0.0, 0.0,
                      (1.0, 0.0), (0.0, 1.0))


def _candidate(edge_id, offset):
    return RoadCandidate(edge_id, _projection(offset), (offset, 0.0), 1.5707963267948966, 8.0, None, None)


def _graph(restrictions=()):
    edges = {
        "a": RoadEdge("a", (10,), 1, 2, ((0.0, 0.0), (0.0001, 0.0)), 10.0, 8.0, {}),
        "b": RoadEdge("b", (11,), 2, 3, ((0.0001, 0.0), (0.0002, 0.0)), 5.0, 8.0, {}),
        "c": RoadEdge("c", (12,), 3, 4, ((0.0002, 0.0), (0.0003, 0.0)), 7.0, 8.0, {}),
    }
    nodes = {i: RoadNode(i, 0.0, 0.0, {}) for i in range(1, 5)}
    return RoadGraph("route", BoundingBox(-1, -1, 1, 1), nodes, edges, tuple(restrictions), {
        1: ("a",), 2: ("b",), 3: ("c",),
    })


def test_router_computes_same_edge_and_direct_cross_edge_distance():
    router = RoadRouter(_graph())

    same = router.transition(_candidate("a", 2.0), _candidate("a", 7.0), 20.0)
    cross = router.transition(_candidate("a", 4.0), _candidate("b", 3.0), 20.0)

    assert same is not None
    assert same.length_m == pytest.approx(5.0)
    assert same.path_edge_ids == ("a",)
    assert cross is not None
    assert cross.length_m == pytest.approx(9.0)
    assert cross.path_edge_ids == ("a", "b")


def test_router_rejects_a_forbidden_turn_and_a_missing_oneway_return():
    restriction = TurnRestriction(99, "a", 2, "b", "no_left_turn")
    router = RoadRouter(_graph((restriction,)))
    assert router.transition(_candidate("a", 4.0), _candidate("b", 3.0), 20.0) is None


def test_router_applies_the_total_distance_bound():
    assert RoadRouter(_graph()).transition(_candidate("a", 4.0), _candidate("c", 3.0), 5.0) is None


def test_via_way_restriction_uses_prior_edges_across_observations():
    router = RoadRouter(_graph((TurnRestriction(90, "a", 2, "c",
                                              "no_straight_on", ("b",)),)))
    assert router.transition(_candidate("a", 4), _candidate("b", 3), 20) is not None
    assert router.transition(_candidate("a", 4), _candidate("c", 3), 20) is None
    assert router.transition(_candidate("b", 3), _candidate("c", 3), 20,
                             history=("a", "b")) is None
    assert router.transition(_candidate("b", 3), _candidate("c", 3), 20,
                             history=("b",)) is not None


def test_via_way_only_restriction_blocks_intermediate_exit():
    from dataclasses import replace
    graph = _graph((TurnRestriction(91, "a", 2, "c", "only_straight_on", ("b",)),))
    edges = dict(graph.edges)
    edges["exit"] = RoadEdge("exit", (13,), 3, 5, ((.0002, 0.), (.0002, .0001)), 5., 8., {})
    graph = replace(graph, edges=edges, outgoing_ids={**graph.outgoing_ids, 3: ("c", "exit")})
    router = RoadRouter(graph)
    assert router.transition(_candidate("b", 2), _candidate("exit", 2), 20, history=("a", "b")) is None
    assert router.transition(_candidate("b", 2), _candidate("c", 2), 20, history=("a", "b")) is not None
    assert router.transition(_candidate("b", 2), _candidate("exit", 2), 20) is not None


def test_router_accepts_reverse_tolerance_keyword_without_breaking_old_call():
    candidate_a = _candidate("a", 5.0)
    candidate_back = _candidate("a", 3.0)

    assert RoadRouter(_graph()).transition(candidate_a, candidate_back, 0.0) is not None
    assert RoadRouter(_graph(), reverse_tolerance_m=1.0).transition(
        candidate_a, candidate_back, 0.0
    ) is None
