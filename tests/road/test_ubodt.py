import math

import pytest

from src.core.road.road_routing import RoadRouter
from src.core.road.ubodt import Ubodt
from src.core.road.road_types import (
    BoundingBox,
    Projection,
    RoadCandidate,
    RoadEdge,
    RoadGraph,
    RoadNode,
)


def _graph():
    edges = {
        "a": RoadEdge("a", (1,), 1, 2, ((0.0, 0.0), (0.0001, 0.0)), 10.0, None, {}),
        "b": RoadEdge("b", (2,), 2, 3, ((0.0001, 0.0), (0.0002, 0.0)), 5.0, None, {}),
        "c": RoadEdge("c", (3,), 3, 4, ((0.0002, 0.0), (0.0003, 0.0)), 7.0, None, {}),
    }
    nodes = {i: RoadNode(i, 0.0, 0.0, {}) for i in range(1, 5)}
    return RoadGraph("ubodt", BoundingBox(-1, -1, 1, 1), nodes, edges, (), {
        1: ("a",), 2: ("b",), 3: ("c",),
    })


def _candidate(edge_id, offset):
    p = Projection(0, (offset, 0.0), offset, offset, 0.0, 0.0,
                   (1.0, 0.0), (0.0, 1.0))
    return RoadCandidate(edge_id, p, (offset, 0.0), math.pi / 2, None, None, None)


def test_ubodt_lookup_matches_bounded_router_distance_and_path():
    graph = _graph()
    table = Ubodt.build(graph, 20.0)
    lookup = table.lookup("a", "c")
    route = RoadRouter(graph, table).transition(_candidate("a", 4.0), _candidate("c", 3.0), 20.0)

    assert lookup is not None
    assert lookup.length_m == pytest.approx(5.0)
    assert lookup.path_edge_ids == ("b",)
    assert route is not None
    assert route.length_m == pytest.approx(14.0)
    assert route.path_edge_ids == ("a", "b", "c")


def test_ubodt_requires_a_finite_nonnegative_bound():
    with pytest.raises(ValueError):
        Ubodt.build(_graph(), math.inf)
