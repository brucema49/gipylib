import math

import numpy as np
import pytest

from src.core.road.candidate_search import CandidateSearch
from src.core.road.road_config import RoadConfig
from src.core.road.road_geometry import RoadFrame
from src.core.road.road_types import (
    BoundingBox,
    RoadEdge,
    RoadGraph,
    RoadMatchInput,
    RoadNode,
)


def _graph():
    edges = {
        "north": RoadEdge("north", (1,), 1, 2, ((0.0, 0.0), (0.0, 0.002)), 221.15, 8.0, {}),
        "south": RoadEdge("south", (2,), 3, 4, ((0.0002, 0.0), (0.0002, 0.002)), 221.15, 8.0, {}),
        "north_reverse": RoadEdge(
            "north_reverse", (1,), 2, 1, ((0.0, 0.002), (0.0, 0.0)), 221.15, 8.0, {}
        ),
    }
    nodes = {
        1: RoadNode(1, 0.0, 0.0, {}),
        2: RoadNode(2, 0.0, 0.002, {}),
        3: RoadNode(3, 0.0002, 0.0, {}),
        4: RoadNode(4, 0.0002, 0.002, {}),
    }
    return RoadGraph("cand", BoundingBox(-1, -1, 1, 1), nodes, edges, (), {1: ("north",), 2: ("north_reverse",)})


def _obs(frame, *, east=0.0, north=100.0, heading=0.0):
    return RoadMatchInput(
        timestamp=1.0,
        position_e=frame.origin_e.copy(),
        position_en=(east, north),
        covariance_en=np.diag([1.0, 1.0]),
        heading_rad=heading,
        speed_mps=12.0,
        displacement_m=None,
    )


def test_candidate_search_returns_nearby_bidirectional_topk_without_shapely():
    frame = RoadFrame.from_llh(0.0, 0.0, 0.0)
    config = RoadConfig.from_config({
        "road": {
            "enabled": True,
            "candidate_k": 3,
            "min_radius_m": 25.0,
            "max_radius_m": 50.0,
        }
    })
    candidates = CandidateSearch(_graph(), frame, config).query(_obs(frame, east=3.0))

    assert {candidate.edge_id for candidate in candidates} == {
        "north", "north_reverse", "south"
    }
    assert candidates[0].edge_id == "north"
    assert candidates[0].projection.distance_m == pytest.approx(3.0, abs=0.1)
    assert candidates[0].heading_rad == pytest.approx(0.0)
    assert candidates[0].q_lonlat[1] == pytest.approx(100 / 110574, abs=2e-5)


def test_candidate_search_catches_a_long_segment_when_query_is_inside_its_grid_bbox():
    graph = _graph()
    frame = RoadFrame.from_llh(0.0, 0.0, 0.0)
    config = RoadConfig.from_config({"road": {"enabled": True, "candidate_k": 1}})
    candidates = CandidateSearch(graph, frame, config).query(_obs(frame, north=210.0))

    assert candidates and candidates[0].edge_id == "north"
