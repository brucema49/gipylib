from types import SimpleNamespace

import numpy as np

from src.core.road.display_refinement import Sample, _turn_curve, lane_centres, lane_probabilities
from src.core.road.road_types import Projection, RoadCandidate, RouteResult


def test_directional_lane_centres():
    def edge(direction, **tags):
        return SimpleNamespace(edge_id=f"way:1:segment:0:{direction}", tags=tags)

    for direction in ("fwd", "rev"):
        centres, inferred = lane_centres(edge(direction, width="7", lanes="2"), True, 3.5, False)
        np.testing.assert_allclose(centres, [1.75])
        assert not inferred
    for count in (4, 6):
        centres, _ = lane_centres(edge("fwd", lanes=str(count)), True, 3.5, True)
        np.testing.assert_allclose(centres, np.arange(count//2)[::-1]*3.5 + 1.75)
    centres, _ = lane_centres(edge("fwd", width="14", lanes="4",
                                  **{"lanes:forward": "3", "lanes:backward": "1"}),
                              True, 3.5, False)
    np.testing.assert_allclose(centres, [5.25, 1.75, -1.75])
    centres, _ = lane_centres(edge("fwd", width="7", lanes="2"), False, 3.5, False)
    np.testing.assert_allclose(centres, [1.75, -1.75])
    centres, inferred = lane_centres(edge("fwd", lanes="1", width="3.5"), False, 3.5, True)
    np.testing.assert_allclose(centres, [1.75, -1.75])
    assert inferred
    centres, inferred = lane_centres(edge("fwd", oneway="yes"), False, 3.5, True)
    np.testing.assert_allclose(centres, [1.75, -1.75])
    assert inferred
    assert lane_centres(edge("fwd", width="14", lanes="4",
                             **{"lanes:both_ways": "1"}), True, 3.5, False) is None
    centres, inferred = lane_centres(edge("fwd", width="7", lanes="2", **{"width:lanes": "3|4"}),
                                    False, 3.5, False)
    np.testing.assert_allclose(centres, [1.5, -2.])
    assert not inferred


def test_lane_probability_preserves_ambiguity_and_tracks_adjacent_motion():
    centres = [5.25, 1.75]
    np.testing.assert_allclose(lane_probabilities(centres, 3.5, 1.), [.5, .5])
    prior = lane_probabilities(centres, 5.25, .3)
    assert prior[0] > .95
    moved = lane_probabilities(centres, 1.75, .3, prior, -3.5)
    assert moved[1] > moved[0]
    assert not lane_probabilities(centres, 100., 1.).any()


def test_turn_fit_retains_times_and_requires_legal_connection():
    row = {"snapshot_id": "local", "status": "ambiguous"}
    def anchor(edge, time, point, tangent):
        projection = Projection(0, point, .5, 4, 0, 0, tangent, (-tangent[1], tangent[0]))
        candidate = RoadCandidate(edge, projection, point, 0, 7, None, None)
        return Sample(row, time, np.array(point), 1., candidate, np.array(point))

    a = anchor("in", 0, (-8., 0.), (1., 0.))
    b = anchor("out", 2, (0., 8.), (0., 1.))
    gap = [Sample(row, t*.5, np.array(point), 1.)
           for t, point in enumerate([(-4., .25), (-1.5, 1.5), (-.25, 4.)], 1)]
    vertices = {"in": [(-12, 0), (0, 0)], "out": [(0, 0), (0, 12)]}
    router = SimpleNamespace(transition=lambda *_: RouteResult(16, ("in", "out")))
    snapshot = SimpleNamespace(router=router)
    curve = _turn_curve(a, gap, b, snapshot, vertices)
    assert curve.shape == (3, 2)
    assert np.all(np.diff(curve, axis=0) > 0)
    router.transition = lambda *_: None
    assert _turn_curve(a, gap, b, snapshot, vertices) is None
