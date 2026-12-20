import math

import numpy as np
import pytest

from src.core.ins.earth_param import llh2ecef
from src.core.road.road_geometry import RoadFrame, project_polyline


def test_project_polyline_keeps_unclipped_alpha_and_local_tangent():
    projection = project_polyline((2.0, 1.0), ((0.0, 0.0), (1.0, 1.0)))

    assert projection.segment_index == 0
    assert projection.alpha_raw == pytest.approx(1.5)
    assert projection.q_en == pytest.approx((1.0, 1.0))
    assert projection.offset_m == pytest.approx(math.sqrt(2.0))
    assert projection.distance_m == pytest.approx(1.0)
    assert projection.tangent_en == pytest.approx((1 / math.sqrt(2), 1 / math.sqrt(2)))
    assert projection.normal_en == pytest.approx((-1 / math.sqrt(2), 1 / math.sqrt(2)))


def test_project_polyline_uses_the_segment_local_to_a_curve():
    projection = project_polyline((10.0, 4.0), ((0.0, 0.0), (10.0, 0.0), (10.0, 10.0)))

    assert projection.segment_index == 1
    assert projection.q_en == pytest.approx((10.0, 4.0))
    assert projection.tangent_en == pytest.approx((0.0, 1.0))
    assert projection.offset_m == pytest.approx(14.0)


def test_road_frame_maps_wgs84_vertices_to_meter_enu():
    frame = RoadFrame.from_llh(0.0, 0.0, 0.0)
    north = frame.ecef_to_enu @ (llh2ecef(math.radians(0.001), 0.0, 0.0) - frame.origin_e)
    east = frame.ecef_to_enu @ (llh2ecef(0.0, math.radians(0.001), 0.0) - frame.origin_e)

    assert north[:2] == pytest.approx((0.0, 110.574), abs=0.02)
    assert east[:2] == pytest.approx((111.319, 0.0), abs=0.02)


def test_project_polyline_rejects_a_polyline_without_a_nonzero_segment():
    with pytest.raises(ValueError, match="non-zero"):
        project_polyline((1.0, 1.0), ((0.0, 0.0), (0.0, 0.0)))
