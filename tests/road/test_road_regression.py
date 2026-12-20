"""合成回归：缺失道路宽度的可选保守估计。"""
import math

import numpy as np

from src.core.ins.earth_param import cal_Ce2n, llh2ecef
from src.core.road.road_config import RoadConfig
from src.core.road.road_types import (
    BoundingBox,
    MatchResult,
    Projection,
    RoadCandidate,
    RoadEdge,
    RoadEpochContext,
    RoadGraph,
)
from src.stream.factory import SensorFactory


def _epoch(timestamp: float = 0.0, *, east: float = 8.0) -> RoadEpochContext:
    """赤道上沿正北行驶，车辆位于道路中心线东侧。"""
    rotation = cal_Ce2n(0.0, 0.0).T
    speed = 15.0
    return RoadEpochContext(
        generation=0,
        timestamp=timestamp,
        pos_e=llh2ecef(0.0, 0.0, 0.0) + rotation @ [speed * timestamp, east, 0.0],
        vel_e=rotation @ [speed, 0.0, 0.0],
        C_b_e=rotation,
        imu_angle=np.zeros(2),
        imu_leverarm=np.zeros(3),
        covariance=np.eye(6),
        gyro_rad_s=np.zeros(3),
        is_static=False,
        meas_count=40,
        last_gnss_update_time=None,
    )


def _provider(tags: dict[str, str]):
    def provide(context: RoadEpochContext):
        edge = RoadEdge(
            "way:12:segment:0:fwd",
            (12,),
            1,
            2,
            ((0.0, -0.01), (0.0, 0.01)),
            2211.5,
            None,
            tags,
        )
        graph = RoadGraph(
            "v1", BoundingBox(-1.0, -1.0, 1.0, 1.0), {},
            {edge.edge_id: edge}, (), {1: (edge.edge_id,)},
        )
        north = context.pos_e[2]
        east = context.pos_e[1]
        projection = Projection(
            0, (0.0, north), 0.5, north + 1105.75, abs(east), -east,
            (0.0, 1.0), (-1.0, 0.0),
        )
        candidate = RoadCandidate(
            edge.edge_id, projection, (0.0, north / 110574.0), 0.0,
            None, 0.0, 100.0,
        )
        return MatchResult(
            context.timestamp, "v1", "matched", candidate, 2, -1.0, 5.0, 5.0,
            10, (edge.edge_id,), "",
        ), graph

    return provide


def _generator(tags: dict[str, str], **road):
    config = {
        "ins": {"enabled": "lc"},
        "gnss": {"gnss_source": "internal"},
        "road": {"enabled": True, "heading_enable": False, "min_match_streak": 1, **road},
    }
    return SensorFactory.create_road_generator(config, match_provider=_provider(tags))


def test_missing_width_is_skipped_by_default_and_switch_parses():
    config = RoadConfig.from_config({"road": {"enabled": True}})
    assert config.estimate_missing_width is False

    packet = _generator({"highway": "unclassified", "oneway": "no"}).generate(_epoch())
    assert packet.road.eligible_rows == ()
    assert packet.road.reasons == ("lateral:unknown_width",)


def test_explicit_bidirectional_unclassified_estimates_boundary_width_conservatively():
    stream = _generator(
        {"highway": "unclassified", "oneway": "no"},
        estimate_missing_width=True,
    )

    measurement = stream.generate(_epoch()).road

    assert measurement.eligible_rows == ("lateral",)
    assert measurement.half_width_m == 3.5
    assert measurement.targets == (-3.5,)
    assert measurement.variances == (4.0 + 4.0 + 3.5**2,)
    assert "lateral:estimated_width" in measurement.reasons


def test_estimation_requires_explicit_two_way_allowed_classes():
    for tags in (
        {"highway": "primary", "oneway": "no"},
        {"highway": "unclassified"},
        {"highway": "residential", "oneway": "yes"},
    ):
        packet = _generator(tags, estimate_missing_width=True).generate(_epoch()).road
        assert packet.eligible_rows == ()
        assert packet.reasons == ("lateral:unknown_width",)


def test_residential_estimate_uses_boundary_mode_only():
    stream = _generator(
        {"highway": "residential", "oneway": "no"},
        estimate_missing_width=True,
        lateral_mode="boundary",
    )
    measurement = stream.generate(_epoch()).road
    assert measurement.lateral_mode == "boundary"
    assert math.isclose(measurement.half_width_m, 3.5)
