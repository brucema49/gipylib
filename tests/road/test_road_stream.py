"""从已传播的 IMU 状态和同步匹配结果生成道路包。"""
from dataclasses import replace
import math
from types import SimpleNamespace

import numpy as np
import pytest

from src.core.data_types import ImuMeasurement, IncrementImuData, SensorData
from src.core.ins.earth_param import cal_Ce2n, llh2ecef
from src.core.ins.state_index import StateIndex
from src.core.road.road_types import (
    BoundingBox, MatchResult, Projection, RoadCandidate, RoadEdge, RoadEpochContext, RoadGraph,
)
from src.stream.factory import SensorFactory


def epoch(t, *, east=8.0, speed=15.0):
    # 赤道上沿正北行驶，车体右侧为东，北向道路左法向指西。
    rotation = cal_Ce2n(0, 0).T
    return RoadEpochContext(
        generation=0, timestamp=t, pos_e=llh2ecef(0, 0, 0) + rotation @ [speed * t, east, 0],
        vel_e=rotation @ [speed, 0, 0], C_b_e=rotation, imu_angle=np.zeros(2),
        imu_leverarm=np.zeros(3), covariance=np.eye(6), gyro_rad_s=np.zeros(3),
        is_static=False, meas_count=40, last_gnss_update_time=None,
    )


def match(context):
    edge = RoadEdge("n", (12,), 1, 2, ((0, -0.01), (0, 0.01)), 2211.5, 10.0, {})
    graph = RoadGraph("v1", BoundingBox(-1, -1, 1, 1), {}, {"n": edge}, (), {1: ("n",)})
    north = context.pos_e[2]
    east = context.pos_e[1]
    projection = Projection(0, (0, north), 0.5, north + 1105.75, abs(east), -east,
                            (0, 1), (-1, 0))
    candidate = RoadCandidate("n", projection, (0, north / 110574), 0, 10, 0, 100)
    result = MatchResult(context.timestamp, "v1", "matched", candidate, 2, -1, 5, 5,
                         10, ("n",), "")
    return result, graph


def generator(provider=match, mode="lc", **road):
    config = {"ins": {"enabled": mode}, "gnss": {"gnss_source": "internal"},
              "road": {"enabled": True, **road}}
    return SensorFactory.create_road_generator(config, match_provider=provider)


def prime_turn_window(stream, end=2.0):
    """推进真实时间但不提交道路行，覆盖转角窗口冷启动。"""
    for index in range(int(end * 100)):
        stream.generate(epoch(index / 100.0))


def test_factory_and_payload():
    assert SensorFactory.create_road_generator({}) is None
    assert SensorFactory.create_road_generator({"road": {"enabled": "false"}}) is None
    with pytest.raises(ValueError, match="road.enabled"):
        generator(mode="off")
    with pytest.raises(ValueError, match="heading_interval_s"):
        generator(heading_interval_s=0.1)
    stream = generator(min_match_streak=1)
    prime_turn_window(stream)
    packet = stream.generate(epoch(2.0))
    assert packet.tag == "road"
    assert packet.imu is packet.gnss_raw is packet.gnss_solution is packet.odometer is None
    road = packet.road
    assert road.eligible_rows == ("lateral", "heading")
    assert road.targets == pytest.approx((-5, 0))
    assert road.variances == pytest.approx((8, math.radians(3)**2))
    assert road.normal_en == pytest.approx((-1, 0))
    with pytest.raises(ValueError):
        SensorData(tag="imu", road=road)
    with pytest.raises(ValueError):
        replace(road, variances=(0, 1))
    with pytest.raises(ValueError):
        replace(road, targets=(0,))


def test_sample_clock_and_commit_60_seconds():
    stream = generator()
    packets = []
    for i in range(6000):
        packet = stream.generate(epoch(i / 100))
        if packet is not None:
            packets.append(packet.road)
            if packet.road.eligible_rows:
                stream.commit(packet.road, packet.road.eligible_rows)
    assert len(packets) == 120
    assert [m.timestamp for m in packets if "heading" in m.eligible_rows] == list(range(2, 60))
    assert [m.timestamp for m in packets if "lateral" in m.eligible_rows] == list(range(1, 60, 2))


def test_rejected_rows_distance_and_stale_commit():
    stream = generator(min_match_streak=1)
    prime_turn_window(stream)
    first = stream.generate(epoch(2.0, speed=4)).road
    stream.commit(first, ("heading",))
    with pytest.raises(ValueError):
        stream.commit(first, ("heading",))
    assert stream.generate(epoch(2.0)) is None
    assert stream.generate(epoch(1.0)) is None
    second = stream.generate(epoch(2.5, speed=4)).road
    assert second.eligible_rows == ("lateral",)
    assert stream.generate(epoch(3.0, speed=4)).road.eligible_rows == ("lateral",)
    with pytest.raises(ValueError):
        stream.commit(second, ("lateral",))
    assert stream.generate(epoch(3.5, speed=4)).road.eligible_rows == ("lateral", "heading")
    stream.reset("replay")
    assert "heading" not in stream.generate(epoch(0, east=1)).road.eligible_rows
    for index in range(1, 200):
        stream.generate(epoch(index / 100.0, east=1))
    assert "heading" in stream.generate(epoch(2.0, east=1)).road.eligible_rows
    stream.close()
    assert stream.generate(epoch(10)) is None


def test_no_map_mismatch_match_only_and_gap():
    stream = generator(None)
    assert stream.generate(epoch(0)).road.match.status == "no_map"
    assert stream.generate(epoch(0.01)) is None
    assert stream.generate(replace(epoch(1), is_static=True)).road.reasons == ("static",)
    result, graph = match(epoch(0))
    stale = generator(lambda ctx: (result, graph))
    assert stale.generate(epoch(1)).road.reasons == ("epoch_mismatch",)
    wrong_map = generator(snapshot_id="v2")
    assert wrong_map.generate(epoch(0)).road.reasons == ("snapshot_mismatch",)
    tracking = generator(heading_enable=False, lateral_enable=False)
    assert tracking.generate(epoch(0)).road.reasons == ("match_only",)
    stream = generator(min_match_streak=2)
    assert not stream.generate(epoch(0)).road.eligible_rows
    assert stream.generate(epoch(0.5)).road.eligible_rows
    assert not stream.generate(epoch(10)).road.eligible_rows


def test_ambiguous_parallel_roads_and_recovery():
    def provider(context):
        result, graph = match(context)
        if context.timestamp == 0.5:
            result = replace(result, status="ambiguous", score_gap=0.1)
        return result, graph

    stream = generator(provider, min_match_streak=2, turn_window_s=0.1)
    assert not stream.generate(epoch(0)).road.eligible_rows
    heading = stream.generate(epoch(0.5)).road
    assert heading.eligible_rows == ("heading",)
    assert heading.variances == pytest.approx((math.radians(10)**2,))
    stream.commit(heading, ("heading",))
    assert not stream.generate(epoch(1)).road.eligible_rows
    assert stream.generate(epoch(1.5)).road.eligible_rows == ("lateral", "heading")


def test_centerline_targets_and_motion_guards():
    stream = generator(min_match_streak=1, lateral_mode="centerline", heading_enable=False)
    packet = stream.generate(epoch(0)).road
    assert packet.eligible_rows == ("lateral",)
    assert packet.targets == (0.0,)
    assert packet.variances == pytest.approx((4 + 25 / 3,))
    assert stream.generate(epoch(1, speed=-8)).road.reasons == ("reverse",)
    assert stream.generate(epoch(2, speed=1)).road.reasons == ("low_speed",)
    turning = replace(epoch(3), gyro_rad_s=np.array([0, 0, 0.5]))
    turning_measurement = stream.generate(turning).road
    assert turning_measurement.eligible_rows == ("lateral",)
    assert turning_measurement.heading_blocked is False


def test_generation_change_invalidates_pending_and_old_epochs():
    stream = generator(min_match_streak=1)
    old = stream.generate(epoch(12)).road
    new = stream.generate(replace(epoch(0), generation=1)).road
    assert new.generation == 1
    assert stream.generate(epoch(13)) is None
    with pytest.raises(ValueError, match="stale"):
        stream.commit(old, old.eligible_rows)
    stream.commit(new, new.eligible_rows)


@pytest.mark.parametrize("mode,increment", [("lc", False), ("tc", True)])
def test_propagation_context_and_imu_units(mode, increment):
    captured = []

    def provider(context):
        captured.append(context)
        return match(context)

    stream = generator(
        provider, mode, min_match_streak=1, match_interval_s=0.01,
        turn_window_s=0.01,
    )
    state = SimpleNamespace(**vars(epoch(0)), gyro_bias=np.array([0, 0, 0.1]),
                            gyro_scale=np.zeros(3))
    si = StateIndex.from_config({"ins": {"estimate_mounting_angle": 1, "estimate_imu_leverarm": 1}})
    est = SimpleNamespace(state=state, si=si, P=np.eye(si.dim),
                          ins_update=SimpleNamespace(last_update_accepted=False))
    gyro = np.array([0, 0, 0.12])
    imu = ImuMeasurement(0, 0, accel=np.zeros(3), gyro=gyro)
    if increment:
        imu = ImuMeasurement(0, 0, payload=IncrementImuData(gyro * 0.01, np.zeros(3), 0.01, 0))
    assert stream.generate_from_imu(est, imu, is_static=False, meas_count=1) is None
    est.ins_update.last_update_accepted = True
    cold_start = stream.generate_from_imu(est, imu, is_static=False, meas_count=1).road
    state.timestamp = 0.02
    imu = ImuMeasurement(0.02, 0, accel=np.zeros(3), gyro=gyro)
    road = stream.generate_from_imu(est, imu, is_static=False, meas_count=1).road
    assert bool(road.eligible_rows) == (mode == "lc")
    assert "heading" not in cold_start.eligible_rows
    assert len(captured) == 2
    assert captured[-1].gyro_rad_s[2] == pytest.approx(0.02)
    assert captured[-1].covariance.shape == (9, 9)
    state.pos_e[:] = 0
    assert captured[-1].pos_e[0] > 6e6
    assert not captured[-1].pos_e.flags.writeable
