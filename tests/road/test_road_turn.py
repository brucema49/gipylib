"""道路航向行转角门控、滞回恢复和冷启动回归。"""

from dataclasses import replace
import math

import numpy as np
import pytest

from src.core.road.road_config import RoadConfig

from test_road_stream import epoch, generator


def sample(stream, timestamp, yaw_rate_deg_s=0.0):
    context = replace(
        epoch(timestamp),
        gyro_rad_s=np.array([0.0, 0.0, math.radians(yaw_rate_deg_s)]),
    )
    packet = stream.generate(context)
    return None if packet is None else packet.road


def test_cold_start_turn_window_only_blocks_heading():
    stream = generator(min_match_streak=1)

    cold = sample(stream, 0.0)
    assert cold.eligible_rows == ("lateral",)
    assert "heading:warmup" in cold.reasons
    assert cold.heading_blocked is False

    ready = sample(stream, 2.0)
    assert ready.eligible_rows == ("lateral", "heading")
    assert ready.turn_angle_deg == pytest.approx(0.0)
    assert ready.straight_samples == 0


def test_cumulative_absolute_turn_angle_blocks_heading_but_keeps_lateral():
    stream = generator(min_match_streak=1)
    sample(stream, 0.0)

    measurement = None
    for index in range(1, 21):
        measurement = sample(stream, index / 10.0, 8.0)

    assert measurement is not None
    assert measurement.turn_angle_deg == pytest.approx(16.0)
    assert measurement.yaw_rate_deg_s == pytest.approx(8.0)
    assert measurement.heading_blocked is True
    assert "heading:turn_angle" in measurement.reasons
    assert "heading" not in measurement.eligible_rows
    assert "lateral" in measurement.eligible_rows


def test_cumulative_absolute_angle_catches_an_s_bend():
    stream = generator(min_match_streak=1)
    sample(stream, 0.0)

    measurement = None
    for index in range(1, 11):
        measurement = sample(stream, index / 10.0, 8.0)
    for index in range(11, 21):
        measurement = sample(stream, index / 10.0, -8.0)

    assert measurement is not None
    assert measurement.turn_angle_deg == pytest.approx(16.0)
    assert measurement.heading_blocked is True
    assert "heading:turn_angle" in measurement.reasons


def test_instantaneous_yaw_rate_is_an_absolute_peak_gate():
    stream = generator(min_match_streak=1)
    sample(stream, 0.0)

    measurement = sample(stream, 0.5, 10.0)

    assert measurement is not None
    assert measurement.heading_blocked is True
    assert "heading:yaw_rate" in measurement.reasons
    assert "heading" not in measurement.eligible_rows
    assert "lateral" in measurement.eligible_rows


def test_heading_recovery_requires_hysteresis_and_three_due_samples():
    stream = generator(min_match_streak=1, turn_window_s=1.0)
    sample(stream, 0.0)
    blocked = sample(stream, 0.1, 11.0)
    assert blocked is None  # 2 Hz association is not due yet.
    blocked = sample(stream, 0.5, 11.0)
    assert blocked is not None and blocked.heading_blocked

    recovery = []
    for timestamp in (1.0, 1.5, 2.0, 2.5):
        measurement = sample(stream, timestamp, 0.0)
        assert measurement is not None
        recovery.append(measurement)

    assert [item.straight_samples for item in recovery] == [0, 1, 2, 3]
    assert recovery[0].heading_blocked is True
    assert recovery[1].heading_blocked is True
    assert recovery[2].heading_blocked is True
    assert recovery[3].heading_blocked is False
    assert "heading" in recovery[3].eligible_rows


def test_gap_restarts_turn_window_warmup_without_backfilling():
    stream = generator(min_match_streak=1, turn_window_s=1.0)
    first = sample(stream, 0.0)
    assert first is not None
    stream.commit(first, first.eligible_rows)
    ready = sample(stream, 1.0)
    assert ready is not None and "heading" in ready.eligible_rows
    stream.commit(ready, ready.eligible_rows)

    after_gap = sample(stream, 10.0)
    assert after_gap is not None
    assert "heading" not in after_gap.eligible_rows
    assert "heading:warmup" in after_gap.reasons
    assert after_gap.heading_blocked is False

    assert sample(stream, 10.5) is not None
    recovered = sample(stream, 11.0)
    assert recovered is not None
    assert "heading" in recovered.eligible_rows


def test_feedback_heading_jump_does_not_add_mechanical_turn_angle():
    stream = generator(min_match_streak=1, turn_window_s=0.1)
    sample(stream, 0.0)
    angle = math.radians(10.0)
    yaw = np.array(
        [[math.cos(angle), -math.sin(angle), 0.0],
         [math.sin(angle), math.cos(angle), 0.0],
         [0.0, 0.0, 1.0]],
    )
    jumped = replace(epoch(0.5), C_b_e=epoch(0.5).C_b_e @ yaw)
    measurement = stream.generate(jumped).road

    assert measurement.turn_angle_deg == pytest.approx(0.0)
    assert measurement.heading_blocked is False


def test_planned_config_fields_and_reserved_noise_flag():
    config = RoadConfig.from_config({"road": {"enabled": True}})
    assert config.constraint_enable is True
    assert config.display_match_enable is True
    assert config.display_interval_s == pytest.approx(0.5)
    assert config.gnss_noise_adapt_enable is False
    assert config.turn_window_s == pytest.approx(2.0)
    assert config.max_turn_angle_deg == pytest.approx(15.0)
    assert config.resume_turn_angle_deg == pytest.approx(5.0)
    assert config.resume_yaw_rate_deg_s == pytest.approx(3.0)
    assert config.resume_straight_samples == 3

    with pytest.raises(ValueError, match="gnss_noise_adapt_enable"):
        RoadConfig.from_config({
            "road": {"enabled": True, "gnss_noise_adapt_enable": True}
        })
    with pytest.raises(ValueError, match="resume_turn_angle_deg"):
        RoadConfig.from_config({
            "road": {"enabled": True, "resume_turn_angle_deg": 15.0}
        })
