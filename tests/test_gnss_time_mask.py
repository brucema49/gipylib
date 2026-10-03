import logging
from pathlib import Path

import pytest
import yaml

from src.core.data_types import GnssEpochEvent, SensorData
from src.core.time_utils import gpst_to_unix, ymdhms_to_gpst
from src.stream.gnss_time_mask import (
    GnssMaskPolicy,
    iter_source_gnss_times,
    validate_gnss_mask,
)
from src.utility.config_loader import load_config


DEFAULT_MASK = {
    "enabled": False,
    "max_gap_s": 30.0,
    "intervals": [{"week": 0, "start_sow": 0.0, "end_sow": 0.0}],
}


def mask_config(*intervals, max_gap_s=30.0, enabled=True):
    return {
        "enabled": enabled,
        "max_gap_s": max_gap_s,
        "intervals": list(intervals),
    }


def interval(start_sow, end_sow, week=2381):
    return {"week": week, "start_sow": start_sow, "end_sow": end_sow}


def config_for(mask, *, mode="tc", source="internal", filtertype="forward",
               reboot_threshold=45.0):
    return {
        "gnss": {
            "gnss_source": source,
            "positioning_mode": "rtd",
            "filtertype": filtertype,
            "observation_mask": mask,
        },
        "ins": {"enabled": mode},
        "tc": {"degrade": {"reboot_threshold": reboot_threshold}},
    }


def minimal_config(mask_marker=True):
    gnss = {
        "gnss_source": "internal",
        "positioning_mode": "spp",
        "rover_path": "rover.obs",
        "eph_path": "nav.rnx",
    }
    if mask_marker:
        gnss["observation_mask"] = DEFAULT_MASK
    return {"gnss": gnss, "ins": {"enabled": "tc", "imu_data_path": "imu.csv"}}


def test_missing_mask_config_is_disabled():
    policy = GnssMaskPolicy.from_config({"gnss": {}, "ins": {"enabled": "tc"}})

    assert policy.enabled is False
    assert policy.effective_limit_s == 30.0
    assert policy.intervals == ()


def test_loader_adds_zero_placeholder_with_mask_disabled(tmp_path):
    path = tmp_path / "config.yaml"
    path.write_text(yaml.safe_dump(minimal_config(mask_marker=False)), encoding="utf-8")

    loaded = load_config(path)

    assert loaded["gnss"]["observation_mask"] == DEFAULT_MASK
    assert GnssMaskPolicy.from_config(loaded).enabled is False


def test_pure_gnss_warns_and_ignores_valid_mask(tmp_path, caplog):
    config = minimal_config()
    config["ins"]["enabled"] = "off"
    config["gnss"]["observation_mask"] = mask_config(interval(100.0, 110.0))
    path = tmp_path / "gnss-only.yaml"
    path.write_text(yaml.safe_dump(config), encoding="utf-8")

    with caplog.at_level(logging.WARNING):
        loaded = load_config(path)

    assert GnssMaskPolicy.from_config(loaded).enabled is False
    assert "仅用于组合导航" in caplog.text


@pytest.mark.parametrize("mask", [
    mask_config(interval(0.0, 0.0, week=0)),
    mask_config(interval(True, 10.0)),
    mask_config(interval("100", 110.0)),
    mask_config(interval(float("nan"), 110.0)),
    mask_config(interval(100.0, float("inf"))),
    mask_config(interval(-1.0, 10.0)),
    mask_config(interval(0.0, 604801.0)),
    mask_config(interval(10.0, 10.0)),
    mask_config(interval(11.0, 10.0)),
    mask_config(interval(0.0, 1.0, week=True)),
    mask_config(interval(0.0, 1.0, week=-1)),
    mask_config(interval(0.0, 1.0), max_gap_s=0.0),
    mask_config(interval(0.0, 1.0), max_gap_s=True),
    mask_config(interval(0.0, 1.0), max_gap_s=float("nan")),
    mask_config(interval(0.0, 1.0), max_gap_s=float("inf")),
])
def test_enabled_mask_rejects_invalid_values_with_config_context(mask):
    with pytest.raises(ValueError) as exc:
        GnssMaskPolicy.from_config(config_for(mask))

    assert "gnss.observation_mask" in str(exc.value)


def test_config_loader_rejects_enabled_zero_placeholder(tmp_path):
    config = minimal_config()
    config["gnss"]["observation_mask"] = mask_config(
        interval(0.0, 0.0, week=0))
    path = tmp_path / "invalid.yaml"
    path.write_text(yaml.safe_dump(config), encoding="utf-8")

    with pytest.raises(ValueError, match="gnss.observation_mask"):
        load_config(path)


@pytest.mark.parametrize("config", [
    config_for(mask_config(interval(100.0, 110.0)), mode="lc", source="external"),
    config_for(mask_config(interval(100.0, 110.0)), mode="lc",
               filtertype="combined"),
    config_for(mask_config(interval(100.0, 110.0)), mode="lc",
               filtertype="backward"),
])
def test_mask_rejects_unsupported_navigation_paths(config):
    with pytest.raises(ValueError, match="gnss.observation_mask"):
        GnssMaskPolicy.from_config(config)


def test_interval_uses_absolute_gps_week_and_half_open_bounds():
    policy = GnssMaskPolicy.from_config(config_for(
        mask_config(interval(374000.0, 374010.0))))

    assert policy.contains(gpst_to_unix(2381, 374000.0)) is True
    assert policy.contains(gpst_to_unix(2381, 374009.999)) is True
    assert policy.contains(gpst_to_unix(2381, 374010.0)) is False
    assert policy.contains(gpst_to_unix(2382, 374000.0)) is False


def test_adjacent_cross_week_intervals_merge_into_one_window():
    policy = GnssMaskPolicy.from_config(config_for(mask_config(
        interval(604799.0, 604800.0, week=2381),
        interval(0.0, 1.0, week=2382),
    )))

    assert len(policy.intervals) == 1
    start, end = policy.intervals[0]
    assert start == gpst_to_unix(2381, 604799.0)
    assert end == gpst_to_unix(2382, 1.0)
    assert end - start == 2.0


def test_exactly_thirty_second_observation_gap_is_allowed():
    policy = GnssMaskPolicy.from_config(config_for(
        mask_config(interval(100.0, 129.0))))
    times = [gpst_to_unix(2381, sow) for sow in range(99, 130)]

    policy.validate_timeline(times)


def test_actual_thirty_one_second_observation_gap_is_rejected():
    policy = GnssMaskPolicy.from_config(config_for(
        mask_config(interval(100.0, 130.0))))
    times = [gpst_to_unix(2381, sow) for sow in range(99, 132)]

    with pytest.raises(ValueError, match="31") as exc:
        policy.validate_timeline(times)

    assert "30" in str(exc.value)


def test_overlapping_windows_are_merged_before_limit_check():
    policy = GnssMaskPolicy.from_config(config_for(mask_config(
        interval(100.0, 120.0), interval(119.0, 141.0))))
    times = [gpst_to_unix(2381, sow) for sow in range(90, 151)]

    with pytest.raises(ValueError, match="41") as exc:
        policy.validate_timeline(times)

    assert "30" in str(exc.value)


@pytest.mark.parametrize("times", [
    [gpst_to_unix(2381, sow) for sow in range(100, 131)],  # no preceding epoch
    [gpst_to_unix(2381, sow) for sow in range(90, 110)],   # no following epoch
    [gpst_to_unix(2381, sow) for sow in range(200, 221)],  # no intersection
])
def test_timeline_requires_mask_intersection_and_both_boundaries(times):
    policy = GnssMaskPolicy.from_config(config_for(
        mask_config(interval(100.0, 110.0))))

    with pytest.raises(ValueError, match="gnss.observation_mask"):
        policy.validate_timeline(times)


def test_tc_uses_the_smaller_of_mask_and_reboot_limits():
    policy = GnssMaskPolicy.from_config(config_for(
        mask_config(interval(100.0, 110.0), max_gap_s=30.0),
        reboot_threshold=12.0))

    assert policy.effective_limit_s == 12.0


def test_masked_event_has_no_payload_and_does_not_evaluate_factory():
    policy = GnssMaskPolicy.from_config(config_for(
        mask_config(interval(100.0, 110.0))))
    calls = []

    event = policy.make_event(
        gpst_to_unix(2381, 105.0),
        lambda: calls.append("called") or SensorData(tag="gnss_raw"),
    )

    assert event == GnssEpochEvent(gpst_to_unix(2381, 105.0), True, None)
    assert calls == []


def test_unmasked_event_invokes_payload_factory():
    payload = SensorData(tag="gnss_raw")
    policy = GnssMaskPolicy.from_config(config_for(
        mask_config(interval(100.0, 110.0))))

    event = policy.make_event(gpst_to_unix(2381, 110.0), lambda: payload)

    assert event == GnssEpochEvent(gpst_to_unix(2381, 110.0), False, payload)


def test_masked_event_rejects_payload():
    with pytest.raises(ValueError, match="payload"):
        GnssEpochEvent(gpst_to_unix(2381, 105.0), True, SensorData(tag="gnss_raw"))


def test_runtime_allows_thirty_seconds_and_rejects_thirty_point_zero_one():
    policy = GnssMaskPolicy.from_config(config_for(
        mask_config(interval(100.0, 110.0))))

    assert policy.check_runtime(130.0, 100.0) == 30.0
    with pytest.raises(ValueError, match="30.010"):
        policy.check_runtime(130.01, 100.0)


def test_runtime_uses_the_actual_successful_update_time():
    policy = GnssMaskPolicy.from_config(config_for(
        mask_config(interval(100.0, 129.0))))

    with pytest.raises(ValueError, match="30.010"):
        policy.check_runtime(129.5, 99.49)


def test_runtime_refuses_masking_before_successful_initialization():
    policy = GnssMaskPolicy.from_config(config_for(
        mask_config(interval(100.0, 110.0))))

    with pytest.raises(ValueError, match="initialization"):
        policy.check_runtime(100.0, None)


def _rinex_header(kind):
    return (f"{3.04:9.2f}           {kind:<40}RINEX VERSION / TYPE\n"
            + " " * 60 + "END OF HEADER\n")


def _rinex_epoch(year, month, day, hour, minute, second):
    return (f"> {year:04d} {month:02d} {day:02d} {hour:02d} {minute:02d}"
            f" {second:10.7f}  0  0\n")


def _internal_timeline_config(rover_path, mask):
    config = config_for(mask)
    config["gnss"].update({
        "gnss_source": "internal",
        "positioning_mode": "spp",
        "rover_path": str(rover_path),
        "eph_path": "unused.nav",
    })
    return config


def test_internal_source_timeline_uses_rover_rinex_gpst(tmp_path):
    rover = tmp_path / "rover.obs"
    rover.write_text(
        _rinex_header("O") + _rinex_epoch(2025, 8, 28, 0, 0, 0.0),
        encoding="utf-8",
    )
    week, sow = ymdhms_to_gpst(2025, 8, 28, 0, 0, 0.0)
    config = _internal_timeline_config(rover, mask_config(
        interval(sow, sow + 1.0, week=week)))

    times = list(iter_source_gnss_times(config))

    assert times == [gpst_to_unix(week, sow)]


def test_startup_timeline_validation_rejects_window_without_previous_epoch(tmp_path):
    rover = tmp_path / "rover.obs"
    rover.write_text(
        _rinex_header("O") + _rinex_epoch(2025, 8, 28, 0, 0, 0.0),
        encoding="utf-8",
    )
    week, sow = ymdhms_to_gpst(2025, 8, 28, 0, 0, 0.0)
    config = _internal_timeline_config(rover, mask_config(
        interval(sow, sow + 1.0, week=week)))

    with pytest.raises(ValueError, match="no preceding source GNSS epoch"):
        validate_gnss_mask(config)
