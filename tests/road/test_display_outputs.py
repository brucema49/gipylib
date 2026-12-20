"""回放输出文件的生命周期与归属回归测试。"""

import csv
import json
from types import SimpleNamespace

import numpy as np
import pytest

from src.core.ins.earth_param import cal_Ce2n, llh2ecef
from src.core.road import road_display
from src.core.road.road_diagnostics import RoadDiagnostics
from src.utility.config_loader import _validate_road_config


def _measurement(timestamp):
    return SimpleNamespace(
        timestamp=float(timestamp),
        match=SimpleNamespace(
            status="matched",
            snapshot_id="snapshot-1",
            candidate=None,
            candidate_count=0,
            log_score=None,
            score_gap=None,
            direction_gap=None,
            streak=0,
            path_edge_ids=(),
        ),
        eligible_rows=(),
        reasons=(),
    )


def _diagnostics_config(tmp_path, *, enabled=True):
    return SimpleNamespace(
        diagnostics_enable=enabled,
        diagnostics_path=str(tmp_path / "road.jsonl"),
        matched_track_path=str(tmp_path / "matched.csv"),
        display_match_enable=True,
    )


class _DisplayProvider:
    def __init__(self, config, service):
        del config, service

    def __call__(self, context):
        return SimpleNamespace(
            timestamp=context.timestamp,
            snapshot_id="snapshot-1",
            status="unmatched",
            candidate=None,
            score_gap=None,
            reason="no_candidate",
        ), None

    def reset(self):
        pass


class _FailOnceDisplayProvider:
    instances = []

    def __init__(self, config, service):
        del config, service
        self.calls = 0
        type(self).instances.append(self)

    def __call__(self, context):
        self.calls += 1
        if self.calls == 1:
            raise RuntimeError("temporary provider failure")
        return SimpleNamespace(
            timestamp=context.timestamp,
            snapshot_id="snapshot-1",
            status="unmatched",
            candidate=None,
            score_gap=None,
            reason="recovered",
        ), None

    def reset(self):
        pass


def _display_config(tmp_path, *, diagnostics_enable=True):
    return SimpleNamespace(
        enabled=True,
        display_match_enable=True,
        diagnostics_enable=diagnostics_enable,
        display_interval_s=0.5,
        matched_track_path=str(tmp_path / "matched.csv"),
        diagnostics_path=str(tmp_path / "road.jsonl"),
        min_speed_mps=3.0,
    )


def _display_state(timestamp):
    rotation = cal_Ce2n(0.0, 0.0).T
    return SimpleNamespace(
        timestamp=float(timestamp),
        pos_e=llh2ecef(0.0, 0.0, 0.0),
        vel_e=rotation @ np.array([5.0, 0.0, 0.0]),
        C_b_e=rotation,
        imu_angle=np.zeros(2),
        imu_leverarm=np.zeros(3),
    )


def _display_si():
    return SimpleNamespace(
        pos=0,
        att=3,
        has_imu_leverarm=lambda: False,
    )


def _run_display(monkeypatch, config, timestamp):
    matcher = _new_display(monkeypatch, config)
    result = matcher.step(
        _display_state(timestamp), np.eye(6), _display_si(),
        gnss_updated=False,
    )
    matcher.close()
    assert result is not None


def _new_display(monkeypatch, config):
    monkeypatch.setattr(road_display, "RoadMatchProvider", _DisplayProvider)
    return road_display.RoadDisplayMatcher(
        config, SimpleNamespace(snapshot=lambda: None))


def test_constraint_replay_starts_a_fresh_jsonl(tmp_path):
    for timestamp in (1.0, 2.0):
        diagnostics = RoadDiagnostics(_diagnostics_config(tmp_path))
        diagnostics.record(_measurement(timestamp), None, (), 0.01)
        diagnostics.close()

    records = [
        json.loads(line)
        for line in (tmp_path / "road.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    assert [record["timestamp"] for record in records] == [2.0]


def test_display_replay_starts_a_fresh_jsonl(tmp_path, monkeypatch):
    for timestamp in (1.0, 2.0):
        _run_display(monkeypatch, _display_config(tmp_path), timestamp)

    records = [
        json.loads(line)
        for line in (tmp_path / "display.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    assert [record["timestamp"] for record in records] == [2.0]


def test_provider_failure_emits_raw_and_later_sample_recovers(tmp_path, monkeypatch):
    _FailOnceDisplayProvider.instances.clear()
    monkeypatch.setattr(road_display, "RoadMatchProvider", _FailOnceDisplayProvider)
    matcher = road_display.RoadDisplayMatcher(
        _display_config(tmp_path), SimpleNamespace(snapshot=lambda: None))

    first = matcher.step(
        _display_state(1.0), np.eye(6), _display_si(), gnss_updated=False)
    assert first is not None
    assert first.display_level == "raw"
    assert first.source == "raw"
    assert "provider_error" in first.degradation_reason
    assert "temporary provider failure" in first.degradation_reason

    assert matcher.step(
        _display_state(1.0), np.eye(6), _display_si(), gnss_updated=False) is None
    assert matcher.step(
        _display_state(1.25), np.eye(6), _display_si(), gnss_updated=False) is None
    recovered = matcher.step(
        _display_state(1.5), np.eye(6), _display_si(), gnss_updated=False)
    matcher.close()

    assert recovered is not None
    assert recovered.degradation_reason == "recovered"
    assert _FailOnceDisplayProvider.instances[0].calls == 2
    records = [json.loads(line) for line in (tmp_path / "display.jsonl").read_text(
        encoding="utf-8").splitlines()]
    assert [record["timestamp"] for record in records] == [1.0, 1.5]
    assert records[0]["display_level"] == "raw"
    assert "provider_error" in records[0]["degradation_reason"]


def test_display_reset_keeps_the_current_output_open(tmp_path, monkeypatch):
    monkeypatch.setattr(road_display, "RoadMatchProvider", _DisplayProvider)
    matcher = road_display.RoadDisplayMatcher(
        _display_config(tmp_path), SimpleNamespace(snapshot=lambda: None))
    matcher.step(_display_state(1.0), np.eye(6), _display_si(), gnss_updated=False)
    matcher.reset("replay")
    matcher.step(_display_state(2.0), np.eye(6), _display_si(), gnss_updated=False)
    matcher.close()

    records = [
        json.loads(line)
        for line in (tmp_path / "display.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    assert [record["timestamp"] for record in records] == [1.0, 2.0]


def test_disabled_diagnostics_do_not_write_jsonl(tmp_path, monkeypatch):
    diagnostics = RoadDiagnostics(_diagnostics_config(tmp_path, enabled=False))
    diagnostics.record(_measurement(1.0), None, (), 0.01)
    diagnostics.close()
    assert not (tmp_path / "road.jsonl").exists()

    _run_display(monkeypatch, _display_config(tmp_path, diagnostics_enable=False), 1.0)
    assert not (tmp_path / "display.jsonl").exists()
    assert list(csv.DictReader(
        (tmp_path / "matched.csv").open(encoding="utf-8")))


def test_display_jsonl_derivation_avoids_csv_path(tmp_path, monkeypatch):
    config = _display_config(tmp_path)
    config.matched_track_path = str(tmp_path / "display.jsonl")
    matcher = _new_display(monkeypatch, config)
    result = matcher.step(
        _display_state(1.0), np.eye(6), _display_si(), gnss_updated=False)
    matcher.close()

    assert result is not None
    assert list(csv.DictReader(
        (tmp_path / "display.jsonl").open(encoding="utf-8")))
    records = [json.loads(line) for line in (
        tmp_path / "display_diagnostics.jsonl").read_text(
            encoding="utf-8").splitlines()]
    assert [record["phase"] for record in records] == ["final_display"]


def test_constraint_diagnostics_never_overwrites_display_track(tmp_path):
    matched = tmp_path / "matched.csv"
    matched.write_text("display-owned\n", encoding="utf-8")
    diagnostics = RoadDiagnostics(SimpleNamespace(
        diagnostics_enable=True,
        diagnostics_path=str(tmp_path / "road.jsonl"),
        matched_track_path=str(matched),
    ))
    diagnostics.record(_measurement(1.0), None, (), 0.01)
    diagnostics.close()

    assert matched.read_text(encoding="utf-8") == "display-owned\n"


def test_config_rejects_csv_jsonl_same_path_alias(tmp_path, monkeypatch):
    shared = tmp_path / "shared.output"
    monkeypatch.chdir(tmp_path)

    with pytest.raises(ValueError, match="diagnostics_path.*matched_track_path"):
        _validate_road_config({
            "road": {
                "enabled": True,
                "diagnostics_enable": True,
                "diagnostics_path": "shared.output",
                "matched_track_path": str(shared),
            },
        }, "lc", "internal")


def test_direct_output_constructors_reject_csv_jsonl_same_path_alias(
        tmp_path, monkeypatch):
    shared = tmp_path / "shared.output"
    monkeypatch.chdir(tmp_path)
    config = SimpleNamespace(
        enabled=True,
        display_match_enable=True,
        diagnostics_enable=True,
        display_interval_s=0.5,
        matched_track_path=str(shared),
        diagnostics_path="shared.output",
        min_speed_mps=3.0,
    )

    with pytest.raises(ValueError, match="diagnostics_path.*matched_track_path"):
        RoadDiagnostics(config)

    monkeypatch.setattr(road_display, "RoadMatchProvider", _DisplayProvider)
    with pytest.raises(ValueError, match="diagnostics_path.*matched_track_path"):
        road_display.RoadDisplayMatcher(
            config, SimpleNamespace(snapshot=lambda: None))


def test_same_named_diagnostics_do_not_truncate_each_other(tmp_path, monkeypatch):
    shared = tmp_path / "display.jsonl"
    config = SimpleNamespace(
        enabled=True,
        display_match_enable=True,
        diagnostics_enable=True,
        display_interval_s=0.5,
        matched_track_path=str(tmp_path / "matched.csv"),
        diagnostics_path=str(shared),
        min_speed_mps=3.0,
    )
    diagnostics = RoadDiagnostics(config)
    diagnostics.record(_measurement(1.0), None, (), 0.01)
    matcher = _new_display(monkeypatch, config)
    matcher.step(_display_state(2.0), np.eye(6), _display_si(), gnss_updated=False)
    diagnostics.record(_measurement(3.0), None, (), 0.01)
    matcher.step(_display_state(4.0), np.eye(6), _display_si(), gnss_updated=False)
    matcher.close()
    diagnostics.close()

    records = [json.loads(line) for line in shared.read_text(
        encoding="utf-8").splitlines()]
    assert [record["phase"] for record in records] == [
        "pre_gnss_constraint", "final_display",
        "pre_gnss_constraint", "final_display",
    ]
