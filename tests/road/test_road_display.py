"""最终导航解的独立道路显示匹配。"""

import csv
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from src.core.ins.earth_param import cal_Ce2n, llh2ecef
from src.core.ins.lc_integration import LcIntegration
from src.core.ins import lc_runner
from src.core.ins.lc_stream import LcStream
from src.core.ins.state_index import StateIndex
from src.core.road import road_display
from src.core.road.road_diagnostics import RoadDiagnostics
from src.core.tc.tc_stream import TcStream
from src.core.tc.tc_integration import TcIntegration
from src.core.road.road_types import (
    BoundingBox,
    MatchResult,
    Projection,
    RoadCandidate,
    RoadEdge,
    RoadGraph,
)


def _edge():
    return RoadEdge(
        "edge-1", (1,), 1, 2,
        ((0.0, -0.01), (0.0, 0.01)), 2211.5, 10.0,
        {"highway": "residential", "lanes": "2"},
    )


def _match(timestamp, *, status="matched", candidate=None):
    if candidate is None:
        candidate = RoadCandidate(
            "edge-1",
            Projection(0, (0.0, 0.0), 0.5, 1105.75, 0.0, 0.0,
                       (0.0, 1.0), (-1.0, 0.0)),
            (0.0, 0.0), 0.0, 10.0, 0.0, 100.0,
        )
    return MatchResult(
        timestamp, "snapshot-1", status, candidate, 2, -1.0, 4.0, 4.0,
        3, (candidate.edge_id,) if candidate is not None else (),
        "" if status == "matched" else status,
    )


def _state(timestamp):
    rotation = cal_Ce2n(0.0, 0.0).T
    return SimpleNamespace(
        timestamp=float(timestamp),
        pos_e=llh2ecef(0.0, 0.0, 0.0),
        vel_e=rotation @ np.array([5.0, 0.0, 0.0]),
        C_b_e=rotation,
        imu_angle=np.zeros(2),
        imu_leverarm=np.zeros(3),
        gyro_bias=np.zeros(3),
        gyro_scale=np.zeros(3),
    )


class _Service:
    def __init__(self):
        edge = _edge()
        self.graph = RoadGraph(
            "snapshot-1", BoundingBox(-1.0, -1.0, 1.0, 1.0),
            {}, {edge.edge_id: edge}, (), {1: (edge.edge_id,)},
        )

    def snapshot(self):
        return SimpleNamespace(graph=self.graph)


class _Provider:
    instances = []
    result = None

    def __init__(self, config, service):
        self.calls = []
        self.service = service
        type(self).instances.append(self)

    def __call__(self, context):
        self.calls.append(context.timestamp)
        return type(self).result(context.timestamp), self.service.snapshot().graph

    def reset(self):
        self.calls.clear()


def _config(tmp_path, *, interval=0.5):
    return SimpleNamespace(
        enabled=True,
        display_match_enable=True,
        display_interval_s=interval,
        matched_track_path=str(tmp_path / "matched.csv"),
        diagnostics_path=str(tmp_path / "road.jsonl"),
        min_speed_mps=3.0,
    )


def test_display_step_deduplicates_and_writes_final_display_files(monkeypatch, tmp_path):
    _Provider.instances.clear()
    _Provider.result = lambda timestamp: _match(timestamp)
    monkeypatch.setattr(road_display, "RoadMatchProvider", _Provider)

    matcher = road_display.RoadDisplayMatcher(_config(tmp_path), _Service())
    si = StateIndex()

    first = matcher.step(_state(10.0), np.eye(si.dim), si, gnss_updated=True)
    assert first.display_level == "road"
    assert first.source == "road"
    assert first.raw_lonlat == pytest.approx((0.0, 0.0))
    assert first.display_lonlat == pytest.approx((0.0, 0.0))
    assert first.confidence > 0.0
    assert first.gnss_updated is True

    assert matcher.step(_state(10.0), np.eye(si.dim), si,
                        gnss_updated=False) is None
    assert matcher.step(_state(10.1), np.eye(si.dim), si,
                        gnss_updated=False) is None
    second = matcher.step(_state(10.5), np.eye(si.dim), si,
                          gnss_updated=False)
    assert second.timestamp == pytest.approx(10.5)
    assert len(_Provider.instances[0].calls) == 2

    matcher.close()
    rows = list(csv.DictReader(
        Path(_config(tmp_path).matched_track_path).open(encoding="utf-8")))
    assert rows[0]["display_level"] == "road"
    assert rows[0]["source"] == "road"
    display_records = [json.loads(line) for line in
                       (tmp_path / "display.jsonl").read_text(
                           encoding="utf-8").splitlines()]
    assert [record["phase"] for record in display_records] == [
        "final_display", "final_display"
    ]


def test_display_uses_lane_only_with_explicit_geometry_and_assignment(
        monkeypatch, tmp_path):
    candidate = SimpleNamespace(
        edge_id="edge-1",
        projection=Projection(0, (0.0, 0.0), 0.5, 1105.75, 0.0, 0.0,
                              (0.0, 1.0), (-1.0, 0.0)),
        q_lonlat=(0.0, 0.0),
        heading_rad=0.0,
        width_m=10.0,
        curvature_per_m=0.0,
        junction_distance_m=100.0,
        lane_id="L1",
        lane_geometry=((0.00001, -0.01), (0.00001, 0.01)),
        lane_reliable=True,
    )
    _Provider.instances.clear()
    _Provider.result = lambda timestamp: _match(timestamp, candidate=candidate)
    monkeypatch.setattr(road_display, "RoadMatchProvider", _Provider)

    matcher = road_display.RoadDisplayMatcher(_config(tmp_path), _Service())
    si = StateIndex()
    result = matcher.step(_state(1.0), np.eye(si.dim), si,
                          gnss_updated=False)
    matcher.close()

    assert result.display_level == "lane"
    assert result.lane_id == "L1"
    assert result.display_lonlat[0] == pytest.approx(0.00001, abs=1e-7)


def test_ambiguous_match_keeps_raw_coordinates(monkeypatch, tmp_path):
    _Provider.instances.clear()
    _Provider.result = lambda timestamp: _match(timestamp, status="ambiguous")
    monkeypatch.setattr(road_display, "RoadMatchProvider", _Provider)

    matcher = road_display.RoadDisplayMatcher(_config(tmp_path), _Service())
    si = StateIndex()
    result = matcher.step(_state(1.0), np.eye(si.dim), si,
                          gnss_updated=False)
    matcher.close()

    assert result.display_level == "raw"
    assert result.source == "raw"
    assert result.display_lonlat == result.raw_lonlat
    assert result.degradation_reason == "ambiguous"


def test_pre_constraint_diagnostics_keep_phase_and_optional_turn_fields(tmp_path):
    diagnostics = RoadDiagnostics(SimpleNamespace(
        diagnostics_enable=True,
        diagnostics_path=str(tmp_path / "road.jsonl"),
        matched_track_path="",
    ))
    measurement = SimpleNamespace(
        timestamp=1.0,
        match=SimpleNamespace(
            status="matched", snapshot_id="s1", candidate=None,
            candidate_count=0, log_score=None, score_gap=None,
            direction_gap=None, streak=0, path_edge_ids=(),
        ),
        eligible_rows=(), accepted_rows=(), reasons=(),
        turn_angle_deg=12.0, yaw_rate_deg_s=2.0,
        heading_diff_deg=3.0, heading_blocked=False,
        straight_samples=4,
    )
    diagnostics.record(measurement, None, (), 0.01)
    diagnostics.close()

    record = json.loads((tmp_path / "road.jsonl").read_text(
        encoding="utf-8"))
    assert record["phase"] == "pre_gnss_constraint"
    assert record["turn_angle_deg"] == pytest.approx(12.0)
    assert record["yaw_rate_deg_s"] == pytest.approx(2.0)
    assert record["heading_diff_deg"] == pytest.approx(3.0)
    assert record["heading_blocked"] is False
    assert record["straight_samples"] == 4


class _Writer:
    def __init__(self):
        self.rows = []

    def write(self, *args, **kwargs):
        self.rows.append((args, kwargs))


class _DisplaySpy:
    def __init__(self):
        self.calls = []

    def step(self, state, P, si, *, gnss_updated):
        self.calls.append((state, P, si, gnss_updated))


def test_lc_stream_normal_imu_output_calls_final_display(monkeypatch):
    writer = _Writer()
    display = _DisplaySpy()
    stream = LcStream.__new__(LcStream)
    stream.writer = writer
    stream.stat_writer = None
    stream._est = SimpleNamespace(state=_state(2.0), P=np.eye(15))
    stream._si = StateIndex()
    stream._integ = SimpleNamespace(
        motion=SimpleNamespace(road_display=display),
        last_gnss_update_time=None,
    )
    stream._output_count = 0
    stream._last_q = 2
    stream._last_gnss_ns = 0

    stream._write_state(2)

    assert len(display.calls) == 1
    assert display.calls[0][3] is False


def test_tc_stream_output_callback_calls_final_display():
    writer = _Writer()
    display = _DisplaySpy()
    stream = TcStream.__new__(TcStream)
    stream.writer = writer
    stream.stat_writer = None
    stream._integ = SimpleNamespace(
        motion=SimpleNamespace(road_display=display),
        _last_q=5,
        _last_ns=0,
        last_gnss_update_time=2.0,
        last_update_info=None,
    )
    stream._output_count = 0

    stream._write_state_values(_state(2.0), np.eye(15), StateIndex(), 3)

    assert len(display.calls) == 1
    assert display.calls[0][3] is True


def test_lc_runner_final_solution_exit_calls_display(monkeypatch):
    display = _DisplaySpy()
    init_state = _state(1.0)

    class FakeEstimator:
        def __init__(self, state, P, config):
            self.state = _state(state.timestamp)
            self.P = np.array(P, copy=True)

    class FakeIntegration:
        def __init__(self, estimator, config):
            self.estimator = estimator
            self.motion = SimpleNamespace(road_display=display)
            self.last_gnss_update_time = None

        def add_imu(self, imu):
            self.estimator.state = _state(imu.timestamp)

        def add_gnss(self, gnss):
            self.last_gnss_update_time = gnss.timestamp

        def close(self):
            pass

    writer = _Writer()
    runner = lc_runner.LcRunner.__new__(lc_runner.LcRunner)
    runner.config = {"ins": {}}
    runner.writer = writer
    monkeypatch.setattr(lc_runner, "LcEstimator", FakeEstimator)
    monkeypatch.setattr(lc_runner, "LcIntegration", FakeIntegration)
    monkeypatch.setattr(lc_runner, "unix_to_gpst",
                        lambda timestamp: (1, int(round(timestamp))))

    count = runner._run_lc(
        [SimpleNamespace(timestamp=2.0)], [], init_state, np.eye(15), 0)

    assert count == 1
    assert len(display.calls) == 1


def test_lc_integration_stream_callback_dispatches_one_final_display_epoch():
    writer = _Writer()
    display = _DisplaySpy()
    state = _state(2.0)
    si = StateIndex()
    P = np.eye(si.dim)

    stream = LcStream.__new__(LcStream)
    stream.writer = writer
    stream.stat_writer = None
    stream._matrix_diag_file = None
    stream._si = si
    stream._integ = None
    stream._output_count = 0
    stream._last_q = 2
    stream._last_gnss_ns = 0

    integration = LcIntegration.__new__(LcIntegration)
    integration.est = SimpleNamespace(state=state, P=P, si=si)
    integration.motion = SimpleNamespace(road_display=display)
    integration.last_gnss_update_time = state.timestamp
    integration._last_gnss_update_accepted = True
    integration._output_callback = stream._write_integration_output
    stream._integ = integration

    integration._emit_output(3)
    integration._emit_output(3)

    assert len(writer.rows) == 2
    assert len(display.calls) == 1
    assert display.calls[0][3] is True


def test_lc_integration_without_callback_does_not_infer_gnss_from_qins():
    display = _DisplaySpy()
    state = _state(2.0)
    si = StateIndex()
    integration = LcIntegration.__new__(LcIntegration)
    integration.est = SimpleNamespace(state=state, P=np.eye(si.dim), si=si)
    integration.motion = SimpleNamespace(road_display=display)
    integration.last_gnss_update_time = None
    integration._last_gnss_update_accepted = False
    integration._output_callback = None

    integration._emit_output(3)

    assert len(display.calls) == 1
    assert display.calls[0][3] is False


def test_tc_integration_stream_callback_dispatches_one_final_display_epoch():
    writer = _Writer()
    display = _DisplaySpy()
    state = _state(2.0)
    si = StateIndex()
    P = np.eye(si.dim)

    stream = TcStream.__new__(TcStream)
    stream.writer = writer
    stream.stat_writer = None
    stream._output_count = 0

    integration = TcIntegration.__new__(TcIntegration)
    integration._est = SimpleNamespace(state=state, P=P, si=si)
    integration.motion = SimpleNamespace(road_display=display)
    integration._last_q = 5
    integration._last_ns = 0
    integration.last_update_info = None
    integration.last_gnss_update_time = state.timestamp
    integration._last_gnss_update_accepted = True
    integration._output_callback = stream._write_integration_output
    stream._integ = integration

    integration._emit_output(3)
    integration._emit_output(3)

    assert len(writer.rows) == 2
    assert len(display.calls) == 1
    assert display.calls[0][3] is True


def test_lc_runner_without_road_display_does_not_deepcopy_state(monkeypatch):
    init_state = _state(1.0)

    class FakeEstimator:
        def __init__(self, state, P, config):
            self.state = _state(state.timestamp)
            self.P = np.array(P, copy=True)

    class FakeIntegration:
        def __init__(self, estimator, config):
            self.estimator = estimator
            self.motion = SimpleNamespace(road_display=None)
            self.last_gnss_update_time = None

        def add_imu(self, imu):
            self.estimator.state = _state(imu.timestamp)

        def add_gnss(self, gnss):
            self.last_gnss_update_time = gnss.timestamp

        def close(self):
            pass

    writer = _Writer()
    runner = lc_runner.LcRunner.__new__(lc_runner.LcRunner)
    runner.config = {"ins": {}}
    runner.writer = writer
    monkeypatch.setattr(lc_runner, "LcEstimator", FakeEstimator)
    monkeypatch.setattr(lc_runner, "LcIntegration", FakeIntegration)
    monkeypatch.setattr(lc_runner, "unix_to_gpst",
                        lambda timestamp: (1, int(round(timestamp))))
    monkeypatch.setattr(
        lc_runner.copy, "deepcopy",
        lambda *_args, **_kwargs: pytest.fail("disabled road copied state"),
    )

    count = runner._run_lc(
        [SimpleNamespace(timestamp=2.0)], [], init_state, np.eye(15), 0)

    assert count == 1
    assert len(writer.rows) == 1
