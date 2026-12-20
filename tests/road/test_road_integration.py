"""5b LC/TC 道路约束接入与诊断测试。"""

import json
import builtins
from types import SimpleNamespace

import numpy as np
import pytest

from src.core.data_types import ImuMeasurement
from src.core.motion import motion_manager
from src.core.motion.motion_manager import MotionConstraintManager
from src.core.road.road_diagnostics import RoadDiagnostics
from src.core.road.road_types import RoadConstraintResult
from src.core.ins.lc_integration import LcIntegration
from src.core.ins import lc_runner
from src.core.ins.lc_runner import LcRunner
from src.core.ins.lc_stream import LcStream
from src.core.tc.tc_integration import TcIntegration
from src.utility.config_loader import _validate_road_config


class _Estimator:
    def __init__(self):
        self.x = np.zeros(3)
        self.P = np.eye(3)
        self.state = SimpleNamespace(
            timestamp=1.0,
            pos_e=np.zeros(3),
            vel_e=np.array([5.0, 0.0, 0.0]),
        )
        self.ins_update = SimpleNamespace(last_update_accepted=True)
        self.joseph_calls = []
        self.feedback_count = 0

    def joseph_update(self, Z, H, R, *, update_kind, update_timestamp):
        self.joseph_calls.append((np.array(Z), np.array(H), np.array(R),
                                  update_kind, update_timestamp))

    def feedback(self):
        self.feedback_count += 1


class _RoadGenerator:
    def __init__(self, measurement=None, error=None):
        self.measurement = measurement
        self.error = error
        self.open_count = 0
        self.close_count = 0
        self.reset_reasons = []
        self.commits = []

    def open(self):
        self.open_count += 1

    def generate_from_imu(self, *args, **kwargs):
        if self.error is not None:
            raise self.error
        if self.measurement is None:
            return None
        return SimpleNamespace(road=self.measurement)

    def commit(self, measurement, accepted_rows):
        self.commits.append((measurement, tuple(accepted_rows)))

    def reset(self, reason):
        self.reset_reasons.append(reason)

    def close(self):
        self.close_count += 1


class _RoadConstraint:
    def __init__(self, result):
        self.result = result
        self.calls = 0

    def build(self, estimator, measurement):
        self.calls += 1
        return self.result


class _Diagnostics:
    def __init__(self):
        self.records = []
        self.closed = 0

    def record(self, *args):
        self.records.append(args)

    def close(self):
        self.closed += 1


class _Service:
    def __init__(self):
        self.open_count = 1
        self.closed = 0

    def open(self):
        self.open_count += 1

    def close(self):
        self.closed += 1


def _components(generator, constraint, diagnostics=None, service=None):
    return generator, constraint, diagnostics or _Diagnostics(), object(), service or _Service()


def _measurement():
    return SimpleNamespace(
        generation=0,
        timestamp=1.0,
        eligible_rows=("lateral", "heading"),
        match=SimpleNamespace(
            snapshot_id="snapshot-1",
            candidate=SimpleNamespace(
                edge_id="edge-1",
                projection=SimpleNamespace(signed_lateral_m=3.0),
                heading_rad=0.25,
            ),
        ),
        reasons=("candidate_ok",),
    )


def _manager(monkeypatch, components):
    monkeypatch.setattr(motion_manager, "_create_road_components",
                        lambda config: components)
    manager = MotionConstraintManager({
        "ins": {},
        "road": {"enabled": True},
    })
    manager.detector.detect = lambda *_args: False
    return manager


def test_road_joint_update_uses_raw_z_and_lc_feedback_is_once(monkeypatch):
    measurement = _measurement()
    result = RoadConstraintResult(
        measurement=(np.array([2.0, 0.5]), np.ones((2, 3)), np.eye(2)),
        row_labels=("lateral", "heading"),
        nis=1.25,
        reasons=(),
    )
    generator = _RoadGenerator(measurement)
    constraint = _RoadConstraint(result)
    diagnostics = _Diagnostics()
    manager = _manager(monkeypatch, _components(generator, constraint, diagnostics))
    estimator = _Estimator()
    imu = ImuMeasurement(1.0, 0, accel=np.zeros(3), gyro=np.zeros(3))

    integration = LcIntegration.__new__(LcIntegration)
    integration.est = estimator
    integration.motion = manager
    integration._meas_count = 1
    integration.last_qins = 2
    integration._apply_constraints(imu)

    assert estimator.feedback_count == 1
    assert len(estimator.joseph_calls) == 1
    assert estimator.joseph_calls[0][0].tolist() == [2.0, 0.5]
    assert estimator.joseph_calls[0][3] == "osm"
    assert generator.commits[0][1] == ("lateral", "heading")
    assert len(diagnostics.records) == 1


def test_road_failure_does_not_stop_imu_constraint_dispatch(monkeypatch):
    generator = _RoadGenerator(error=RuntimeError("map unavailable"))
    manager = _manager(monkeypatch, _components(
        generator, _RoadConstraint(None)))
    estimator = _Estimator()
    imu = ImuMeasurement(1.0, 0, accel=np.zeros(3), gyro=np.zeros(3))

    assert manager.apply_constraints(imu, estimator, meas_count=1) is False
    assert estimator.joseph_calls == []


def test_road_packet_is_generated_after_motion_feedback(monkeypatch):
    events = []
    measurement = _measurement()
    result = RoadConstraintResult(
        measurement=(np.array([2.0, 0.5]), np.ones((2, 3)), np.eye(2)),
        row_labels=("lateral", "heading"),
        nis=1.25,
        reasons=(),
    )

    class EventGenerator(_RoadGenerator):
        def generate_from_imu(self, *args, **kwargs):
            events.append("generate")
            return super().generate_from_imu(*args, **kwargs)

    class EventConstraint(_RoadConstraint):
        def build(self, estimator, road_measurement):
            events.append("road_build")
            return super().build(estimator, road_measurement)

    generator = EventGenerator(measurement)
    constraint = EventConstraint(result)
    monkeypatch.setattr(motion_manager, "_create_road_components",
                        lambda config: _components(generator, constraint))
    manager = _manager(monkeypatch, _components(generator, constraint))
    manager.nhc_enable = 1
    manager.nhc_warmup = 0
    manager._nhc_counter.min_count = 0
    manager.detector.detect = lambda *_args: events.append("static") or False

    def record_inject(source, estimator, timestamp, build, *, info=None):
        events.append(source)
        return True

    manager._inject = record_inject
    estimator = _Estimator()
    imu = ImuMeasurement(1.0, 0, accel=np.zeros(3), gyro=np.zeros(3))

    estimator.feedback = lambda: events.append("feedback")
    integration = LcIntegration.__new__(LcIntegration)
    integration.est = estimator
    integration.motion = manager
    integration._meas_count = 1
    integration.last_qins = 2
    integration._apply_constraints(imu)

    assert events == [
        "static", "nhc", "feedback", "generate", "road_build", "osm",
        "feedback",
    ]


def test_static_motion_feedback_skips_road_generation(monkeypatch):
    events = []
    generator = _RoadGenerator(_measurement())

    class EventGenerator(_RoadGenerator):
        def generate_from_imu(self, *args, **kwargs):
            events.append("generate")
            return super().generate_from_imu(*args, **kwargs)

    generator = EventGenerator(_measurement())
    manager = _manager(monkeypatch, _components(
        generator, _RoadConstraint(None)))
    manager.zupt_enable = 1
    manager._zupt_counter.min_count = 0
    manager.detector.detect = lambda *_args: events.append("static") or True
    manager._inject = lambda source, *args, **kwargs: events.append(source) or True

    estimator = _Estimator()
    estimator.feedback = lambda: events.append("feedback")
    integration = LcIntegration.__new__(LcIntegration)
    integration.est = estimator
    integration.motion = manager
    integration._meas_count = 1
    integration.last_qins = 2
    integration._apply_constraints(
        ImuMeasurement(1.0, 0, accel=np.zeros(3), gyro=np.zeros(3)))

    assert events == ["static", "zupt", "feedback"]


def test_road_commit_failure_preserves_successful_inject_feedback(monkeypatch):
    measurement = _measurement()
    result = RoadConstraintResult(
        measurement=(np.array([2.0, 0.5]), np.ones((2, 3)), np.eye(2)),
        row_labels=("lateral", "heading"),
        nis=1.25,
        reasons=(),
    )

    class CommitErrorGenerator(_RoadGenerator):
        def commit(self, measurement, accepted_rows):
            super().commit(measurement, accepted_rows)
            raise RuntimeError("commit failed")

    generator = CommitErrorGenerator(measurement)
    manager = _manager(monkeypatch, _components(
        generator, _RoadConstraint(result)))
    estimator = _Estimator()
    integration = LcIntegration.__new__(LcIntegration)
    integration.est = estimator
    integration.motion = manager
    integration._meas_count = 1
    integration.last_qins = 2
    imu = ImuMeasurement(1.0, 0, accel=np.zeros(3), gyro=np.zeros(3))

    integration._apply_constraints(imu)

    assert len(estimator.joseph_calls) == 1
    assert estimator.feedback_count == 1
    assert len(generator.commits) == 1


def test_disabled_road_has_zero_effect_and_close_is_idempotent(monkeypatch):
    called = []
    monkeypatch.setattr(motion_manager, "_create_road_components",
                        lambda config: called.append(config))
    manager = MotionConstraintManager({"ins": {}})
    assert manager.road_generator is None
    assert not manager.enabled
    assert called == []
    manager.close()
    manager.close()

    disabled = MotionConstraintManager({
        "ins": {}, "road": {"enabled": "false"},
    })
    assert disabled.road_generator is None
    assert called == []


def test_motion_open_does_not_reload_an_already_open_road_service(monkeypatch):
    service = _Service()
    manager = _manager(monkeypatch, _components(
        _RoadGenerator(), _RoadConstraint(None), service=service))

    manager.open()

    assert service.open_count == 1
    manager.close()


def test_lc_integration_close_releases_motion_resources():
    closed = []
    integration = LcIntegration.__new__(LcIntegration)
    integration.motion = SimpleNamespace(close=lambda: closed.append("lc"))

    integration.close()

    assert closed == ["lc"]


def test_lc_stream_close_closes_integration_before_writer():
    events = []
    stream = LcStream.__new__(LcStream)
    stream._matrix_diag_file = None
    stream.stat_writer = None
    stream.writer = SimpleNamespace(close=lambda: events.append("writer"))
    stream._integ = SimpleNamespace(close=lambda: events.append("integration"))

    stream.close()

    assert events == ["integration", "writer"]


def test_lc_runner_closes_integration_when_replay_raises(monkeypatch):
    closed = []

    class _State:
        timestamp = 1.0

    class _Estimator:
        def __init__(self, *args):
            self.state = _State()
            self.P = np.eye(3)

    class _Integration:
        def __init__(self, *args, **kwargs):
            pass

        def add_imu(self, imu):
            raise RuntimeError("replay failed")

        def close(self):
            closed.append(True)

    monkeypatch.setattr(lc_runner, "LcEstimator", _Estimator)
    monkeypatch.setattr(lc_runner, "LcIntegration", _Integration)
    monkeypatch.setattr(lc_runner.StateIndex, "from_config", lambda *_: object())
    runner = LcRunner({"ins": {}}, SimpleNamespace())
    runner._initialize = lambda *_: (_State(), np.eye(3), 0)

    with pytest.raises(RuntimeError, match="replay failed"):
        runner._run_lc(
            [SimpleNamespace(timestamp=2.0)], [], _State(), np.eye(3), 0)

    assert closed == [True]


def test_tc_integration_close_releases_motion_resources():
    events = []
    integration = TcIntegration.__new__(TcIntegration)
    integration._flush_pending_init_propagation_trace = lambda **kwargs: None
    integration._init_propagation_trace_first_gnss_sow = None
    integration._matrix_diagnostics = None
    integration._residual_fp = None
    integration._ar_fp = None
    integration._residual_writer = None
    integration._ar_writer = None
    integration.motion = SimpleNamespace(close=lambda: events.append("tc"))

    integration.close()

    assert events == ["tc"]


def test_road_config_rejects_unsupported_navigation_mode():
    with pytest.raises(ValueError, match="road.enabled"):
        _validate_road_config({"road": {"enabled": True}}, "off", "internal")


def test_local_road_config_requires_local_path_or_snapshot():
    with pytest.raises(ValueError, match="local_path"):
        _validate_road_config(
            {"road": {"enabled": True, "source": "local"}},
            "lc", "internal",
        )


def test_disabled_road_config_does_not_import_map_modules(monkeypatch):
    real_import = builtins.__import__

    def guarded_import(name, *args, **kwargs):
        if name == "src.core.road.road_config":
            raise AssertionError("disabled road imported map config")
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", guarded_import)
    assert _validate_road_config(
        {"road": {"enabled": False}}, "lc", "internal") is None


def test_road_diagnostics_writes_required_fields_and_no_nonfinite_json(tmp_path):
    config = SimpleNamespace(
        diagnostics_enable=True,
        diagnostics_path=str(tmp_path / "road.jsonl"),
        matched_track_path=str(tmp_path / "track.csv"),
    )
    diagnostics = RoadDiagnostics(config)
    measurement = _measurement()
    measurement.match.candidate.projection.signed_lateral_m = float("nan")
    measurement.match.candidate.heading_rad = float("inf")
    result = SimpleNamespace(nis=float("nan"), reasons=("NIS",))

    diagnostics.record(measurement, result, ("heading",), float("nan"))
    diagnostics.close()
    diagnostics.close()

    record = json.loads((tmp_path / "road.jsonl").read_text(encoding="utf-8"))
    assert {
        "timestamp", "status", "edge_id", "eligible_rows", "accepted_rows",
        "reasons", "signed_lateral_m", "heading_rad", "NIS", "elapsed_s",
    } <= set(record)
    assert record["signed_lateral_m"] is None
    assert record["heading_rad"] is None
    assert record["NIS"] is None
    assert record["elapsed_s"] is None
    assert "nan" not in (tmp_path / "road.jsonl").read_text(encoding="utf-8").lower()
    assert (tmp_path / "track.csv").read_text(encoding="utf-8").splitlines()[0].startswith("timestamp")
