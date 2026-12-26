from queue import Queue
from pathlib import Path
from threading import Event, Thread
from types import SimpleNamespace
import subprocess
import sys

import numpy as np
import pytest
import yaml

from src.core.data_types import (
    GnssEpochEvent,
    GnssSolution,
    ImuMeasurement,
    SensorData,
)
from src.core.thread_control import ThreadControl
from src.core.time_utils import gpst_to_unix, ymdhms_to_gpst
from src.core.ins.initializer import InitMode
from src.core.ins.lc_integration import LcIntegration
from src.core.ins.lc_stream import LcStream
from src.log.aligner import Aligner
from src.log.logger import Logger, TcLogger
from src.stream.awesome_sensor import AwesomeGnssSensor
from src.stream.factory import SensorFactory
from src.stream.gnss_time_mask import GnssMaskPolicy
from src.stream.internal_gnss_sensor import InternalGnssSensor
from src.stream.tc_gnss_sensor import TcGnssSensor
from src.core.tc.tc_integration import TcIntegration
from src.core.tc.tc_stream import TcStream


WEEK = 2381
T0 = gpst_to_unix(WEEK, 100.0)


def make_policy(start=100.0, end=101.0):
    return GnssMaskPolicy.from_config({
        "gnss": {
            "gnss_source": "internal",
            "positioning_mode": "rtd",
            "filtertype": "forward",
            "observation_mask": {
                "enabled": True,
                "max_gap_s": 30.0,
                "intervals": [{"week": WEEK, "start_sow": start, "end_sow": end}],
            },
        },
        "ins": {"enabled": "lc"},
    })


def make_solution(timestamp):
    return GnssSolution(
        timestamp=timestamp,
        week=WEEK,
        position=np.array([1.0, 2.0, 3.0]),
        quality=1,
        num_sv=8,
        sd=np.ones(3),
    )


def make_imu(timestamp):
    return ImuMeasurement(
        timestamp=timestamp,
        week=WEEK,
        accel=np.zeros(3),
        gyro=np.zeros(3),
    )


def make_obs(timestamp):
    return SimpleNamespace(t=SimpleNamespace(time=timestamp, sec=0.0), sat=[])


def make_raw(timestamp, nav=None):
    obsr = make_obs(timestamp)
    return SensorData(tag="gnss_raw", gnss_raw=(obsr, None, nav))


class RecordingProcessor:
    def __init__(self, solutions):
        self.solutions = iter(solutions)
        self.calls = []

    def process_epoch(self, obsr):
        self.calls.append(float(obsr.t.time + obsr.t.sec))
        return next(self.solutions)


class RecordingWriter:
    def __init__(self):
        self.blocks = []
        self.opened = False
        self.closed = False

    def open(self):
        self.opened = True

    def write(self, block):
        self.blocks.append(block)

    def close(self):
        self.closed = True


class RecordingStream:
    def __init__(self):
        self.events = []
        self.last_gnss_update_time = None

    def open(self):
        pass

    def close(self):
        pass

    def finalize(self):
        pass

    def feed_gnss(self, gnss):
        self.events.append(("gnss", gnss.timestamp))

    def feed_gnss_raw(self, obsr, obsb, nav):
        self.events.append(("gnss", float(obsr.t.time + obsr.t.sec)))

    def feed_imu(self, imu):
        self.events.append(("imu", imu.timestamp))


def test_internal_sensor_masks_before_positioning_and_keeps_no_solution_epoch():
    queue = Queue()
    config = {
        "gnss": {"gnss_source": "internal", "positioning_mode": "rtd",
                 "rover_path": "rover.obs", "base_path": "base.obs",
                 "eph_path": "nav.rnx", "filtertype": "forward"},
        "ins": {"enabled": "lc"},
    }
    sensor = InternalGnssSensor(
        config, queue, ThreadControl(), mask_policy=make_policy())
    processor = RecordingProcessor([None])
    sensor._run_spp_loop(processor, SimpleNamespace(obslist=[
        make_obs(T0 + 0.5),  # masked
        make_obs(T0 + 1.0),  # left-closed end, unmasked, no solution
    ]))

    masked, no_solution = queue.get_nowait(), queue.get_nowait()
    assert processor.calls == [T0 + 1.0]
    assert masked == GnssEpochEvent(T0 + 0.5, True, None)
    assert no_solution == GnssEpochEvent(T0 + 1.0, False, None)
    assert queue.empty()


def test_tc_sensor_emits_time_only_event_without_eof_or_raw_observation():
    queue = Queue()
    config = {"gnss": {"gnss_source": "internal", "positioning_mode": "rtd"}}
    sensor = TcGnssSensor(config, queue, ThreadControl(), mask_policy=make_policy())
    nav = object()

    sensor._queue_epoch(make_obs(T0 + 0.5), object(), nav)

    event = queue.get_nowait()
    assert event == GnssEpochEvent(T0 + 0.5, True, None)
    assert event is not None
    assert queue.empty()


def test_awesome_sensor_wraps_masked_solution_before_it_reaches_navigation():
    queue = Queue()
    sensor = AwesomeGnssSensor(
        "unused.pos", queue, ThreadControl(), mask_policy=make_policy())
    data = SensorData(tag="gnss_solution", gnss_solution=make_solution(T0 + 0.5))

    event = sensor._process_data(data)

    assert event == GnssEpochEvent(T0 + 0.5, True, None)


def test_factory_injects_policy_only_into_supported_gnss_sensor():
    config = {
        "gnss": {
            "gnss_source": "internal", "positioning_mode": "spp",
            "rover_path": "rover.obs", "eph_path": "nav.rnx",
            "filtertype": "forward",
            "observation_mask": {
                "enabled": True, "max_gap_s": 30.0,
                "intervals": [{"week": WEEK, "start_sow": 100.0, "end_sow": 101.0}],
            },
        },
        "ins": {"enabled": "lc", "imu_data_path": "imu.csv",
                "data_rate": 100, "imu_format": "gpst"},
    }

    sensors = SensorFactory.create_sensors(config, Queue(), Queue(), ThreadControl())
    gnss_sensor = next(s for s in sensors if isinstance(s, InternalGnssSensor))

    assert gnss_sensor.mask_policy.enabled is True


def test_lc_logger_schedules_time_events_and_excludes_masked_aligned_imus():
    policy = make_policy(end=102.0)
    masked = policy.make_event(T0, lambda: make_solution(T0))
    masked_next = policy.make_event(T0 + 1.0, lambda: make_solution(T0 + 1.0))
    no_fix = policy.make_event(T0 + 2.0, lambda: None)
    recovered = policy.make_event(
        T0 + 3.0,
        lambda: SensorData(tag="gnss_solution", gnss_solution=make_solution(T0 + 3.0)),
    )
    gnss_queue = Queue()
    for item in (masked, masked_next, no_fix, recovered, None):
        gnss_queue.put(item)
    imu_queue = Queue()
    for timestamp in (T0, T0 + 1.0, T0 + 2.0, T0 + 3.0, T0 + 4.0):
        imu_queue.put(SensorData(tag="imu", imu=make_imu(timestamp)))
    imu_queue.put(None)
    writer = RecordingWriter()
    stream = RecordingStream()
    stream.last_gnss_update_time = T0 - 1.0

    logger = Logger(
        imu_queue, gnss_queue, writer, Aligner(imu_dt=0.01), ThreadControl(),
        lc_stream=stream, gnss_mask_policy=policy)
    logger.run()

    assert stream.events == [
        ("imu", T0), ("imu", T0 + 1.0), ("imu", T0 + 2.0),
        ("gnss", T0 + 3.0), ("imu", T0 + 3.0), ("imu", T0 + 4.0),
    ]
    assert len(writer.blocks) == 1
    assert [imu.timestamp for imu in writer.blocks[0].imu_list] == [T0 + 3.0]
    assert logger._lc_imu_buffer.maxlen is None
    assert len(logger._lc_imu_buffer) == 0


def test_tc_logger_orders_recovery_gnss_before_its_endpoint_imu_after_mask():
    gnss_queue = Queue()
    for item in (make_raw(T0), GnssEpochEvent(T0 + 1.0, True, None),
                 GnssEpochEvent(T0 + 2.0, True, None), make_raw(T0 + 3.0), None):
        gnss_queue.put(item)
    imu_queue = Queue()
    for timestamp in (T0, T0 + 1.0, T0 + 2.0, T0 + 3.0, T0 + 4.0):
        imu_queue.put(SensorData(tag="imu", imu=make_imu(timestamp)))
    imu_queue.put(None)
    stream = RecordingStream()
    stream.last_gnss_update_time = T0 - 1.0

    logger = TcLogger(
        imu_queue, gnss_queue, stream, ThreadControl(), harvest_window=1.0,
        gnss_mask_policy=make_policy(start=101.0, end=103.0))
    logger.run()

    assert stream.events == [
        ("gnss", T0), ("imu", T0), ("imu", T0 + 1.0),
        ("imu", T0 + 2.0), ("gnss", T0 + 3.0),
        ("imu", T0 + 3.0), ("imu", T0 + 4.0),
    ]


def test_tc_wait_returns_when_new_sample_first_covers_target():
    imu_queue = Queue()
    sample = make_imu(T0 + 1.0)
    imu_queue.put(sample)
    imu_queue.put(None)
    logger = TcLogger(imu_queue, Queue(), RecordingStream(), ThreadControl())

    received = logger._wait_for_imu(T0 + 1.0)

    assert received == [sample]
    assert logger.imu_eof is False
    assert imu_queue.get_nowait() is None


def test_lc_mask_eof_drain_streams_imu_instead_of_caching_the_entire_tail():
    imu_queue = Queue()
    samples = [make_imu(T0 + index / 100.0) for index in range(250)]
    for sample in samples:
        imu_queue.put(SensorData(tag="imu", imu=sample))
    imu_queue.put(None)
    stream = RecordingStream()
    stream.last_gnss_update_time = T0
    logger = Logger(
        imu_queue, Queue(), RecordingWriter(), Aligner(0.01), ThreadControl(),
        lc_stream=stream, gnss_mask_policy=make_policy())

    logger._drain_imu_until_eof()

    assert logger.imu_eof is True
    assert len(logger._lc_imu_buffer) == 0
    assert len(logger.aligner.imu_buffer) == 0
    assert stream.events == [("imu", sample.timestamp) for sample in samples]


def test_tc_mask_eof_drain_streams_imu_instead_of_caching_the_entire_tail():
    imu_queue = Queue()
    samples = [make_imu(T0 + index / 100.0) for index in range(250)]
    for sample in samples:
        imu_queue.put(SensorData(tag="imu", imu=sample))
    imu_queue.put(None)
    stream = RecordingStream()
    stream.last_gnss_update_time = T0
    logger = TcLogger(
        imu_queue, Queue(), stream, ThreadControl(), harvest_window=1.0,
        gnss_mask_policy=make_policy())

    logger._drain_imu_until_eof()

    assert logger.imu_eof is True
    assert len(logger._tc_imu_buffer) == 0
    assert stream.events == [("imu", sample.timestamp) for sample in samples]


@pytest.mark.parametrize("logger_kind", ["lc", "tc"])
def test_outage_safety_clock_continues_until_successful_recovery(logger_kind):
    gnss_queue = Queue()
    gnss_queue.put(GnssEpochEvent(T0, True, None))
    gnss_queue.put(GnssEpochEvent(T0 + 1.0, False, None))
    gnss_queue.put(None)
    imu_queue = Queue()
    for tick in range(0, 6301, 10):
        timestamp = T0 + tick / 100.0
        imu_queue.put(SensorData(tag="imu", imu=make_imu(timestamp)))
    imu_queue.put(None)
    stream = RecordingStream()
    stream.last_gnss_update_time = T0 - 1.0

    if logger_kind == "lc":
        logger = Logger(
            imu_queue, gnss_queue, RecordingWriter(), Aligner(0.01),
            ThreadControl(), lc_stream=stream,
            gnss_mask_policy=make_policy())
    else:
        logger = TcLogger(
            imu_queue, gnss_queue, stream, ThreadControl(), harvest_window=1.0,
            gnss_mask_policy=make_policy())

    with pytest.raises(ValueError, match="GNSS outage safety limit exceeded"):
        logger.run()

    assert all(timestamp <= T0 + 29.0
               for kind, timestamp in stream.events if kind == "imu")


def test_disabled_internal_sensor_keeps_legacy_solution_payload():
    queue = Queue()
    config = {
        "gnss": {"gnss_source": "internal", "positioning_mode": "rtd",
                 "rover_path": "rover.obs", "base_path": "base.obs",
                 "eph_path": "nav.rnx", "filtertype": "forward"},
        "ins": {"enabled": "lc"},
    }
    sensor = InternalGnssSensor(config, queue, ThreadControl())
    solution = make_solution(T0)
    processor = RecordingProcessor([solution])

    sensor._run_spp_loop(processor, SimpleNamespace(obslist=[make_obs(T0)]))

    item = queue.get_nowait()
    assert isinstance(item, SensorData)
    assert item.tag == "gnss_solution"
    assert item.gnss_solution is solution


def test_disabled_tc_sensor_keeps_legacy_raw_payload():
    queue = Queue()
    sensor = TcGnssSensor(
        {"gnss": {"gnss_source": "internal", "positioning_mode": "rtd"}},
        queue, ThreadControl())
    obsr, obsb, nav = make_obs(T0), object(), object()

    assert sensor._queue_epoch(obsr, obsb, nav) is True

    item = queue.get_nowait()
    assert isinstance(item, SensorData)
    assert item.tag == "gnss_raw"
    assert item.gnss_raw == (obsr, obsb, nav)


def test_full_queue_producer_put_returns_after_cancellation():
    control = ThreadControl()
    queue = Queue(maxsize=1)
    queue.put("held")
    started = Event()
    result = []

    def produce():
        started.set()
        result.append(control.put(queue, "blocked"))

    worker = Thread(target=produce)
    worker.start()
    assert started.wait(timeout=1.0)
    control.shutdown()
    worker.join(timeout=1.0)

    assert not worker.is_alive()
    assert result == [False]
    assert queue.get_nowait() == "held"


class MeasurementEstimator:
    def __init__(self):
        self.last_meas_update_diag = None
        self.accept_update = True

    def meas_update_pos(self, gnss):
        if self.accept_update:
            self.last_meas_update_diag = object()

    def feedback(self):
        pass


def test_lc_timestamp_tracks_successful_gnss_update_not_rejected_measurement_or_constraint():
    estimator = MeasurementEstimator()
    integration = LcIntegration.__new__(LcIntegration)
    integration.est = estimator
    integration._use_gnss_velocity_update = False
    integration.last_gnss_update_time = None
    integration._meas_count = 0
    integration._gnss_health_window_s = 2.0
    integration.last_qins = 2

    integration._apply_gnss_update(make_solution(T0))
    assert integration.last_gnss_update_time == T0

    estimator.accept_update = False
    integration._apply_gnss_update(make_solution(T0 + 1.0))
    assert integration.last_gnss_update_time == T0

    integration.motion = SimpleNamespace(apply_constraints=lambda *args, **kwargs: True)
    integration._apply_constraints(make_imu(T0 + 2.0))
    assert integration.last_gnss_update_time == T0


def test_lc_stream_copies_success_time_after_real_integration_imu_step():
    class Integration:
        def __init__(self):
            self.last_qins = 2
            self.last_gnss_update_time = None

        def add_imu(self, imu):
            if imu.timestamp == T0 + 1.0:
                self.last_gnss_update_time = T0 + 0.5

    stream = LcStream.__new__(LcStream)
    stream._initialized = True
    stream._integ = Integration()
    stream._last_gnss_update_time = None
    stream._write_state = lambda _qins: None

    stream.feed_imu(make_imu(T0))
    assert stream.last_gnss_update_time is None
    stream.feed_imu(make_imu(T0 + 1.0))
    assert stream.last_gnss_update_time == T0 + 0.5


def test_lc_stream_initialization_records_input_gnss_epoch(monkeypatch):
    class Initializer:
        def initialize(self, block, mode):
            assert block.gnss.timestamp == T0 + 1.0
            return SimpleNamespace(timestamp=T0 + 99.0), np.eye(15)

    class Estimator:
        def __init__(self, *args):
            pass

    class Integration:
        def __init__(self, *args, **kwargs):
            self.last_gnss_update_time = None

    stream = LcStream.__new__(LcStream)
    stream.config = {"ins": {}, "gnss": {}}
    stream.initializer = Initializer()
    stream._init_mode = InitMode.POSITION_DIFF
    stream._init_gnss = [make_solution(T0 + 1.0)]
    stream._latest_imu = make_imu(T0)
    stream._initialized = False
    stream._last_gnss_update_time = None
    stream._last_q = 5
    stream._last_gnss_ns = 0

    monkeypatch.setattr("src.core.ins.lc_stream.LcEstimator", Estimator)
    monkeypatch.setattr("src.core.ins.lc_stream.LcIntegration", Integration)
    monkeypatch.setattr(
        "src.core.ins.lc_stream.StateIndex.from_config", lambda _config: object())

    stream._try_init()

    assert stream.last_gnss_update_time == T0 + 1.0


def test_tc_integration_insufficient_satellites_skips_without_fallback():
    """卫星数不足时不得由 SPP fallback 变相更新, 也不刷新更新时间。"""
    class Builder:
        _measurement_trace = None

        def build(self, *args, **kwargs):
            return [], np.empty((0, 15)), np.empty((0, 0)), {}

    integration = TcIntegration.__new__(TcIntegration)
    integration.last_gnss_update_time = None
    integration._init_propagation_trace_active = False
    integration._est = SimpleNamespace(
        si=SimpleNamespace(has_ambiguity=lambda: False),
        state=SimpleNamespace(pos_e=np.zeros(3), vel_e=np.zeros(3)),
        P=np.eye(15), x=np.zeros(15),
        reset_clk_variance=lambda: None,
        effective_x=lambda: np.zeros(15),
        snapshot_update_state=lambda: {},
        tc_meas_update=lambda *a, **k: None,
        last_tc_update_v=None, last_tc_update_H=None,
        last_tc_update_R=None, last_tc_update_info=None,
        last_meas_update_diag=None,
    )
    integration._degrade = SimpleNamespace(current_mode="rtd")
    integration._prev_obs_t = None
    integration._meas_builder = Builder()
    integration._measurement_trace_sink = None
    integration._cfg = {"tc": {"satellite_retry_enable": False}}
    integration._ambiguity = SimpleNamespace(reset=lambda: None)
    integration._amb_fixed = False
    integration._min_obs_satellites = 4
    integration._spp_fallback_enabled = True
    fallback_calls = []
    integration._spp_fallback_update = lambda *args: fallback_calls.append(args) or True
    events = []
    integration._on_meas_failure = lambda *a, **k: None
    integration._record_gnss_event = lambda *a, **kw: events.append(kw)
    integration._emit_final_measurement_trace = lambda *a, **k: None

    integration._trigger_meas(
        make_imu(T0), make_obs(T0 + 0.25),
        SimpleNamespace(sat=[]), object(), T0 + 0.25)

    assert fallback_calls == []
    assert integration.last_gnss_update_time is None
    assert events and events[0]["reason"] == "insufficient_observation_satellites"
    assert events[0]["n_sat"] == 0


def test_tc_stream_initialization_records_successful_gnss_epoch():
    class Integration:
        initialized = True
        last_gnss_update_time = None
        state = SimpleNamespace(pos_e=np.zeros(3))

        def _try_init(self):
            pass

    stream = TcStream.__new__(TcStream)
    stream._integ = Integration()
    stream._init_obs = [(None, None, None, T0 + 1.0)]
    stream._init_imu = [make_imu(T0)]
    stream._initialized = False
    stream._last_gnss_update_time = None
    stream._tc_mode = "rtd"

    stream._try_init()

    assert stream.last_gnss_update_time == T0 + 1.0


@pytest.mark.parametrize("last_update,match", [
    (None, "initialization"),
    (T0 - 30.01, "30.010"),
])
def test_lc_logger_stops_before_masked_propagation_when_safety_check_fails(
        last_update, match):
    policy = make_policy()
    gnss_queue = Queue()
    gnss_queue.put(GnssEpochEvent(T0, True, None))
    gnss_queue.put(None)
    imu_queue = Queue()
    imu_queue.put(SensorData(tag="imu", imu=make_imu(T0)))
    imu_queue.put(None)
    stream = RecordingStream()
    stream.last_gnss_update_time = last_update
    logger = Logger(
        imu_queue, gnss_queue, RecordingWriter(), Aligner(0.01), ThreadControl(),
        lc_stream=stream, gnss_mask_policy=policy)

    with pytest.raises(ValueError, match=match):
        logger.run()

    assert stream.events == []


def test_tc_logger_checks_the_last_successful_time_for_masked_imu():
    gnss_queue = Queue()
    gnss_queue.put(GnssEpochEvent(T0, True, None))
    gnss_queue.put(None)
    imu_queue = Queue()
    imu_queue.put(SensorData(tag="imu", imu=make_imu(T0)))
    imu_queue.put(None)
    stream = RecordingStream()
    stream.last_gnss_update_time = T0 - 30.01
    logger = TcLogger(
        imu_queue, gnss_queue, stream, ThreadControl(), harvest_window=1.0,
        gnss_mask_policy=make_policy())

    with pytest.raises(ValueError, match="30.010"):
        logger.run()

    assert stream.events == []


def _startup_cli_config(tmp_path):
    week, sow = ymdhms_to_gpst(2025, 8, 28, 0, 0, 0.0)
    def rinex_header(kind):
        return (f"{3.04:9.2f}           {kind:<40}RINEX VERSION / TYPE\n"
                + " " * 60 + "END OF HEADER\n")

    rover = tmp_path / "rover.obs"
    rover.write_text(
        rinex_header("O")
        + f"> 2025 08 28 00 00  0.0000000  0  0\n",
        encoding="utf-8",
    )
    nav = tmp_path / "nav.rnx"
    nav.write_text(
        rinex_header("N"),
        encoding="utf-8",
    )
    imu = tmp_path / "imu.csv"
    imu.write_text("1756365319504000000,0,0,0,0,0,9.8\n", encoding="utf-8")
    output = tmp_path / "output"
    output.mkdir()
    existing = output / "RTKTC.rslt"
    existing.write_text("existing output\n", encoding="utf-8")
    config = {
        "gnss": {
            "gnss_source": "internal", "positioning_mode": "spp",
            "filtertype": "forward", "rover_path": str(rover),
            "eph_path": str(nav),
            "observation_mask": {
                "enabled": True, "max_gap_s": 30.0,
                "intervals": [{"week": week, "start_sow": sow,
                               "end_sow": sow + 1.0}],
            },
        },
        "ins": {"enabled": "tc", "imu_data_path": str(imu),
                "imu_format": "euroc", "data_rate": 100},
        "tc": {"degrade": {"reboot_threshold": 30.0}},
        "output": {"output_dir": str(output), "rslt_filename": existing.name},
    }
    cfg_path = tmp_path / "config.yaml"
    cfg_path.write_text(yaml.safe_dump(config), encoding="utf-8")
    return cfg_path, existing


def test_cli_rejects_invalid_source_timeline_before_opening_output(tmp_path):
    config, existing = _startup_cli_config(tmp_path)
    before = existing.read_bytes()

    result = subprocess.run(
        [sys.executable, "src/main.py", str(config)],
        cwd=Path(__file__).resolve().parents[1],
        capture_output=True,
        text=True,
        timeout=15,
    )

    assert result.returncode == 1
    assert "no preceding source GNSS epoch" in result.stderr
    assert "运行时长:" not in result.stdout
    assert existing.read_bytes() == before


def test_cli_propagates_uninitialized_and_runtime_mask_failures(tmp_path):
    config, _existing = _startup_cli_config(tmp_path)
    script = r'''
import sys
from queue import Queue
import numpy as np
import src.main as main_module
from src.core.data_types import GnssEpochEvent, ImuMeasurement, SensorData
from src.core.thread_control import ThreadControl
from src.core.time_utils import gpst_to_unix
from src.log.aligner import Aligner
from src.log.logger import Logger
from src.stream.gnss_time_mask import GnssMaskPolicy

class Writer:
    def open(self): pass
    def write(self, block): pass
    def close(self): pass

class Stream:
    def __init__(self, last_update):
        self.last_gnss_update_time = last_update
    def open(self): pass
    def close(self): pass
    def finalize(self): pass
    def feed_imu(self, imu): raise AssertionError("unsafe IMU was propagated")
    def feed_gnss(self, gnss): pass

def assemble(config, control, imu_queue, gnss_queue):
    policy = GnssMaskPolicy.from_config(config)
    window = config["gnss"]["observation_mask"]["intervals"][0]
    timestamp = gpst_to_unix(window["week"], window["start_sow"])
    gnss_queue.put(GnssEpochEvent(timestamp, True, None))
    gnss_queue.put(None)
    imu_queue.put(SensorData(tag="imu", imu=ImuMeasurement(
        timestamp, 2381, accel=np.zeros(3), gyro=np.zeros(3))))
    imu_queue.put(None)
    stream = Stream(None if sys.argv[2] == "none" else timestamp - 30.01)
    return [], Logger(imu_queue, gnss_queue, Writer(), Aligner(0.01), control,
                      lc_stream=stream, gnss_mask_policy=policy)

main_module.validate_input_files = lambda _config: None
main_module._assemble_pipeline = assemble
try:
    main_module.main(sys.argv[1])
except Exception as exc:
    print(str(exc), file=sys.stderr)
    sys.exit(1)
'''
    for mode, expected in (("none", "initialization"), ("old", "30.010")):
        result = subprocess.run(
            [sys.executable, "-c", script, str(config), mode],
            cwd=Path(__file__).resolve().parents[1],
            capture_output=True,
            text=True,
            timeout=15,
        )
        assert result.returncode == 1
        assert expected in result.stderr
        assert "运行时长:" not in result.stdout
