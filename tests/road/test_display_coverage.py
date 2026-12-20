"""Road display-only map coverage prefetch regression tests."""

import logging
from types import SimpleNamespace

import numpy as np
import pytest

from src.core.motion.motion_manager import MotionConstraintManager


class _MapService:
    def __init__(self):
        self.positions = []

    def ensure_coverage(self, pos_e):
        self.positions.append(pos_e)


def _manager(service, *, interval=0.5, road_generator=None):
    manager = MotionConstraintManager.__new__(MotionConstraintManager)
    manager.nhc_enable = 0
    manager.zupt_enable = 0
    manager.zaru_enable = 0
    manager.odometer_enable = 0
    manager.road_generator = road_generator
    manager.road_display = SimpleNamespace(
        config=SimpleNamespace(display_interval_s=interval),
    )
    manager.road_service = service
    manager.road_provider = None
    manager._last_road_display_prefetch_timestamp = None
    manager.detect_count = 0
    manager.static_count = 0
    manager._last_is_static = False
    return manager


def _estimator(timestamp, *, accepted=True):
    state = SimpleNamespace(
        timestamp=float(timestamp),
        pos_e=np.array([1.0, 2.0, 3.0]),
        vel_e=np.zeros(3),
    )
    return SimpleNamespace(
        state=state,
        ins_update=SimpleNamespace(last_update_accepted=accepted),
    )


def test_display_only_prefetches_after_accepted_matching_propagation():
    service = _MapService()
    manager = _manager(service)
    estimator = _estimator(10.0)

    assert manager.apply_constraints(
        SimpleNamespace(timestamp=10.0), estimator) is False

    assert len(service.positions) == 1
    np.testing.assert_array_equal(service.positions[0], estimator.state.pos_e)


def test_display_only_requires_accepted_matching_epoch():
    service = _MapService()
    manager = _manager(service)

    assert manager.apply_constraints(
        SimpleNamespace(timestamp=10.0), _estimator(10.0, accepted=False)
    ) is False
    assert manager.apply_constraints(
        SimpleNamespace(timestamp=10.1), _estimator(10.0)
    ) is False

    assert service.positions == []


def test_display_only_prefetch_is_throttled_and_reset_restarts_window():
    service = _MapService()
    manager = _manager(service, interval=1.0)

    manager.apply_constraints(SimpleNamespace(timestamp=10.0), _estimator(10.0))
    manager.apply_constraints(SimpleNamespace(timestamp=10.9), _estimator(10.9))
    assert len(service.positions) == 1

    manager.reset()
    manager.apply_constraints(SimpleNamespace(timestamp=10.9), _estimator(10.9))

    assert len(service.positions) == 2


@pytest.mark.parametrize(
    ("road_display", "road_generator"),
    ((None, None), (SimpleNamespace(), object())),
)
def test_disabled_or_constraint_generator_path_does_not_prefetch(
        road_display, road_generator):
    service = _MapService()
    manager = _manager(service, road_generator=road_generator)
    manager.road_display = road_display
    manager.detector = SimpleNamespace(detect=lambda *_: False)

    assert manager.apply_constraints(
        SimpleNamespace(timestamp=10.0), _estimator(10.0)
    ) is False
    assert service.positions == []


def test_display_prefetch_failure_is_logged_and_does_not_escape(caplog):
    class _FailingMapService(_MapService):
        def ensure_coverage(self, pos_e):
            super().ensure_coverage(pos_e)
            raise RuntimeError("prefetch unavailable")

    service = _FailingMapService()
    manager = _manager(service)

    with caplog.at_level(logging.WARNING):
        assert manager.apply_constraints(
            SimpleNamespace(timestamp=10.0), _estimator(10.0)
        ) is False

    assert len(service.positions) == 1
    assert "road display coverage prefetch failed" in caplog.text
