"""Absolute-GPST GNSS outage windows and scheduling events."""
from bisect import bisect_left, bisect_right
from dataclasses import dataclass, field
import logging
import math
from numbers import Real
from typing import Callable, Iterable, Iterator

from src.core.data_types import GnssEpochEvent, SensorData
from src.core.time_utils import (
    SECONDS_PER_WEEK,
    gpst_to_unix,
    unix_to_gpst,
)


DEFAULT_MAX_GAP_S = 30.0
logger = logging.getLogger(__name__)


def default_observation_mask() -> dict:
    """Return a fresh, disabled configuration with the documented zero window."""
    return {
        "enabled": False,
        "max_gap_s": DEFAULT_MAX_GAP_S,
        "intervals": [{"week": 0, "start_sow": 0.0, "end_sow": 0.0}],
    }


def _finite_number(value, key: str) -> float:
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ValueError(f"{key} must be a finite number, got {value!r}")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{key} must be finite, got {value!r}")
    return result


@dataclass(frozen=True)
class GnssMaskPolicy:
    """Validated, merged GNSS mask windows on the project's GPST Unix axis."""

    enabled: bool
    effective_limit_s: float
    intervals: tuple[tuple[float, float], ...]
    _starts: tuple[float, ...] = field(init=False, repr=False, compare=False)

    def __post_init__(self) -> None:
        object.__setattr__(self, "_starts", tuple(start for start, _ in self.intervals))

    @classmethod
    def from_config(cls, config: dict) -> "GnssMaskPolicy":
        gnss_cfg = config.get("gnss", {}) if isinstance(config, dict) else {}
        if not isinstance(gnss_cfg, dict):
            raise ValueError("gnss must be a mapping")
        if "observation_mask" not in gnss_cfg:
            return cls(False, DEFAULT_MAX_GAP_S, ())

        mask_cfg = gnss_cfg["observation_mask"]
        key = "gnss.observation_mask"
        if not isinstance(mask_cfg, dict):
            raise ValueError(f"{key} must be a mapping")
        enabled = mask_cfg.get("enabled", False)
        if not isinstance(enabled, bool):
            raise ValueError(f"{key}.enabled must be a boolean, got {enabled!r}")
        if not enabled:
            # Disabled defaults may intentionally contain the zero-length placeholder.
            return cls(False, DEFAULT_MAX_GAP_S, ())

        ins_cfg = config.get("ins", {})
        mode = ins_cfg.get("enabled") if isinstance(ins_cfg, dict) else None
        if mode == "off":
            # Pure GNSS is intentionally unaffected; load_config emits the warning.
            return cls(False, DEFAULT_MAX_GAP_S, ())

        source = gnss_cfg.get("gnss_source")
        if source == "external":
            raise ValueError(
                f"{key} is unsupported for gnss_source='external' because that path "
                "does not run an INS navigation stream"
            )
        if source not in ("internal", "awesome_external"):
            raise ValueError(f"{key} requires gnss_source='internal' or 'awesome_external'")
        if mode not in ("lc", "tc"):
            raise ValueError(f"{key} requires ins.enabled='lc' or 'tc', got {mode!r}")
        if source == "awesome_external" and mode != "lc":
            raise ValueError(f"{key} with gnss_source='awesome_external' requires ins.enabled='lc'")
        if source == "internal" and mode == "lc":
            filtertype = gnss_cfg.get("filtertype", "forward")
            if filtertype != "forward":
                raise ValueError(
                    f"{key} with internal LC requires gnss.filtertype='forward', "
                    f"got {filtertype!r}"
                )

        max_gap = _finite_number(mask_cfg.get("max_gap_s", DEFAULT_MAX_GAP_S),
                                 f"{key}.max_gap_s")
        if max_gap <= 0.0:
            raise ValueError(f"{key}.max_gap_s must be greater than 0, got {max_gap}")

        effective_limit = max_gap
        if mode == "tc":
            tc_cfg = config.get("tc", {})
            degrade_cfg = tc_cfg.get("degrade", {}) if isinstance(tc_cfg, dict) else {}
            if not isinstance(degrade_cfg, dict):
                raise ValueError("tc.degrade must be a mapping when GNSS masking is enabled")
            reboot_limit = _finite_number(
                degrade_cfg.get("reboot_threshold", 30.0),
                "tc.degrade.reboot_threshold")
            if reboot_limit <= 0.0:
                raise ValueError("tc.degrade.reboot_threshold must be greater than 0")
            effective_limit = min(max_gap, reboot_limit)

        raw_intervals = mask_cfg.get("intervals")
        if not isinstance(raw_intervals, (list, tuple)) or not raw_intervals:
            raise ValueError(f"{key}.intervals must be a non-empty list")

        normalized = []
        for index, raw in enumerate(raw_intervals):
            interval_key = f"{key}.intervals[{index}]"
            if not isinstance(raw, dict):
                raise ValueError(f"{interval_key} must be a mapping")
            week = raw.get("week")
            if isinstance(week, bool) or not isinstance(week, int) or week < 0:
                raise ValueError(f"{interval_key}.week must be a non-negative integer")
            start_sow = _finite_number(raw.get("start_sow"),
                                      f"{interval_key}.start_sow")
            end_sow = _finite_number(raw.get("end_sow"), f"{interval_key}.end_sow")
            if not (0.0 <= start_sow < end_sow <= 604800.0):
                raise ValueError(
                    f"{interval_key} must satisfy 0 <= start_sow < end_sow <= 604800; "
                    f"got [{start_sow}, {end_sow})"
                )
            normalized.append((gpst_to_unix(week, start_sow),
                               gpst_to_unix(week, end_sow)))

        normalized.sort()
        merged: list[list[float]] = []
        for start, end in normalized:
            if merged and start <= merged[-1][1]:
                merged[-1][1] = max(merged[-1][1], end)
            else:
                merged.append([start, end])
        intervals = tuple((start, end) for start, end in merged)
        return cls(True, effective_limit, intervals)

    def contains(self, timestamp: float) -> bool:
        """Return whether an absolute timestamp is inside a left-closed window."""
        if not self.enabled:
            return False
        t = _finite_number(timestamp, "GNSS timestamp")
        index = bisect_right(self._starts, t) - 1
        return index >= 0 and t < self.intervals[index][1]

    def window_for(self, timestamp: float) -> tuple[float, float] | None:
        """Return the merged window containing ``timestamp``, if any."""
        if not self.enabled:
            return None
        t = _finite_number(timestamp, "GNSS timestamp")
        index = bisect_right(self._starts, t) - 1
        if index < 0 or t >= self.intervals[index][1]:
            return None
        return self.intervals[index]

    def validate_timeline(self, times: Iterable[float]) -> None:
        """Check each window against sorted source epochs and the real update gap."""
        if not self.enabled:
            return
        source_times = sorted({_finite_number(t, "source GNSS timestamp") for t in times})
        for start, end in self.intervals:
            window = f"[{start:.3f}, {end:.3f})"
            length = end - start
            if length > self.effective_limit_s:
                raise ValueError(
                    f"gnss.observation_mask window {window} is {length:.3f}s, "
                    f"exceeding effective limit {self.effective_limit_s:.3f}s"
                )

            first_inside = bisect_left(source_times, start)
            first_after = bisect_left(source_times, end)
            if first_inside == first_after:
                raise ValueError(
                    f"gnss.observation_mask window {window} does not intersect source GNSS epochs"
                )
            if first_inside == 0:
                raise ValueError(
                    f"gnss.observation_mask window {window} has no preceding source GNSS epoch"
                )
            if first_after == len(source_times):
                raise ValueError(
                    f"gnss.observation_mask window {window} has no following source GNSS epoch"
                )

            actual_gap = source_times[first_after] - source_times[first_inside - 1]
            if actual_gap > self.effective_limit_s:
                raise ValueError(
                    f"gnss.observation_mask window {window} creates an actual GNSS gap "
                    f"of {actual_gap:.3f}s, exceeding effective limit "
                    f"{self.effective_limit_s:.3f}s"
                )

    def check_runtime(self, timestamp: float,
                      last_update_time: float | None) -> float | None:
        """Raise when masked propagation exceeds the allowed time since success."""
        if not self.enabled:
            return None
        current = _finite_number(timestamp, "GNSS mask runtime timestamp")
        if last_update_time is None:
            raise ValueError(
                "GNSS masking cannot start before successful GNSS initialization/update"
            )
        last = _finite_number(last_update_time, "last successful GNSS timestamp")
        gap = current - last
        if gap < 0.0:
            raise ValueError(
                f"GNSS mask runtime timestamp {current:.3f} precedes last successful "
                f"GNSS update {last:.3f}"
            )
        if gap > self.effective_limit_s:
            raise ValueError(
                f"GNSS outage safety limit exceeded: actual gap {gap:.3f}s, "
                f"effective limit {self.effective_limit_s:.3f}s"
            )
        return gap

    def make_event(self, timestamp: float,
                   payload_factory: Callable[[], SensorData | None]) -> GnssEpochEvent:
        """Create a time-only event for masked epochs without building its payload."""
        t = _finite_number(timestamp, "GNSS event timestamp")
        if self.contains(t):
            return GnssEpochEvent(timestamp=t, masked=True, payload=None)
        return GnssEpochEvent(timestamp=t, masked=False, payload=payload_factory())


def iter_source_gnss_times(config: dict) -> Iterator[float]:
    """Yield sorted, unique source GNSS epochs on the project's GPST Unix axis."""
    policy = GnssMaskPolicy.from_config(config)
    if not policy.enabled:
        return
    gnss_cfg = config["gnss"]
    source = gnss_cfg.get("gnss_source")
    times: list[float] = []

    if source == "internal":
        from src.utility.gnutlib import iter_obs_epochs, parse_obs_header

        rover_path = gnss_cfg["rover_path"]
        header = parse_obs_header(rover_path)
        for epoch in iter_obs_epochs(rover_path, header):
            seconds = float(epoch.epoch_seconds)
            week = int(seconds // SECONDS_PER_WEEK)
            sow = seconds - week * SECONDS_PER_WEEK
            times.append(gpst_to_unix(week, sow))
    elif source == "awesome_external":
        from src.stream.awesome_sensor import AwesomeGnssFormator

        ins_cfg = config.get("ins", {})
        formator = AwesomeGnssFormator(
            int(gnss_cfg.get("week", 0)),
            ins_cfg.get("start_sow"),
            ins_cfg.get("end_sow"),
        )
        with open(gnss_cfg["external_sol_path"], "r", encoding="utf-8") as stream:
            for line in stream:
                data = formator.decode(line)
                if data is not None and data.gnss_solution is not None:
                    times.append(float(data.gnss_solution.timestamp))
    else:
        raise ValueError(
            "gnss.observation_mask source timeline supports only internal and "
            "awesome_external GNSS"
        )

    yield from sorted(set(times))


def validate_gnss_mask(config: dict,
                       source_times: Iterable[float] | None = None) -> None:
    """Validate source boundaries and actual GNSS outage gaps before output opens."""
    policy = GnssMaskPolicy.from_config(config)
    if not policy.enabled:
        return
    timeline = (source_times if source_times is not None
                else iter_source_gnss_times(config))
    policy.validate_timeline(timeline)
    windows = []
    for start, end in policy.intervals:
        start_week, start_sow = unix_to_gpst(start)
        end_week, end_sow = unix_to_gpst(end)
        windows.append(
            f"{start_week}:{start_sow:.3f}..{end_week}:{end_sow:.3f}")
    logger.info(
        "GNSS observation mask enabled: windows=%s effective_limit=%.3fs",
        ", ".join(windows), policy.effective_limit_s)
