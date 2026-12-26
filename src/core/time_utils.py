"""时间转换工具。

本项目内部统一使用 Unix 时间戳（float 秒，从 1970-01-01 00:00:00 UTC 起算），
与 rtklib-py 的 gtime_t.time + gtime_t.sec 一致。

GPST 起点：1980-01-06 00:00:00 UTC（GPS 周 0，周内秒 0）= Unix 315964800。
一周 = 604800 秒。
"""
from datetime import datetime, timedelta, timezone
from typing import Tuple

GPS_EPOCH = datetime(1980, 1, 6)
SECONDS_PER_WEEK = 604800
GPST_EPOCH_UNIX = 315964800  # 1980-01-06 00:00:00 UTC 的 Unix 时间戳

# Effective UTC dates when GPS−UTC gained a second.  RINEX observation
# calendar epochs are treated by this project as GPST-like Unix time, so true
# UTC timestamps from EuRoC files need an epoch-dependent adjustment before
# the streams can be compared.
GPS_UTC_LEAP_EFFECTIVE = (
    (datetime(1981, 7, 1, tzinfo=timezone.utc), 1),
    (datetime(1982, 7, 1, tzinfo=timezone.utc), 2),
    (datetime(1983, 7, 1, tzinfo=timezone.utc), 3),
    (datetime(1985, 7, 1, tzinfo=timezone.utc), 4),
    (datetime(1988, 1, 1, tzinfo=timezone.utc), 5),
    (datetime(1990, 1, 1, tzinfo=timezone.utc), 6),
    (datetime(1991, 1, 1, tzinfo=timezone.utc), 7),
    (datetime(1992, 7, 1, tzinfo=timezone.utc), 8),
    (datetime(1993, 7, 1, tzinfo=timezone.utc), 9),
    (datetime(1994, 7, 1, tzinfo=timezone.utc), 10),
    (datetime(1996, 1, 1, tzinfo=timezone.utc), 11),
    (datetime(1997, 7, 1, tzinfo=timezone.utc), 12),
    (datetime(1999, 1, 1, tzinfo=timezone.utc), 13),
    (datetime(2006, 1, 1, tzinfo=timezone.utc), 14),
    (datetime(2009, 1, 1, tzinfo=timezone.utc), 15),
    (datetime(2012, 7, 1, tzinfo=timezone.utc), 16),
    (datetime(2015, 7, 1, tzinfo=timezone.utc), 17),
    (datetime(2017, 1, 1, tzinfo=timezone.utc), 18),
)
_GPS_UTC_LEAP_UNIX = tuple(
    (int(effective.timestamp()), offset)
    for effective, offset in GPS_UTC_LEAP_EFFECTIVE
)
_GPST_LEAP_THRESHOLDS = tuple(
    (effective_unix + offset, offset)
    for effective_unix, offset in _GPS_UTC_LEAP_UNIX
)


def ymdhms_to_gpst(year: int, month: int, day: int,
                   hour: int, minute: int, second: float):
    dt = datetime(year, month, day, hour, minute) + timedelta(seconds=second)
    delta = (dt - GPS_EPOCH).total_seconds()
    week = int(delta // SECONDS_PER_WEEK)
    sow = delta - week * SECONDS_PER_WEEK
    return week, sow


def sow_to_ymdhms(week: int, sow: float):
    dt = GPS_EPOCH + timedelta(seconds=week * SECONDS_PER_WEEK + sow)
    return (dt.year, dt.month, dt.day, dt.hour, dt.minute,
            dt.second + dt.microsecond * 1e-6)


def gpst_to_unix(week: int, sow: float) -> float:
    """GPS 周 + 周内秒 → GPST-like Unix time (not true UTC)."""
    return GPST_EPOCH_UNIX + week * SECONDS_PER_WEEK + sow


def unix_to_gpst(unix_ts: float) -> Tuple[int, float]:
    """GPST-like Unix time → (GPS 周, 周内秒)."""
    total = unix_ts - GPST_EPOCH_UNIX
    week = int(total // SECONDS_PER_WEEK)
    sow = total - week * SECONDS_PER_WEEK
    return week, sow


def gps_utc_offset(utc_unix: float) -> int:
    """Return GPS−UTC leap seconds at a true UTC Unix timestamp."""
    offset = 0
    for effective_unix, new_offset in _GPS_UTC_LEAP_UNIX:
        if utc_unix < effective_unix:
            break
        offset = new_offset
    return offset


def gps_utc_offset_from_gpst(week: int, sow: float) -> int:
    """Return GPS−UTC seconds for a GPS week and seconds-of-week pair."""
    gpst_unix = gpst_to_unix(week, sow)
    offset = 0
    for effective_gpst_unix, new_offset in _GPST_LEAP_THRESHOLDS:
        if gpst_unix < effective_gpst_unix:
            break
        offset = new_offset
    return offset


def gpst_to_utc_unix(week: int, sow: float) -> float:
    """GPS week + seconds of week → true UTC Unix time (seconds)."""
    return gpst_to_unix(week, sow) - gps_utc_offset_from_gpst(week, sow)


def utc_to_gpst_unix(utc_unix: float) -> float:
    """True UTC Unix time → GPST-like Unix time used by GNSS streams."""
    return utc_unix + gps_utc_offset(utc_unix)
