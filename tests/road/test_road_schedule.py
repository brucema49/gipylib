"""5a 道路采样调度的独立回归测试。"""

from dataclasses import replace

from test_road_stream import epoch, generator


def test_schedule_matches_section_6_2_example():
    stream = generator()
    packets = []
    for index in range(6000):
        packet = stream.generate(epoch(index / 100.0))
        if packet is not None:
            packets.append(packet.road)
            if packet.road.eligible_rows:
                stream.commit(packet.road, packet.road.eligible_rows)

    assert len(packets) == 120
    assert [m.timestamp for m in packets if "heading" in m.eligible_rows] == list(range(2, 60))
    assert [m.timestamp for m in packets if "lateral" in m.eligible_rows] == list(range(1, 60, 2))


def test_low_speed_and_gap_do_not_backfill_missing_periods():
    stream = generator(min_match_streak=1)

    assert stream.generate(epoch(0.0, speed=1.0)).road.reasons == ("low_speed",)
    assert stream.generate(epoch(0.5, speed=1.0)).road.reasons == ("low_speed",)

    first = stream.generate(epoch(1.0, speed=15.0)).road
    assert first.eligible_rows == ("lateral",)
    stream.commit(first, first.eligible_rows)
    for index in range(101, 300):
        stream.generate(epoch(index / 100.0, speed=15.0))
    ready = stream.generate(epoch(3.0, speed=15.0)).road
    assert ready.eligible_rows == ("lateral", "heading")
    stream.commit(ready, ready.eligible_rows)

    # A gap clears continuity and skips the missing 0.5 s cycles; it must not
    # replay all overdue samples at the next successful epoch.
    after_gap = stream.generate(epoch(10.0, speed=15.0)).road
    assert after_gap.reasons
    assert not stream.generate(replace(epoch(10.0), timestamp=10.01))


def test_rejected_row_keeps_its_own_distance_clock():
    stream = generator(min_match_streak=1, turn_window_s=0.1)
    assert "heading" not in stream.generate(epoch(0.0)).road.eligible_rows
    first = stream.generate(epoch(0.5)).road
    assert first.eligible_rows == ("lateral", "heading")
    stream.commit(first, ("heading",))

    second = stream.generate(epoch(1.0)).road
    assert second.eligible_rows == ("lateral",)
    # Rejected lateral row is still eligible at the next sample because the
    # distance clock advances only after a real accepted commit.
    third = stream.generate(epoch(1.5)).road
    assert third.eligible_rows == ("lateral", "heading")
