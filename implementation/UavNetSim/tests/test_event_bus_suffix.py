"""The event-query fast path must preserve retained history and event order."""

from telemetry.event_bus import EventBus


def test_suffix_query_matches_linear_scan_after_history_rollover(monkeypatch):
    bus = EventBus(history_size=100)
    for index in range(1000):
        bus.publish("probe", index, index=index)

    for cursor in (-1, 0, 898, 899, 950, 998, 999, 1000):
        monkeypatch.setenv("UAVNETSIM_LINEAR_EVENT_SCAN", "1")
        expected = bus.since(cursor)
        monkeypatch.delenv("UAVNETSIM_LINEAR_EVENT_SCAN")
        actual = bus.since(cursor)
        assert actual == expected

    assert len(bus.since(899)) == 100
    assert bus.since(1000) == []
