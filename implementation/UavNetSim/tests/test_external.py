import pytest

from simulator.external import ExternalSession
from utils import config


@pytest.fixture
def session(monkeypatch):
    for key in ('CHANNEL_MODE', 'ROUTING_PROTOCOL', 'MAC_PROTOCOL', 'SIONNA_SAMPLES_PER_SOURCE',
                'SIONNA_MAX_DEPTH', 'TRANSMITTING_POWER', 'MAP_LENGTH', 'MAP_WIDTH', 'MAP_HEIGHT'):
        monkeypatch.setattr(config, key, getattr(config, key))
    nodes = [{'name': 'car', 'role': 'vehicle', 'position': [10,10,1.5]},
             {'name': 'uav', 'role': 'drone', 'position': [10,10,30]}]
    instance = ExternalSession(nodes, channel_mode='a2a')
    yield instance
    instance.close()


def positions():
    return {'car': [10,10,1.5], 'uav': [10,10,30]}


def test_external_positions_and_no_background_traffic(session):
    point = positions()
    point['car'] = [-10,-20,.5]  # ground node may be outside UAV flight envelope
    result = session.advance(.2, point)
    assert result['nodes'][0]['position'] == point['car']
    assert result['metrics']['generated'] == 0
    assert session.simulator.drones[0].mobility_model is None
    assert session.simulator.drones[0].energy_model is None


def test_pause_and_backwards_clock(session):
    session.submit('x', 'uav', 'car', 128, 2)
    before = session.events.sequence
    for _ in range(10):
        assert session.advance(0, positions())['results'] == []
    assert session.events.sequence == before
    session.advance(.2, positions())
    with pytest.raises(ValueError, match='backwards'):
        session.advance(.1, positions())


def test_actual_packet_round_trip(session):
    replies = []
    session.submit('notice', 'uav', 'car', 128, 2)
    for tick in range(1, 81):
        result = session.advance(tick*.05, positions())
        for item in result['results']:
            replies.append(item)
            if item['message_id'] == 'notice' and item['status'] == 'delivered':
                session.submit('ack', 'car', 'uav', 128, 2)
    assert [(x['message_id'], x['status']) for x in replies] == [('notice','delivered'),('ack','delivered')]
    assert 0 < replies[0]['sim_time_s'] < replies[1]['sim_time_s']
    assert session.simulator.metrics.phy_success_num > 0


def test_direct_only_unicast_has_no_relay(session):
    session.submit('direct', 'car', 'uav', 128, 2, direct_only=True)
    events, results = [], []
    for tick in range(1, 41):
        out = session.advance(tick*.05, positions())
        events.extend(out['radio_events'])
        results.extend(out['results'])
    assert [(r['message_id'], r['status']) for r in results] == [('direct', 'delivered')]
    delivered = [e for e in events if e['event_type'] == 'packet_delivered'
                 and e['data'].get('packet_id') == results[0]['packet_id']]
    assert delivered[0]['data']['hops'] == 1


def test_radio_event_delta_exposes_actual_phy_measurements(session):
    session.submit('notice', 'uav', 'car', 128, 2)
    events = []
    for tick in range(1, 21):
        events.extend(session.advance(tick * .05, positions())['radio_events'])
    types = {event['event_type'] for event in events}
    assert 'packet_tx_started' in types
    assert 'packet_rx_succeeded' in types
    receptions = [event for event in events
                  if event['event_type'] == 'packet_rx_succeeded'
                  and event['data']['packet_type'] == 'DataPacket']
    assert receptions
    assert 'sinr_db' in receptions[0]['data']
    assert 'signal_dbm' in receptions[0]['data']
    second = session.advance(1.0, positions())
    assert second['radio_events'] == []


def test_rf_outage_never_delivers(session, monkeypatch):
    monkeypatch.setattr(config, 'TRANSMITTING_POWER', 0)
    session.submit('lost', 'uav', 'car', 128, .4)
    result = session.advance(.5, positions())
    assert result['results'][0]['status'] == 'expired'
    assert result['metrics']['delivered'] == 0
    assert session.advance(.6, positions())['results'] == []


def test_duplicate_and_invalid_requests(session):
    session.submit('once', 'uav', 'car', 128, 1)
    with pytest.raises(ValueError, match='duplicate'):
        session.submit('once', 'uav', 'car', 128, 1)
    with pytest.raises(ValueError):
        session.submit('bad', 'uav', 'missing', 128, 1)
    with pytest.raises(ValueError):
        session.advance(float('nan'), positions())
    with pytest.raises(ValueError):
        session.advance(.1, {'car':[1,2,3]})
    assert session.env.now == 0


def test_large_step_rejected(session):
    with pytest.raises(ValueError, match='step'):
        session.advance(2, positions())


def test_opt_in_active_capacity_preserves_default_limit():
    nodes = [{'name': f'node-{i}', 'role': 'vehicle', 'position': [10+i*.1, 10, 1.5]}
             for i in range(69)]
    nodes += [{'name':'uav', 'role':'drone', 'position':[10,10,150]},
              {'name':'rsu', 'role':'rsu', 'position':[10,10,3]}]
    with pytest.raises(ValueError, match='2..64'):
        ExternalSession(nodes, channel_mode='a2a')
    expanded = ExternalSession(nodes, channel_mode='a2a', max_active_nodes=128)
    try:
        assert len(set(expanded.names.values())) == 71
        assert expanded.simulator.airspace.max_flight_height >= 150
        out = expanded.advance(.1, {n['name']:n['position'] for n in nodes})
        assert len(out['active_nodes']) == 71
    finally:
        expanded.close()


def test_dynamic_join_retire_and_delayed_packet_identity(session):
    session.dynamic = True
    session.submit('departing', 'uav', 'car', 128, 2)
    points = {'uav':[10,10,30], 'vehicle_2':[20,10,1.5]}
    result = session.advance(0, points)
    assert result['results'][0]['reason'] == 'node_departed'
    assert session.simulator.drones[0].sleep
    assert session.names['vehicle_2'] == 2
    session.submit('new', 'uav', 'vehicle_2', 128, 2)
    results = []
    for tick in range(1, 41):
        results.extend(session.advance(tick*.05, points)['results'])
    assert [(r['message_id'],r['status']) for r in results] == [('new','delivered')]
    with pytest.raises(ValueError, match='Retired'):
        session.advance(2, {**points,'car':[10,10,1.5]})
    assert len(session.simulator.drones) == 3


def test_departure_cancels_inflight_phy_and_delivery(session):
    session.dynamic = True
    pid = session.submit('inflight', 'car', 'uav', 128, 2)['packet_id']
    session.advance(.6005, positions())
    changed = {'uav':[10,10,30], 'replacement':[20,10,1.5]}
    departed = session.advance(.6005, changed)
    assert departed['results'][0]['reason'] == 'node_departed'
    late=[]
    for tick in range(1, 21):
        late.extend(session.advance(.6005+tick*.1, changed)['radio_events'])
    assert not [e for e in late if e['data'].get('packet_id') == pid and
                e['event_type'] in ('packet_rx_succeeded', 'packet_delivered', 'packet_tx_started')]


def test_invalid_dynamic_snapshot_does_not_retire_or_advance(session):
    session.dynamic = True
    with pytest.raises(ValueError):
        session.advance(.1, {'uav':[10,10,30], 'new':[float('nan'),0,0]})
    assert session.env.now == 0
    assert set(session.names) == {'uav','car'}
    assert not session.retired


def test_scheduled_power_recovery(session):
    nominal = session.initial_power_w
    assert session.set_power(0)['power_w'] == 0
    session.submit('outage', 'uav', 'car', 128, .3)
    failed = session.advance(.4, positions())['results']
    assert [(x['message_id'],x['status']) for x in failed] == [('outage','expired')]
    assert session.set_power()['power_w'] == nominal
    session.submit('recovered', 'uav', 'car', 128, 2)
    results=[]
    for tick in range(9,49):
        results.extend(session.advance(tick*.05, positions())['results'])
    assert [(x['message_id'],x['status']) for x in results] == [('recovered','delivered')]
    with pytest.raises(ValueError):
        session.set_power(-1)
