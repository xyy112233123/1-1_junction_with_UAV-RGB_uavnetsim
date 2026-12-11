import importlib.util
from pathlib import Path

import pytest

spec = importlib.util.spec_from_file_location('ccsp_bridge', Path(__file__).parents[1]/'integrations/ccsp/bridge.py')
bridge = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge)


def test_frame_conversion():
    assert bridge.map_position([2,3,4], [1,1,1], [10,20,30]) == [11,18,33]
    assert bridge.map_position([1,0,0], yaw_deg=90) == pytest.approx([0,1,0])
    with pytest.raises(ValueError):
        bridge.map_position([float('nan'),0,0])


def test_worker_error_is_visible_and_process_closes(tmp_path):
    repo = Path(__file__).parents[1]
    nodes = [{'name':'car','role':'vehicle','position':[10,10,1.5]},
             {'name':'uav','role':'drone','position':[10,10,30]}]
    worker = bridge.Worker(repo, nodes, tmp_path/'worker.log', channel_mode='a2a')
    try:
        with pytest.raises(RuntimeError, match='Unknown endpoint'):
            worker.request(op='submit', message_id='bad', source='unknown', destination='car', length_bytes=4, ttl_s=1)
        response = worker.request(op='advance', time_s=0, positions={n['name']:n['position'] for n in nodes})
        assert response['metrics']['generated'] == 0
    finally:
        worker.close()
    assert worker.process.poll() is not None


def test_benchmark_application_backend_preserves_tcp_delivery_without_worker(monkeypatch):
    import io
    import time
    monkeypatch.syspath_prepend(str(Path(__file__).parents[1]/'integrations/ccsp'))
    import cooperative_backend
    def forbidden(*args, **kwargs):
        raise AssertionError('Application baseline must not create a radio worker')
    monkeypatch.setattr(cooperative_backend, 'Worker', forbidden)
    Bus, Node = bridge.load_bus(Path('/ssd/xyy/for_carla/custom_maps/ccsp/scripts'))
    bus=cooperative_backend.create_bus(Bus,0,io.StringIO(),Path('.'),{'backend':'application','seed':354})
    source=Node(bus,'vehicle_1');dest=Node(bus,'rsu_353')
    try:
        for _ in range(10):
            bus.pump(0);source.receive(0);dest.receive(0);time.sleep(.001)
        source.send('vehicle.state','rsu_353',{'speed_m_s':1},0)
        received=[]
        for _ in range(10):
            source.receive(.05);bus.pump(.05);received.extend(dest.receive(.05));time.sleep(.001)
        assert len(received)==1 and received[0]['type']=='vehicle.state'
        assert bus.stats['seed']==354 and bus.worker is None
    finally:
        source.close();dest.close();bus.close()


def test_direct_vehicle_state_and_drone_ack_on_application_bus(tmp_path):
    import io
    import time
    Bus, Node = bridge.load_bus(Path('/ssd/xyy/for_carla/custom_maps/ccsp/scripts'))
    bus=Bus(0,io.StringIO())
    car=Node(bus,'vehicle_1');drone=Node(bus,'drone_1')
    try:
        for _ in range(10):
            bus.pump(0);car.receive(0);drone.receive(0);time.sleep(.001)
        assert Bus.permitted('vehicle_1','vehicle.state','drone_1')
        assert Bus.permitted('drone_1','vehicle.state.ack','vehicle_1')
        assert not Bus.permitted('drone_1','vehicle.advice','vehicle_1')
        message_id=car.send('vehicle.state','drone_1',{'actor_id':1,'speed_m_s':4},.05,ttl=1)
        received=[]
        for _ in range(10):
            car.receive(.05);bus.pump(.05);received.extend(drone.receive(.05));time.sleep(.001)
        assert len(received)==1 and received[0]['message_id']==message_id
        assert received[0]['payload']['speed_m_s']==4
        drone.send('vehicle.state.ack','vehicle_1',{'ack_for':message_id,'status':'received',
                                                   'drone_receive_sim_time_s':.05},.1,ttl=1)
        replies=[]
        for _ in range(10):
            drone.receive(.1);bus.pump(.1);replies.extend(car.receive(.1));time.sleep(.001)
        assert len(replies)==1 and replies[0]['payload']['ack_for']==message_id
    finally:
        car.close();drone.close();bus.close()
