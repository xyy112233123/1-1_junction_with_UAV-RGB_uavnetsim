#!/usr/bin/env python3
"""One vehicle / one UAV diagnostic round trip. No vehicle or flight commands."""
import argparse
import contextlib
import json
from pathlib import Path
import sys

from bridge import Worker, load_bus, map_position, network_bus_class

REPO = Path(__file__).resolve().parents[2]


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mode', choices=['synthetic', 'live'], default='synthetic')
    p.add_argument('--channel', choices=['online', 'a2a'], default='online')
    p.add_argument('--ccsp', type=Path, default=Path('/ssd/xyy/for_carla/custom_maps/ccsp'))
    p.add_argument('--output', type=Path, required=True, help='New output directory; existing paths refused')
    p.add_argument('--duration', type=float, default=8)
    p.add_argument('--step', type=float, default=.05)
    p.add_argument('--samples', type=int, default=10000)
    p.add_argument('--scene', type=Path, help='Compiled radio scene.xml with sibling scene.json')
    p.add_argument('--tx-power-w', type=float, help='Use 0 for deliberate RF outage verification')
    p.add_argument('--vehicle-id', type=int)
    p.add_argument('--drone-id', type=int)
    p.add_argument('--host', default='127.0.0.1')
    p.add_argument('--port', type=int, default=2000)
    p.add_argument('--drive-clock', action='store_true', help='Own CARLA ticks; use only without another tick owner')
    p.add_argument('--origin', type=float, nargs=3, default=[0,0,0])
    p.add_argument('--offset', type=float, nargs=3, default=[10,10,0])
    p.add_argument('--yaw', type=float, default=0)
    return p


def main():
    args = parser().parse_args()
    if not 0 < args.duration <= 3600 or not .001 <= args.step <= 1:
        raise ValueError('duration must be 0..3600, step .001..1')
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output/'request.json').write_text(json.dumps(vars(args), default=str, indent=2))
    Base, Node = load_bus(args.ccsp/'scripts')
    bus = worker = world = original_settings = None
    nodes = []
    files = contextlib.ExitStack()
    received = []
    report = {'completed': False, 'mode': args.mode, 'channel': args.channel,
              'geometry': str(args.scene or REPO/'artifacts/scene/scene.xml'),
              'coordinate_mapping_calibrated': False, 'acks': 0, 'notices_received': 0}
    try:
        if args.mode == 'live':
            sys.path.insert(0, str(args.ccsp/'python_api'))
            import carla
            client = carla.Client(args.host, args.port)
            client.set_timeout(15)
            world = client.get_world()
            def choose(pattern, identifier):
                candidates = list(world.get_actors().filter(pattern))
                if identifier is not None:
                    candidates = [a for a in candidates if a.id == identifier]
                if len(candidates) != 1:
                    raise RuntimeError(f'Choose exactly one {pattern}; available IDs: {[a.id for a in candidates]}')
                return candidates[0]
            vehicle = choose('vehicle.*', args.vehicle_id)
            drone = choose('airsim.drone', args.drone_id)
            vehicle_name = 'vehicle_' + str(vehicle.id)
            settings = world.get_settings()
            if args.drive_clock:
                if settings.synchronous_mode:
                    raise RuntimeError('CARLA already synchronous; refusing to take over another tick owner')
                original_settings = world.get_settings()
                settings.synchronous_mode = True
                settings.fixed_delta_seconds = args.step
                world.apply_settings(settings)
            elif not settings.synchronous_mode:
                raise RuntimeError('Live bridge requires synchronous CARLA; supply an external tick owner or use --drive-clock in an isolated session')
            def sample(snapshot):
                result = {}
                for name, actor in ((vehicle_name, vehicle), ('drone_1', drone)):
                    state = snapshot.find(actor.id)
                    if state is None:
                        raise RuntimeError('Selected actor departed; stop and initialize a new session')
                    pos = state.get_transform().location
                    result[name] = map_position([pos.x,pos.y,pos.z], args.origin, args.offset, args.yaw)
                return snapshot.timestamp.elapsed_seconds, result
            origin_time, positions = sample(world.get_snapshot())
        else:
            vehicle_name = 'vehicle_1'
            origin_time = 100.0
            positions = {vehicle_name: [10,10,1.5], 'drone_1': [10,10,30]}
        description = [{'name': name, 'role': 'drone' if name == 'drone_1' else 'vehicle', 'position': pos}
                       for name, pos in positions.items()]
        options = {'samples': args.samples}
        if args.scene:
            options['scene_path'] = str(args.scene.resolve())
        if args.tx_power_w is not None:
            options['tx_power_w'] = args.tx_power_w
        worker = Worker(REPO, description, args.output/'worker.log', channel_mode=args.channel, **options)
        logfile = files.enter_context((args.output/'bus.jsonl').open('w'))
        position_log = files.enter_context((args.output/'positions.jsonl').open('w'))
        bus = network_bus_class(Base)(worker, logfile, origin_time, positions)
        car = Node(bus, vehicle_name)
        drone_node = Node(bus, 'drone_1')
        nodes = [car, drone_node]
        now, next_send, sent = origin_time, origin_time + 1, 0
        def exchange():
            nonlocal sent, next_send
            # Multiple same-clock rounds drain local TCP; none advances the RF clock.
            for _ in range(4):
                bus.pump(now)
                for node in nodes:
                    for msg in node.receive(now):
                        received.append(msg)
                        if node is car and msg['type'] == 'uav.notice':
                            report['notices_received'] += 1
                            car.send('command.ack', 'drone_1', {'ack_for': msg['message_id'],
                                'status': 'received', 'notice_id': msg['payload']['notice_id']}, now, ttl=2)
                        elif node is drone_node and msg['type'] == 'command.ack':
                            report['acks'] += 1
            if now >= next_send and now < origin_time + args.duration - 2.5:
                sent += 1
                drone_node.send('uav.notice', vehicle_name, {'notice_id': sent,
                    'text': 'CCSP diagnostic notice; no control action'}, now, ttl=2)
                next_send = now + 1
        exchange()
        while now - origin_time < args.duration - 1e-8:
            if args.mode == 'live':
                if args.drive_clock:
                    world.tick(15)
                    snapshot = world.get_snapshot()
                else:
                    snapshot = world.wait_for_tick(15)
                next_time, positions = sample(snapshot)
                if next_time == now:
                    continue
                if next_time - now > 1:
                    raise RuntimeError('CARLA outran network worker by >1 s; use an isolated --drive-clock session')
                now = next_time
            else:
                now = min(origin_time + args.duration, now + args.step)
                positions = {vehicle_name: [10+(now-origin_time)*.2,10,1.5], 'drone_1': [10,10,30]}
            bus.positions = positions
            position_log.write(json.dumps({'time_s': now, 'positions': positions})+'\n')
            exchange()
        report.update(completed=True, notices_sent=sent, bus=bus.stats,
                      network=bus.latest, received=received)
    except Exception as exc:
        report['error'] = f'{type(exc).__name__}: {exc}'
        raise
    finally:
        # Run every cleanup even if an earlier one fails; do not leave CARLA synchronous.
        cleanup_errors = []
        callbacks = [node.close for node in nodes]
        if bus:
            callbacks.append(bus.close)
        if worker:
            callbacks.append(worker.close)
        if original_settings is not None:
            callbacks.append(lambda: world.apply_settings(original_settings))
        callbacks.append(files.close)
        for callback in callbacks:
            try:
                callback()
            except Exception as exc:
                cleanup_errors.append(str(exc))
        if cleanup_errors:
            report['cleanup_errors'] = cleanup_errors
            report['completed'] = False
        (args.output/'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False))
    if report.get('cleanup_errors'):
        raise RuntimeError('Cleanup failed: ' + '; '.join(report['cleanup_errors']))
    print(json.dumps({key: report[key] for key in ('completed','notices_sent','notices_received','acks')}, indent=2))
    if args.tx_power_w != 0 and report['acks'] == 0:
        raise SystemExit('No ACK arrived; inspect summary.json and bus.jsonl')
    if args.tx_power_w == 0 and (report['acks'] or report['notices_received']):
        raise SystemExit('Outage failed: message bypassed RF')


if __name__ == '__main__':
    main()
