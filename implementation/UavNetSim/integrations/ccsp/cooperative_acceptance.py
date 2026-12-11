#!/usr/bin/env python3
"""Exercise real CCSP vehicle join/leave through the original cooperative loop.

No image observations are fabricated: use junction-comm for the image pipeline test.
"""
import argparse
import json
from pathlib import Path
import sys
import time


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--ccsp', type=Path, default=Path('/ssd/xyy/for_carla/custom_maps/ccsp'))
    p.add_argument('--scene', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--samples', type=int, default=1000)
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    sys.path[:0] = [str(args.ccsp/'python_api'), str(args.ccsp/'scripts')]
    import carla
    from j353_traffic import TrafficFlow
    from j353_cooperative import CooperativeSession
    client = carla.Client('127.0.0.1',2000)
    client.set_timeout(15)
    world = client.get_world()
    settings = world.get_settings()
    if settings.synchronous_mode or list(world.get_actors().filter('vehicle.*')):
        raise RuntimeError('Requires an idle CCSP scene with no cars or tick owner')
    config = json.loads((args.ccsp/'runtime/junction353.json').read_text())
    flow = TrafficFlow(client,world,config,target=3)
    session = None
    retired = None
    start_sim = None
    start_wall = time.monotonic()
    try:
        session = CooperativeSession(config,args.output,port=0,network_options={
            'scene':str(args.scene),'samples':args.samples})
        while time.monotonic()-start_wall < 240:
            if session.error:
                raise RuntimeError(session.error)
            report = session.snapshot()
            if 'last_sim_time_s' not in report:
                time.sleep(.05)
                continue
            now = report['last_sim_time_s']
            if start_sim is None:
                start_sim = now
            if retired is None and now-start_sim >= 3 and len(flow.vehicles)==3:
                identifier = min(flow.vehicles)
                actor,_ = flow.vehicles.pop(identifier)
                actor.set_autopilot(False,8053)
                actor.destroy()
                retired = 'vehicle_'+str(identifier)
            flow.update(now)
            session.update_vehicles({i:r for i,(_,r) in flow.vehicles.items()})
            if now-start_sim >= 8:
                break
            time.sleep(.02)
        else:
            raise TimeoutError('Live acceptance exceeded 240 wall seconds')
    finally:
        try:
            if session is not None:
                session.close()
        finally:
            flow.close()
    report = session.snapshot()
    final_settings = world.get_settings()
    report['acceptance'] = {
        'retired_node':retired, 'spawned':flow.stats['spawned'],
        'simulated_seconds':report['last_sim_time_s']-start_sim,
        'wall_seconds':time.monotonic()-start_wall,
        'remaining_owned_vehicles':len(flow.vehicles),
        'synchronous_mode_restored':final_settings.synchronous_mode==settings.synchronous_mode,
        'fixed_delta_restored':final_settings.fixed_delta_seconds==settings.fixed_delta_seconds}
    (args.output/'report.json').write_text(json.dumps(report,indent=2))
    assert retired and retired not in report['network_active_nodes'], report
    assert flow.stats['spawned'] >= 4 and report['max_live_vehicles']==3, report
    assert report['rsu_vehicle_messages_received'] > 0, report
    assert not report['errors'] and not report['cleanup_errors'], report
    assert report['acceptance']['synchronous_mode_restored'], report
    assert report['acceptance']['fixed_delta_restored'], report
    print(json.dumps(report['acceptance']))


if __name__=='__main__':
    main()
