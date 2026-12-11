#!/usr/bin/env python3
"""Create one owned test vehicle in an otherwise idle CCSP scene; always remove it."""
import argparse
from pathlib import Path
import subprocess
import sys


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--ccsp', type=Path, default=Path('/ssd/xyy/for_carla/custom_maps/ccsp'))
    args = p.parse_args()
    if args.output.exists():
        raise ValueError('Choose a new output directory')
    sys.path.insert(0, str(args.ccsp/'python_api'))
    import carla
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(15)
    world = client.get_world()
    if world.get_settings().synchronous_mode or list(world.get_actors().filter('vehicle.*')):
        raise RuntimeError('Acceptance requires a fresh idle scene, with no cars or other tick owner')
    drones = list(world.get_actors().filter('airsim.drone'))
    if len(drones) != 1:
        raise RuntimeError('Expected exactly one registered AirSim drone')
    drone = drones[0]
    starts = sorted(world.get_map().get_spawn_points(), key=lambda t: t.location.distance(drone.get_location()))
    vehicle = None
    try:
        blueprint = world.get_blueprint_library().find('vehicle.tesla.model3')
        blueprint.set_attribute('role_name', 'ccsp_uavnetsim_acceptance')
        for start in starts[:10]:
            vehicle = world.try_spawn_actor(blueprint, start)
            if vehicle is not None:
                break
        if vehicle is None:
            raise RuntimeError('No free test spawn point')
        vehicle.apply_control(carla.VehicleControl(throttle=.15))
        snapshot = world.wait_for_tick(15)
        point = snapshot.find(vehicle.id).get_transform().location
        # Place actors near the default radio scene origin for interface validation.
        # This is not a surveyed CCSP-to-radio-scene alignment.
        origin_z = min(point.z, drone.get_location().z) - 5
        command = [sys.executable, str(Path(__file__).resolve().with_name('run_bridge.py')),
            '--mode', 'live', '--drive-clock', '--channel', 'online',
            '--ccsp', str(args.ccsp), '--vehicle-id', str(vehicle.id), '--drone-id', str(drone.id),
            '--origin', str(point.x), str(point.y), str(origin_z), '--offset', '10', '40', '0',
            '--output', str(args.output.resolve())]
        return subprocess.call(command)
    finally:
        if vehicle is not None:
            vehicle.destroy()


if __name__ == '__main__':
    raise SystemExit(main())
