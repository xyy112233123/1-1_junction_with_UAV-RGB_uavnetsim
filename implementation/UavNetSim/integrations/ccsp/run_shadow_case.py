#!/usr/bin/env python3
"""Run a temporary offset-position mesh-shadow case in the CCSP GUI; restore pose on exit.

Use the carlaAir interpreter. No image capture or keyboard input is performed.
"""
import argparse
import copy
import json
from pathlib import Path
import subprocess
import signal
import sys
import time


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--scene',type=Path,required=True)
    p.add_argument('--ccsp',type=Path,default=Path('/ssd/xyy/for_carla/custom_maps/ccsp'))
    p.add_argument('--radio-position',type=float,nargs=3,default=[300,375,90],help='Drone antenna XYZ in exported scene coordinates, metres')
    p.add_argument('--cars',type=int,default=3);p.add_argument('--seconds',type=float,default=20)
    p.add_argument('--seed',type=int,default=353);p.add_argument('--samples',type=int,default=1000)
    args=p.parse_args()
    if args.output.exists():p.error('Output already exists; choose a new directory')
    sys.path[:0]=[str(args.ccsp/'python_api'),str(args.ccsp/'scripts')]
    import airsim
    import carla
    from junction353_comm_count import position_gui_drone,restore_gui_drone
    client=carla.Client('127.0.0.1',2000);client.set_timeout(15);world=client.get_world()
    if world.get_settings().synchronous_mode or list(world.get_actors().filter('vehicle.*')):
        raise RuntimeError('Requires idle CARLA world without vehicles or another tick owner')
    cfg=json.loads((args.ccsp/'runtime/junction353.json').read_text())
    manifest=json.loads(args.scene.with_name('ccsp_manifest.json').read_text())
    if manifest.get('yaw_deg',0)!=0 or any(manifest.get('radio_offset',[0,0,0])):
        raise RuntimeError('Shadow placement currently requires unrotated CCSP radio coordinates')
    x,y,z=args.radio_position;ox,oy,oz=manifest['carla_origin']
    target=copy.deepcopy(cfg);target['center']=[x+ox,oy-y,cfg['center'][2]]
    altitude=z+oz-.3-cfg['center'][2]
    if not 40<=altitude<=200 or not (0<x<manifest['size_m'] and 0<y<manifest['size_m']):
        raise RuntimeError('Target outside scene or GUI anchor height range (40..200 m above road centre)')
    air=airsim.MultirotorClient();anchor=None;code=1
    original=air.simGetVehiclePose(vehicle_name='Drone1')
    previous_control=air.isApiControlEnabled(vehicle_name='Drone1')
    previous_flying=air.getMultirotorState(vehicle_name='Drone1').landed_state==airsim.LandedState.Flying
    original_ned=[original.position.x_val,original.position.y_val,original.position.z_val]
    placement={'original_pose_ned':original_ned,'previous_api_control':previous_control}
    try:
        _,original,placement,anchor=position_gui_drone(air,world,target,altitude)
        placement['requested_radio_position']=args.radio_position
        placement['original_pose_ned']=[original.position.x_val,original.position.y_val,original.position.z_val]
        cmd=[sys.executable,str(Path(__file__).with_name('run_benchmark.py')),'--scene',str(args.scene.resolve()),'--output',str(args.output.resolve()),
             '--cars',str(args.cars),'--seconds',str(args.seconds),'--seeds',str(args.seed),'--samples',str(args.samples),
             '--backends','uavnetsim','--diagnostics','--timeout','3600','--ccsp',str(args.ccsp)]
        child=subprocess.Popen(cmd)
        try:
            code=child.wait()
        except KeyboardInterrupt:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                child.wait()
            raise
    finally:
        if original is not None:
            restore_gui_drone(air,original,anchor)
            air.enableApiControl(previous_control,vehicle_name='Drone1')
            if previous_control and previous_flying:
                air.armDisarm(True,vehicle_name='Drone1')
                air.moveToPositionAsync(*original_ned,velocity=3,timeout_sec=30,vehicle_name='Drone1').join()
            import math
            # Pose RPC returns before Unreal has applied the requested transform.
            deadline=time.monotonic()+3
            while True:
                current=air.simGetVehiclePose(vehicle_name='Drone1')
                placement['restored_pose_ned']=[current.position.x_val,current.position.y_val,current.position.z_val]
                placement['restore_error_m']=math.dist(placement['original_pose_ned'],placement['restored_pose_ned'])
                if placement['restore_error_m']<=2 or time.monotonic()>=deadline:break
                time.sleep(.05)
            if args.output.exists():(args.output/'drone_placement.json').write_text(json.dumps(placement,indent=2)+'\n')
            if placement['restore_error_m']>2:raise RuntimeError('Drone pose restoration exceeded 2 m tolerance')
    raise SystemExit(code)

if __name__=='__main__':main()
