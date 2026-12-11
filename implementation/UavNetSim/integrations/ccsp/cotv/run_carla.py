#!/usr/bin/env python3
"""One-tick-owner CARLA/AirSim fixed-signal, image-driven CAV closed loop.

Run only against an idle CCSP_Rebuilt world. The CAV position beacon is an
explicit ideal, same-process identity transport for this no-delay stage.
"""
import argparse
import json
import math
import os
from pathlib import Path
import queue
import sys
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[3]
CCSP = Path('/ssd/xyy/for_carla/custom_maps/ccsp')
PYTHON = Path('/home/xyy/miniconda3/envs/carlaAir/bin/python')
sys.path[:0] = [str(ROOT/'artifacts/vision-deps'), str(CCSP/'python_api'),
                str(CCSP/'scripts'), str(Path(__file__).resolve().parents[1])]
os.environ.setdefault('YOLO_AUTOINSTALL', 'false')
os.environ.setdefault('YOLO_CONFIG_DIR', str(ROOT/'artifacts/vision-config'))

from cotv.association import CAVAssociator
from cotv.driver import NoLearningController
from cotv.execution import choose_command, fallback_idm, longitudinal_actuation
from cotv.full_protocol import FixedSignal, continuous_demand, demand_hash, fixed_demand, merge_release_offsets
from cotv.signal_control import (MERGE_TIME_SLOT_S, SignalActuator,
                                 merge_time_slot_hold, signal_reward)
from cotv.map_adapter import load_lanes
from cotv.observation_adapter import ObservationAdapter, collapse_duplicate_tracks, covered_lanes


def write_json(stream, value):
    stream.write(json.dumps(value, allow_nan=False) + '\n')


def scenario_routes(config, scenario):
    wanted = [(3, 4)] if scenario == 'single' else [(3, 4), (3, 5)]
    return [next(r for r in config['routes'] if (r['in_road'], r['in_lane']) == key
                 and r['movement'] == 'straight') for key in wanted]


def signal_phase(elapsed, red_seconds):
    return 'Red' if elapsed < red_seconds else 'Green'


class EpisodeCancelled(Exception):
    """Cooperative environment close; always restore the CARLA world."""


def run(args, bridge=None):
    import airsim
    import carla
    import numpy as np
    from hover_manual import track_frame
    from hover_speed import RoadProjector, YoloTracker, speed_estimator_from_args
    from junction353_comm_count import prepare_drone, return_drone, restore_gui_drone
    from route_driver import RouteDriver, RoadOption

    config = json.loads((CCSP/'runtime/junction353.json').read_text())
    lanes = load_lanes(CCSP/'runtime/junction353.json', CCSP/'source/baidutest2test.xodr')
    routes = scenario_routes(config, args.scenario) if args.scenario != 'full' else []
    fixed_signal = FixedSignal.from_config(config) if args.scenario == 'full' else None
    demand_mode = getattr(args, 'demand_mode', 'fixed')
    demand = (continuous_demand(config, lanes, args.seed, args.seconds,
        args.flow_veh_h_lane, args.cav_ratio, getattr(args, 'route_variant', None))
        if fixed_signal and demand_mode == 'continuous' else
        fixed_demand(config, lanes, args.seed, args.vehicles_per_lane, args.cav_ratio,
                     getattr(args, 'route_variant', None))
        if fixed_signal else None)
    merge_arrival_offset_s = getattr(args, 'merge_arrival_offset_s', 0.)
    if demand and demand_mode == 'fixed' and merge_arrival_offset_s:
        for planned in demand:
            if planned['route']['in_road'] == 26 and planned['route']['in_lane'] == 5:
                planned['arrival_s'] = merge_arrival_offset_s
    signal_actuator = (SignalActuator(fixed_signal.order, fixed_signal.signal_ids,
        getattr(args, 'min_green_s', 10.), getattr(args, 'max_green_s', 30.),
        fixed_signal.yellow_s, fixed_signal.all_red_s) if bridge else None)
    merge_offsets = merge_release_offsets(config, lanes) if fixed_signal else {}
    route_lanes = {(lane.road, lane.lane): lane for lane in lanes}
    road_points = np.asarray([entry['xyz'] for approach in config['approaches']
                              for entry in approach['lanes']])
    plane = np.linalg.lstsq(np.column_stack((road_points[:, :2], np.ones(len(road_points)))),
                            road_points[:, 2], rcond=None)[0].tolist()
    client = carla.Client(args.host, args.port)
    client.set_timeout(20)
    world = client.get_world()
    settings_before = world.get_settings()
    if not world.get_map().name.endswith('/CCSP_Rebuilt'):
        raise RuntimeError('Expected CCSP_Rebuilt map')
    if settings_before.synchronous_mode or world.get_actors().filter('vehicle.*'):
        raise RuntimeError('World must be idle: another tick owner or existing vehicles found')
    if settings_before.no_rendering_mode:
        raise RuntimeError('RGB camera requires rendering')
    drones = list(world.get_actors().filter('airsim.drone'))
    if len(drones) != 1:
        raise RuntimeError('Expected one AirSim drone')
    air = airsim.MultirotorClient(timeout_value=30)
    original_pose = air.simGetVehiclePose(vehicle_name='Drone1')
    original_api = air.isApiControlEnabled(vehicle_name='Drone1')
    flying_before = air.getMultirotorState(vehicle_name='Drone1').landed_state == airsim.LandedState.Flying
    lights = {a.get_opendrive_id(): a for a in world.get_actors().filter('traffic.traffic_light')}
    needed_signals = {lane.signal_id for lane in lanes}
    if not needed_signals <= lights.keys():
        raise RuntimeError(f'Missing CCSP traffic lights: {needed_signals-lights.keys()}')
    saved_lights = [(a, a.get_green_time(), a.get_yellow_time(), a.get_red_time(),
                     a.is_frozen(), a.get_state()) for a in lights.values() if a.get_opendrive_id() in needed_signals]
    output = args.output
    output.mkdir(parents=True, exist_ok=False)
    manifest = dict(status='starting', scenario=args.scenario, seconds=args.seconds,
                    red_seconds=args.red_seconds, observer='UAV RGB',
                    camera_resolution_px=args.resolution, detector_imgsz=args.imgsz,
                    detector_device=args.device, camera_altitude_m=args.altitude,
                    camera_fov_deg=args.fov, speed_estimator=args.speed_estimator,
                    speed_min_span_s=(getattr(args, 'speed_min_span_s', None)
                                      or min(.4, args.window)),
                    beacon_transport='ideal_instant_simulation_only',
                    observation_m=45, selection_m=40, tick_s=.05,
                    image_interval_s=.1, fixed_signal=bridge is None,
                    ppo=getattr(args, 'signal_policy_label', '') == 'ppo',
                    weights=str(args.weights), injected_faults=args.inject_faults,
                    policy=args.policy if fixed_signal else 'cav_rule', seed=args.seed if fixed_signal else None,
                    demand_mode=demand_mode, flow_veh_h_lane=getattr(args, 'flow_veh_h_lane', None),
                    signal_control=('fixed' if bridge is None else
                        'ppo_actions' if getattr(args, 'signal_policy_label', '') == 'ppo'
                        else 'scripted_actions'),
                    signal_policy_label=getattr(args, 'signal_policy_label',
                        'external_actions' if bridge else 'fixed'),
                    demand=demand, demand_sha256=demand_hash(demand) if demand else None,
                    fixed_phase_order=list(fixed_signal.order) if fixed_signal else None,
                    phase_durations_s=dict(green=fixed_signal.green_s if bridge is None else None,
                        yellow=fixed_signal.yellow_s,
                        all_red=fixed_signal.all_red_s) if fixed_signal else None,
                    phase_constraints_s=(dict(min_green=signal_actuator.min_green_s,
                        max_green=signal_actuator.max_green_s,
                        yellow=signal_actuator.yellow_s,
                        all_red=signal_actuator.all_red_s) if signal_actuator else
                        dict(min_green=fixed_signal.green_s, max_green=fixed_signal.green_s,
                        yellow=fixed_signal.yellow_s, all_red=fixed_signal.all_red_s)
                        if fixed_signal else None),
                    merge_release_offsets_s={str(key): value for key,value in merge_offsets.items()
                                             if value > 0},
                    merge_time_slot_s=MERGE_TIME_SLOT_S if fixed_signal else None,
                    continuous_spawn_clearance_m=8.0 if demand_mode == 'continuous' else None)
    (output/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    owned = []
    vehicles = {}
    crossed_ids = set()
    collisions = []
    camera = None
    flight = None
    cleanup_errors = []
    image_queue = queue.Queue()
    try:
        _, _, flight = prepare_drone(air, world, config, args.altitude)
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = .05
        world.apply_settings(settings)
        camera_bp = world.get_blueprint_library().find('sensor.camera.rgb')
        for name, value in {'image_size_x':args.resolution, 'image_size_y':args.resolution,
                            'fov':args.fov, 'sensor_tick':.1, 'motion_blur_intensity':0.}.items():
            if camera_bp.has_attribute(name):
                camera_bp.set_attribute(name, str(value))
        camera = world.spawn_actor(camera_bp, carla.Transform(carla.Location(z=-.15),
            carla.Rotation(pitch=-90)), attach_to=drones[0],
            attachment_type=carla.AttachmentType.Rigid)
        owned.append(camera)
        camera.listen(image_queue.put)
        for light, *_ in saved_lights:
            light.freeze(True)
            light.set_state(carla.TrafficLightState.Red)
        warm_frames = []
        for _ in range(40):
            warm_frame = world.tick()
            warm_snapshot = world.get_snapshot()
            if warm_snapshot.frame != warm_frame:
                raise RuntimeError('Another client ticked during camera warmup')
            try:
                warm_image = image_queue.get(timeout=.5)
            except queue.Empty:
                continue
            if warm_image.frame != warm_frame:
                raise RuntimeError('Camera warmup frame mismatch')
            warm_frames.append(warm_frame)
            if len(warm_frames) >= 6 and all(b-a == 2 for a,b in zip(warm_frames[-6:-1], warm_frames[-5:])):
                break
        else:
            raise RuntimeError('Camera did not settle at one image per two ticks')
        image_phase = warm_frames[-1] % 2
        manifest['camera_warmup_frames'] = warm_frames
        road_map = world.get_map()
        lengths = {int(r.get('id')):float(r.get('length'))
                   for r in ET.fromstring(road_map.to_opendrive()).findall('road')}
        blueprint = world.get_blueprint_library().find('vehicle.tesla.model3')
        def spawn(route, distance, kind, number, demand_id=None, logical_id=None):
            approach = next(a for a in config['approaches'] if a['road'] == route['in_road'])
            stop = road_map.get_waypoint_xodr(route['in_road'], route['in_lane'], approach['s'])
            short_transition = (route['in_road'], route['in_lane']) == (20, -5)
            # The right-turn lane is -4 upstream of the final lane-section boundary.
            source = road_map.get_waypoint_xodr(20, -4, 74.05) if short_transition else stop
            distance_from_source = distance - (approach['s'] - 74.05) if short_transition else distance
            upstream = [w for w in source.previous(distance_from_source)
                        if w.road_id == route['in_road']
                        and w.lane_id == (-4 if short_transition else route['in_lane'])]
            if not upstream:
                raise RuntimeError(f'No upstream spawn point for {route} at {distance} m')
            start = upstream[0]
            transform = start.transform
            transform.location.z += .6
            if demand_mode == 'continuous':
                lane_key = route_lanes[(route['in_road'], route['in_lane'])].key
                for existing in vehicles.values():
                    if existing['lane'].key != lane_key:
                        continue
                    location = existing['actor'].get_transform().location
                    if math.hypot(location.x - transform.location.x,
                                  location.y - transform.location.y) < 8.0:
                        raise RuntimeError('Continuous entrance headway below 8 m')
            blueprint.set_attribute('role_name', f'ccsp_closed_loop_{kind.lower()}_{number}')
            actor = world.try_spawn_actor(blueprint, transform)
            if actor is None:
                raise RuntimeError(f'Could not spawn {kind} at {route["in_road"]}/{route["in_lane"]}: {distance} m')
            owned.append(actor)
            actor.set_autopilot(False)
            out_s = 12 if route['out_lane'] < 0 else lengths[route['out_road']]-12
            goal = road_map.get_waypoint_xodr(route['out_road'], route['out_lane'], out_s)
            if goal is None:
                raise RuntimeError('Missing route goal')
            if short_transition:
                continuation = road_map.get_waypoint_xodr(20, -5, 74.30)
                driver = RouteDriver(actor, road_map, continuation, goal, route, lengths)
                prefix = []
                for s in np.linspace(start.s, 74.05, max(2, int(74.05-start.s)+1)):
                    wp = road_map.get_waypoint_xodr(20, -4, float(s))
                    if wp is None:
                        raise RuntimeError(f'Incomplete 20/-4 to 20/-5 route at s={s}')
                    prefix.append((wp, RoadOption.LANEFOLLOW))
                driver.planner.set_global_plan(prefix + list(driver.planner._waypoints_queue),
                    stop_waypoint_creation=True, clean_queue=True)
            else:
                driver = RouteDriver(actor, road_map, start, goal, route, lengths)
            logical_id = logical_id if demand_id is not None else (f'cav_{number}' if kind == 'CAV' else None)
            vehicles[actor.id] = dict(actor=actor, route=route, lane=route_lanes[(route['in_road'],route['in_lane'])],
                                      driver=driver, logical_id=logical_id, kind=kind,
                                      demand_id=demand_id, length=actor.bounding_box.extent.x*2,
                                      stop_crossed=False, crossed=False, settled=False)
            collision_bp = world.get_blueprint_library().find('sensor.other.collision')
            sensor = world.spawn_actor(collision_bp, carla.Transform(), attach_to=actor)
            owned.append(sensor)
            vehicles[actor.id]['collision_sensor'] = sensor
            sensor.listen(lambda event, actor_id=actor.id: collisions.append(dict(
                frame=event.frame, actor_id=actor_id, other_id=event.other_actor.id,
                impulse=event.normal_impulse.length())))
        manifest['spawn_failures'] = []
        manifest['spawn_attempts'] = []
        pending_demand = []
        last_spawn_attempt = {}
        if demand is not None:
            for index, planned in enumerate(demand):
                if planned['arrival_s'] > 0 or demand_mode == 'continuous':
                    pending_demand.append((index, planned))
                    continue
                try:
                    spawn(planned['route'], planned['spawn_distance_m'], planned['kind'], index,
                          planned['demand_id'], planned['logical_vehicle_id'])
                except Exception as exc:
                    manifest['spawn_failures'].append(dict(demand_id=planned['demand_id'], error=repr(exc)))
        else:
            for index, route in enumerate(routes):
                spawn(route, 18, 'HDV', index)
                spawn(route, 32, 'CAV', index)
                if args.scenario == 'multi':
                    spawn(route, 44, 'CAV', index+len(routes))
        manifest['vehicles'] = [dict(actor_id=actor_id, logical_vehicle_id=item['logical_id'],
            kind=item['kind'], lane_key=list(item['lane'].key), length_m=item['length'],
            demand_id=item['demand_id'], route=item['route'])
            for actor_id,item in vehicles.items()]
        manifest['departures'] = []
        # Newly spawned CARLA actors report an uninitialized pose until one physics tick.
        # Settle initial actors under all-red before reading positions or judging crossings.
        settled_frame = world.tick()
        if world.get_snapshot().frame != settled_frame:
            raise RuntimeError('Another client ticked during spawn settlement')
        for item in vehicles.values():
            item['settled'] = True
        tracker = YoloTracker(args.weights, args.imgsz, args.device, args.confidence)
        # Keep the general tracker default; CAV association has its own
        # unique-position and consecutive-frame checks.
        tracker.tracker.new_track_confirmations = 3
        history = speed_estimator_from_args(args)
        associator = CAVAssociator()
        adapter = ObservationAdapter(lanes)
        controller = NoLearningController(lanes)
        reference = np.asarray(camera.get_transform().get_matrix())
        if reference[2, 0] > -.95:
            raise RuntimeError('Camera is not downward facing')
        latest = None
        start_sim = None
        selected_signals = {route_lanes[(r['in_road'],r['in_lane'])].signal_id for r in routes}
        with (output/'frames.jsonl').open('w', buffering=1) as log:
            crossing_events = []
            collision_cursor = 0
            interval_reward = 0.0
            interval_departures = 0
            decision_ticks = max(1, round(getattr(args, 'decision_interval_s', 1.)/.05))
            for tick_index in range(round(args.seconds/.05)):
                before = world.get_snapshot()
                elapsed = 0. if start_sim is None else before.timestamp.elapsed_seconds-start_sim
                if bridge is not None and tick_index % decision_ticks == 0:
                    signal_action = bridge.exchange(dict(
                        observation=latest['observation'] if latest else None,
                        phase=signal_actuator.at(), elapsed_s=elapsed,
                        sim_time_s=before.timestamp.elapsed_seconds,
                        reward=interval_reward, departures=interval_departures,
                        pending_demand=len(pending_demand), done=False))
                    signal_actuator.request(signal_action)
                    interval_reward = 0.0
                    interval_departures = 0
                newly_spawned = set()
                blocked_lanes = set()
                for index, planned in list(pending_demand):
                    if elapsed + 1e-6 < planned['arrival_s']:
                        continue
                    lane_key = tuple(planned['lane_key'])
                    if lane_key in blocked_lanes:
                        continue
                    if elapsed - last_spawn_attempt.get(planned['demand_id'], -1e9) < 1.0:
                        blocked_lanes.add(lane_key)
                        continue
                    last_spawn_attempt[planned['demand_id']] = elapsed
                    try:
                        spawn(planned['route'], planned['spawn_distance_m'], planned['kind'], index,
                              planned['demand_id'], planned['logical_vehicle_id'])
                    except Exception as exc:
                        blocked_lanes.add(lane_key)
                        manifest['spawn_attempts'].append(dict(demand_id=planned['demand_id'],
                            elapsed_s=elapsed, error=repr(exc)))
                        # A blocked entrance is backlogged, never silently dropped.
                    else:
                        pending_demand.remove((index, planned))
                        item = next(v for v in vehicles.values() if v['demand_id'] == planned['demand_id'])
                        newly_spawned.add(item['actor'].id)
                        manifest['vehicles'].append(dict(actor_id=item['actor'].id,
                            logical_vehicle_id=item['logical_id'], kind=item['kind'],
                            lane_key=list(item['lane'].key), length_m=item['length'],
                            demand_id=item['demand_id'], route=item['route'], actual_spawn_s=elapsed))
                signal_elapsed = elapsed
                if fixed_signal and args.smoke_movement:
                    signal_elapsed = elapsed - args.smoke_warmup_s + (
                        fixed_signal.order.index(args.smoke_movement) * fixed_signal.phase_s)
                warming = fixed_signal and args.smoke_movement and elapsed < args.smoke_warmup_s
                phase_info = (signal_actuator.at() if signal_actuator else
                    dict(index=-1, movement='prestart_all_red', signal_id=None,
                    stage='AllRed', elapsed_in_phase_s=elapsed) if warming else
                    fixed_signal.at(signal_elapsed) if fixed_signal else None)
                phase = phase_info['stage'] if fixed_signal else signal_phase(elapsed, args.red_seconds)
                signal_states = (signal_actuator.states() if signal_actuator else
                    {sid:'Red' for sid in fixed_signal.signal_ids} if warming else
                    fixed_signal.states(signal_elapsed) if fixed_signal else {
                    s:phase if s in selected_signals else 'Red' for s in needed_signals}
                    )
                for signal, light in lights.items():
                    if signal in needed_signals:
                        state = signal_states[signal]
                        light.set_state(carla.TrafficLightState.Green if state == 'Green' else
                            carla.TrafficLightState.Yellow if state == 'Yellow' else carla.TrafficLightState.Red)
                # One application of VehicleControl per vehicle and exactly one world.tick below.
                actual = {}
                crossing_events.clear()
                for actor_id, item in vehicles.items():
                    if not item['settled']:
                        continue
                    actor = item['actor']
                    transform = actor.get_transform()
                    velocity = actor.get_velocity()
                    speed = math.hypot(velocity.x, velocity.y)
                    waypoint = road_map.get_waypoint(transform.location, project_to_road=True,
                                                      lane_type=carla.LaneType.Driving)
                    on_approach = waypoint is not None and (
                        (waypoint.road_id, waypoint.lane_id) ==
                            (item['route']['in_road'], item['route']['in_lane'])
                        or (item['route']['in_road'], item['route']['in_lane']) == (20, -5)
                            and (waypoint.road_id, waypoint.lane_id) == (20, -4))
                    distance = item['lane'].coordinates((transform.location.x, transform.location.y))[0] if on_approach else None
                    actual[actor_id] = dict(speed=speed, distance=distance, waypoint=waypoint,
                                             xy=(transform.location.x, transform.location.y))
                    projected_distance = item['lane'].coordinates((transform.location.x, transform.location.y))[0]
                    connector = waypoint is not None and (waypoint.road_id, waypoint.lane_id) in {
                        tuple(pair) for pair in item['route']['connectors']}
                    if not item['stop_crossed'] and projected_distance <= item['length']/2:
                        item['stop_crossed'] = True
                        crossing_events.append(dict(actor_id=actor_id, demand_id=item['demand_id'],
                            lane_key=list(item['lane'].key), signal_state=signal_states[item['lane'].signal_id],
                            elapsed_s=elapsed, front_at_stop_line=True))
                    if not item['crossed'] and connector and projected_distance < item['length']/2:
                        item['crossed'] = True
                applied = []
                departures = []
                for actor_id, item in vehicles.items():
                    if not item['settled']:
                        continue
                    state = actual[actor_id]
                    gap = leader_speed = None
                    if state['distance'] is not None:
                        ahead = [(state['distance']-other['distance']-(item['length']+vehicles[other_id]['length'])/2,
                                  other['speed']) for other_id, other in actual.items()
                                 if other_id != actor_id and other['distance'] is not None
                                 and vehicles[other_id]['lane'].key == item['lane'].key
                                 and other['distance'] < state['distance']]
                        if ahead:
                            gap, leader_speed = min(ahead)
                    signal = signal_states[item['lane'].signal_id]
                    fallback = fallback_idm(state['speed'], state['distance'], item['length'],
                                             gap, leader_speed, signal)
                    command = (choose_command(actor_id, item['logical_id'], latest,
                        before.timestamp.elapsed_seconds) if item['logical_id'] and
                        (not fixed_signal or args.policy == 'cav_rule') else None)
                    target = command['target_acceleration_m_s2'] if command else fallback
                    safety_reasons = []
                    hold_until = merge_offsets.get((item['route']['in_road'],
                        item['route']['in_lane'], item['route']['movement']), 0.)
                    merge_hold = (hold_until > 0 and phase_info is not None
                        and signal == 'Green' and phase_info['elapsed_in_phase_s'] < hold_until
                        and state['distance'] is not None)
                    merge_slot_hold = (state['distance'] is not None and
                        merge_time_slot_hold(item['lane'].key, phase_info, signal))
                    if merge_hold or merge_slot_hold:
                        held_target = fallback_idm(state['speed'], state['distance'], item['length'],
                            gap, leader_speed, 'Red')
                        if held_target < target - 1e-6:
                            safety_reasons.append('merge_hold' if merge_hold else 'merge_time_slot')
                        target = min(target, held_target)
                    # Simulator-state emergency constraint belongs to the actuator, not the visual policy.
                    if gap is not None and gap < max(2., state['speed']*.5):
                        if target > -3.: safety_reasons.append('leader_gap')
                        target = min(target, -3.)
                    if (signal in ('Red', 'Yellow') or merge_hold or merge_slot_hold) and state['distance'] is not None:
                        stop_gap = state['distance']-item['length']/2
                        if 0 <= stop_gap < max(2., state['speed']**2/5.):
                            if target > -3.: safety_reasons.append('stop_line')
                            target = min(target, -3.)
                    route_control = item['driver'].planner.run_step(debug=False)
                    route_complete = route_control.brake >= .99 and route_control.throttle == 0
                    steer = route_control.steer
                    throttle, brake = (0., 1.) if route_complete else longitudinal_actuation(target, state['speed'])
                    item['actor'].apply_control(carla.VehicleControl(throttle=throttle,
                        steer=steer, brake=brake))
                    if route_complete:
                        departures.append(actor_id)
                    applied.append(dict(actor_id=actor_id, logical_vehicle_id=item['logical_id'],
                        mode='CAV_RULE' if command else 'IDM',
                        session_id=command['control_session_id'] if command else None,
                        requested_acceleration_m_s2=command['target_acceleration_m_s2'] if command else fallback,
                        executed_target_acceleration_m_s2=target, throttle=throttle, brake=brake,
                        steer=steer, route_complete=route_complete,
                        safety_override_reasons=safety_reasons,
                        signal_state=signal, lane_key=list(item['lane'].key),
                        speed_m_s=state['speed'], distance_to_stop_m=state['distance']))
                frame = world.tick()
                snapshot = world.get_snapshot()
                if snapshot.frame != frame:
                    raise RuntimeError('Another client ticked the world')
                for actor_id in newly_spawned:
                    vehicles[actor_id]['settled'] = True
                for actor_id in departures:
                    item = vehicles.pop(actor_id)
                    sensor = item['collision_sensor']
                    sensor.stop()
                    sensor.destroy()
                    item['actor'].destroy()
                    owned.remove(sensor)
                    owned.remove(item['actor'])
                    manifest['departures'].append(dict(actor_id=actor_id, frame=frame,
                        logical_vehicle_id=item['logical_id'], demand_id=item['demand_id'],
                        elapsed_s=snapshot.timestamp.elapsed_seconds-start_sim if start_sim else 0.))
                interval_departures += len(departures)
                if start_sim is None:
                    start_sim = snapshot.timestamp.elapsed_seconds
                image = None
                while True:
                    try:
                        candidate = image_queue.get_nowait()
                    except queue.Empty:
                        break
                    if candidate.frame == frame:
                        image = candidate
                    elif candidate.frame > frame:
                        raise RuntimeError('Camera frame ahead of world')
                # The first image can arrive after tick asynchronously.
                if image is None and frame % 2 == image_phase:
                    try:
                        candidate = image_queue.get(timeout=10)
                        if candidate.frame == frame:
                            image = candidate
                        elif candidate.frame > frame:
                            raise RuntimeError('Camera skipped expected frame')
                    except queue.Empty:
                        raise RuntimeError('Camera timed out')
                observed = None
                if image is not None:
                    if abs(image.timestamp-snapshot.timestamp.elapsed_seconds) > 1e-5:
                        raise RuntimeError('Image and world timestamps differ')
                    matrix = np.asarray(image.transform.get_matrix())
                    drift = float(np.linalg.norm(matrix[:3,3]-reference[:3,3]))
                    pose_valid = matrix[2,0] < -.94 and drift <= 2.
                    rgb = np.frombuffer(image.raw_data, np.uint8).reshape(
                        image.height, image.width, 4)[:, :, :3].copy()
                    camera_record = dict(sim_time_s=image.timestamp,
                                         measurement_status='valid' if pose_valid else 'invalid_camera_pose')
                    projector = RoadProjector(image.width, image.height, args.fov, matrix, plane)
                    detections, tracks = track_frame(tracker, history, camera_record, projector, rgb)
                    rows = history.update(image.timestamp, tracks, projector) if pose_valid else []
                    raw_visual_track_count = len(rows)
                    rows = collapse_duplicate_tracks(rows, lanes)
                    beacons = []
                    for actor_id, item in vehicles.items():
                        state = snapshot.find(actor_id)
                        if item['logical_id'] and state is not None:
                            p = state.get_transform().location
                            beacons.append(dict(logical_vehicle_id=item['logical_id'], seq=frame,
                                sample_sim_time_s=image.timestamp, self_xy_m=[p.x,p.y]))
                    fault = None
                    if args.inject_faults and 5 <= elapsed < 6:
                        beacons = []
                        fault = 'beacon_blackout'
                    elif args.inject_faults and 7 <= elapsed < 8:
                        rows = []
                        pose_valid = False
                        fault = 'vision_blackout'
                    associations = associator.update(image.timestamp, rows, beacons)
                    # Audit-only geometry: never pass these simulator distances to
                    # the observation adapter or the vehicle controller.
                    association_diagnostics = []
                    for beacon in beacons:
                        distances = sorted((math.dist(beacon['self_xy_m'], row['world_xy_m']),
                                            row['track_id']) for row in rows
                                           if row.get('world_xy_m') is not None)
                        identifier = beacon['logical_vehicle_id']
                        association_diagnostics.append(dict(
                            logical_vehicle_id=identifier,
                            nearest_track_id=distances[0][1] if distances else None,
                            nearest_error_m=round(distances[0][0], 3) if distances else None,
                            second_error_m=round(distances[1][0], 3)
                                if len(distances) > 1 else None,
                            associated=any(value['logical_vehicle_id'] == identifier
                                           for value in associations.values())))
                    association_errors = []
                    track_by_id = {row['track_id']: row for row in rows}
                    by_logical_id = {item['logical_id']: actor_id for actor_id, item in vehicles.items()
                                     if item['logical_id']}
                    for track_id, identity in associations.items():
                        actor_id = by_logical_id.get(identity['logical_vehicle_id'])
                        state = snapshot.find(actor_id) if actor_id is not None else None
                        xy = track_by_id.get(track_id, {}).get('world_xy_m')
                        if state is not None and xy is not None:
                            p = state.get_transform().location
                            error_m = math.hypot(p.x-xy[0], p.y-xy[1])
                            if error_m > 8.:
                                association_errors.append(dict(track_id=track_id, actor_id=actor_id,
                                    error_m=error_m))
                    association_actor_ids = {identity['logical_vehicle_id']:actor_id
                        for actor_id, item in vehicles.items() for identity in associations.values()
                        if identity['logical_vehicle_id'] == item['logical_id']}
                    coverage = covered_lanes(lanes, projector, plane) if pose_valid else set()
                    observation = adapter.update(image.timestamp, rows, associations, coverage,
                                                 measurement_valid=pose_valid)
                    connected_ids = set()
                    for actor_id, item in vehicles.items():
                        state = snapshot.find(actor_id)
                        if state is None or not item['logical_id']:
                            continue
                        p = state.get_transform().location
                        distance = item['lane'].coordinates((p.x,p.y))[0]
                        wp = road_map.get_waypoint(p, project_to_road=True,
                            lane_type=carla.LaneType.Driving)
                        if (distance < item['length']/2 and wp is not None
                                and (wp.road_id,wp.lane_id) in map(tuple,item['route']['connectors'])):
                            connected_ids.add(item['logical_id'])
                            item['crossed'] = True
                            crossed_ids.add(item['logical_id'])
                    result = controller.step(observation, signal_states, connected_ids)
                    selection_log = {**result['selection'], 'slots':
                        {str(key): value for key,value in result['selection']['slots'].items()}}
                    latest = dict(sample_sim_time_s=image.timestamp, commands=result['commands'],
                                  association_actor_ids=association_actor_ids,
                                  observation=observation)
                    observed = dict(vision_tracks=rows, associations=associations,
                                    raw_visual_track_count=raw_visual_track_count,
                                    association_diagnostics=association_diagnostics,
                                    association_errors=association_errors,
                                    association_actor_ids=association_actor_ids, fault=fault,
                                    coverage_lanes=[list(k) for k in coverage],
                                    observation=observation, selection=selection_log,
                                    commands=result['commands'], connected_ids=sorted(connected_ids),
                                    camera_pose_valid=pose_valid)
                new_collisions = collisions[collision_cursor:]
                collision_cursor = len(collisions)
                pending_arrived = sum(row['arrival_s'] <= elapsed + 1e-6
                                      for _, row in pending_demand)
                terminal_unresolved = (len(pending_demand) + len(vehicles)
                                       if tick_index == round(args.seconds/.05)-1 else 0)
                tick_reward = signal_reward(applied, len(departures), new_collisions,
                    crossing_events, pending_arrived=pending_arrived,
                    terminal_unresolved=terminal_unresolved)
                write_json(log, dict(frame=frame, sim_time_s=snapshot.timestamp.elapsed_seconds,
                    elapsed_s=snapshot.timestamp.elapsed_seconds-start_sim, signal=phase,
                    phase_info=phase_info, signal_states=signal_states,
                    applied=applied, observed=observed, crossings=list(crossing_events),
                    collisions=new_collisions, pending_arrived=pending_arrived,
                    terminal_unresolved=terminal_unresolved, tick_reward=tick_reward))
                interval_reward += tick_reward
                if signal_actuator:
                    signal_actuator.advance(.05)
            if bridge is not None:
                bridge.publish(dict(observation=latest['observation'] if latest else None,
                    phase=signal_actuator.at(), elapsed_s=args.seconds,
                    sim_time_s=world.get_snapshot().timestamp.elapsed_seconds,
                    reward=interval_reward, departures=interval_departures,
                    pending_demand=len(pending_demand), done=True))
        manifest.update(status='complete', collisions=len(collisions),
                        crossed_ids=sorted(crossed_ids), frames=round(args.seconds/.05),
                        pending_demand_ids=[row['demand_id'] for _, row in pending_demand],
                        signal_switches=signal_actuator.switches if signal_actuator else None)
    except EpisodeCancelled:
        manifest.update(status='cancelled', pending_demand_ids=[row['demand_id'] for _, row in pending_demand])
    except BaseException as exc:
        manifest.update(status='failed', error=repr(exc))
        raise
    finally:
        if camera:
            try: camera.stop()
            except Exception as exc: cleanup_errors.append(f'camera.stop: {exc!r}')
        for actor in reversed(owned):
            try: actor.destroy()
            except Exception as exc: cleanup_errors.append(f'actor.destroy: {exc!r}')
        for actor, green, yellow, red, frozen, state in saved_lights:
            try:
                actor.set_green_time(green); actor.set_yellow_time(yellow)
                actor.set_red_time(red); actor.set_state(state); actor.freeze(frozen)
            except Exception as exc: cleanup_errors.append(f'light.restore: {exc!r}')
        try: world.apply_settings(settings_before)
        except Exception as exc: cleanup_errors.append(f'world.restore: {exc!r}')
        if flight:
            try:
                return_drone(air, flight['takeoff_ned'], args.altitude)
                restore_gui_drone(air, original_pose)
                if flying_before:
                    air.enableApiControl(True, vehicle_name='Drone1')
                    air.armDisarm(True, vehicle_name='Drone1')
                    p = original_pose.position
                    air.moveToPositionAsync(p.x_val,p.y_val,p.z_val,3,
                        timeout_sec=30,vehicle_name='Drone1').join()
                air.enableApiControl(original_api, vehicle_name='Drone1')
            except Exception as exc: cleanup_errors.append(f'drone.restore: {exc!r}')
        manifest['cleanup_errors'] = cleanup_errors
        (output/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')


def main():
    if Path(sys.executable).resolve() != PYTHON.resolve() and not {'-h','--help'} & set(sys.argv):
        os.execv(str(PYTHON), [str(PYTHON), str(Path(__file__).resolve()), *sys.argv[1:]])
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=2000)
    parser.add_argument('--scenario', choices=['single','multi','full'], default='single')
    parser.add_argument('--seconds', type=float, default=60.)
    parser.add_argument('--red-seconds', type=float, default=12.)
    parser.add_argument('--policy', choices=['idm','cav_rule'], default='cav_rule')
    parser.add_argument('--seed', type=int, default=353)
    parser.add_argument('--vehicles-per-lane', type=int, default=2)
    parser.add_argument('--cav-ratio', type=float, default=.5)
    parser.add_argument('--demand-mode', choices=['fixed', 'continuous'], default='fixed')
    parser.add_argument('--flow-veh-h-lane', type=float, default=240.,
                        help='per-lane hourly arrival rate in continuous mode')
    parser.add_argument('--route-variant', type=int, choices=[0, 1], default=None,
                        help='select the first or second 3/6 right-turn exit')
    parser.add_argument('--merge-arrival-offset-s', type=float, default=0.,
                        help='delay 26/5 demand for merge safety scenarios')
    parser.add_argument('--smoke', action='store_true', help='short full-junction integration check; cannot pass acceptance')
    parser.add_argument('--smoke-movement', choices=FixedSignal.from_config(
        json.loads((CCSP/'runtime/junction353.json').read_text())).order)
    parser.add_argument('--smoke-warmup-s', type=float, default=0.)
    parser.add_argument('--altitude', type=float, default=100.)
    parser.add_argument('--resolution', type=int, default=1600)
    parser.add_argument('--fov', type=float, default=90.)
    parser.add_argument('--weights', type=Path, default=ROOT/'artifacts/vision-models/ccsp_hover_fullbox_yolo26s.pt')
    parser.add_argument('--imgsz', type=int, default=1280)
    parser.add_argument('--device', default='0')
    parser.add_argument('--confidence', type=float, default=.15)
    parser.add_argument('--window', type=float, default=.6)
    parser.add_argument('--speed-min-span-s', type=float,
                        help='Minimum visual history span for speed; default min(0.4, window)')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--no-faults', action='store_false', dest='inject_faults',
                        help='disable the one-second beacon and vision blackouts')
    parser.set_defaults(inject_faults=True)
    from hover_speed import add_speed_arguments, speed_config
    add_speed_arguments(parser)
    args = parser.parse_args()
    speed_config(args)
    if (args.speed_min_span_s is not None and
            (not math.isfinite(args.speed_min_span_s) or
             not 0 < args.speed_min_span_s <= args.window)):
        parser.error('--speed-min-span-s must be positive and at most --window')
    if args.output.exists() or not args.weights.is_file():
        parser.error('Output must be a new directory and detector weights must exist')
    if args.scenario == 'full':
        config = json.loads((CCSP/'runtime/junction353.json').read_text())
        cycle_s = FixedSignal.from_config(config).cycle_s
        if (args.seconds < (5 if args.smoke or args.demand_mode == 'continuous' else cycle_s)
                or args.seconds > 6*cycle_s or not 0 <= args.cav_ratio <= 1
                or args.flow_veh_h_lane <= 0 or args.merge_arrival_offset_s < 0):
            parser.error('Invalid full-run duration, arrival rate, or CAV ratio')
        if not 1 <= args.vehicles_per_lane <= 3:
            parser.error('Use one to three vehicles per lane in the 45 m observation zone')
        if args.smoke_movement and (not args.smoke or args.smoke_warmup_s < 0):
            parser.error('--smoke-movement requires --smoke and nonnegative warmup')
        args.inject_faults = False
    elif not 5 <= args.seconds <= 180 or not 1 <= args.red_seconds < args.seconds-10:
        parser.error('Require 5..180 seconds with a shorter red phase')
    run(args)
    if args.scenario == 'full' and args.demand_mode == 'fixed':
        from cotv.audit_full import audit
    elif args.scenario == 'full':
        from cotv.audit_training import audit
    else:
        from cotv.audit_run import audit
    report = audit(args.output)
    (args.output/'audit.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report['checks'], indent=2), flush=True)
    if not report['passed'] and not args.smoke:
        raise SystemExit('CARLA closed-loop acceptance did not pass; inspect audit.json')


if __name__ == '__main__':
    main()
