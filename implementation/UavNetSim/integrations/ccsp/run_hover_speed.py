#!/usr/bin/env python3
"""Capture a CARLA UAV hover sequence and estimate per-vehicle speed from RGB."""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import queue
import shutil
import subprocess
import sys
import time
from datetime import datetime

ROOT = Path(__file__).resolve().parents[2]
PYTHON = Path('/home/xyy/miniconda3/envs/carlaAir/bin/python')
sys.path.insert(0, str(ROOT / 'artifacts/vision-deps'))
os.environ.setdefault('YOLO_AUTOINSTALL', 'false')
os.environ.setdefault('YOLO_CONFIG_DIR', str(ROOT / 'artifacts/vision-config'))


def dump(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n')


def capture(args):
    import carla
    import airsim
    import cv2
    import numpy as np
    from hover_traffic import TrafficFlow
    from junction353_comm_count import prepare_drone, return_drone, restore_gui_drone

    output = args.output
    output.mkdir(parents=True, exist_ok=False)
    (output / 'images').mkdir()
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(20)
    world = client.get_world()
    original_settings = world.get_settings()
    if original_settings.synchronous_mode or world.get_actors().filter('vehicle.*'):
        raise RuntimeError('Requires idle CARLA: no vehicles and no other synchronous tick owner')
    if original_settings.no_rendering_mode:
        raise RuntimeError('RGB capture requires rendering; disable no_rendering_mode')
    drones = list(world.get_actors().filter('airsim.drone'))
    if len(drones) != 1:
        raise RuntimeError('Expected exactly one airsim.drone')
    drone = drones[0]
    config = json.loads((args.ccsp / 'runtime/junction353.json').read_text())
    # Static surveyed/map points only: no vehicle locations calibrate the plane.
    road_points = np.asarray([lane['xyz'] for a in config['approaches'] for lane in a['lanes']])
    design = np.column_stack((road_points[:, :2], np.ones(len(road_points))))
    plane = np.linalg.lstsq(design, road_points[:, 2], rcond=None)[0]
    camera = None
    flow = None
    flight = None
    live = None
    patrol = None
    manual = None
    manual_command = None
    previous_flight_frame = None
    flight_offset = None
    air = airsim.MultirotorClient(timeout_value=30)
    original_pose = air.simGetVehiclePose(vehicle_name='Drone1')
    original_api = air.isApiControlEnabled(vehicle_name='Drone1')
    original_flying = air.getMultirotorState(vehicle_name='Drone1').landed_state == airsim.LandedState.Flying
    signal_ids = {m['signal_id'] for a in config['approaches'] for m in a['movements'].values()}
    lights = [a for a in world.get_actors().filter('traffic.traffic_light') if a.get_opendrive_id() in signal_ids]
    saved_lights = [(a, a.get_green_time(), a.get_yellow_time(), a.get_red_time(), a.is_frozen(), a.get_state()) for a in lights]
    errors = []
    captured = 0
    start_wall = time.monotonic()
    manifest = {'schema': 'ccsp.hover.rgb.v1', 'status': 'capturing',
        'source': 'sensor.camera.rgb rigidly attached to airsim.drone',
        'clock': 'carla.Image.timestamp; frame matched to WorldSnapshot.frame',
        'road_plane': plane.tolist(), 'road_calibration_points': road_points.tolist(),
        'road_plane_residual_max_m': float(np.max(np.abs(design @ plane - road_points[:, 2]))),
        'width': args.resolution, 'height': args.resolution, 'fov_deg': args.fov,
        'capture_hz': 10, 'camera_sensor_tick_s': .1, 'fixed_delta_s': .05, 'seconds_requested': args.seconds,
        'cars_requested': args.cars, 'spawn_every_s': args.spawn_every, 'seed': args.seed, 'position': args.position,
        'ground_truth_use': 'evaluation only; not passed to detector, tracker or speed estimator',
        'anchor': 'bbox center for nadir imagery; projected to static road plane',
        'pose_source': 'per-image simulator camera extrinsics; real deployment needs calibrated pose/IMU',
        'flight_profile': args.flight_profile,
        'hover_tolerance': {'translation_m': 2, 'rotation_deg': 5},
        'motion_config': {'radius_m':args.patrol_radius,'speed_m_s':args.patrol_speed,
                          'controller':'AirSim physical moveToPositionAsync waypoints; no capture-time teleport'},
        'signal_telemetry': 'separate truth log only; not passed to vision',
        'scope': 'hover RGB perception validation; no radio transmission or control claim'}
    dump(output / 'capture.json', manifest)
    image_queue = queue.Queue()

    def tick_image(expect_image=True):
        tick_started = time.perf_counter()
        frame = world.tick()
        snapshot = world.get_snapshot()
        if snapshot.frame != frame:
            raise RuntimeError('Another client advanced the world')
        if not expect_image:
            return None, snapshot, None, tick_started
        deadline = time.monotonic() + 20
        while True:
            image, received = image_queue.get(timeout=max(.01, deadline - time.monotonic()))
            if image.frame == frame:
                if abs(image.timestamp - snapshot.timestamp.elapsed_seconds) > 1e-5:
                    raise RuntimeError('Image and snapshot timestamps disagree')
                return image, snapshot, received, tick_started
            if image.frame > frame or time.monotonic() > deadline:
                raise RuntimeError(f'Camera frame mismatch: image={image.frame}, world={frame}')

    try:
        if args.flight_profile == 'manual':
            from hover_manual import ManualControl
            input_path = args.ccsp / 'runtime/gui_drone_input.txt'
            if (args.ccsp / 'runtime/gui_pose_anchor.request').exists():
                raise RuntimeError('Stop the existing GUI pose anchor before manual speed capture')
            manual = ManualControl(input_path, args.manual_speed, args.manual_vertical_speed)
        if args.mode == 'live':
            from hover_live import LiveSession
            live = LiveSession(args, manifest)
        if args.position == 'overhead':
            print('将无人机飞到路口上空并悬停…', flush=True)
            flight_offset, _, flight = prepare_drone(air, world, config, args.altitude)
            manifest['flight'] = flight
        elif drone.get_location().z - config['center'][2] < 30:
            raise RuntimeError('Current drone is too low; use --position overhead or fly above the junction')
        if manual:
            # prepare_drone's external placement makes the GUI worker publish intent;
            # Python retains API ownership and is the only flight command producer.
            manual.align_yaw(math.degrees(airsim.to_eularian_angles(
                air.simGetVehiclePose(vehicle_name='Drone1').orientation)[2]))
            manifest['motion_config'] = {'controller': 'GUI keyboard intent + physical AirSim velocity',
                'speed_limit_m_s': args.manual_speed, 'vertical_speed_limit_m_s': args.manual_vertical_speed,
                'input_timeout_s': .5,
                'gui_yaw_offset_deg': manual.yaw_offset,
                'horizontal_range_m': args.manual_horizontal_range, 'height_change_m': args.manual_height_change, 'max_tilt_deg': 20,
                'yaw_rate_limit_deg_s': 15}
            manifest['scope'] = 'Manual physical flight with per-image simulator pose; bounded road-plane view'
            print('手动测速已就绪：点击地图，WASD 移动，Space/左 Shift 升降，鼠标改变航向；松键停止。', flush=True)
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = .05
        world.apply_settings(settings)
        bp = world.get_blueprint_library().find('sensor.camera.rgb')
        attributes = {'image_size_x': str(args.resolution), 'image_size_y': str(args.resolution),
            'fov': str(args.fov), 'sensor_tick': '0.1', 'motion_blur_intensity': '0.0',
            'exposure_mode': 'histogram', 'exposure_compensation': '-8.0',
            'exposure_min_bright': '1.0', 'exposure_max_bright': '1.0',
            'exposure_speed_up': '100.0', 'exposure_speed_down': '100.0'}
        for key, value in attributes.items():
            if bp.has_attribute(key):
                bp.set_attribute(key, value)
        camera = world.spawn_actor(bp, carla.Transform(carla.Location(z=-.15),
            carla.Rotation(pitch=-90)), attach_to=drone, attachment_type=carla.AttachmentType.Rigid)
        camera.listen(lambda image: image_queue.put((image, time.perf_counter())))
        flow = TrafficFlow(client, world, config, target=args.cars, spawn_every_s=args.spawn_every, seed=args.seed)
        flow.tm.set_synchronous_mode(True)
        # Unreal's first sensor interval can be three ticks. Observe a stable
        # two-tick cadence before choosing the capture phase (outside timed run).
        warm_frames = []
        for _ in range(40):
            _, snapshot, _, _ = tick_image(False)
            try:
                warm_image, _ = image_queue.get(timeout=.5)
            except queue.Empty:
                continue
            if warm_image.frame != snapshot.frame:
                raise RuntimeError('Camera warmup image/snapshot mismatch')
            warm_frames.append(warm_image.frame)
            if len(warm_frames) >= 6 and all(b-a == 2 for a,b in zip(warm_frames[-6:-1],warm_frames[-5:])):
                break
        else:
            raise RuntimeError('Camera did not settle at one image per two physics ticks')
        manifest['camera_warmup_frames'] = warm_frames
        reference = np.asarray(camera.get_transform().get_matrix())
        manifest['initial_camera_to_world'] = reference.tolist()
        if reference[2, 0] > -.95:
            raise RuntimeError('Camera must face downward for this hover baseline')
        # Preserve the native signal sequence, shorten phases to observe stops
        # and starts in a bounded capture. Original durations are restored.
        for light in lights:
            light.set_green_time(8); light.set_yellow_time(2); light.set_red_time(2)
        if lights:
            lights[0].reset_group()
        if args.flight_profile == 'patrol':
            from hover_motion import Patrol
            position=air.simGetVehiclePose(vehicle_name='Drone1').position
            patrol=Patrol([position.x_val,position.y_val,position.z_val],args.patrol_radius,args.patrol_speed)
            manifest['motion_origin_ned']=patrol.origin
            manifest['scope']='Slow moving UAV RGB perception with image-aligned simulator camera pose; no real IMU/GNSS claim'
        manifest['motion_commands']=[]
        max_translation = max_rotation = 0.
        if live:
            live.start()
        # No extra per-tick sleeps: synchronous backpressure bounds the simulation.
        with (output / 'frames.jsonl').open('w', buffering=1) as frames, \
                (output / 'truth.jsonl').open('w', buffering=1) as truth, \
                (output / 'TRAFFIC.csv').open('w', buffering=1) as traffic_file:
            traffic_log = csv.DictWriter(traffic_file, fieldnames=['frame','elapsed_s','target_active','actual_active','spawned','despawned','explicit_departures','externally_removed'])
            traffic_log.writeheader()
            for step in range(round(args.seconds / .05)):
                if step % 2 == 0:
                    sample_started = time.perf_counter()
                if manual and step % 2 == 0:
                    manual_command = manual.command()
                    air.moveByVelocityAsync(*manual_command['velocity_ned'], duration=.3,
                        yaw_mode=airsim.YawMode(False, manual_command['yaw_deg']), vehicle_name='Drone1')
                if patrol:
                    location=world.get_snapshot().find(drone.id).get_transform().location
                    position=[location.x-flight_offset[0],location.y-flight_offset[1],flight_offset[2]-location.z]
                    command=patrol.update(step*.05,position)
                    if command:
                        air.moveToPositionAsync(*command['target_ned'],velocity=patrol.speed,
                            timeout_sec=120,yaw_mode=airsim.YawMode(False,0),vehicle_name='Drone1')
                        manifest['motion_commands'].append(command)
                flow.update(step * .05)
                image, snapshot, received, tick_started = tick_image(expect_image=bool(step % 2))
                if step % 2 == 0:
                    continue
                matrix = np.asarray(image.transform.get_matrix())
                translation = float(np.linalg.norm(matrix[:3, 3] - reference[:3, 3]))
                rotation = math.degrees(math.acos(float(np.clip(
                    (np.trace(reference[:3, :3].T @ matrix[:3, :3]) - 1) / 2, -1, 1))))
                max_translation, max_rotation = max(max_translation, translation), max(max_rotation, rotation)
                if patrol:
                    patrol.check_camera(matrix,reference)
                elif not manual and (translation > 2 or rotation > 5):
                    raise RuntimeError(f'Hover tolerance exceeded: {translation:.2f} m / {rotation:.2f} deg')
                rgb = np.frombuffer(image.raw_data, np.uint8).reshape(image.height, image.width, 4)[:, :, :3].copy()
                filename = f'images/{image.frame:08d}.jpg'
                if not live and not cv2.imwrite(str(output / filename), rgb, [cv2.IMWRITE_JPEG_QUALITY, 95]):
                    raise RuntimeError('Image write failed')
                record = {'frame': image.frame, 'sim_time_s': image.timestamp,
                    'elapsed_s': (step + 1) * .05, 'image': filename, 'camera_to_world': matrix.tolist()}
                if manual:
                    from hover_manual import measurement_status
                    record['measurement_status'] = measurement_status(matrix, reference, args.manual_horizontal_range, args.manual_height_change)
                    record['manual_command'] = manual_command
                    from hover_manual import flight_telemetry
                    record['flight_telemetry'] = flight_telemetry(matrix, plane, image.timestamp, previous_flight_frame)
                    previous_flight_frame = record
                frames.write(json.dumps(record) + '\n')
                flow.reconcile(snapshot, (step + 1) * .05)
                vehicles = []
                for actor_id, (actor, _) in flow.vehicles.items():
                    state = snapshot.find(actor_id)
                    if state is None:
                        continue
                    transform, velocity = state.get_transform(), state.get_velocity()
                    p = transform.location
                    corners = flow.bounding_boxes[actor_id].get_world_vertices(transform)
                    vehicles.append({'actor_id': actor_id, 'xyz': [p.x, p.y, p.z],
                        'velocity_xy_m_s': [velocity.x, velocity.y],
                        'speed_m_s': math.hypot(velocity.x, velocity.y),
                        'bbox_world': [[v.x, v.y, v.z] for v in corners]})
                truth.write(json.dumps({'frame': image.frame, 'sim_time_s': image.timestamp,
                                         'vehicles': vehicles,
                                         'signals': [{'actor_id': light.id, 'opendrive_id': light.get_opendrive_id(),
                                                      'state': str(light.get_state())} for light in lights]}) + '\n')
                if live:
                    live.set_population(len(vehicles), args.cars)
                    live.submit(rgb, record, received, sample_started)
                traffic_log.writerow({'frame': image.frame, 'elapsed_s': record['elapsed_s'],
                    'target_active': args.cars, 'actual_active': len(vehicles),
                    'spawned': flow.stats['spawned'], 'despawned': flow.stats['despawned'],
                    'explicit_departures': flow.stats['explicit_departures'],
                    'externally_removed': flow.stats['externally_removed']})
                captured += 1
                if captured % 50 == 0:
                    print(f'采图 {captured} 帧 / {(step+1)*.05:.1f} 仿真秒 / {len(vehicles)} 车', flush=True)
        flow.stats['final_active'] = len(flow.vehicles)
        flow.stats['accounting_balanced'] = flow.stats['spawned']-flow.stats['despawned'] == len(flow.vehicles)
        manifest.update(status='complete', max_camera_drift_m=max_translation,
            max_camera_rotation_deg=max_rotation, traffic=flow.stats,
            reached_waypoints=patrol.reached if patrol else 0)
    except BaseException as exc:
        errors.append(repr(exc))
        manifest['status'] = 'failed'
        raise
    finally:
        def cleanup(label, action):
            try:
                action()
            except Exception as exc:
                errors.append(f'{label}: {exc!r}')
        if patrol or manual:
            cleanup('cancel flight', lambda: air.cancelLastTask(vehicle_name='Drone1'))
        if live:
            cleanup('online close', live.close)
        if camera:
            cleanup('camera stop', camera.stop)
            cleanup('camera destroy', camera.destroy)
        if flow:
            cleanup('traffic destroy', flow.close)
            cleanup('TM restore', lambda: flow.tm.set_synchronous_mode(False))
        cleanup('world restore', lambda: world.apply_settings(original_settings))
        for actor, green, yellow, red, frozen, state in saved_lights:
            def restore_light():
                actor.set_green_time(green); actor.set_yellow_time(yellow)
                actor.set_red_time(red); actor.set_state(state); actor.freeze(frozen)
            cleanup('signal restore', restore_light)
        if args.position == 'overhead':
            if flight:
                cleanup('flight API ownership', lambda: air.enableApiControl(True, vehicle_name='Drone1'))
                cleanup('landing', lambda: return_drone(air, flight['takeoff_ned'], args.altitude))
            cleanup('drone pose restore', lambda: restore_gui_drone(air, original_pose))
            if original_flying:
                def restore_flight():
                    air.enableApiControl(True, vehicle_name='Drone1')
                    air.armDisarm(True, vehicle_name='Drone1')
                    p = original_pose.position
                    air.moveToPositionAsync(p.x_val, p.y_val, p.z_val, 3,
                                            timeout_sec=30, vehicle_name='Drone1').join()
                cleanup('original flight restore', restore_flight)
            cleanup('API control restore', lambda: air.enableApiControl(original_api, vehicle_name='Drone1'))
        manifest.update(captured_frames=captured, errors=errors,
                        wall_s=time.monotonic() - start_wall)
        try:
            restored = world.get_settings()
            manifest['cleanup'] = {'remaining_vehicles': len(world.get_actors().filter('vehicle.*')),
                'world_settings_restored': restored.synchronous_mode == original_settings.synchronous_mode
                    and restored.fixed_delta_seconds == original_settings.fixed_delta_seconds}
            if manifest['cleanup']['remaining_vehicles'] or not manifest['cleanup']['world_settings_restored']:
                errors.append('Incomplete world cleanup')
        except Exception as exc:
            errors.append(f'cleanup verification: {exc!r}')
        if errors:
            manifest['status'] = 'failed'
        dump(output / 'capture.json', manifest)
    if errors:
        raise RuntimeError('; '.join(errors))
    if live:
        live.finish()


def analyze(args):
    import cv2
    import numpy as np
    (ROOT / 'artifacts/vision-config').mkdir(parents=True, exist_ok=True)
    import ultralytics
    from hover_speed import RoadProjector, speed_estimator_from_args, speed_config, YoloTracker
    from evaluate_hover_speed import evaluate, write_report

    directory = args.output
    manifest = json.loads((directory / 'capture.json').read_text())
    if manifest['status'] != 'complete' and not args.allow_incomplete:
        raise RuntimeError('Capture is incomplete; inspect capture.json, or use --allow-incomplete to analyze saved frames')
    result_dir = directory / args.analysis_name
    result_dir.mkdir(exist_ok=False)
    tracker = YoloTracker(args.weights, args.imgsz, args.device, args.confidence, stabilize_camera=manifest.get('flight_profile') in {'patrol','manual'})
    history = speed_estimator_from_args(args)
    frames = [json.loads(line) for line in (directory / 'frames.jsonl').read_text().splitlines()]
    request = {'capture_status': manifest['status'], 'allow_incomplete': args.allow_incomplete, 'weights': str(args.weights), 'weights_sha256': hashlib.sha256(args.weights.read_bytes()).hexdigest(),
        'ultralytics': ultralytics.__version__, 'classes': tracker.model.names,
        'imgsz': args.imgsz, 'confidence': args.confidence, 'window_s': args.window, **speed_config(args),
        'training_provenance': json.loads(args.weights.with_suffix('.json').read_text())
            if args.weights.with_suffix('.json').exists() else None,
        'source_sha256': {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
            for p in (Path(__file__), Path(__file__).with_name('hover_speed.py'),
                      Path(__file__).with_name('evaluate_hover_speed.py'))}}
    dump(result_dir / 'request.json', request)
    width, height = manifest['width'], manifest['height']
    video = cv2.VideoWriter(str(result_dir / 'annotated.mp4'), cv2.VideoWriter_fourcc(*'mp4v'),
                            manifest['capture_hz'], (width, height))
    if not video.isOpened():
        raise RuntimeError('Cannot create annotated video')
    observations = []
    best_preview_score = -1
    try:
        with (result_dir / 'observations.jsonl').open('w') as output:
            for i, frame in enumerate(frames):
                image = cv2.imread(str(directory / frame['image']))
                if image is None:
                    raise RuntimeError(f'Missing image {frame["image"]}')
                projector = RoadProjector(width, height, manifest['fov_deg'], frame['camera_to_world'], manifest['road_plane'])
                from hover_manual import track_frame
                detections, tracks = track_frame(tracker, history, frame, projector, image)
                rows = history.update(frame['sim_time_s'], tracks, projector)
                record = {'frame': frame['frame'], 'sim_time_s': frame['sim_time_s'],
                          'elapsed_s': frame['elapsed_s'], 'measurement_status': frame.get('measurement_status','valid'), 'detections': detections, 'tracks': rows}
                observations.append(record)
                output.write(json.dumps(record, allow_nan=False) + '\n')
                from hover_live import draw_vehicle_labels
                draw_vehicle_labels(image, rows, top_margin=43)
                cv2.rectangle(image, (0, 0), (width, 42), (25, 25, 25), -1)
                cv2.putText(image, f'Hover RGB | sim {frame["elapsed_s"]:.2f}s | {len(rows)} tracks | km/h | {args.speed_estimator}',
                    (15, 28), cv2.FONT_HERSHEY_SIMPLEX, .7, (255, 255, 255), 2)
                if frame.get('measurement_status','valid') != 'valid':
                    cv2.putText(image, 'SPEED UNAVAILABLE: '+frame['measurement_status'], (15,70),
                        cv2.FONT_HERSHEY_SIMPLEX,.65,(0,0,255),2)
                video.write(image)
                score = sum(r['status'] == 'valid' for r in rows)
                if score > best_preview_score:
                    cv2.imwrite(str(result_dir / 'preview.jpg'), image)
                    best_preview_score = score
                if (i+1) % 50 == 0:
                    print(f'YOLO + ByteTrack {i+1}/{len(frames)} 帧', flush=True)
    finally:
        video.release()
    # Prefer browser-compatible H.264, including the optional local bundled binary.
    ffmpeg = shutil.which('ffmpeg')
    if not ffmpeg:
        try:
            import imageio_ffmpeg
            ffmpeg = imageio_ffmpeg.get_ffmpeg_exe()
        except ImportError:
            pass
    if ffmpeg:
        converted = result_dir / 'annotated-h264.mp4'
        subprocess.run([ffmpeg, '-loglevel', 'error', '-y', '-i', str(result_dir / 'annotated.mp4'),
                        '-c:v', 'libx264', '-preset', 'fast', '-crf', '22', '-pix_fmt', 'yuv420p',
                        '-movflags', '+faststart', str(converted)], check=True)
        converted.replace(result_dir / 'annotated.mp4')
    with (result_dir / 'VISUAL_SPEED.csv').open('w') as output:
        fields = ['frame', 'sim_time_s', 'track_id', 'status', 'speed_m_s', 'speed_km_h',
                  'world_x_m', 'world_y_m', 'confidence', 'estimate_sim_time_s']
        writer = csv.DictWriter(output, fieldnames=fields)
        writer.writeheader()
        for record in observations:
            for row in record['tracks']:
                writer.writerow({'frame': record['frame'], 'sim_time_s': record['sim_time_s'],
                    **{key: row.get(key) for key in fields[2:] if not key.startswith('world_')},
                    'world_x_m': row['world_xy_m'][0], 'world_y_m': row['world_xy_m'][1]})
    # Ground truth is opened only after all visual observations are finalized.
    report = evaluate(directory, result_dir, observations)
    write_report(directory, result_dir, report)
    print(json.dumps(report['overall'], ensure_ascii=False, indent=2), flush=True)
    print(f'结果：{result_dir / "REPORT.html"}', flush=True)


def main():
    if Path(sys.executable).resolve() != PYTHON.resolve() and '--help' not in sys.argv and '-h' not in sys.argv:
        os.execv(str(PYTHON), [str(PYTHON), str(Path(__file__).resolve()), *sys.argv[1:]])
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=['all', 'capture', 'analyze', 'live'], default='all')
    parser.add_argument('--ccsp', type=Path, default=Path('/ssd/xyy/for_carla/custom_maps/ccsp'))
    parser.add_argument('--output', type=Path)
    parser.add_argument('--weights', type=Path, help='override detector; defaults to the hover or moving model for this profile')
    parser.add_argument('--seconds', type=float, default=300, help='capture duration in simulation seconds (2..3600; default: 300)')
    parser.add_argument('--cars', type=int, default=50, help='target simultaneous active vehicles (1..50; default: 50)')
    parser.add_argument('--spawn-every', type=float, default=.5, help='simulation seconds between insertion attempts (default: 0.5)')
    parser.add_argument('--seed', type=int, default=353)
    parser.add_argument('--position', choices=['overhead', 'current'], default='overhead')
    parser.add_argument('--flight-profile', choices=['hover','patrol','manual'], default='hover')
    parser.add_argument('--patrol-radius', type=float, default=10.)
    parser.add_argument('--manual-speed', type=float, default=3., help='manual flight speed cap, 0.5..6 m/s')
    parser.add_argument('--manual-vertical-speed', type=float, default=1.5, help='manual climb/descent cap, 0.2..1.5 m/s')
    parser.add_argument('--manual-horizontal-range', type=float, default=50., help='measurement envelope radius, 10..100 m; expanded values require validation')
    parser.add_argument('--manual-height-change', type=float, default=25., help='measurement envelope height change, 1..40 m; expanded values require validation')
    parser.add_argument('--patrol-speed', type=float, default=1.)
    parser.add_argument('--altitude', type=float, default=100)
    parser.add_argument('--fov', type=float, default=90)
    parser.add_argument('--resolution', type=int, default=1600)
    parser.add_argument('--imgsz', type=int, default=1280)
    parser.add_argument('--device', default='0')
    parser.add_argument('--confidence', type=float, default=.15)
    parser.add_argument('--window', type=float, default=.6)
    from hover_speed import add_speed_arguments, speed_config
    add_speed_arguments(parser)
    parser.add_argument('--analysis-name', default='vision')
    parser.add_argument('--allow-incomplete', action='store_true', help='analyze saved frames of an interrupted capture; does not mark it complete')
    parser.add_argument('--preview-port', type=int, default=8766)
    args = parser.parse_args()
    try:
        speed_config(args)
    except ValueError as exc:
        parser.error(str(exc))
    from hover_motion import Patrol
    try:
        Patrol([0,0,0],args.patrol_radius,args.patrol_speed)
    except ValueError as exc:
        parser.error(str(exc))
    from hover_manual import ManualControl, validate_envelope
    try:
        validate_envelope(args.manual_horizontal_range, args.manual_height_change)
        ManualControl('/unused', args.manual_speed, args.manual_vertical_speed)
    except ValueError as exc:
        parser.error(str(exc))
    if args.flight_profile in {'patrol','manual'} and args.position != 'overhead':
        parser.error('patrol/manual requires --position overhead')
    if args.allow_incomplete and args.mode != 'analyze':
        parser.error('--allow-incomplete is only valid with --mode analyze')
    if not 1024 <= args.preview_port <= 65535:
        parser.error('preview-port must be 1024..65535')
    if not math.isfinite(args.seconds) or not 2 <= args.seconds <= 3600 or abs(args.seconds * 20 - round(args.seconds * 20)) > 1e-6:
        parser.error('seconds must be 2..3600 in 0.05 s steps')
    if not 1 <= args.cars <= 50 or not 40 <= args.altitude <= 180 or not 30 <= args.fov <= 110:
        parser.error('cars 1..50, altitude 40..180, fov 30..110')
    if not math.isfinite(args.spawn_every) or not .5 <= args.spawn_every <= 10:
        parser.error('spawn-every must be 0.5..10 simulation seconds')
    if not 640 <= args.resolution <= 2400 or not 320 <= args.imgsz <= 2400:
        parser.error('resolution 640..2400; imgsz 320..2400')
    if not .1 <= args.confidence <= .9 or not .4 <= args.window <= 2:
        parser.error('confidence .1.. .9; window .4..2 seconds')
    if not args.analysis_name or Path(args.analysis_name).name != args.analysis_name or args.analysis_name in {'.', '..'}:
        parser.error('analysis-name must be a directory name')
    if args.mode == 'analyze' and args.output is None:
        parser.error('--mode analyze requires --output pointing to a capture')
    args.output = (args.output or ROOT / 'artifacts' / ('hover-speed-' + datetime.now().strftime('%Y%m%d-%H%M%S'))).resolve()
    if args.weights is None:
        profile=args.flight_profile
        if args.mode=='analyze':
            profile=json.loads((args.output/'capture.json').read_text()).get('flight_profile','hover')
        model='ccsp_moving_fullbox_yolo26s.pt' if profile in {'patrol','manual'} else 'ccsp_hover_fullbox_yolo26s.pt'
        args.weights=ROOT/'artifacts/vision-models'/model
    args.weights = args.weights.resolve()
    sys.path[:0] = [str(args.ccsp / 'python_api'), str(args.ccsp / 'scripts')]
    if args.mode != 'capture' and not args.weights.is_file():
        parser.error(f'Weights not found: {args.weights}')
    print(f'本次目录：{args.output}', flush=True)
    try:
        if args.mode != 'analyze':
            capture(args)
        if args.mode in {'all', 'analyze'}:
            analyze(args)
    except BaseException as exc:
        if args.output.exists():
            dump(args.output / 'failure.json', {'error': repr(exc), 'mode': args.mode})
        raise


if __name__ == '__main__':
    main()
