"""Gym style signal environment backed by the existing CARLA tick owner.

The worker pauses at each decision boundary. Only UAV observation fields enter
the policy vector; simulator state is used solely for the reward and audit.
"""
from pathlib import Path
from queue import Queue
from threading import Thread
from types import SimpleNamespace

from .run_carla import EpisodeCancelled, ROOT, run


def encode_observation(event, lane_keys):
    observed = event.get('observation')
    fresh = (observed is not None and event['sim_time_s'] -
             observed['sample_sim_time_s'] <= 0.5)
    lane_rows = {tuple(row['lane_key']): row for row in observed['lanes']} if fresh else {}
    speeds = {}
    if fresh:
        for vehicle in observed['vehicles']:
            key = tuple(vehicle['lane_key']) if vehicle['lane_key'] else None
            if key is not None and vehicle['speed_valid']:
                speeds.setdefault(key, []).append(vehicle['speed_m_s'])
    vector = []
    for key in lane_keys:
        row = lane_rows.get(key, {})
        covered = bool(row.get('coverage_valid'))
        count_valid = covered and bool(row.get('count_valid'))
        queue_valid = covered and bool(row.get('queue_valid'))
        samples = speeds.get(key, [])
        vector.extend((
            min(1., (row['vehicle_count'] or 0) / 10.) if count_valid else 0.,
            min(1., (row['queue_count'] or 0) / 10.) if queue_valid else 0.,
            min(1., sum(samples) / len(samples) / 15.) if samples and covered else 0.,
            float(count_valid), float(queue_valid), float(bool(samples) and covered)))
    phase = event['phase']
    vector.extend(float(i == phase['index']) for i in range(12))
    vector.extend(float(phase['stage'] == name) for name in ('Green', 'Yellow', 'AllRed'))
    vector.extend((min(1., phase['elapsed_in_phase_s'] / 30.),
                   float(fresh and any(row.get('coverage_valid')
                       for row in lane_rows.values()))))
    return vector


class _Bridge:
    def __init__(self):
        self.events = Queue()
        self.actions = Queue()

    def exchange(self, event):
        self.events.put(event)
        action = self.actions.get()
        if action is None:
            raise EpisodeCancelled()
        return action

    def publish(self, event):
        self.events.put(event)


class SignalEnv:
    action_count = 2
    observation_size = 16 * 6 + 12 + 3 + 2

    def __init__(self, output_dir, seconds=90., flow_veh_h_lane=240., cav_ratio=0.,
                 decision_interval_s=1., resolution=1920, imgsz=1920, device='0',
                 min_green_s=10., max_green_s=30., all_red_s=29., inject_faults=False,
                 signal_policy_label='external_actions'):
        if not 0 <= cav_ratio <= 1 or seconds <= 0 or decision_interval_s <= 0:
            raise ValueError('Invalid episode settings')
        from .full_protocol import FixedSignal
        from .map_adapter import load_lanes
        import json
        config_dir = Path('/ssd/xyy/for_carla/custom_maps/ccsp')
        self.config = json.loads((config_dir/'runtime/junction353.json').read_text())
        self.lanes = load_lanes(config_dir/'runtime/junction353.json',
                                config_dir/'source/baidutest2test.xodr')
        self.lane_keys = tuple(lane.key for lane in self.lanes)
        fixed = FixedSignal.from_config(self.config)
        if abs(all_red_s - fixed.all_red_s) > 1e-6:
            raise ValueError('All-red differs from the fixed baseline; review before comparing policies')
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.settings = dict(seconds=seconds, flow_veh_h_lane=flow_veh_h_lane,
            cav_ratio=cav_ratio, decision_interval_s=decision_interval_s,
            resolution=resolution, imgsz=imgsz, device=device,
            min_green_s=min_green_s, max_green_s=max_green_s,
            inject_faults=inject_faults, signal_policy_label=signal_policy_label)
        self.episode = 0
        self.thread = None
        self.bridge = None
        self.done = True
        self.total_reward = 0.0

    def reset(self, seed, flow_veh_h_lane=None):
        if self.thread is not None:
            if not self.done:
                self.close()
            else:
                self.thread.join(timeout=120)
                if self.thread.is_alive():
                    raise RuntimeError('Previous CARLA episode did not clean up')
        self.episode += 1
        self.done = False
        self.total_reward = 0.0
        self.bridge = _Bridge()
        output = self.output_dir / f'episode_{self.episode:03d}_seed_{seed}'
        config = dict(self.settings)
        args = SimpleNamespace(host='127.0.0.1', port=2000, scenario='full',
            policy='idm', seed=seed, demand_mode='continuous',
            vehicles_per_lane=2, route_variant=None, red_seconds=12.,
            smoke_movement=None, smoke_warmup_s=0., altitude=100.,
            fov=90., weights=ROOT/'artifacts/vision-models/ccsp_hover_fullbox_yolo26s.pt',
            confidence=.15, window=.6, output=output,
            speed_estimator='regression', kalman_position_std=.2,
            kalman_acceleration_std=4., all_red_s=29., **config)
        if flow_veh_h_lane is not None:
            args.flow_veh_h_lane = flow_veh_h_lane

        def worker():
            try:
                run(args, self.bridge)
            except BaseException as exc:
                self.bridge.publish(exc)

        self.thread = Thread(target=worker, name='ccsp-carla-tick-owner', daemon=True)
        self.thread.start()
        event = self.bridge.events.get()
        if isinstance(event, BaseException):
            self.done = True
            self.thread.join(timeout=120)
            raise event
        return encode_observation(event, self.lane_keys), dict(output=str(output), **event)

    def step(self, action):
        if self.done or self.bridge is None:
            raise RuntimeError('Call reset before step')
        if action not in (0, 1):
            raise ValueError('Action must be 0 or 1')
        self.bridge.actions.put(action)
        event = self.bridge.events.get()
        if isinstance(event, BaseException):
            self.done = True
            self.thread.join(timeout=120)
            raise event
        self.total_reward += event['reward']
        self.done = event['done']
        info = {key: value for key, value in event.items() if key != 'observation'}
        info['episode_reward'] = self.total_reward
        return encode_observation(event, self.lane_keys), event['reward'], self.done, info

    def close(self):
        if self.thread is not None and self.thread.is_alive():
            if not self.done:
                self.bridge.actions.put(None)
            self.thread.join(timeout=120)
            if self.thread.is_alive():
                raise RuntimeError('CARLA worker failed to clean up')
        self.done = True

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
