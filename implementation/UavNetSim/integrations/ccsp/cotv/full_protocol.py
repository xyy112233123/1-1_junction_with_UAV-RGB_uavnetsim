"""Deterministic CCSP353 route, demand and fixed-signal definitions."""
import hashlib
import json
from dataclasses import dataclass


def route_key(route):
    return (route['in_road'], route['in_lane'], route['movement'])


def route_catalog(config, lanes):
    """Choose one documented route per lane; retain alternative routes for audit."""
    by_key = {}
    alternatives = {}
    for route in config['routes']:
        key = route_key(route)
        alternatives.setdefault(key, []).append(route)
        by_key.setdefault(key, route)
    expected = {(lane.road, lane.lane, lane.movement) for lane in lanes}
    if set(by_key) != expected:
        raise ValueError(f'Route/approach mismatch: missing={expected-set(by_key)}, extra={set(by_key)-expected}')
    return by_key, alternatives


@dataclass(frozen=True)
class FixedSignal:
    order: tuple
    signal_ids: tuple
    green_s: float
    yellow_s: float
    all_red_s: float

    @classmethod
    def from_config(cls, config):
        phases = config['phases']
        groups = {f"{a['road']}:{movement}": spec['signal_id']
                  for a in config['approaches'] for movement, spec in a['movements'].items()}
        order = tuple(phases['movement_order'])
        if len(order) != 12 or set(order) != set(groups) or len(set(groups.values())) != 12:
            raise ValueError('Expected 12 unique configured movements and signals')
        durations = [float(phases[key]) for key in ('green_s', 'yellow_s', 'all_red_s')]
        if min(durations) <= 0:
            raise ValueError('Phase durations must be positive')
        return cls(order, tuple(groups[name] for name in order), *durations)

    @property
    def phase_s(self):
        return self.green_s + self.yellow_s + self.all_red_s

    @property
    def cycle_s(self):
        return len(self.order) * self.phase_s

    def at(self, elapsed_s):
        index = int(max(0., elapsed_s) // self.phase_s) % len(self.order)
        offset = max(0., elapsed_s) % self.phase_s
        stage = ('Green' if offset < self.green_s else
                 'Yellow' if offset < self.green_s + self.yellow_s else 'AllRed')
        return dict(index=index, movement=self.order[index],
                    signal_id=self.signal_ids[index], stage=stage,
                    elapsed_in_phase_s=offset)

    def states(self, elapsed_s):
        current = self.at(elapsed_s)
        return {sid: current['stage'] if sid == current['signal_id']
                and current['stage'] != 'AllRed' else 'Red' for sid in self.signal_ids}


def fixed_demand(config, lanes, seed=353, vehicles_per_lane=2, cav_ratio=.5,
                 route_variant=None):
    """The same identities, routes and arrival times feed IDM and CAV runs."""
    import random
    if not 0 <= cav_ratio <= 1 or vehicles_per_lane < 1:
        raise ValueError('Invalid demand parameters')
    routes, alternatives = route_catalog(config, lanes)
    if route_variant is not None:
        key = (3, 6, 'right')
        if not 0 <= route_variant < len(alternatives[key]):
            raise ValueError('Invalid 3/6 route variant')
        routes[key] = alternatives[key][route_variant]
    rng = random.Random(seed)
    rows = []
    for lane in sorted(lanes, key=lambda x: x.key):
        key = (lane.road, lane.lane, lane.movement)
        kinds = ['CAV'] * round(vehicles_per_lane * cav_ratio)
        kinds += ['HDV'] * (vehicles_per_lane - len(kinds))
        rng.shuffle(kinds)
        for position, kind in enumerate(kinds):
            identifier = f'{lane.road}_{lane.lane}_{position}_{seed}'
            rows.append(dict(demand_id=identifier, kind=kind,
                             logical_vehicle_id=f'cav_{identifier}' if kind == 'CAV' else None,
                             lane_key=list(lane.key), route=routes[key],
                             arrival_s=0., spawn_distance_m=18. + 14. * position))
    return rows


def continuous_demand(config, lanes, seed, horizon_s, flow_veh_h_lane,
                      cav_ratio=0.0, route_variant=None):
    """Seeded Poisson arrivals, with a manifest row for every requested vehicle.

    The generator does not discard blocked requests. The runner owns their pending
    queue until a safe spawn succeeds or the episode ends.
    """
    import random
    if horizon_s <= 0 or flow_veh_h_lane <= 0 or not 0 <= cav_ratio <= 1:
        raise ValueError('Invalid continuous demand parameters')
    routes, alternatives = route_catalog(config, lanes)
    rng = random.Random(seed)
    rows = []
    for lane in sorted(lanes, key=lambda value: value.key):
        key = (lane.road, lane.lane, lane.movement)
        available = alternatives[key]
        if route_variant is not None and key == (3, 6, 'right'):
            if not 0 <= route_variant < len(available):
                raise ValueError('Invalid 3/6 route variant')
            route = available[route_variant]
        else:
            route = routes[key]
        arrival = 0.0
        index = 0
        while True:
            arrival += rng.expovariate(flow_veh_h_lane / 3600.0)
            if arrival >= horizon_s:
                break
            identifier = f'{lane.road}_{lane.lane}_{index}_{seed}'
            kind = 'CAV' if rng.random() < cav_ratio else 'HDV'
            rows.append(dict(demand_id=identifier, kind=kind,
                logical_vehicle_id=f'cav_{identifier}' if kind == 'CAV' else None,
                lane_key=list(lane.key), route=route, arrival_s=round(arrival, 3),
                spawn_distance_m=40.0))
            index += 1
    rows.sort(key=lambda row: (row['arrival_s'], row['demand_id']))
    return rows


def demand_hash(rows):
    return hashlib.sha256(json.dumps(rows, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


def merge_release_offsets(config, lanes, spacing_s=8.0):
    """Delay secondary approach lanes when their routes join the same exit lane."""
    routes, _ = route_catalog(config, lanes)
    groups = {}
    for key, route in routes.items():
        group = (key[0], key[2], route['out_road'], route['out_lane'])
        groups.setdefault(group, []).append(key)
    offsets = {}
    for keys in groups.values():
        for rank, key in enumerate(sorted(keys, key=lambda item: item[1])):
            offsets[key] = rank * spacing_s
    return offsets
