"""Check evidence from a real CARLA fixed-signal closed-loop run."""
import argparse
import json
from collections import defaultdict
from pathlib import Path


def audit(directory):
    manifest = json.loads((directory/'manifest.json').read_text())
    frames = [json.loads(line) for line in (directory/'frames.jsonl').open()]
    vehicles = {v['actor_id']:v for v in manifest.get('vehicles', [])}
    cav_ids = {v['logical_vehicle_id'] for v in vehicles.values() if v['kind'] == 'CAV'}
    cav_actors = {aid for aid,v in vehicles.items() if v['kind'] == 'CAV'}
    cav_by_lane = defaultdict(set)
    for vehicle in vehicles.values():
        if vehicle['kind'] == 'CAV':
            cav_by_lane[tuple(vehicle['lane_key'])].add(vehicle['logical_vehicle_id'])
    events = []
    controlled = defaultdict(list)
    fallbacks = defaultdict(set)
    wrong_selection = []
    red_violations = []
    red_stops = set()
    collisions = {}
    associated = set()
    prior_observation = None
    prior_distance = {}
    for frame in frames:
        observed = frame['observed']
        if observed:
            selected = observed['selection']
            events.extend(selected['events'])
            for track_id, identity in observed['associations'].items():
                associated.add(identity['logical_vehicle_id'])
            for slot in selected['slots'].values():
                if slot['logical_id'] not in cav_ids:
                    wrong_selection.append((frame['frame'],slot))
            for fault_name in ('beacon_blackout','vision_blackout'):
                if observed['fault'] == fault_name:
                    fallbacks[fault_name].add(frame['frame'])
            if frame['signal'] == 'Red' and observed['connected_ids']:
                red_violations.append((frame['frame'],observed['connected_ids']))
        for action in frame['applied']:
            aid = action['actor_id']
            if action['mode'] == 'CAV_RULE':
                controlled[aid].append((frame['elapsed_s'], action))
                if (vehicles[aid]['logical_vehicle_id'] != action['logical_vehicle_id']
                        or action['session_id'] is None or prior_observation is None
                        or prior_observation['association_actor_ids'].get(action['logical_vehicle_id']) != aid
                        or not any(slot['logical_id'] == action['logical_vehicle_id']
                                   and slot['session_id'] == action['session_id']
                                   for slot in prior_observation['selection']['slots'].values())):
                    wrong_selection.append((frame['frame'],action))
            if frame['signal'] == 'Red' and action['distance_to_stop_m'] is not None:
                if action['distance_to_stop_m'] < -vehicles[aid]['length_m']/2:
                    red_violations.append((frame['frame'],aid))
                if (4 <= frame['elapsed_s'] < manifest['red_seconds']
                        and 0 <= action['distance_to_stop_m'] <= 30
                        and action['speed_m_s'] < .5):
                    red_stops.add(aid)
            if (frame['signal'] == 'Red' and prior_distance.get(aid) is not None
                    and action['distance_to_stop_m'] is None):
                red_violations.append((frame['frame'],aid,'left_approach_on_red'))
            prior_distance[aid] = action['distance_to_stop_m']
            if (manifest.get('injected_faults') and 5.3 <= frame['elapsed_s'] < 5.8
                    and vehicles[aid]['kind'] == 'CAV' and action['mode'] == 'CAV_RULE'):
                fallbacks['beacon_failed'].add(frame['frame'])
            if (manifest.get('injected_faults') and 7.3 <= frame['elapsed_s'] < 7.8
                    and vehicles[aid]['kind'] == 'CAV' and action['mode'] == 'CAV_RULE'):
                fallbacks['vision_failed'].add(frame['frame'])
        for collision in frame['collisions']:
            collisions[(collision['frame'],collision['actor_id'],collision['other_id'])] = collision
        if observed:
            prior_observation = observed
    selected_ids = {e['logical_vehicle_id'] for e in events if e['event'] == 'select'}
    released = {e['logical_vehicle_id'] for e in events
                if e['event'] == 'release' and e['reason'] == 'crossed_into_connector'}
    handed_off_lanes = {tuple(a['lane_key']) for index,a in enumerate(events)
        if a['event'] == 'release' and a['reason'] == 'crossed_into_connector'
        and any(b['event'] == 'select' and b['lane_key'] == a['lane_key']
                and b['logical_vehicle_id'] != a['logical_vehicle_id']
                for b in events[index+1:])}
    checks = dict(
        run_completed=manifest['status'] == 'complete' and not manifest.get('cleanup_errors'),
        frame_count=len(frames) == manifest.get('frames'),
        identity_confirmed=cav_ids <= associated,
        correct_cav_selected=cav_ids <= selected_ids and not wrong_selection,
        command_applied=all(any(a['throttle'] or a['brake'] for _,a in controlled[aid])
                            for aid in cav_actors),
        sustained_control=all(len(controlled[aid]) >= 10 for aid in cav_actors),
        red_stop=cav_actors <= red_stops,
        no_red_crossing=not red_violations,
        crossing_released=cav_ids <= released,
        no_collision=not collisions,
        beacon_fault_fallback=not manifest.get('injected_faults') or
            (bool(fallbacks['beacon_blackout']) and not fallbacks['beacon_failed']),
        vision_fault_fallback=not manifest.get('injected_faults') or
            (bool(fallbacks['vision_blackout']) and not fallbacks['vision_failed']),
        multilanes=manifest['scenario'] != 'multi' or len({tuple(v['lane_key']) for v in vehicles.values()}) >= 2,
        handoff=manifest['scenario'] != 'multi' or
            {lane for lane,ids in cav_by_lane.items() if len(ids) >= 2} <= handed_off_lanes)
    return dict(passed=all(checks.values()), checks=checks,
                selected_ids=sorted(selected_ids), released_ids=sorted(released),
                controlled_ticks={str(aid):len(actions) for aid,actions in controlled.items()},
                red_stopped_actor_ids=sorted(red_stops), red_violations=red_violations[:20],
                collisions=list(collisions.values())[:20], events=events)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    args = parser.parse_args()
    result = audit(args.run)
    (args.run/'audit.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result['checks'],indent=2))
    raise SystemExit(0 if result['passed'] else 1)


if __name__ == '__main__':
    main()
