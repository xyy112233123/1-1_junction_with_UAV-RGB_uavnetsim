"""Audit short route and 26/4→26/5 merge validation runs."""
import argparse
import json
from pathlib import Path


def audit(directory, target):
    directory = Path(directory)
    manifest = json.loads((directory/'manifest.json').read_text())
    lanes = {'right_exit': {(3, 6)}, 'merge': {(26, 4), (26, 5)}}[target]
    demand = {row['demand_id']: row for row in manifest['demand']
              if (row['route']['in_road'], row['route']['in_lane']) in lanes}
    spawned = {row['demand_id'] for row in manifest['vehicles']}
    completed = {row['demand_id'] for row in manifest['departures']}
    crossings = []
    collisions = []
    hold_ticks = 0
    early_merge_crossings = []
    for frame in (json.loads(line) for line in (directory/'frames.jsonl').open()):
        collisions.extend(frame['collisions'])
        crossings.extend(event for event in frame['crossings'] if event['demand_id'] in demand)
        phase = frame['phase_info']
        if target == 'merge' and phase and phase['movement'] == '26:straight':
            for action in frame['applied']:
                if (action['lane_key'][0], action['lane_key'][2]) == (26, 5):
                    hold_ticks += 'merge_hold' in action['safety_override_reasons']
            for event in frame['crossings']:
                if ((event['lane_key'][0], event['lane_key'][2]) == (26, 5)
                        and phase['stage'] == 'Green'
                        and phase['elapsed_in_phase_s'] < 8):
                    early_merge_crossings.append(event)
    crossed = {row['demand_id'] for row in crossings}
    checks = dict(run_completed=manifest['status'] == 'complete'
        and not manifest.get('cleanup_errors'),
        target_spawned=set(demand) <= spawned,
        target_crossed=set(demand) <= crossed,
        target_route_completed=set(demand) <= completed,
        no_collision=not collisions,
        no_red_crossing=not [row for row in crossings if row['signal_state'] == 'Red'],
        merge_hold_respected=not early_merge_crossings)
    if target == 'right_exit':
        checks['second_exit_selected'] = all(row['route']['out_road'] == 23
            and row['route']['out_lane'] == 6 for row in demand.values())
    return dict(passed=all(checks.values()), target=target, checks=checks,
        demand_ids=sorted(demand), crossings=len(crossed), completed=len(set(demand) & completed),
        merge_hold_intervention_ticks=hold_ticks,
        early_merge_crossings=early_merge_crossings,
        collisions=collisions[:20], demand_sha256=manifest['demand_sha256'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--target', choices=['right_exit', 'merge'], required=True)
    args = parser.parse_args()
    result = audit(args.directory, args.target)
    (args.directory/f'{args.target}_audit.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))
    if not result['passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
