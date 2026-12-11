"""Safety and demand accounting for partial, continuously arriving episodes."""
import argparse
import json
from collections import Counter
from pathlib import Path


def read_frames(directory):
    with (directory/'frames.jsonl').open() as stream:
        for line in stream:
            yield json.loads(line)


def audit(directory):
    directory = Path(directory)
    manifest = json.loads((directory/'manifest.json').read_text())
    planned = {row['demand_id'] for row in manifest['demand']}
    spawned = {row['demand_id'] for row in manifest['vehicles']}
    departed = {row['demand_id'] for row in manifest['departures']}
    crossings = []
    collisions = []
    stages = Counter()
    invalid_lanes = 0
    image_count = 0
    waiting_s = 0.0
    pending_waiting_s = 0.0
    pending_peak = 0
    logged_reward = 0.0
    reward_frames = 0
    terminal_unresolved_logged = 0
    phase_indices = set()
    cycle_wraps = 0
    phase_errors = []
    timing_errors = []
    last_index = None
    segment = None
    segment_ticks = 0
    frame_count = 0
    for frame in read_frames(directory):
        frame_count += 1
        phase = frame['phase_info']
        if phase:
            stages[phase['stage']] += 1
            index = phase['index']
            phase_indices.add(index)
            if last_index == 11 and index == 0:
                cycle_wraps += 1
            current_segment = (index, phase['stage'])
            if segment is not None and current_segment != segment:
                duration = segment_ticks * manifest['tick_s']
                constraints = manifest.get('phase_constraints_s')
                if constraints:
                    # A stage may switch on the next logged physics tick when
                    # accumulated floating-point time lands just below its
                    # boundary. This can add one tick, never shorten green.
                    expected = (constraints['min_green'] - 1e-8 <= duration <=
                        constraints['max_green'] + manifest['tick_s'] + 1e-8
                        if segment[1] == 'Green' else
                        abs(duration - constraints['yellow' if segment[1] == 'Yellow'
                                                     else 'all_red']) <= manifest['tick_s'] + 1e-8)
                    if not expected:
                        timing_errors.append(dict(segment=segment, duration_s=duration))
                segment_ticks = 0
            segment = current_segment
            segment_ticks += 1
            if last_index is not None and index not in (last_index, (last_index + 1) % 12):
                phase_errors.append(frame['frame'])
            last_index = index
            expected = {sid: (phase['stage'] if sid == phase['signal_id']
                and phase['stage'] != 'AllRed' else 'Red') for sid in frame['signal_states']}
            if frame['signal_states'] != expected:
                phase_errors.append(frame['frame'])
        crossings.extend(frame['crossings'])
        collisions.extend(frame['collisions'])
        waiting_s += manifest['tick_s'] * sum(row['distance_to_stop_m'] is not None
            and row['speed_m_s'] < 1.0 for row in frame['applied'])
        pending = frame.get('pending_arrived', 0)
        pending_waiting_s += manifest['tick_s'] * pending
        pending_peak = max(pending_peak, pending)
        if 'tick_reward' in frame:
            logged_reward += frame['tick_reward']
            reward_frames += 1
        terminal_unresolved_logged += frame.get('terminal_unresolved', 0)
        if frame['observed']:
            image_count += 1
            invalid_lanes += sum(not row['coverage_valid']
                for row in frame['observed']['observation']['lanes'])
    unspawned = sorted(planned - spawned)
    unfinished = sorted(spawned - departed)
    red_crossings = [row for row in crossings if row['signal_state'] == 'Red']
    unique_collision_pairs = {tuple(sorted((row['actor_id'], row['other_id'])))
                              for row in collisions}
    unresolved = len(unspawned) + len(unfinished)
    reward = (5 * len(departed) - waiting_s - pending_waiting_s
              - 5 * unresolved - 100 * (len(collisions) + len(red_crossings)))
    checks = dict(run_completed=manifest['status'] == 'complete'
        and not manifest.get('cleanup_errors'),
        demand_accounted=spawned <= planned and departed <= spawned
        and set(manifest.get('pending_demand_ids', [])) == set(unspawned),
        ordered_phases=not phase_errors,
        phase_safety_timings=not timing_errors,
        no_collision=not collisions,
        no_red_crossing=not red_crossings,
        images_received=image_count > 0,
        all_phases_if_long=manifest['seconds'] < 1800 or
            len(phase_indices) == 12 and cycle_wraps >= 2,
        reward_reconciled=reward_frames == 0 or
            reward_frames == frame_count and abs(logged_reward - reward) < .001
            and terminal_unresolved_logged == unresolved)
    return dict(passed=all(checks.values()), checks=checks,
        metrics=dict(planned=len(planned), spawned=len(spawned),
            completed=len(departed), unspawned_count=len(unspawned),
            unfinished_count=len(unfinished), unspawned=unspawned,
            unfinished=unfinished,
            collision_count=len(collisions),
            unique_collision_pairs=len(unique_collision_pairs),
            red_crossing_count=len(red_crossings),
            red_crossings=red_crossings[:20], collisions=collisions[:20],
            image_count=image_count, invalid_lane_image_samples=invalid_lanes,
            phase_stage_ticks=dict(stages), frames=frame_count,
            phase_indices=sorted(phase_indices), cycle_wraps=cycle_wraps,
            waiting_total_vehicle_s=round(waiting_s, 3),
            pending_waiting_vehicle_s=round(pending_waiting_s, 3),
            pending_peak=pending_peak, terminal_unresolved=unresolved,
            reward=round(reward, 3),
            logged_reward=round(logged_reward, 3) if reward_frames else None),
        timing_errors=timing_errors[:20],
        demand_sha256=manifest['demand_sha256'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    result = audit(args.directory)
    (args.directory/'audit.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result['checks'], indent=2))
    if not result['passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
