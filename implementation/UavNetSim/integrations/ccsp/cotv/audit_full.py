"""Stream a full-junction CARLA run into a demand-complete acceptance report."""
import argparse
import json
from collections import defaultdict
from pathlib import Path


def control_gap_reason(actor_id, logical_id, latest, now, release_reason=None,
                       lane_key=None):
    """Explain why choose_command could not authorize a control-zone CAV.

    The camera log cannot tell a detector miss from a track that was detected
    but never associated when neither has a logical identity. Keep that case
    under target_missing rather than claiming an identity error.
    """
    if latest is None:
        return 'no_observation_yet'
    if now - latest['observation']['sample_sim_time_s'] > .15 + 1e-8:
        return 'command_expired'
    if release_reason == 'crossed_into_connector':
        return 'normal_release'
    if lane_key is not None:
        lane_slot = latest['selection']['slots'].get(str(tuple(lane_key)))
        if lane_slot is not None and lane_slot['logical_id'] != logical_id:
            return 'waiting_for_lane_slot'
    if not latest['camera_pose_valid'] or release_reason == 'observation_invalid':
        return 'observation_invalid'
    identity_actor = latest['association_actor_ids'].get(logical_id)
    if identity_actor is not None and identity_actor != actor_id:
        return 'identity_mismatch'
    rows = [row for row in latest['observation']['vehicles']
            if row['logical_vehicle_id'] == logical_id]
    if identity_actor is None:
        return 'identity_unavailable' if rows else 'target_missing'
    if not rows:
        return 'target_missing'
    if not any(slot['logical_id'] == logical_id
               for slot in latest['selection']['slots'].values()):
        return 'observation_invalid' if not rows[0]['longitudinal_speed_valid'] else 'not_selected'
    commands = [command for command in latest['commands']
                if command['logical_vehicle_id'] == logical_id]
    if not any(command['mode'] == 'CAV_RULE' and command['control_session_id'] is not None
               and command['valid'] for command in commands):
        return ('command_invalid:' + str(commands[0].get('reason', 'unspecified'))
                if commands else 'command_missing')
    return 'unexplained'


def nearby_unassociated_track(latest, lane_key, distance_to_stop_m, tolerance_m=2.):
    """Find a plausible visual track for offline gap diagnosis only.

    Lane and longitudinal proximity cannot establish vehicle identity. This
    result must never be used to authorize a CAV command.
    """
    if latest is None or not latest['camera_pose_valid']:
        return None
    candidates = [row for row in latest['observation']['vehicles']
                  if row['logical_vehicle_id'] is None and row['lane_valid']
                  and row['distance_valid'] and row['lane_key'] == list(lane_key)
                  and abs(row['distance_to_stop_m'] - distance_to_stop_m) <= tolerance_m]
    if not candidates:
        return None
    return min(candidates, key=lambda row: abs(row['distance_to_stop_m'] - distance_to_stop_m))


def physical_handoffs(planned, crossings, selection_events, controlled_times):
    """Verify rear CAV selection and control around the lead CAV's real crossing."""
    by_lane = defaultdict(list)
    for row in planned:
        if row['kind'] == 'CAV':
            by_lane[tuple(row['lane_key'])].append(row)
    crossing_time = {row['demand_id']: row['elapsed_s'] for row in crossings}
    evidence = {}
    handed_off = set()
    for lane, rows in by_lane.items():
        if len(rows) < 2:
            continue
        lead, rear = sorted(rows, key=lambda row: row['spawn_distance_m'])[:2]
        crossed_at = crossing_time.get(lead['demand_id'])
        selects = ([event['elapsed_s'] for event in selection_events
                    if event['event'] == 'select' and tuple(event['lane_key']) == lane
                    and event['logical_vehicle_id'] == rear['logical_vehicle_id']
                    and crossed_at is not None
                    and crossed_at - 2 <= event['elapsed_s'] <= crossed_at + 5])
        control_ticks = (sum(crossed_at <= sample <= crossed_at + 10
                             for sample in controlled_times[rear['logical_vehicle_id']])
                         if crossed_at is not None else 0)
        passed = bool(selects) and control_ticks >= 10
        evidence[str(lane)] = dict(lead_crossed_at_s=crossed_at,
            rear_selected_near_crossing_s=min(selects, key=lambda t: abs(t-crossed_at))
                if selects else None,
            rear_control_ticks_after_crossing=control_ticks, passed=passed)
        if passed:
            handed_off.add(lane)
    return handed_off, evidence


def audit(directory):
    directory = Path(directory)
    manifest = json.loads((directory/'manifest.json').read_text())
    if manifest.get('scenario') != 'full':
        raise ValueError('Full-junction audit requires scenario=full')
    vehicles = {v['actor_id']: v for v in manifest.get('vehicles', [])}
    planned = manifest['demand']
    spawned = {v['demand_id'] for v in vehicles.values()}
    departed = {v['demand_id'] for v in manifest.get('departures', [])}
    waits = defaultdict(float)
    controlled_s = defaultdict(float)
    queue_integral = defaultdict(float)
    queue_peak = defaultdict(int)
    phase_stages = defaultdict(set)
    phase_errors = []
    signal_errors = []
    movement_signal_ids = {}
    phase_order = manifest['fixed_phase_order']
    phase_durations = manifest['phase_durations_s']
    phase_length = sum(phase_durations.values())
    last_phase_index = None
    covered_lanes = set()
    association_errors = []
    crossings = []
    collisions = {}
    selection_errors = []
    release_reasons = defaultdict(int)
    handoff_events = []
    controlled_times = defaultdict(list)
    slots_peak = 0
    image_count = invalid_observations = fallback_ticks = fallback_transitions = 0
    duplicate_track_drops = duplicate_track_images = 0
    eligible_cav_control_ticks = controlled_cav_control_ticks = 0
    frontline_cav_control_ticks = 0
    invalid_lane_image_samples = 0
    safety_interventions = eligible_actions = 0
    safety_reasons = defaultdict(int)
    total_frames = 0
    prior_observed = None
    last_mode_by_actor = {}
    consecutive_control_ticks = defaultdict(int)
    longest_control_ticks = defaultdict(int)
    consecutive_gap_ticks = defaultdict(int)
    longest_gap_ticks = defaultdict(int)
    control_gap_reasons = defaultdict(int)
    control_gap_by_demand_id = defaultdict(lambda: defaultdict(int))
    control_gap_examples = defaultdict(list)
    target_missing_diagnostics = defaultdict(int)
    target_missing_nearby_examples = []
    release_by_logical_id = {}
    merge_hold_eligible_ticks = merge_hold_recorded_ticks = 0
    merge_hold_crossings = []
    for frame in (json.loads(line) for line in (directory/'frames.jsonl').open()):
        total_frames += 1
        phase = frame['phase_info']
        if phase:
            phase_stages[phase['movement']].add(phase['stage'])
            index = phase['index']
            offset = phase['elapsed_in_phase_s']
            expected_stage = ('Green' if offset < phase_durations['green'] else
                              'Yellow' if offset < phase_durations['green'] + phase_durations['yellow']
                              else 'AllRed')
            if (index < 0 or index >= len(phase_order) or
                    phase['movement'] != phase_order[index] or
                    not 0 <= offset < phase_length or phase['stage'] != expected_stage or
                    last_phase_index is not None and index not in
                    (last_phase_index, (last_phase_index + 1) % len(phase_order))):
                if len(phase_errors) < 20:
                    phase_errors.append((frame['frame'], phase))
            last_phase_index = index
            previous_signal_id = movement_signal_ids.setdefault(phase['movement'], phase['signal_id'])
            if previous_signal_id != phase['signal_id'] and len(signal_errors) < 20:
                signal_errors.append((frame['frame'], 'movement_signal_changed'))
            expected_states = {sid: ('Red' if sid != phase['signal_id'] or
                                     phase['stage'] == 'AllRed' else phase['stage'])
                               for sid in frame['signal_states']}
            if phase['signal_id'] not in frame['signal_states'] or frame['signal_states'] != expected_states:
                if len(signal_errors) < 20:
                    signal_errors.append((frame['frame'], frame['signal_states']))
        observed = frame['observed']
        if observed:
            image_count += 1
            removed = max(0, observed.get('raw_visual_track_count',
                len(observed['vision_tracks'])) - len(observed['vision_tracks']))
            duplicate_track_drops += removed
            duplicate_track_images += removed > 0
            covered_lanes.update(tuple(key) for key in observed['coverage_lanes'])
            invalid_lane_image_samples += len({tuple(row['lane_key']) for row in planned}
                                              - {tuple(key) for key in observed['coverage_lanes']})
            for event in observed['selection']['events']:
                handoff_events.append(dict(event, elapsed_s=frame['elapsed_s']))
                if event['event'] == 'release':
                    release_reasons[event['reason']] += 1
            association_errors.extend((frame['frame'], error)
                                      for error in observed.get('association_errors', []))
            if not observed['camera_pose_valid']:
                invalid_observations += 1
            slots = observed['selection']['slots']
            slots_peak = max(slots_peak, len(slots))
            if len(slots) > 16:
                selection_errors.append((frame['frame'], 'too_many_slots'))
        lane_queues = defaultdict(int)
        for action in frame['applied']:
            vehicle = vehicles[action['actor_id']]
            lane = tuple(vehicle['lane_key'])
            if action['distance_to_stop_m'] is not None:
                if action['speed_m_s'] < 1.:
                    lane_queues[lane] += 1
                    waits[vehicle['demand_id']] += .05
            eligible_actions += 1
            if (vehicle['kind'] == 'CAV' and action['distance_to_stop_m'] is not None
                    and 0 <= action['distance_to_stop_m'] <= manifest['selection_m']):
                eligible_cav_control_ticks += 1
                if action['mode'] == 'CAV_RULE':
                    controlled_cav_control_ticks += 1
                    frontline_cav_control_ticks += 1
                    consecutive_gap_ticks[action['actor_id']] = 0
                elif manifest['policy'] == 'cav_rule':
                    reason = control_gap_reason(action['actor_id'], action['logical_vehicle_id'],
                                                prior_observed, frame['sim_time_s'],
                                                release_by_logical_id.get(action['logical_vehicle_id']),
                                                vehicle['lane_key'])
                    control_gap_reasons[reason] += 1
                    control_gap_by_demand_id[vehicle['demand_id']][reason] += 1
                    if reason == 'waiting_for_lane_slot':
                        consecutive_gap_ticks[action['actor_id']] = 0
                    else:
                        frontline_cav_control_ticks += 1
                        consecutive_gap_ticks[action['actor_id']] += 1
                        longest_gap_ticks[vehicle['demand_id']] = max(
                            longest_gap_ticks[vehicle['demand_id']],
                            consecutive_gap_ticks[action['actor_id']])
                    if reason == 'target_missing':
                        candidate = nearby_unassociated_track(
                            prior_observed, vehicle['lane_key'], action['distance_to_stop_m'])
                        if candidate is None:
                            target_missing_diagnostics['no_nearby_unassociated_track'] += 1
                        else:
                            target_missing_diagnostics['nearby_unassociated_track_inferred'] += 1
                            if len(target_missing_nearby_examples) < 10:
                                target_missing_nearby_examples.append(dict(
                                    frame=frame['frame'], demand_id=vehicle['demand_id'],
                                    track_id=candidate['track_id'],
                                    longitudinal_error_m=round(abs(
                                        candidate['distance_to_stop_m'] -
                                        action['distance_to_stop_m']), 3)))
                    if len(control_gap_examples[reason]) < 5:
                        control_gap_examples[reason].append(dict(
                            frame=frame['frame'], demand_id=vehicle['demand_id'],
                            distance_to_stop_m=round(action['distance_to_stop_m'], 3)))
            elif vehicle['kind'] == 'CAV':
                consecutive_gap_ticks[action['actor_id']] = 0
            if (tuple(action['lane_key']) == (26, 0, 5, 'straight') and phase
                    and phase['movement'] == '26:straight' and phase['stage'] == 'Green'
                    and phase['elapsed_in_phase_s'] < 8
                    and action['distance_to_stop_m'] is not None):
                merge_hold_eligible_ticks += 1
                if 'merge_hold' in action.get('safety_override_reasons', []):
                    merge_hold_recorded_ticks += 1
            if action.get('safety_override_reasons'):
                safety_interventions += 1
                for reason in action['safety_override_reasons']:
                    safety_reasons[reason] += 1
            if action['mode'] == 'CAV_RULE':
                controlled_times[action['logical_vehicle_id']].append(frame['elapsed_s'])
                controlled_s[vehicle['demand_id']] += .05
                consecutive_control_ticks[action['actor_id']] += 1
                longest_control_ticks[vehicle['demand_id']] = max(
                    longest_control_ticks[vehicle['demand_id']],
                    consecutive_control_ticks[action['actor_id']])
                if (manifest['policy'] != 'cav_rule' or vehicle['kind'] != 'CAV'
                        or action['logical_vehicle_id'] != vehicle['logical_vehicle_id']
                        or not prior_observed or
                        prior_observed['association_actor_ids'].get(action['logical_vehicle_id']) != action['actor_id']
                        or not any(slot['logical_id'] == action['logical_vehicle_id']
                                   and slot['session_id'] == action['session_id']
                                   for slot in prior_observed['selection']['slots'].values())):
                    selection_errors.append((frame['frame'], action['actor_id']))
            elif vehicle['kind'] == 'CAV':
                consecutive_control_ticks[action['actor_id']] = 0
                fallback_ticks += 1
                if last_mode_by_actor.get(action['actor_id']) == 'CAV_RULE':
                    fallback_transitions += 1
            last_mode_by_actor[action['actor_id']] = action['mode']
        for lane, count in lane_queues.items():
            queue_integral[lane] += count * .05
            queue_peak[lane] = max(queue_peak[lane], count)
        for event in frame.get('crossings', []):
            crossings.append(event)
            if (tuple(event['lane_key']) == (26, 0, 5, 'straight') and phase
                    and phase['movement'] == '26:straight' and phase['stage'] == 'Green'
                    and phase['elapsed_in_phase_s'] < 8):
                merge_hold_crossings.append(event)
        for collision in frame['collisions']:
            collisions[(collision['frame'], collision['actor_id'], collision['other_id'])] = collision
        if observed:
            for event in observed['selection']['events']:
                if event['event'] == 'release':
                    release_by_logical_id[event['logical_vehicle_id']] = event['reason']
                elif event['event'] == 'select':
                    release_by_logical_id.pop(event['logical_vehicle_id'], None)
            prior_observed = observed
    lane_keys = {tuple(row['lane_key']) for row in planned}
    if len(set(movement_signal_ids.values())) != len(phase_order):
        signal_errors.append(('all', 'signal_ids_not_unique'))
    vehicle_signal_errors = []
    for frame in (json.loads(line) for line in (directory/'frames.jsonl').open()):
        for action in frame['applied']:
            lane = vehicles[action['actor_id']]['lane_key']
            movement = f'{lane[0]}:{lane[3]}'
            signal_id = movement_signal_ids.get(movement)
            if (signal_id is None or action['signal_state'] != frame['signal_states'].get(signal_id)):
                if len(vehicle_signal_errors) < 20:
                    vehicle_signal_errors.append((frame['frame'], action['actor_id']))
        for crossing in frame['crossings']:
            lane = crossing['lane_key']
            signal_id = movement_signal_ids.get(f'{lane[0]}:{lane[3]}')
            if (signal_id is None or crossing['signal_state'] != frame['signal_states'].get(signal_id)):
                if len(vehicle_signal_errors) < 20:
                    vehicle_signal_errors.append((frame['frame'], crossing['actor_id'], 'crossing'))
    cav_demand_ids = {row['demand_id'] for row in planned if row['kind'] == 'CAV'}
    cav_ids_by_lane = defaultdict(set)
    for row in planned:
        if row['kind'] == 'CAV':
            cav_ids_by_lane[tuple(row['lane_key'])].add(row['logical_vehicle_id'])
    release_reason_handoffs = {tuple(release['lane_key']) for i, release in enumerate(handoff_events)
                  if release['event'] == 'release' and release['reason'] == 'crossed_into_connector'
                  and any(select['event'] == 'select' and select['lane_key'] == release['lane_key']
                          and select['logical_vehicle_id'] != release['logical_vehicle_id']
                          for select in handoff_events[i+1:])}
    handed_off, handoff_evidence = physical_handoffs(
        planned, crossings, handoff_events, controlled_times)
    handoff_expected = {lane for lane, ids in cav_ids_by_lane.items() if len(ids) >= 2}
    crossed_ids = {event['demand_id'] for event in crossings}
    red_crossings = [e for e in crossings if e['signal_state'] == 'Red']
    unspawned = sorted({row['demand_id'] for row in planned} - spawned)
    unfinished = sorted(spawned - departed)
    missing_crossings = sorted(spawned - crossed_ids)
    phase_complete = (len(phase_stages) == len(phase_order) == 12 and
                      all(stages == {'Green','Yellow','AllRed'}
                          for stages in phase_stages.values()) and
                      total_frames == round(manifest['seconds'] / manifest['tick_s']) and
                      manifest['seconds'] >= len(phase_order) * phase_length)
    checks = dict(run_completed=manifest['status'] == 'complete' and not manifest.get('cleanup_errors'),
                  full_cycle=phase_complete,
                  phase_sequence_correct=not phase_errors,
                  signal_states_correct=not signal_errors,
                  vehicle_signals_correct=not vehicle_signal_errors,
                  all_16_lanes_spawned=len(lane_keys) == 16 and not unspawned,
                  all_16_lanes_covered=lane_keys <= covered_lanes,
                  all_routes_crossed=not missing_crossings,
                  all_routes_finished=not unfinished,
                  no_red_crossing=not red_crossings,
                  no_collision=not collisions,
                  merge_hold_respected=not merge_hold_crossings,
                  no_identity_error=not association_errors,
                  correct_control=not selection_errors,
                  all_cavs_controlled=(manifest['policy'] == 'idm' or
                                       cav_demand_ids <= set(controlled_s)),
                  sustained_control=(manifest['policy'] == 'idm' or
                      all(longest_control_ticks[demand_id] >= 10 for demand_id in cav_demand_ids)),
                  handoff=handoff_expected <= handed_off if manifest['policy'] == 'cav_rule' else True,
                  policy_exercised=(manifest['policy'] == 'idm' and not controlled_s or
                                    manifest['policy'] == 'cav_rule' and bool(controlled_s)))
    metrics = dict(planned=len(planned), spawned=len(spawned), unspawned=unspawned,
                   unfinished=unfinished, crossed=len(crossed_ids), completed=len(departed),
                   throughput_veh_per_hour=len(departed) * 3600 / manifest['seconds'],
                   waiting_total_vehicle_s=round(sum(waits.values()), 3),
                   waiting_mean_per_planned_vehicle_s=round(sum(waits.values())/len(planned), 3),
                   waiting_by_demand_id=dict(waits),
                   queue_peak_by_lane={str(k):v for k,v in queue_peak.items()},
                   queue_mean_by_lane={str(k):round(queue_integral[k]/manifest['seconds'], 3)
                                       for k in lane_keys},
                   controlled_s_by_demand_id=dict(controlled_s),
                   longest_control_ticks_by_demand_id=dict(longest_control_ticks),
                   total_controlled_s=round(sum(controlled_s.values()), 3),
                   fallback_cav_vehicle_ticks=fallback_ticks,
                   eligible_cav_control_ticks=eligible_cav_control_ticks,
                   controlled_cav_control_ticks=controlled_cav_control_ticks,
                   cav_control_zone_share=(controlled_cav_control_ticks / eligible_cav_control_ticks
                                           if eligible_cav_control_ticks else None),
                   cav_frontline_control_share=(controlled_cav_control_ticks /
                       frontline_cav_control_ticks if frontline_cav_control_ticks else None),
                   frontline_cav_control_ticks=frontline_cav_control_ticks,
                   cav_control_to_idm_transitions=fallback_transitions,
                   cav_control_gap_reasons=dict(control_gap_reasons),
                   target_missing_diagnostics=dict(target_missing_diagnostics),
                   target_missing_nearby_examples=target_missing_nearby_examples,
                   longest_control_gap_s_by_demand_id={key:round(value*.05, 3)
                       for key,value in longest_gap_ticks.items()},
                   cav_control_gap_by_demand_id={key: dict(value)
                       for key, value in control_gap_by_demand_id.items()},
                   cav_control_gap_examples=dict(control_gap_examples),
                   selection_release_reasons=dict(release_reasons),
                   merge_hold_eligible_vehicle_ticks=merge_hold_eligible_ticks,
                   merge_hold_intervention_vehicle_ticks=merge_hold_recorded_ticks,
                   merge_hold_early_crossings=merge_hold_crossings[:20],
                   image_count=image_count, missing_image_ticks=total_frames-image_count,
                   duplicate_track_drops=duplicate_track_drops,
                   duplicate_track_images=duplicate_track_images,
                   invalid_observation_count=invalid_observations,
                   invalid_lane_image_samples=invalid_lane_image_samples,
                   total_lane_image_samples=image_count*len(lane_keys),
                   association_error_count=len(association_errors),
                   safety_intervention_vehicle_ticks=safety_interventions,
                   safety_eligible_vehicle_ticks=eligible_actions,
                   safety_intervention_reason_counts=dict(safety_reasons),
                   safety_intervention_ratio=(safety_interventions/eligible_actions if eligible_actions else None),
                   peak_simultaneous_control_slots=slots_peak)
    metrics['handoff_lanes'] = [list(lane) for lane in sorted(handed_off)]
    metrics['handoff_release_reason_lanes'] = [list(lane)
        for lane in sorted(release_reason_handoffs)]
    metrics['handoff_evidence_by_lane'] = handoff_evidence
    metrics['handoff_missing_lanes'] = [list(lane) for lane in sorted(handoff_expected - handed_off)]
    readiness = dict(min_frontline_share=.95, max_single_fallback_s=1.0,
        observed_frontline_share=metrics['cav_frontline_control_share'],
        observed_max_single_fallback_s=round(max(longest_gap_ticks.values(), default=0)*.05, 3),
        all_expected_handoffs=len(handoff_expected) == 16 and checks['handoff'])
    readiness['cav_ppo_ready'] = (manifest['policy'] == 'cav_rule' and all(checks.values())
        and readiness['observed_frontline_share'] is not None
        and readiness['observed_frontline_share'] >= readiness['min_frontline_share']
        and readiness['observed_max_single_fallback_s'] <= readiness['max_single_fallback_s']
        and readiness['all_expected_handoffs'])
    return dict(passed=all(checks.values()), checks=checks, metrics=metrics,
                training_readiness=readiness,
                phase_stages={key:sorted(value) for key,value in phase_stages.items()},
                red_crossings=red_crossings[:20], collisions=list(collisions.values())[:20],
                phase_errors=phase_errors, signal_errors=signal_errors,
                vehicle_signal_errors=vehicle_signal_errors,
                association_errors=association_errors[:20], selection_errors=selection_errors[:20],
                frames=total_frames, demand_sha256=manifest['demand_sha256'])


def compare(idm_dir, cav_dir):
    reports = [audit(Path(path)) for path in (idm_dir, cav_dir)]
    manifests = [json.loads((Path(path)/'manifest.json').read_text()) for path in (idm_dir, cav_dir)]
    if [m['policy'] for m in manifests] != ['idm','cav_rule']:
        raise ValueError('Pass IDM baseline first, CAV rule run second')
    if manifests[0]['demand_sha256'] != manifests[1]['demand_sha256']:
        raise ValueError('Demand manifests differ')
    keys = ('completed','throughput_veh_per_hour','waiting_total_vehicle_s',
            'waiting_mean_per_planned_vehicle_s','total_controlled_s','safety_intervention_ratio')
    return dict(demand_sha256=manifests[0]['demand_sha256'],
                idm=reports[0], cav_rule=reports[1],
                delta_cav_minus_idm={key:reports[1]['metrics'][key]-reports[0]['metrics'][key]
                                     for key in keys},
                passed=all(report['passed'] for report in reports))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', type=Path, nargs='+')
    args = parser.parse_args()
    if len(args.runs) not in (1, 2):
        parser.error('Pass one run for audit or two runs for paired comparison')
    report = audit(args.runs[0]) if len(args.runs) == 1 else compare(*args.runs)
    name = 'audit.json' if len(args.runs) == 1 else 'comparison.json'
    (args.runs[-1]/name).write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report['checks'] if len(args.runs) == 1 else report['delta_cav_minus_idm'], indent=2))
    raise SystemExit(0 if report['passed'] else 1)


if __name__ == '__main__':
    main()
