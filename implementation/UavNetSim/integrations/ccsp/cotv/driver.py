"""Longitudinal no-learning control targets for a separately owned executor."""
import math


def idm_acceleration(speed_m_s, desired_speed_m_s, gap_m=None, leader_speed_m_s=None,
                     time_headway_s=1.5, minimum_gap_m=2.0, comfortable_accel_m_s2=1.5,
                     comfortable_brake_m_s2=2.0):
    if speed_m_s < 0 or desired_speed_m_s <= 0:
        raise ValueError('Invalid speeds for IDM')
    free = 1 - (speed_m_s / desired_speed_m_s) ** 4
    if gap_m is None:
        return max(-3.0, min(3.0, comfortable_accel_m_s2 * free))
    if leader_speed_m_s is None:
        raise ValueError('Leader speed required with finite gap')
    closing = speed_m_s - leader_speed_m_s
    desired_gap = minimum_gap_m + max(0.0, speed_m_s * time_headway_s +
        speed_m_s * closing / (2 * math.sqrt(comfortable_accel_m_s2 * comfortable_brake_m_s2)))
    target = comfortable_accel_m_s2 * (free - (desired_gap / max(gap_m, 0.1)) ** 2)
    return max(-3.0, min(3.0, target))


def fixed_signal_target(vehicle, leader, signal_state, desired_speed_m_s=12.0):
    """IDM target; a red stop line is a stationary leader at vehicle front."""
    if signal_state not in ('Red', 'Yellow', 'Green'):
        return None, 'invalid_signal'
    if not vehicle['longitudinal_speed_valid']:
        return None, 'invalid_speed'
    speed = vehicle['longitudinal_speed_m_s']
    constraints = []
    if leader is not None:
        if not vehicle['net_gap_valid'] or not leader['longitudinal_speed_valid']:
            return None, 'invalid_leader'
        constraints.append((vehicle['net_gap_m'], leader['longitudinal_speed_m_s']))
    if signal_state in ('Red', 'Yellow') and vehicle['distance_valid']:
        stop_gap = vehicle['distance_to_stop_m'] - vehicle['length_est_m'] / 2
        if stop_gap >= 0:
            constraints.append((stop_gap, 0.0))
    target = idm_acceleration(speed, desired_speed_m_s)
    for gap, leader_speed in constraints:
        target = min(target, idm_acceleration(speed, desired_speed_m_s, gap, leader_speed))
    return target, 'idm_fixed_signal'


class NoLearningController:
    """Emit target accelerations; CARLA throttle/brake/steering require a separate executor."""
    def __init__(self, lanes):
        from .selector import LaneSelector
        self.selector = LaneSelector(lanes)
        self.lanes = {lane.key: lane for lane in lanes}

    def step(self, observation, signal_states, connected_ids=()):
        selection = self.selector.update(observation, connected_ids)
        rows = {r['track_id']: r for r in observation['vehicles']}
        covered = {r['lane_key'] for r in observation['lanes'] if r['coverage_valid']}
        active = {slot['logical_id']: (slot['session_id'], key)
                  for key, slot in selection['slots'].items()}
        commands = []
        for row in observation['vehicles']:
            reserved = active.get(row['logical_vehicle_id'])
            session = reserved[0] if reserved and reserved[1] == row['lane_key'] else None
            if (not row['in_observation_zone'] and session is None) or row['lane_key'] not in covered:
                continue
            lane = self.lanes[row['lane_key']]
            leader = rows.get(row['leader_track_id']) if row['leader_exists'] else None
            target, reason = fixed_signal_target(row, leader, signal_states.get(lane.signal_id, 'Unknown'))
            commands.append(dict(track_id=row['track_id'], logical_vehicle_id=row['logical_vehicle_id'],
                lane_key=row['lane_key'], control_session_id=session,
                mode='CAV_RULE' if session is not None else 'IDM',
                target_acceleration_m_s2=target, valid=target is not None, reason=reason))
        return dict(selection=selection, commands=commands)
