"""Pure longitudinal execution decisions for the single CARLA tick owner."""
import math

from .driver import idm_acceleration


def fallback_idm(speed, lane_distance, length, leader_gap=None, leader_speed=None,
                 signal='Green', desired_speed=6.0):
    """Simulator-state fallback for vehicles without a current visual command."""
    target = idm_acceleration(speed, desired_speed)
    if leader_gap is not None:
        target = min(target, idm_acceleration(speed, desired_speed, leader_gap, leader_speed))
    if signal in ('Red', 'Yellow') and lane_distance is not None:
        gap = lane_distance - length / 2
        if gap >= 0:
            target = min(target, idm_acceleration(speed, desired_speed, gap, 0.0))
        elif lane_distance > -length / 2:
            target = -3.0
    return target


def longitudinal_actuation(target_acceleration, actual_speed, desired_speed=6.0):
    """Small speed servo; returns mutually exclusive throttle and brake."""
    if not all(map(math.isfinite, (target_acceleration, actual_speed))):
        return 0.0, 1.0
    # Feed forward the target acceleration and damp excess measured speed.
    request = target_acceleration - 0.7 * max(0.0, actual_speed - desired_speed)
    if request >= 0:
        return min(0.55, request / 3.0 + 0.06), 0.0
    return 0.0, min(1.0, -request / 4.5)


def choose_command(actor_id, logical_id, latest, now, max_age_s=0.15):
    """A CAV command is usable only while the visual identity and selection agree."""
    if latest is None or now - latest['sample_sim_time_s'] > max_age_s:
        return None
    if latest['association_actor_ids'].get(logical_id) != actor_id:
        return None
    for command in latest['commands']:
        if (command['logical_vehicle_id'] == logical_id and command['mode'] == 'CAV_RULE'
                and command['control_session_id'] is not None and command['valid']):
            return command
    return None
