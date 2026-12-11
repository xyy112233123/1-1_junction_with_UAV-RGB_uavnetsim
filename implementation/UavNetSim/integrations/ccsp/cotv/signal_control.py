"""Bounded, ordered signal actuator for the 12 CCSP353 movements."""
from dataclasses import dataclass


MERGE_TIME_SLOT_S = dict(primary_cutoff=8.0, secondary_release=13.0)


def merge_time_slot_hold(lane_key, phase, signal):
    """Separate 26/4 and 26/5 entries to their shared exit lane.

    Keep the original 8 s secondary hold as a minimum. After 8 s the primary
    approach closes, then five seconds clear the merge before the secondary
    approach opens. Both fixed and PPO signals use this actuator protection.
    """
    if (phase is None or phase['movement'] != '26:straight'
            or phase['stage'] != 'Green' or signal != 'Green'):
        return False
    lane_key = tuple(lane_key)
    elapsed = phase['elapsed_in_phase_s']
    return ((lane_key == (26, 0, 4, 'straight') and
             elapsed >= MERGE_TIME_SLOT_S['primary_cutoff']) or
            (lane_key == (26, 0, 5, 'straight') and
             elapsed < MERGE_TIME_SLOT_S['secondary_release']))


@dataclass
class SignalActuator:
    order: tuple
    signal_ids: tuple
    min_green_s: float = 10.0
    max_green_s: float = 30.0
    yellow_s: float = 3.0
    all_red_s: float = 29.0

    def __post_init__(self):
        if len(self.order) != 12 or len(self.signal_ids) != 12:
            raise ValueError('Expected 12 ordered movements')
        if not 0 < self.min_green_s <= self.max_green_s or self.yellow_s <= 0 or self.all_red_s <= 0:
            raise ValueError('Invalid signal safety timings')
        self.reset()

    def reset(self):
        self.index = 0
        self.stage = 'Green'
        self.stage_elapsed_s = 0.0
        self.switch_pending = False
        self.switches = 0

    def request(self, action):
        if action not in (0, 1):
            raise ValueError('Signal action must be 0 (hold) or 1 (switch)')
        if action == 1 and self.stage == 'Green':
            self.switch_pending = True
        return dict(requested_action=action, pending=self.switch_pending,
                    stage=self.stage, phase_index=self.index)

    def advance(self, dt):
        if dt <= 0:
            raise ValueError('dt must be positive')
        self.stage_elapsed_s += dt
        if self.stage == 'Green' and self.stage_elapsed_s + 1e-9 >= self.min_green_s:
            if self.switch_pending or self.stage_elapsed_s + 1e-9 >= self.max_green_s:
                self.stage = 'Yellow'
                self.stage_elapsed_s = 0.0
                self.switch_pending = False
        elif self.stage == 'Yellow' and self.stage_elapsed_s + 1e-9 >= self.yellow_s:
            self.stage = 'AllRed'
            self.stage_elapsed_s = 0.0
        elif self.stage == 'AllRed' and self.stage_elapsed_s + 1e-9 >= self.all_red_s:
            self.index = (self.index + 1) % 12
            self.stage = 'Green'
            self.stage_elapsed_s = 0.0
            self.switches += 1

    def at(self):
        return dict(index=self.index, movement=self.order[self.index],
                    signal_id=self.signal_ids[self.index], stage=self.stage,
                    elapsed_in_phase_s=self.stage_elapsed_s)

    def states(self):
        active = self.signal_ids[self.index]
        return {sid: self.stage if sid == active and self.stage != 'AllRed' else 'Red'
                for sid in self.signal_ids}


def signal_reward(applied, departures, collisions, crossings, tick_s=.05,
                  pending_arrived=0, terminal_unresolved=0):
    """Truth-only per-tick training reward; never part of policy observation."""
    if pending_arrived < 0 or terminal_unresolved < 0:
        raise ValueError('Demand counts must be nonnegative')
    stopped = sum(row['distance_to_stop_m'] is not None and row['speed_m_s'] < 1.0
                  for row in applied)
    red_crossings = sum(row['signal_state'] == 'Red' for row in crossings)
    return (5.0 * departures - tick_s * (stopped + pending_arrived)
            - 5.0 * terminal_unresolved
            - 100.0 * (len(collisions) + red_crossings))
