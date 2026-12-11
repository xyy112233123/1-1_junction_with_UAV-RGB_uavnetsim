"""One persistent CAV control session per incoming lane."""
from dataclasses import dataclass


@dataclass
class Slot:
    logical_id: str
    track_id: int
    session_id: int


class LaneSelector:
    def __init__(self, lanes):
        self.lanes = {lane.key: lane for lane in lanes}
        self.slots = {}
        self.next_session = 1

    def update(self, observation, connected_ids=()):
        """connected_ids: owned CAVs physically confirmed on the connector.

        Crossing alone cannot confirm connector entry. Keep the lane reservation
        during visual gaps so a rear CAV cannot take the slot before the lead
        enters its connector. Command validity is checked separately each image.
        """
        connected_ids = set(connected_ids)
        rows = {r['logical_vehicle_id']: r for r in observation['vehicles']
                if r['association_valid'] and r['vehicle_type'] == 'CAV'}
        covered = {r['lane_key'] for r in observation['lanes'] if r['coverage_valid']}
        events = []
        for key, slot in list(self.slots.items()):
            if slot.logical_id in connected_ids:
                events.append(dict(event='release', lane_key=key, logical_vehicle_id=slot.logical_id,
                                   session_id=slot.session_id, reason='crossed_into_connector'))
                del self.slots[key]
        for key, lane in self.lanes.items():
            if key in self.slots or key not in covered:
                continue
            candidates = [row for row in rows.values() if row['lane_key'] == key
                          and row['logical_vehicle_id'] not in connected_ids
                          and row['distance_valid']
                          and 0 <= row['distance_to_stop_m'] <= lane.control_m
                          and not any(slot.logical_id == row['logical_vehicle_id']
                                      for slot in self.slots.values())]
            if not candidates:
                continue
            selected = min(candidates, key=lambda row: row['distance_to_stop_m'])
            if not selected['longitudinal_speed_valid']:
                continue
            slot = Slot(selected['logical_vehicle_id'], selected['track_id'], self.next_session)
            self.next_session += 1
            self.slots[key] = slot
            events.append(dict(event='select', lane_key=key, logical_vehicle_id=slot.logical_id,
                               session_id=slot.session_id))
        return dict(slots={key: vars(slot).copy() for key, slot in self.slots.items()}, events=events)
