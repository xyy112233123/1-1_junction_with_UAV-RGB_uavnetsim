"""CAV self-position beacon -> current UAV track association.

Beacon XY is consumed only here. The returned record contains identity, never
the beacon position, so policy geometry remains image-derived.
"""
import math


class CAVAssociator:
    def __init__(self, max_position_error_m=2.25, ambiguity_margin_m=0.75,
                 confirmations=3, max_time_error_s=0.06):
        self.max_error = max_position_error_m
        self.margin = ambiguity_margin_m
        self.confirmations = confirmations
        self.max_time_error = max_time_error_s
        self.pending = {}
        self.last_sample = None
        self.last_seq = {}

    def update(self, sample_sim_time_s, tracks, beacons):
        """Beacons: logical_vehicle_id, seq, sample_sim_time_s, self_xy_m.

        Caller must provide only CAV-owned beacons sampled at this image frame.
        Missing/ambiguous samples immediately revoke a confirmed mapping.
        """
        if self.last_sample is not None and sample_sim_time_s <= self.last_sample:
            raise ValueError('Association timestamps must increase')
        self.last_sample = sample_sim_time_s
        valid_beacons = []
        counts = {}
        for beacon in beacons:
            identifier = beacon.get('logical_vehicle_id')
            counts[identifier] = counts.get(identifier, 0) + 1
        next_seq = {}
        for beacon in beacons:
            identifier = beacon.get('logical_vehicle_id')
            xy = beacon.get('self_xy_m')
            stamp = beacon.get('sample_sim_time_s')
            seq = beacon.get('seq')
            if (not identifier or counts[identifier] != 1 or xy is None or len(xy) != 2
                    or not all(math.isfinite(x) for x in xy)
                    or stamp is None or abs(stamp-sample_sim_time_s) > self.max_time_error
                    or not isinstance(seq, int) or seq <= self.last_seq.get(identifier, -1)):
                continue
            next_seq[identifier] = seq
            valid_beacons.append(beacon)
        self.last_seq.update(next_seq)
        track_counts = {}
        for track in tracks:
            tid = track.get('track_id')
            track_counts[tid] = track_counts.get(tid, 0) + 1
        visual = [track for track in tracks
                  if track_counts[track.get('track_id')] == 1
                  and track.get('track_id') is not None
                  and track.get('world_xy_m') is not None
                  and len(track['world_xy_m']) == 2
                  and all(math.isfinite(value) for value in track['world_xy_m'])]
        candidates = {}
        for beacon in valid_beacons:
            identifier = beacon['logical_vehicle_id']
            distances = sorted((math.dist(beacon['self_xy_m'], track['world_xy_m']), track['track_id'])
                               for track in visual)
            if not distances or distances[0][0] > self.max_error:
                continue
            if len(distances) > 1 and distances[1][0]-distances[0][0] < self.margin:
                continue
            distance, track_id = distances[0]
            competing = sorted(math.dist(other['self_xy_m'], next(t['world_xy_m'] for t in visual
                                  if t['track_id'] == track_id)) for other in valid_beacons
                               if other['logical_vehicle_id'] != identifier)
            if competing and competing[0]-distance < self.margin:
                continue
            candidates[identifier] = (track_id, distance)
        track_claims = {}
        for identifier, (track_id, _) in candidates.items():
            track_claims.setdefault(track_id, []).append(identifier)
        candidates = {identifier: candidate for identifier, candidate in candidates.items()
                      if len(track_claims[candidate[0]]) == 1}
        current = {}
        result = {}
        for identifier, (track_id, distance) in candidates.items():
            prior = self.pending.get(identifier)
            # A detector may assign a new track ID to the same uniquely matched
            # physical CAV. Confirm identity across consecutive beacon/image
            # pairs; each pair has already passed both ambiguity checks.
            count = prior[1] + 1 if prior else 1
            current[identifier] = (track_id, count)
            if count >= self.confirmations:
                result[track_id] = dict(logical_vehicle_id=identifier, vehicle_type='CAV',
                    method='same_frame_self_position_unique', valid=True,
                    confidence=max(0., 1.-distance/self.max_error))
        self.pending = current
        return result
