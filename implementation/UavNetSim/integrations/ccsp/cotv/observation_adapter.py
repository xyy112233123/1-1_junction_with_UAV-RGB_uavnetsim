"""Turn existing image tracks into explicit, masked control fields."""
import math
from collections import defaultdict

from .map_adapter import match_lane


def collapse_duplicate_tracks(tracks, lanes, max_center_distance_m=3.2,
                              tiny_box_distance_m=5.5, tiny_box_area_ratio=.15):
    """Remove physically too-close visual tracks in one lane.

    Uses only image-derived boxes and positions. Two cars of the declared 4.7 m
    length cannot have centers within 3.2 m. A much smaller box within 5.5 m
    of a same-lane car is also an image artifact: on the overhead camera, cars
    separated by that distance have nearly identical apparent scale.
    Prefer the larger image box: in the recorded 26/5 duplicate pairs this
    had the smaller stop-line projection error even while its speed warmed up.
    """
    kept = []
    for track in sorted(tracks, key=lambda row: (
            ((row['bbox'][2] - row['bbox'][0]) *
             (row['bbox'][3] - row['bbox'][1])) if row.get('bbox') else 0.,
            row.get('status') == 'valid', row.get('sample_count', 0),
            row.get('confidence', 0.)), reverse=True):
        xy = track.get('world_xy_m')
        box = track.get('bbox')
        lane_match = match_lane(lanes, xy) if xy is not None else None
        duplicate = False
        for prior in kept:
            other_xy = prior.get('world_xy_m')
            other_box = prior.get('bbox')
            other_lane = match_lane(lanes, other_xy) if other_xy is not None else None
            if (lane_match is None or other_lane is None or box is None or other_box is None
                    or lane_match[0].key != other_lane[0].key):
                continue
            distance = math.dist(xy, other_xy)
            area = (box[2] - box[0]) * (box[3] - box[1])
            other_area = (other_box[2] - other_box[0]) * (other_box[3] - other_box[1])
            if not (distance < max_center_distance_m or
                    (distance < tiny_box_distance_m and
                     area <= tiny_box_area_ratio * other_area)):
                continue
            # Road-plane centers this close, or grossly mismatched image scales
            # at close range, cannot be two declared vehicles in one lane.
            duplicate = True
            break
        if not duplicate:
            kept.append(track)
    return kept


class ObservationAdapter:
    def __init__(self, lanes, vehicle_length_m=4.7, queue_speed_m_s=1.0):
        self.lanes = tuple(lanes)
        self.length_m = vehicle_length_m  # Declared estimate; no HDV actor dimensions.
        self.queue_speed_m_s = queue_speed_m_s
        self.previous_speed = {}
        self.last_sample_sim_time_s = None

    def update(self, sample_sim_time_s, tracks, associations=None, coverage=None,
               measurement_valid=True):
        """Associations are externally verified track_id -> (logical_id, CAV/HDV).

        coverage is a set of fully observable lane keys. Unknown coverage is invalid,
        even when no vehicles are detected. No CARLA actor values enter this method.
        """
        associations = associations or {}
        coverage = set(coverage or ())
        if (self.last_sample_sim_time_s is not None
                and sample_sim_time_s <= self.last_sample_sim_time_s):
            raise ValueError('Control observation timestamps must strictly increase')
        self.last_sample_sim_time_s = sample_sim_time_s
        vehicles = []
        seen = set()
        for track in tracks:
            tid = track['track_id']
            seen.add(tid)
            xy = track.get('world_xy_m')
            match = match_lane(self.lanes, xy) if xy is not None else None
            lane, distance = match if match else (None, None)
            speed = track.get('speed_m_s')
            speed_valid = (measurement_valid and track.get('status') == 'valid' and speed is not None
                           and math.isfinite(speed) and speed >= 0)
            velocity_xy = track.get('velocity_xy_m_s')
            long_speed = None
            if speed_valid and lane is not None and velocity_xy is not None and len(velocity_xy) == 2:
                projected = velocity_xy[0] * lane.forward[0] + velocity_xy[1] * lane.forward[1]
                if math.isfinite(projected) and projected >= -0.5:
                    long_speed = max(0.0, projected)
            accel, accel_valid = None, False
            previous = self.previous_speed.get(tid)
            if long_speed is not None and previous is not None:
                dt = sample_sim_time_s - previous[0]
                if 0.19 <= dt <= 0.5 and previous[2] == (lane.key if lane else None):
                    estimate = (long_speed - previous[1]) / dt
                    if abs(estimate) <= 8.0:
                        accel, accel_valid = estimate, True
            if long_speed is not None:
                if previous is None or sample_sim_time_s - previous[0] >= 0.19:
                    self.previous_speed[tid] = (sample_sim_time_s, long_speed, lane.key)
            else:
                self.previous_speed.pop(tid, None)
            associated = associations.get(tid)
            if isinstance(associated, dict):
                logical_id = associated.get('logical_vehicle_id')
                kind = associated.get('vehicle_type', 'UNKNOWN')
                method = associated.get('method')
                confidence = associated.get('confidence')
                valid_association = associated.get('valid') is True
            else:
                logical_id, kind = associated if associated else (None, 'UNKNOWN')
                method, confidence = 'externally_verified' if associated else None, None
                valid_association = associated is not None
            if not valid_association or kind not in ('CAV', 'HDV') or not logical_id:
                logical_id, kind, method, confidence = None, 'UNKNOWN', None, None
            vehicles.append(dict(track_id=tid, sample_sim_time_s=sample_sim_time_s,
                source='uav_vision', world_xy_m=xy, lane_key=lane.key if lane else None,
                lane_valid=lane is not None, distance_to_stop_m=distance,
                distance_valid=lane is not None, in_observation_zone=lane is not None and distance >= 0,
                in_control_zone=lane is not None and 0 <= distance <= lane.control_m,
                length_est_m=self.length_m, length_source='fixed_conservative_estimate',
                speed_m_s=speed if speed_valid else None, speed_valid=speed_valid,
                longitudinal_speed_m_s=long_speed, longitudinal_speed_valid=long_speed is not None,
                acceleration_m_s2=accel, acceleration_valid=accel_valid,
                logical_vehicle_id=logical_id, vehicle_type=kind,
                association_valid=logical_id is not None,
                association_method=method, association_confidence=confidence,
                leader_track_id=None, leader_exists=False, leader_relation_valid=False,
                net_gap_m=None, net_gap_valid=False))
        self.previous_speed = {tid: value for tid, value in self.previous_speed.items() if tid in seen}
        by_lane = defaultdict(list)
        for vehicle in vehicles:
            if vehicle['in_observation_zone']:
                by_lane[vehicle['lane_key']].append(vehicle)
        lane_states = []
        for lane in self.lanes:
            items = sorted(by_lane[lane.key], key=lambda row: row['distance_to_stop_m'])
            valid = measurement_valid and lane.key in coverage
            for index, follower in enumerate(items):
                follower['leader_relation_valid'] = valid
                if index:
                    leader = items[index - 1]
                    follower['leader_exists'] = True
                    follower['leader_track_id'] = leader['track_id']
                    gap = follower['distance_to_stop_m'] - leader['distance_to_stop_m'] - self.length_m
                    follower['net_gap_m'] = gap
                    follower['net_gap_valid'] = valid and gap >= 0
            lane_states.append(dict(lane_key=lane.key, coverage_valid=valid,
                vehicle_count=len(items) if valid else None,
                queue_count=sum(v['speed_m_s'] < self.queue_speed_m_s for v in items)
                    if valid and all(v['speed_valid'] for v in items) else None,
                count_valid=valid, queue_valid=valid and all(v['speed_valid'] for v in items),
                nearest_track_id=items[0]['track_id'] if valid and items else None))
        return dict(sample_sim_time_s=sample_sim_time_s, vehicles=vehicles, lanes=lane_states)


def covered_lanes(lanes, projector, road_plane, margin_px=12):
    """Require all four ROI corners inside the real image, not just the stop line."""
    a, b, c = road_plane
    covered = set()
    for lane in lanes:
        fx, fy = lane.forward
        nx, ny = -fy, fx
        corners = []
        for distance in (0, lane.obs_m):
            for side in (-1, 1):
                x = lane.stop_xy[0] - distance * fx + side * lane.width_m / 2 * nx
                y = lane.stop_xy[1] - distance * fy + side * lane.width_m / 2 * ny
                corners.append(projector.world_to_pixel((x, y, a*x+b*y+c)))
        if all(uv is not None and margin_px <= uv[0] < projector.width-margin_px
               and margin_px <= uv[1] < projector.height-margin_px for uv in corners):
            covered.add(lane.key)
    return covered
