"""GUI keyboard intent -> bounded physical flight; no pose teleport during capture."""
import math
import time
from pathlib import Path


class ManualControl:
    def __init__(self, input_file, speed=3.0, vertical_speed=1.5):
        if not math.isfinite(speed) or not .5 <= speed <= 6:
            raise ValueError('manual-speed must be 0.5..6 m/s')
        if not math.isfinite(vertical_speed) or not .2 <= vertical_speed <= 1.5:
            raise ValueError('manual-vertical-speed must be 0.2..1.5 m/s')
        self.vertical_speed = vertical_speed
        self.input_file = Path(input_file)
        self.speed = speed
        self.yaw = None
        self.yaw_offset = 0.

    def read_input(self):
        try:
            age = time.time() - self.input_file.stat().st_mtime
            values = list(map(float, self.input_file.read_text().split()))
            if not 0 <= age <= .5 or len(values) != 4 or not all(map(math.isfinite, values)):
                raise ValueError('stale or malformed keyboard input')
            return values, 'ready'
        except (OSError, ValueError):
            return [0., 0., 0., self.yaw or 0.], 'input_unavailable'

    def align_yaw(self, actual_yaw):
        values, status = self.read_input()
        if status != 'ready':
            raise RuntimeError('No fresh GUI keyboard input; start run_ccsp_carlaair.sh gui')
        self.yaw = actual_yaw
        self.yaw_offset = actual_yaw - values[3]

    def command(self, dt=.1):
        values, status = self.read_input()
        vx, vy, vz, target_yaw = values
        if status == 'ready':
            angle = math.radians(self.yaw_offset)
            vx, vy = (vx*math.cos(angle)-vy*math.sin(angle),
                      vx*math.sin(angle)+vy*math.cos(angle))
            target_yaw += self.yaw_offset
        # Native GUI slider can request much faster motion. Cap vector magnitude.
        scale = self.speed / max(self.speed, math.sqrt(vx*vx + vy*vy + vz*vz))
        velocity = [vx*scale, vy*scale, max(-self.vertical_speed, min(self.vertical_speed, vz*scale))]
        if self.yaw is None:
            self.yaw = target_yaw
        delta = (target_yaw - self.yaw + 180) % 360 - 180
        self.yaw += max(-15*dt, min(15*dt, delta))
        return {'velocity_ned': velocity,
                'yaw_deg': self.yaw, 'input_status': status}


def validate_envelope(horizontal_range=50., height_change=25.):
    if not math.isfinite(horizontal_range) or not 10 <= horizontal_range <= 100:
        raise ValueError("manual-horizontal-range must be 10..100 m")
    if not math.isfinite(height_change) or not 1 <= height_change <= 40:
        raise ValueError("manual-height-change must be 1..40 m")


def measurement_status(matrix, reference, horizontal_range=50., height_change=25.):
    """Bounded road-plane calibration envelope; yaw is allowed, tilt is limited."""
    import numpy as np
    m, r = np.asarray(matrix), np.asarray(reference)
    if m.shape != (4,4) or not np.all(np.isfinite(m)):
        return 'invalid_camera_pose'
    validate_envelope(horizontal_range, height_change)
    if r.shape != (4,4) or not np.all(np.isfinite(r)):
        return "invalid_camera_pose"
    delta = m[:3,3] - r[:3,3]
    if np.linalg.norm(delta[:2]) > horizontal_range:
        return 'outside_horizontal_range'
    if abs(delta[2]) > height_change:
        return 'outside_height_range'
    if m[2,0] > -math.cos(math.radians(20)):
        return 'camera_tilt_exceeded'
    return 'valid'


def track_frame(tracker, history, frame, projector, image, detections=None):
    """Never bridge invalid-view intervals with old IDs or stale speed history."""
    if frame.get('measurement_status', 'valid') != 'valid':
        detector = getattr(tracker, 'tracker', None) if hasattr(tracker, 'model') else tracker
        next_id = detector.identity.next_id
        detector.__init__(stabilize_camera=True)
        detector.identity.next_id = next_id
        for name in ('histories', 'states'):
            if hasattr(history, name):
                getattr(history, name).clear()
        return [], []
    if detections is not None:
        return detections, tracker.update(detections, frame['sim_time_s'], projector, image)
    return tracker.update(image, frame['sim_time_s'], projector)


def flight_telemetry(matrix, road_plane, timestamp, previous=None):
    """Camera motion in CARLA image time; road-plane height, not takeoff NED Z."""
    import numpy as np
    xyz = np.asarray(matrix, dtype=float)[:3, 3]
    a, b, c = road_plane
    result = {'height_above_road_m': float(xyz[2] - (a*xyz[0] + b*xyz[1] + c)),
              'horizontal_speed_m_s': None, 'vertical_speed_m_s': None,
              'speed_m_s': None}
    if previous is not None and timestamp > previous['sim_time_s']:
        old = np.asarray(previous['camera_to_world'], dtype=float)[:3, 3]
        velocity = (xyz-old)/(timestamp-previous['sim_time_s'])
        result.update(horizontal_speed_m_s=float(np.linalg.norm(velocity[:2])),
                      vertical_speed_m_s=float(velocity[2]), speed_m_s=float(np.linalg.norm(velocity)))
    return result
