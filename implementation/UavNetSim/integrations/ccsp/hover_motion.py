"""Slow physical UAV patrol; camera pose always comes from the rendered image."""
import math


class Patrol:
    def __init__(self, origin_ned, radius=10., speed=1.):
        if len(origin_ned) != 3 or not all(math.isfinite(x) for x in origin_ned):
            raise ValueError('Patrol origin must be a finite NED position')
        if not math.isfinite(radius) or not 5 <= radius <= 15:
            raise ValueError('patrol-radius must be 5..15 metres')
        if not math.isfinite(speed) or not .5 <= speed <= 2:
            raise ValueError('patrol-speed must be 0.5..2 m/s')
        self.origin = list(origin_ned)
        self.radius, self.speed = radius, speed
        x,y,z = origin_ned
        self.waypoints = [(x+radius,y,z),(x,y+radius,z),(x-radius,y,z),(x,y-radius,z)]
        self.index = -1
        self.reached = 0
        self.command_time = None

    def update(self, elapsed_s, position_ned):
        if self.index >= 0:
            distance = math.dist(position_ned,self.waypoints[self.index])
            if distance > .8:
                if elapsed_s-self.command_time > 90:
                    raise RuntimeError('Patrol waypoint not reached within 90 simulation seconds')
                return None
            self.reached += 1
        self.index = (self.index+1) % len(self.waypoints)
        self.command_time = elapsed_s
        return {'elapsed_s':elapsed_s,'waypoint_index':self.index,
                'target_ned':list(self.waypoints[self.index]),'speed_m_s':self.speed,
                'reached_waypoints':self.reached}

    def check_camera(self, matrix, reference):
        # Keep the entire flight near the surveyed road plane and nadir view.
        import numpy as np
        delta=np.asarray(matrix)[:3,3]-np.asarray(reference)[:3,3]
        rotation=math.degrees(math.acos(float(np.clip(
            (np.trace(np.asarray(reference)[:3,:3].T@np.asarray(matrix)[:3,:3])-1)/2,-1,1))))
        if np.linalg.norm(delta[:2])>self.radius+5 or abs(delta[2])>3 or rotation>15:
            raise RuntimeError(f'Patrol envelope exceeded: delta={delta.tolist()}, rotation={rotation:.2f}')
