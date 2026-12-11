"""Image-only hover speed estimation. No CARLA actor state enters this module."""
from collections import deque
import math

import numpy as np


class RoadProjector:
    """CARLA camera axes: x forward, y right, z up; road z = ax + by + c."""

    def __init__(self, width, height, fov, camera_to_world, road_plane):
        self.width, self.height = width, height
        self.focal = width / (2 * math.tan(math.radians(fov) / 2))
        self.matrix = np.asarray(camera_to_world, dtype=float)
        self.inverse = np.linalg.inv(self.matrix)
        self.plane = np.asarray(road_plane, dtype=float)

    def pixel_to_world(self, uv):
        ray = self.matrix[:3, :3] @ np.array(
            [1., (uv[0] - self.width / 2) / self.focal,
             -(uv[1] - self.height / 2) / self.focal])
        origin = self.matrix[:3, 3]
        a, b, c = self.plane
        normal = np.array([-a, -b, 1.])
        denominator = float(normal @ ray)
        if abs(denominator) < 1e-9:
            return None
        distance = (c - float(normal @ origin)) / denominator
        if distance <= 0:
            return None
        return (origin + distance * ray)[:2]

    def world_to_pixel(self, xyz):
        local = self.inverse @ np.array([*xyz, 1.])
        if local[0] <= 0:
            return None
        return [self.width / 2 + self.focal * local[1] / local[0],
                self.height / 2 - self.focal * local[2] / local[0]]


def fit_velocity(samples):
    """Least-squares XY velocity against actual source timestamps, in m/s."""
    times = np.asarray([s[0] for s in samples], dtype=float)
    positions = np.asarray([s[1] for s in samples], dtype=float)
    dt = times - times.mean()
    denominator = float(dt @ dt)
    if denominator <= 1e-12:
        raise ValueError('Velocity requires distinct timestamps')
    velocity = dt @ positions / denominator
    fitted = positions.mean(axis=0) + dt[:, None] * velocity
    residual = float(np.sqrt(np.mean(np.sum((positions - fitted) ** 2, axis=1))))
    return velocity, residual


class SpeedHistory:
    def __init__(self, window_s=.6, min_span_s=.4, max_gap_s=.25, max_speed_m_s=45):
        if not 0 < min_span_s <= window_s or max_gap_s <= 0:
            raise ValueError('Invalid speed history durations')
        self.window_s, self.min_span_s = window_s, min_span_s
        self.max_gap_s, self.max_speed = max_gap_s, max_speed_m_s
        self.histories = {}
        self.last_time = None

    def update(self, timestamp, tracks, projector):
        if not math.isfinite(timestamp) or (self.last_time is not None and timestamp <= self.last_time):
            raise ValueError('Image simulation timestamps must strictly increase')
        self.last_time = timestamp
        for tid in list(self.histories):
            if timestamp - self.histories[tid][-1][0] > self.max_gap_s:
                del self.histories[tid]
        output = []
        for track in tracks:
            x1, y1, x2, y2 = track['bbox']
            # At nadir the footprint/roof center is more stable than the bottom
            # edge of an axis-aligned box, whose meaning changes when a car turns.
            uv = [(x1 + x2) / 2, (y1 + y2) / 2]
            xy = projector.pixel_to_world(uv)
            if xy is None:
                continue
            tid = track['track_id']
            history = self.histories.setdefault(tid, deque())
            history.append((timestamp, xy.tolist()))
            while history and timestamp - history[0][0] > self.window_s + 1e-7:
                history.popleft()
            row = {**track, 'sample_sim_time_s': timestamp, 'pixel': uv,
                   'world_xy_m': xy.tolist(), 'speed_m_s': None,
                   'status': 'warming_up', 'source': 'rgb_yolo_bytetrack',
                   'sample_count': len(history), 'speed_estimator': 'regression'}
            if len(history) >= 3 and timestamp - history[0][0] >= self.min_span_s - 1e-7:
                velocity, residual = fit_velocity(history)
                speed = float(np.linalg.norm(velocity))
                row.update(window_start_s=history[0][0], window_end_s=timestamp,
                           estimate_sim_time_s=float(np.mean([s[0] for s in history])),
                           fit_residual_m=residual, history_times_s=[s[0] for s in history])
                if speed > self.max_speed or residual > 1.0:
                    row['status'] = 'unreliable'
                    history.clear()
                    history.append((timestamp, xy.tolist()))
                else:
                    row.update(speed_m_s=speed, speed_km_h=speed * 3.6,
                               velocity_xy_m_s=velocity.tolist(), status='valid')
            output.append(row)
        return output


class KalmanSpeed:
    """Causal road-plane constant-velocity KF; source timestamps, no truth input.

    State [x, y, vx, vy]. Independent per-step random acceleration gives
    Q = acceleration_std**2 * G @ G.T. Missing frames emit no predictions;
    gaps over max_gap_s reset both state and warmup, matching SpeedHistory.
    """
    def __init__(self, position_std_m=.2, acceleration_std_m_s2=4.,
                 min_span_s=.4, max_gap_s=.25, max_speed_m_s=45., gate_squared=25.):
        values=(position_std_m,acceleration_std_m_s2,min_span_s,max_gap_s,max_speed_m_s,gate_squared)
        if any(not math.isfinite(v) or v <= 0 for v in values):
            raise ValueError('Kalman parameters must be finite and positive')
        self.position_std=position_std_m
        self.acceleration_std=acceleration_std_m_s2
        self.min_span_s,self.max_gap_s,self.max_speed=min_span_s,max_gap_s,max_speed_m_s
        self.gate_squared=gate_squared
        self.states={}
        self.last_time=None

    def initialize(self, timestamp, xy):
        return dict(x=np.r_[xy,[0.,0.]], P=np.diag([self.position_std**2]*2+[100.]*2),
                    time=timestamp,start=timestamp,count=1)

    def update(self, timestamp, tracks, projector):
        if not math.isfinite(timestamp) or (self.last_time is not None and timestamp <= self.last_time):
            raise ValueError('Image simulation timestamps must strictly increase')
        self.last_time=timestamp
        self.states={i:s for i,s in self.states.items() if timestamp-s['time'] <= self.max_gap_s}
        output=[]
        for track in tracks:
            x1,y1,x2,y2=track['bbox']
            uv=[(x1+x2)/2,(y1+y2)/2]
            xy=projector.pixel_to_world(uv)
            if xy is None or not np.all(np.isfinite(xy)):
                continue
            xy=np.asarray(xy,dtype=float)
            tid=track['track_id']
            state=self.states.get(tid)
            rejected=False
            nis=None
            if state is None:
                state=self.initialize(timestamp,xy)
            else:
                dt=timestamp-state['time']
                F=np.eye(4); F[0,2]=F[1,3]=dt
                G=np.vstack((np.eye(2)*(.5*dt*dt),np.eye(2)*dt))
                x=F @ state['x']
                P=F @ state['P'] @ F.T + self.acceleration_std**2*(G @ G.T)
                R=np.eye(2)*self.position_std**2
                innovation=xy-x[:2]
                S=P[:2,:2]+R
                nis=float(innovation @ np.linalg.solve(S,innovation))
                if nis > self.gate_squared:
                    # Reinitialize and warm up rather than publishing a jump speed.
                    state=self.initialize(timestamp,xy)
                    rejected=True
                else:
                    K=np.linalg.solve(S,P[:2,:]).T
                    x=x+K @ innovation
                    A=np.eye(4); A[:,:2]-=K
                    P=A @ P @ A.T + K @ R @ K.T  # Joseph form
                    state={**state,'x':x,'P':(P+P.T)*.5,'time':timestamp,'count':state['count']+1}
            row={**track,'sample_sim_time_s':timestamp,'pixel':uv,'world_xy_m':xy.tolist(),
                 'filtered_world_xy_m':state['x'][:2].tolist(),'speed_m_s':None,
                 'status':'unreliable' if rejected else 'warming_up','source':'rgb_yolo_bytetrack',
                 'speed_estimator':'kalman','sample_count':state['count'],
                 'estimate_sim_time_s':timestamp,'innovation_squared':nis,
                 'velocity_std_m_s':np.sqrt(np.maximum(0,np.diag(state['P'])[2:])).tolist()}
            if not rejected and state['count']>=3 and timestamp-state['start'] >= self.min_span_s-1e-7:
                speed=float(np.linalg.norm(state['x'][2:]))
                if speed > self.max_speed:
                    state=self.initialize(timestamp,xy)
                    row['status']='unreliable'
                else:
                    row.update(status='valid',speed_m_s=speed,speed_km_h=3.6*speed,
                               velocity_xy_m_s=state['x'][2:].tolist())
            self.states[tid]=state
            output.append(row)
        return output


def make_speed_estimator(mode='regression', window_s=.6, position_std_m=.2,
                         acceleration_std_m_s2=4., min_span_s=None):
    min_span_s = min(.4, window_s) if min_span_s is None else min_span_s
    if mode=='regression':
        return SpeedHistory(window_s=window_s,min_span_s=min_span_s)
    if mode=='kalman':
        return KalmanSpeed(position_std_m,acceleration_std_m_s2,min_span_s=min_span_s)
    raise ValueError(f'Unknown speed estimator: {mode}')


def add_speed_arguments(parser):
    parser.add_argument('--speed-estimator',choices=['regression','kalman'],default='regression')
    parser.add_argument('--kalman-position-std',type=float,default=.2,help='position measurement std in metres')
    parser.add_argument('--kalman-acceleration-std',type=float,default=4.,help='per-step acceleration std in m/s^2')


def speed_config(args):
    config={'speed_estimator':args.speed_estimator,'position_std_m':args.kalman_position_std,
            'acceleration_std_m_s2':args.kalman_acceleration_std}
    if any(not math.isfinite(config[k]) or config[k]<=0 for k in ('position_std_m','acceleration_std_m_s2')):
        raise ValueError('Kalman noise standard deviations must be finite and positive')
    return config


def speed_estimator_from_args(args):
    config=speed_config(args)
    return make_speed_estimator(config.pop('speed_estimator'),window_s=args.window,
        min_span_s=getattr(args,'speed_min_span_s',None),**config)


def vehicle_appearance(image, bbox):
    """Rotation-invariant colour descriptor from the central vehicle crop."""
    if image is None:
        return None
    x1, y1, x2, y2 = bbox
    dx, dy = (x2-x1)*.15, (y2-y1)*.15
    x1, x2 = max(0, int(x1+dx)), min(image.shape[1], int(x2-dx))
    y1, y2 = max(0, int(y1+dy)), min(image.shape[0], int(y2-dy))
    crop = image[y1:y2, x1:x2]
    if crop.size < 48:
        return None
    import cv2
    hist = np.concatenate([cv2.calcHist([crop], [c], None, [8], [0, 256]).ravel()
                           for c in range(3)]).astype(float)
    return (hist / hist.sum()).tolist()


class VehicleIdentity:
    """Conservative recovery in pose-compensated road coordinates.

    Short gaps use road-position and motion gates. Longer returns require
    compatible appearance and bounded road displacement; established tracks
    can retain their state through extended occlusion. Assignment requires a
    unique candidate within each recency tier.

    No actor IDs or truth are used. Ambiguous candidates keep separate IDs;
    missing detections never produce synthetic tracks or speed samples.
    """
    def __init__(self, max_gap_s=1.5, appearance_gap_s=4.0, moving_camera=False, publish_after=1):
        self.moving_camera = moving_camera
        self.publish_after = publish_after
        self.max_gap_s = max_gap_s
        self.appearance_gap_s = max(max_gap_s, appearance_gap_s)
        self.states = {}
        self.next_id = 1
        self.last_time = None

    def update(self, timestamp, tracks, projector):
        if not math.isfinite(timestamp) or (self.last_time is not None and timestamp <= self.last_time):
            raise ValueError('Identity timestamps must strictly increase')
        self.last_time = timestamp
        self.states = {i:s for i,s in self.states.items() if timestamp-s['time'] <=
                       (55. if self.moving_camera and s.get('anchor_point') is not None
                        and s.get('appearance') is not None
                        else 55. if self.moving_camera and s.get('observations',0)>=20
                        and s.get('appearance') is not None
                        else self.appearance_gap_s if s.get('appearance') is not None else self.max_gap_s)}
        points = []
        for t in tracks:
            x1,y1,x2,y2 = t['bbox']
            points.append(projector.pixel_to_world([(x1+x2)/2,(y1+y2)/2]))
        extents = []
        for track in tracks:
            x1,y1,x2,y2 = track['bbox']
            a,b = projector.pixel_to_world([x1,y1]),projector.pixel_to_world([x2,y2])
            extents.append(np.abs(b-a) if a is not None and b is not None else np.zeros(2))
        # Moving viewpoints can expose only a bumper or merge adjacent cars.
        # Reject abrupt footprint changes before they corrupt motion
        # and appearance. Missing measurements do not publish synthetic boxes.
        rejected = set()
        if self.moving_camera:
            for j, (track, point) in enumerate(zip(tracks, points)):
                known = [s for s in self.states.values() if s['raw_id'] == track['track_id']]
                if point is None:
                    continue
                if not known and track.get('appearance') is not None:
                    # A new raw ID can be a visible fragment of an established
                    # car. Withhold it while its smaller footprint lies inside
                    # that car's predicted footprint and its colour agrees.
                    # Keep lateral tolerance narrow to protect adjacent lanes.
                    for state in self.states.values():
                        sizes = state.get('sizes', [])
                        old_appearance = state.get('appearance')
                        if state.get('observations',0) < 20 or old_appearance is None:
                            continue
                        reference_size=max(float(np.median(sizes)) if len(sizes)>=5 else 0.,
                                           float(np.linalg.norm(state['extent'])))
                        if np.linalg.norm(extents[j]) >= .8*reference_size:
                            continue
                        if np.linalg.norm(point-state['point'])>3.2:
                            continue
                        major=int(np.argmax(state['extent']))
                        if abs(point[1-major]-state['point'][1-major])>1.2:
                            continue
                        dt = timestamp-state['time']
                        prediction = state['point']+state['velocity']*dt
                        padding = np.full(2,1.5)
                        padding[int(np.argmax(state['extent']))] += min(2.,dt*dt)
                        if not np.all(np.abs(point-prediction) <= .5*state['extent']+padding):
                            continue
                        distance = np.linalg.norm(np.sqrt(track['appearance'])-np.sqrt(old_appearance))/math.sqrt(2)
                        if distance <= .45:
                            rejected.add(j)
                            break
                if len(known) != 1:
                    continue
                state = known[0]
                sizes = state.get('sizes', [])
                if len(sizes) >= 5 and timestamp-state['time'] <= 2.:
                    ratio = np.linalg.norm(extents[j])/max(float(np.median(sizes)), 1e-6)
                    if ratio < .8 or ratio > 1.45:
                        rejected.add(j)
        candidates = {}
        state_items = list(self.states.items())
        predictions = np.asarray([s['point']+s['velocity']*(timestamp-s['time'])
                                  for _,s in state_items]).reshape(-1,2)
        for j,(track,point) in enumerate(zip(tracks,points)):
            if j in rejected:
                continue
            if point is None:
                continue
            # All association gates below are bounded by 25 m. Prune distant
            # candidates in a batch before evaluating appearance and direction.
            parked = np.asarray([state.get('anchor_point') if state.get('anchor_point') is not None else state['point']
                                 for _,state in state_items]).reshape(-1,2)
            same_raw_long=np.asarray([self.moving_camera and state['raw_id']==track['track_id']
                and 4.<timestamp-state['time']<=55.
                and np.linalg.norm(point-state['point'])<=25. for _,state in state_items],dtype=bool)
            nearby = np.flatnonzero((np.sum((predictions-point)**2,axis=1) <= 625.) |
                                    (np.sum((parked-point)**2,axis=1) <= .65**2) |
                                    same_raw_long)
            for index in nearby:
                identity,state = state_items[index]
                dt = timestamp-state['time']
                if dt > self.appearance_gap_s:
                    # Long view losses need a strong, unique visual match. A
                    # settled car can return at its road anchor; a slow moving
                    # car may resume near the bounded motion prediction.
                    anchor = state.get('anchor_point')
                    old_appearance = state.get('appearance')
                    appearance = track.get('appearance')
                    if not self.moving_camera or appearance is None or old_appearance is None:
                        continue
                    colour = np.linalg.norm(np.sqrt(appearance)-np.sqrt(old_appearance))/math.sqrt(2)
                    old_extent = state.get('extent',extents[j])
                    ratio = np.linalg.norm(extents[j])/max(np.linalg.norm(old_extent),1e-6)
                    near_last=np.linalg.norm(point-state['point'])<=1.5
                    if not ((.55 <= ratio <= 1.6) if near_last else (.65 <= ratio <= 1.5)):
                        continue
                    settled = anchor is not None and np.linalg.norm(state['point']-anchor) <= 1.5
                    delta = point-state['point']
                    speed = np.linalg.norm(state['velocity'])
                    lateral = (abs(state['velocity'][0]*delta[1]-state['velocity'][1]*delta[0])/speed
                               if speed >= .5 else float('inf'))
                    if settled and colour <= .2 and np.linalg.norm(point-anchor) <= 1.5:
                        candidates[j,identity] = float(np.linalg.norm(point-anchor))
                    elif (near_last and state.get('observations',0)>=20 and dt<=30.
                            and colour<=.28 and speed<=1.5):
                        # A long parked queue may never hold the fitted speed
                        # below the anchor threshold because partial boxes
                        # jitter. Its road position is still a tight anchor.
                        candidates[j,identity] = float(np.linalg.norm(delta))
                    elif (state.get('observations',0)>=20 and dt<=30.
                            and colour <= .25 and np.linalg.norm(delta) <= min(30.,1.5*dt)
                            and np.linalg.norm(point-predictions[index]) <= 12.
                            and np.dot(delta,state['velocity']) > 0 and lateral <= 2.):
                        candidates[j,identity] = float(np.linalg.norm(point-predictions[index]))
                    elif (state.get('observations',0)>=20 and dt<=8. and colour<=.15
                            and 1.<=np.linalg.norm(delta)<=min(8.,1.5*dt)
                            and np.dot(delta,state['velocity'])>0 and lateral<=1.2):
                        # A car may stop while hidden on the same lane.
                        candidates[j,identity] = float(np.linalg.norm(delta))
                    elif (state['raw_id']==track['track_id'] and dt<=55. and colour<=.25
                            and 5.<=np.linalg.norm(delta)<=min(25.,1.5*dt)):
                        # ByteTrack kept the same raw identity through partial
                        # observations; preserve it across a long visual gap.
                        candidates[j,identity] = float(np.linalg.norm(delta))
                    continue
                predicted = state['point'] + state['velocity']*dt
                if (self.moving_camera and dt <= .5 and state.get('anchor_point') is not None
                        and np.linalg.norm(state['velocity']) < .6
                        and np.linalg.norm(point-state['point']) > max(1.5, .7+2.*dt)):
                    # A parked vehicle cannot jump to its neighbour in one
                    # frame even if ByteTrack retains the same raw ID.
                    continue
                if (self.moving_camera and state['raw_id'] == track['track_id']
                        and dt > .5 and np.linalg.norm(point-state['point']) > 2.):
                    # A raw ID may cross to another car. Good motion agreement
                    # can also justify a viewpoint-induced colour change.
                    a,b = track.get('appearance'),state.get('appearance')
                    colour = (np.linalg.norm(np.sqrt(a)-np.sqrt(b))/math.sqrt(2)
                              if a is not None and b is not None else float('inf'))
                    if colour > .45 or (colour > .3 and np.linalg.norm(point-predicted) > 2.5):
                        continue
                if (self.moving_camera and self.max_gap_s < dt <= 3.
                        and state['raw_id']==track['track_id']
                        and state.get('observations',0)>=7):
                    a,b=track.get('appearance'),state.get('appearance')
                    colour=(np.linalg.norm(np.sqrt(a)-np.sqrt(b))/math.sqrt(2)
                            if a is not None and b is not None else float('inf'))
                    delta=point-state['point']
                    speed=np.linalg.norm(state['velocity'])
                    lateral=(abs(state['velocity'][0]*delta[1]-state['velocity'][1]*delta[0])/speed
                             if speed>=1. else float('inf'))
                    if (colour<=.25 and speed>=1. and lateral<=2.
                            and 3.<=np.linalg.norm(delta)<=min(25.,12.*dt)
                            and np.dot(delta,state['velocity'])>0
                            and np.linalg.norm(point-predicted)<=12.):
                        candidates[j,identity]=float(np.linalg.norm(point-predicted))
                        continue
                turn_return=False
                if (self.moving_camera and dt > .5 and state['raw_id'] != track['track_id']
                        and track.get('identity_velocity_xy_m_s') is None):
                    # A confirmed new raw track can still contain unstable
                    # partial boxes. Do not reuse a moving ID until the new
                    # track has motion, unless its centre is near the old
                    # motion prediction. This prevents colour-only cross-car
                    # links at adjacent turn lanes.
                    if (np.linalg.norm(state['velocity']) >= .8
                            and np.linalg.norm(point-predicted) > (3. if dt<=1. else 1.5)):
                        anchor=state.get('anchor_point')
                        a,b=track.get('appearance'),state.get('appearance')
                        colour=(np.linalg.norm(np.sqrt(a)-np.sqrt(b))/math.sqrt(2)
                                if a is not None and b is not None else float('inf'))
                        delta=point-state['point']
                        speed=np.linalg.norm(state['velocity'])
                        lateral=(abs(state['velocity'][0]*delta[1]-state['velocity'][1]*delta[0])/speed
                                 if speed>=.8 else float('inf'))
                        parked_return=(anchor is not None and np.linalg.norm(point-anchor)<=1.5
                                       and colour<=.2)
                        braking_return=(state.get('observations',0)>=20 and dt<=4.
                                        and colour<=.18 and np.linalg.norm(delta)<=min(4.,1.5*dt)
                                        and np.dot(delta,state['velocity'])>0 and lateral<=1.2)
                        established_turn=(state.get('observations',0)>=20 and colour<=.17
                                          and speed>=1. and lateral<=6.)
                        short_turn=(state.get('observations',0)>=7 and colour<=.12
                                    and speed>=1.5 and lateral<=1.)
                        turn_return=(dt<=3. and (established_turn or short_turn)
                                     and 3.<=np.linalg.norm(delta)<=min(25.,12.*dt)
                                     and np.dot(delta,state['velocity'])>0
                                     and np.linalg.norm(point-predicted)<=15.)
                        if not (parked_return or braking_return or turn_return):
                            continue
                    if (dt > self.max_gap_s and state.get('observations',0)<20
                            and state.get('anchor_point') is None and not turn_return
                            and np.linalg.norm(point-state['point']) > 1.):
                        continue
                if self.moving_camera and dt > self.max_gap_s and state.get('observations',0)<20 and state.get('anchor_point') is None:
                    a,b = track.get('appearance'),state.get('appearance')
                    colour = (np.linalg.norm(np.sqrt(a)-np.sqrt(b))/math.sqrt(2)
                              if a is not None and b is not None else float('inf'))
                    if state.get('observations',0)<5:
                        # A first short tracklet has no fitted velocity. A later
                        # observed motion vector can identify it only if the
                        # displacement and measured direction agree closely.
                        observed = track.get('identity_velocity_xy_m_s')
                        implied = (point-state['point'])/dt
                        if (dt<=3. and colour<=.15 and observed is not None
                                and 2.<=np.linalg.norm(observed)<=12.
                                and np.linalg.norm(implied)<=12.
                                and np.linalg.norm(implied-observed)<=3.
                                and np.dot(implied,observed)>0):
                            candidates[j,identity] = float(np.linalg.norm(point-predicted))
                        elif dt<=3. and colour<=.1 and np.linalg.norm(point-state['point'])<=1.:
                            # A brief tracklet can reappear at the same road
                            # point after braking, before velocity is stable.
                            candidates[j,identity] = float(np.linalg.norm(point-state['point']))
                        continue
                    if colour > .2:
                        continue
                if self.moving_camera and dt > 2.5 and np.linalg.norm(state['velocity']) >= 1.:
                    if np.linalg.norm(point-state['point']) > 8.:
                        a,b=track.get('appearance'),state.get('appearance')
                        colour=(np.linalg.norm(np.sqrt(a)-np.sqrt(b))/math.sqrt(2)
                                if a is not None and b is not None else float('inf'))
                        rapid_turn=(dt<=3. and colour<=.17
                                        and np.dot(point-state['point'],state['velocity'])>0
                                        and np.linalg.norm(point-predicted)<=15.
                                        and np.linalg.norm(point-state['point'])<=12.*dt)
                        if not rapid_turn and (colour > .2 or np.linalg.norm(point-predicted) > 1.5):
                            continue
                if self.moving_camera and dt > .5:
                    # A settled car may resume near its anchor despite a partial
                    # box shifting the old centre. Do not project it across lanes.
                    anchor = state.get('anchor_point')
                    if (anchor is not None and state.get('stationary_since') is not None
                            and np.linalg.norm(state['velocity']) < .6
                            and np.linalg.norm(point-anchor) > 1.5):
                        continue
                    observed = track.get('identity_velocity_xy_m_s')
                    if (dt > self.max_gap_s and np.linalg.norm(state['velocity']) >= .8
                            and observed is not None and np.linalg.norm(observed) < .5
                            and not (anchor is not None and np.linalg.norm(point-anchor) <= 1.5)):
                        # A car can brake while hidden at a turn. Accept its
                        # new slow tracklet only at the predicted road position
                        # with a near-identical appearance, still subject to
                        # mutual uniqueness at assignment time.
                        a,b = track.get('appearance'),state.get('appearance')
                        colour = (np.linalg.norm(np.sqrt(a)-np.sqrt(b))/math.sqrt(2)
                                  if a is not None and b is not None else float('inf'))
                        same_raw_near=(state['raw_id']==track['track_id']
                                       and colour<=.12 and np.linalg.norm(point-state['point'])<=.5)
                        if not same_raw_near and (colour > .15 or np.linalg.norm(point-predicted) > 1.5):
                            continue
                # Widen modestly for acceleration; bounded horizon and radius.
                radius = min(3., 1.0 + 1.5*dt)
                appearance = track.get('appearance')
                old_appearance = state.get('appearance')
                similar = False
                distance = None
                center_uncertainty = 0.
                displacement = float(np.linalg.norm(point-predicted))
                if displacement <= 25 and appearance is not None and old_appearance is not None and (dt > .5 or displacement > radius):
                    distance = np.linalg.norm(np.sqrt(appearance)-np.sqrt(old_appearance))/math.sqrt(2)
                    similar = distance <= .45
                if dt <= self.max_gap_s and distance is not None and distance <= .45:
                    # Full/partial vehicle boxes shift their centres. Bound the extra
                    # tolerance by the measured footprint, not raw ID alone.
                    old_extent = state.get('extent',extents[j])
                    center_uncertainty = min(2., .25*(np.linalg.norm(extents[j])+np.linalg.norm(old_extent)))
                    radius += center_uncertainty
                near_last_strong = (self.moving_camera and dt > .5
                    and displacement <= 1.5 and distance is not None and distance <= .15
                    and state.get('observations',0) >= 20)
                if dt > self.max_gap_s and not similar:
                    continue
                if near_last_strong:
                    candidates[j,identity] = float(np.linalg.norm(point-state['point']))
                    continue
                observed_velocity = track.get('identity_velocity_xy_m_s')
                if self.moving_camera and dt>.5 and observed_velocity is not None and state['raw_id']!=track['track_id']:
                    # Reject an opposing arrival even when its initial measured speed is low.
                    old_norm=np.linalg.norm(state['velocity']);new_norm=np.linalg.norm(observed_velocity)
                    if old_norm>=1 and new_norm>=.3 and np.dot(state['velocity'],observed_velocity)<0:
                        # At a stop, the first five partial-box centres can
                        # drift backward. A close same-lane return with strong
                        # appearance may still be the old car braking.
                        delta=point-state['point']
                        lateral=abs(state['velocity'][0]*delta[1]-state['velocity'][1]*delta[0])/old_norm
                        if not (state.get('observations',0)>=20 and dt<=4.
                                and np.linalg.norm(delta)<=3. and np.dot(delta,state['velocity'])>0
                                and lateral<=1. and distance is not None and distance<=.17):
                            continue
                if dt > .5 and observed_velocity is not None:
                    old_speed = np.linalg.norm(state['velocity'])
                    new_speed = np.linalg.norm(observed_velocity)
                    if old_speed >= 1. and new_speed >= 1.:
                        direction = state['velocity']/old_speed
                        cosine = np.dot(direction,np.asarray(observed_velocity)/new_speed)
                        if cosine >= math.cos(math.radians(20)):
                            # Nearly parallel tracklets must also share a lateral
                            # corridor. Longitudinal acceleration/partial-box shifts
                            # do not justify jumping to the adjacent lane.
                            delta = point-state['point']
                            # Average the two measured headings so gentle bends do
                            # not look like a jump to a parallel neighbouring lane.
                            corridor = direction + np.asarray(observed_velocity)/new_speed
                            corridor /= np.linalg.norm(corridor)
                            lateral = abs(corridor[0]*delta[1]-corridor[1]*delta[0])
                            if lateral > 1.+.4*dt:
                                continue
                if dt > .5 and similar:
                    # Large turn recovery additionally needs measured motion from
                    # the new raw track. Opposite-direction arrivals must not reuse
                    # an outbound car's identity merely because colour matches.
                    motion_consistent = (observed_velocity is not None
                        and np.linalg.norm(observed_velocity) >= 1.
                        and np.linalg.norm(state['velocity']) >= 1.
                        and np.dot(observed_velocity,state['velocity']) > 0)
                    limit = 25. if motion_consistent else 15. if distance is not None and distance <= .2 else 8.
                    radius = max(radius, min(limit, 1.0 + 1.5*dt + 2.*dt*dt + center_uncertainty))
                if state['raw_id'] == track['track_id'] and dt <= self.max_gap_s:
                    # Existing tracks tolerate a partial-box center shift.
                    radius = max(radius, max(3., min(6.,45*dt))) if self.moving_camera else max(3., min(6.,45*dt))
                    if self.moving_camera and dt > .5 and similar:
                        # A confirmed raw track may accelerate while its partial
                        # boxes are withheld. Bound recovery by 12 m/s² plus
                        # 3 m centre uncertainty, and cap it at 10 m.
                        radius = max(radius, min(10., 3.+6.*dt*dt))
                if displacement <= radius:
                    candidates[j,identity] = displacement
        assignments = {}
        used = set()
        # Continue known ByteTrack identities only when geometrically plausible.
        for j,track in enumerate(tracks):
            known = [i for i,s in self.states.items() if s['raw_id']==track['track_id'] and (j,i) in candidates]
            if len(known)==1 and known[0] not in used:
                assignments[j]=known[0]; used.add(known[0])
        # A parked car can disappear during camera pitch and return with a new
        # raw ID. Match only a close, visually compatible, isolated anchor.
        close = {}
        for (j,i),distance in candidates.items():
            if j in assignments or i in used or distance > .65:
                continue
            state = self.states[i]
            anchor = state.get('anchor_point')
            if anchor is None or np.linalg.norm(points[j]-anchor) > .8:
                continue
            a,b = tracks[j].get('appearance'),state.get('appearance')
            if a is None or b is None or np.linalg.norm(np.sqrt(a)-np.sqrt(b))/math.sqrt(2) > (.45 if distance <= .3 else .35):
                continue
            close[j,i] = distance
        for (j,i),distance in sorted(close.items(),key=lambda pair:pair[1]):
            if j in assignments or i in used:
                continue
            alternatives = [d for (jj,ii),d in close.items() if (jj==j and ii!=i) or (ii==i and jj!=j)]
            if alternatives and min(alternatives)-distance < .75:
                continue
            assignments[j]=i;used.add(i)
        # Prefer a unique recent continuation before considering stale lost cars.
        # Otherwise a departed car's extrapolated position can block a short-gap
        # recovery for a different car. Every tier still requires mutual uniqueness.
        for horizon in ((.5, self.max_gap_s, self.appearance_gap_s, 30., 55.)
                        if self.moving_camera else (.5, self.max_gap_s, self.appearance_gap_s)):
            # First use the original small motion gate, then the expanded gate.
            # A weak expanded candidate in the adjacent lane must not block a
            # mutually unique match inside the original motion uncertainty.
            for strict in (True, False):
                remaining = {(j,i):d for (j,i),d in candidates.items()
                             if j not in assignments and i not in used
                             and timestamp-self.states[i]['time'] <= horizon+1e-7
                             and (not strict or d <= min(3.,1.+1.5*(timestamp-self.states[i]['time'])))}
                for j in range(len(tracks)):
                    options = [i for jj,i in remaining if jj==j]
                    if len(options)==1:
                        identity=options[0]
                        if sum(i==identity for _,i in remaining)==1:
                            assignments[j]=identity
                            used.add(identity)
        output=[]
        for j,(track,point) in enumerate(zip(tracks,points)):
            if point is None or j in rejected:
                continue
            identity=assignments.get(j)
            if identity is None:
                identity=self.next_id; self.next_id+=1
            old=self.states.get(identity)
            continuous = old is not None and old['raw_id']==track['track_id'] and timestamp-old['time'] <= .25
            samples=deque(old['samples'] if continuous else [], maxlen=8)
            samples.append((timestamp,point.tolist()))
            while len(samples)>1 and timestamp-samples[0][0]>.7:
                samples.popleft()
            velocity=fit_velocity(samples)[0] if len(samples)>=(5 if self.moving_camera else 2) else (old['velocity'] if old else np.zeros(2))
            if np.linalg.norm(velocity)>45:
                velocity=np.zeros(2)
            for other_id,state in self.states.items():
                if other_id != identity and state['raw_id'] == track['track_id']:
                    state['raw_id'] = None
            stationary_since = ((old.get('stationary_since') or timestamp)
                                if old and np.linalg.norm(velocity)<.6 and np.linalg.norm(point-old['point'])<.6
                                else (timestamp if np.linalg.norm(velocity)<.6 else None))
            anchor = old.get('anchor_point') if old else None
            if stationary_since is not None and timestamp-stationary_since>=2.:
                anchor=point.copy()
            elif anchor is not None and np.linalg.norm(point-anchor)>3.:
                anchor=None
            self.states[identity]={'time':timestamp,'point':point,'velocity':velocity,
                                   'raw_id':track['track_id'],'samples':samples,
                                   'observations':old.get('observations',0)+1 if old else 1,
                                   'appearance':track.get('appearance'),'extent':extents[j],
                                   'sizes':(old.get('sizes', [])[-19:] if old and old['raw_id']==track['track_id'] else [])+[float(np.linalg.norm(extents[j]))],
                                   'stationary_since':stationary_since,'anchor_point':anchor}
            # A stable ID seen only once is tentative; suppress a flashing ID
            # until another actual observation confirms it. Established IDs
            # remain visible immediately after a gap.
            border_tentative=(self.moving_camera and self.states[identity]['observations']<7
                              and hasattr(projector,'width') and hasattr(projector,'height')
                              and (track['bbox'][0]<10 or track['bbox'][1]<10
                                   or track['bbox'][2]>projector.width-10
                                   or track['bbox'][3]>projector.height-10))
            if self.states[identity]['observations'] >= self.publish_after and not border_tentative:
                output.append({**track,'raw_track_id':track['track_id'],'track_id':identity,
                               'identity_recovered':old is not None and old['raw_id']!=track['track_id']})
        return output


def suppress_duplicate_boxes(raw, threshold=.3):
    """Class-agnostic NMS: a car/truck class disagreement is not another car."""
    # A detector can emit the front and rear of one car as separate boxes.
    # Retain its enclosing full-car box before confidence-ordered NMS.
    candidates=[]
    for box in raw:
        a=box['bbox']
        area=max(0,a[2]-a[0])*max(0,a[3]-a[1])
        contained=False
        for other in raw:
            if other is box or other['confidence'] < .25:
                continue
            b=other['bbox']
            other_area=max(0,b[2]-b[0])*max(0,b[3]-b[1])
            intersection=max(0,min(a[2],b[2])-max(a[0],b[0]))*max(0,min(a[3],b[3])-max(a[1],b[1]))
            if 0 < area < .8*other_area and intersection/area > .9:
                contained=True
                break
        if not contained:
            # Use the strongest supporting detection for association confidence.
            support=box['confidence']
            for part in raw:
                b=part['bbox']
                part_area=max(0,b[2]-b[0])*max(0,b[3]-b[1])
                overlap=max(0,min(a[2],b[2])-max(a[0],b[0]))*max(0,min(a[3],b[3])-max(a[1],b[1]))
                if 0 < part_area < .8*area and overlap/part_area > .9:
                    support=max(support,part['confidence'])
            candidates.append({**box,'confidence':support})
    kept=[]
    for box in sorted(candidates,key=lambda b:b['confidence'],reverse=True):
        a=box['bbox']
        duplicate=False
        for other in kept:
            b=other['bbox']
            intersection=max(0,min(a[2],b[2])-max(a[0],b[0]))*max(0,min(a[3],b[3])-max(a[1],b[1]))
            union=(a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-intersection
            if union>0 and intersection/union>threshold:
                duplicate=True; break
        if not duplicate:
            kept.append(box)
    return kept


def stabilized_box(box, source, reference):
    """Map a detected footprint to fixed camera coordinates for association only."""
    x1,y1,x2,y2=box
    pixels=[]
    for uv in ((x1,y1),(x2,y1),(x2,y2),(x1,y2)):
        xy=source.pixel_to_world(uv)
        if xy is None:return None
        a,b,c=source.plane
        pixel=reference.world_to_pixel([*xy,a*xy[0]+b*xy[1]+c])
        if pixel is None:return None
        pixels.append(pixel)
    lo=np.min(pixels,axis=0);hi=np.max(pixels,axis=0)
    return [*lo,*hi]


class DetectionTracker:
    """Shared online/replay path, including duplicate suppression and identity."""
    def __init__(self, stabilize_camera=False):
        self.stabilize_camera = stabilize_camera
        self.reference_projector = None
        from ultralytics.trackers.byte_tracker import BYTETracker
        from types import SimpleNamespace
        self.tracker=BYTETracker(SimpleNamespace(track_high_thresh=.25,
            track_low_thresh=.1,new_track_thresh=.25,track_buffer=15,
            match_thresh=.8,fuse_score=True))
        self.identity=VehicleIdentity(moving_camera=stabilize_camera, publish_after=2 if stabilize_camera else 1)
        self.track_confirmation={}
        self.new_track_confirmations=5
        self.motion_history={}

    def update(self, raw, timestamp, projector, image=None):
        from ultralytics.engine.results import Boxes
        filtered=suppress_duplicate_boxes(raw)
        if self.stabilize_camera:
            if self.reference_projector is None:
                self.reference_projector = projector
            paired=[(b,stabilized_box(b['bbox'],projector,self.reference_projector)) for b in filtered]
            paired=[(b,box) for b,box in paired if box is not None]
            filtered=[b for b,_ in paired]
            coordinates=[box for _,box in paired]
        else:
            coordinates=[b['bbox'] for b in filtered]
        array=np.asarray([[*box,b['confidence'],b['class_id']] for box,b in zip(coordinates,filtered)],dtype=np.float32).reshape(-1,6)
        boxes=Boxes(array,(projector.height,projector.width))
        tracked=self.tracker.update(boxes)
        tracks=[{**filtered[int(item[-1])],'track_id':int(item[4])} for item in tracked]
        if self.stabilize_camera:
            # ByteTrack's first observation is pending. It can still be an exact
            # return of an established vehicle; only the strict recovery below
            # may publish it. Never use predicted boxes from lost tracks.
            tracks += [{**filtered[int(t.idx)], 'track_id':int(t.track_id), 'pending_raw':True}
                       for t in self.tracker.tracked_stracks if not t.is_activated
                       and t.frame_id == self.tracker.frame_id]
        tracks=[{**t, 'appearance':t.get('appearance') or vehicle_appearance(image,t['bbox'])} for t in tracks]
        self.motion_history={k:v for k,v in self.motion_history.items() if timestamp-v[-1][0] <= .25}
        for track in tracks:
            x1,y1,x2,y2=track['bbox']
            point=projector.pixel_to_world([(x1+x2)/2,(y1+y2)/2])
            if point is None:
                continue
            samples=self.motion_history.setdefault(track['track_id'],deque(maxlen=5))
            footprint=np.linalg.norm(projector.pixel_to_world([x1,y1])-projector.pixel_to_world([x2,y2])) if self.stabilize_camera else 1.
            samples.append((timestamp,point.tolist(),float(footprint)))
            if len(samples)==5 and .3 <= timestamp-samples[0][0] <= .6:
                stable_size = max(s[2] for s in samples) <= 1.2*max(min(s[2] for s in samples),1e-6)
                if not self.stabilize_camera or stable_size:
                    track['identity_velocity_xy_m_s']=fit_velocity([(s[0],s[1]) for s in samples])[0].tolist()
        return self.identity.update(timestamp,self.confirm_tracks(timestamp,tracks,projector),projector)

    def confirm_tracks(self, timestamp, tracks, projector=None):
        # Require five consecutive observations before publishing a new ID.
        # Once confirmed, short losses are handled by VehicleIdentity as before.
        self.track_confirmation={k:v for k,v in self.track_confirmation.items()
                                 if timestamp-v[1] <= 1.5}
        present={t['track_id'] for t in tracks}
        self.track_confirmation={k:v for k,v in self.track_confirmation.items()
                                 if v[0] >= self.new_track_confirmations or k in present}
        recoverable = set()
        if projector is not None and self.stabilize_camera:
            # Five-frame confirmation applies to new vehicles. An established,
            # stationary, uniquely matching vehicle can resume immediately after
            # occlusion; otherwise the delay leaves a visible car without its ID.
            pairs = []
            for track in tracks:
                box = track['bbox']
                point = projector.pixel_to_world([(box[0]+box[2])/2, (box[1]+box[3])/2])
                appearance = track.get('appearance')
                if point is None or appearance is None:
                    continue
                for identity,state in self.identity.states.items():
                    dt = timestamp-state['time']
                    old_appearance = state.get('appearance')
                    if state['raw_id'] in present or not 0 < dt <= 1.5 or old_appearance is None:
                        continue
                    if state.get('observations',len(state['samples'])) < 5 or np.linalg.norm(state['velocity']) > .5:
                        continue
                    distance = np.linalg.norm(np.sqrt(appearance)-np.sqrt(old_appearance))/math.sqrt(2)
                    if np.linalg.norm(point-state['point']) <= .75 and distance <= .2:
                        pairs.append((track['track_id'],identity))
            for raw_id,identity in pairs:
                if sum(r==raw_id for r,_ in pairs)==1 and sum(i==identity for _,i in pairs)==1:
                    recoverable.add(raw_id)
        confirmed=[]
        for track in tracks:
            raw_id=track['track_id']
            if track.get('pending_raw') and raw_id not in recoverable:
                continue
            count,last=self.track_confirmation.get(raw_id,(0,timestamp))
            if count < self.new_track_confirmations and timestamp-last > .25:
                count=0
            count=(self.new_track_confirmations if raw_id in recoverable else
                   min(self.new_track_confirmations,count+1))
            self.track_confirmation[raw_id]=(count,timestamp)
            if count >= self.new_track_confirmations:
                confirmed.append(track)
        return confirmed


class YoloTracker:
    def __init__(self, weights, imgsz=1280, device='0', confidence=.15, stabilize_camera=False):
        from ultralytics import YOLO
        self.model = YOLO(str(weights))
        self.classes = [i for i, name in self.model.names.items()
                        if name.lower() in {'vehicle', 'car', 'truck', 'bus', 'van'}]
        if not self.classes:
            raise ValueError(f'No vehicle classes in weights: {self.model.names}')
        self.imgsz, self.device, self.confidence = imgsz, device, confidence
        self.tracker = DetectionTracker(stabilize_camera=stabilize_camera)

    def update(self, image, timestamp, projector):
        result = self.model.predict(image, imgsz=self.imgsz, device=self.device,
            conf=self.confidence, classes=self.classes, verbose=False)[0]
        boxes = result.boxes.cpu().numpy()
        raw = [{'bbox': b.xyxy[0].tolist(), 'confidence': float(b.conf[0]),
                'class_id': int(b.cls[0])} for b in boxes]
        return raw, self.tracker.update(raw, timestamp, projector, image)
