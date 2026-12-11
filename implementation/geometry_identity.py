"""Public-map projection and delivered GNSS/RGB association; no TraCI API."""
import math
INPUTS = []


def project(point, shape):
    length = sum(math.hypot(b[0]-a[0], b[1]-a[1]) for a, b in zip(shape, shape[1:]))
    best, prefix = None, 0.
    for a, b in zip(shape, shape[1:]):
        dx, dy = b[0]-a[0], b[1]-a[1]
        segment = math.hypot(dx, dy)
        if segment == 0:
            continue
        fraction = ((point[0]-a[0])*dx + (point[1]-a[1])*dy) / segment**2
        bounded = max(0., min(1., fraction))
        distance = math.hypot(point[0]-a[0]-bounded*dx, point[1]-a[1]-bounded*dy)
        candidate = (distance, (prefix + bounded*segment) / length,
                     (dx/segment, dy/segment), fraction)
        if best is None or candidate[0] < best[0]:
            best = candidate
        prefix += segment
    if best is None:
        raise ValueError('Degenerate public lane shape')
    return best


class Map:
    def __init__(self, lanes):
        self.lanes = lanes

    def locate(self, point):
        matches = []
        for name, lane in self.lanes.items():
            cross, progress, direction, fraction = project(point, lane['shape'])
            # Reject points beyond either end instead of snapping junction/exit to an inbound lane.
            if 0 <= fraction <= 1 and cross < lane['width'] / 2. - .15:
                matches.append((cross, name, progress, direction))
        if not matches:
            return None
        matches.sort()
        if len(matches) > 1 and matches[1][0] - matches[0][0] < .4:
            return None
        _, lane, progress, direction = matches[0]
        distance = (1 - progress) * self.lanes[lane]['length'] - 2.5
        return {'lane': lane, 'distance_m': max(0., distance), 'direction': direction,
                'progress_m': progress * self.lanes[lane]['length']}

    def enrich(self, tracks):
        for track in tracks:
            found = self.locate(track['world_xy_m'])
            track.update(found or {'lane': None})
            track['front'] = None
        for ego in tracks:
            if ego['lane'] not in INPUTS:
                continue
            candidates = []
            dx, dy = ego['direction']
            for front in tracks:
                if front is ego:
                    continue
                rx, ry = [a-b for a, b in zip(front['world_xy_m'], ego['world_xy_m'])]
                along, cross = rx*dx+ry*dy, abs(rx*dy-ry*dx)
                # Only the visible continuation corridor; never infer intended turn from a route.
                if 0 < along <= 85 and cross < 1.4:
                    candidates.append((along, front))
            if candidates:
                along, front = min(candidates, key=lambda x: x[0])
                values = (ego.get('speed_mps'), front.get('speed_mps'), front.get('acceleration_mps2'))
                if all(x is not None for x in values):
                    ego['front'] = [(values[1]-values[0])/15., (max(0., along-5.)+2.5)/300., values[2]/3.]
        return tracks


class Identity:
    """Three distinct successful beacon sequences for one unchanged visual association."""
    def __init__(self):
        self.beacons, self.confirmations = {}, {}

    def accept(self, payload, received, now):
        if not payload['generated_s'] <= payload['sent_s'] <= received <= now:
            raise ValueError('Noncausal beacon')
        vehicle = payload['cav_id']
        old = self.beacons.get(vehicle)
        if old is not None and payload['seq'] <= old['seq']:
            return
        self.beacons[vehicle] = dict(payload, received=received)

    def associate(self, tracks, image_time, now):
        if image_time > now:
            raise ValueError('Future image')
        proposals = []
        for vehicle, beacon in self.beacons.items():
            age = image_time - beacon['generated_s']
            if age < 0 or now - beacon['generated_s'] > 2.5 or beacon['received'] > now:
                continue
            speed = beacon['speed_mps']
            heading = math.radians(beacon['heading_deg'])
            position = (beacon['gnss_xy_m'][0] + math.sin(heading)*speed*age,
                        beacon['gnss_xy_m'][1] + math.cos(heading)*speed*age)
            sigma = math.sqrt(1.5**2 + (.5*age)**2 + (speed*math.radians(5)*age)**2 + (.25*age**2)**2)
            candidates = []
            for track in tracks:
                direction = track.get('direction')
                if direction is not None and direction[0]*math.sin(heading)+direction[1]*math.cos(heading) < .5:
                    continue
                distance = math.hypot(track['world_xy_m'][0]-position[0], track['world_xy_m'][1]-position[1])
                if (distance <= 3*sigma and (track.get('speed_mps') is None or
                                             abs(track['speed_mps']-speed) <= 2.5)):
                    candidates.append((distance, track['track_id'], track))
            candidates.sort(key=lambda x: x[:2])
            if candidates and (len(candidates) == 1 or candidates[1][0]-candidates[0][0] >= .75):
                proposals.append((vehicle, beacon, candidates[0][2]))
        counts = {}
        for _, _, track in proposals:
            counts[track['track_id']] = counts.get(track['track_id'], 0)+1
        current, confirmed = {}, []
        for vehicle, beacon, track in proposals:
            if counts[track['track_id']] != 1:
                continue
            previous = self.confirmations.get(vehicle)
            n = previous[1] + int(beacon['seq'] > previous[2]) if previous and previous[0] == track['track_id'] else 1
            current[vehicle] = (track['track_id'], n, beacon['seq'])
            if n >= 3:
                confirmed.append(dict(track, vehicle=vehicle, confirmations=n))
        self.confirmations = current
        return confirmed


def control_identities(identity, tracks, allowed_lanes, image_time, now):
    """Address only controllable approach tracks; junction blobs have no control ID.

    Run the unchanged matcher on all tracks first, so conflict checks and identity
    history for valid approach candidates are exactly the same as before.
    """
    matches = identity.associate(tracks, image_time, now)
    return ([x for x in matches if x.get('lane') in allowed_lanes],
            [x for x in matches if x.get('lane') not in allowed_lanes])
