"""Accounted hover traffic adapter; upstream route/spawn policy is unchanged."""
from j353_traffic import TrafficFlow as BaseTrafficFlow


class TrafficFlow(BaseTrafficFlow):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.bounding_boxes = {}
        self.stats.update(explicit_departures=0, externally_removed=0, actor_access_errors=0)

    def _spawn(self, route, sim_time):
        event = super()._spawn(route, sim_time)
        if event:
            actor_id = event['actor_id']
            # Static geometry must be cached while the newly spawned actor is alive.
            # Later snapshots can still contain an actor just destroyed by Traffic Manager.
            self.bounding_boxes[actor_id] = self.vehicles[actor_id][0].bounding_box
        return event

    def _retire(self, actor_id, sim_time, reason):
        if actor_id not in self.vehicles:
            return None
        del self.vehicles[actor_id]
        self.bounding_boxes.pop(actor_id, None)
        self.stats['despawned'] += 1
        key = 'externally_removed' if reason == 'actor_missing' else 'explicit_departures'
        self.stats[key] += 1
        event = dict(type='despawn', actor_id=actor_id, sim_time_s=sim_time, reason=reason)
        self.stats['events'].append(event)
        return event

    def reconcile(self, snapshot, sim_time):
        # In synchronous capture this snapshot is authoritative for the completed tick.
        # No assumption about why Traffic Manager/the simulator removed an actor.
        events = []
        for actor_id in list(self.vehicles):
            if snapshot.find(actor_id) is None:
                events.append(self._retire(actor_id, sim_time, 'actor_missing'))
        return events

    def update(self, sim_time):
        events = self.reconcile(self.world.get_snapshot(), sim_time)
        center = self.config['center']
        for actor_id, (car, record) in list(self.vehicles.items()):
            try:
                loc = car.get_location()
                distance2 = (loc.x-center[0])**2+(loc.y-center[1])**2
                near = self.map.get_waypoint(loc)
                far = distance2 > 120**2
                exited = near is not None and near.road_id == record['out_road'] and distance2 > 80**2
                if not far and not exited:
                    continue
                car.set_autopilot(False, 8053)
                if car.destroy():
                    events.append(self._retire(actor_id, sim_time, 'outside_capture_area'))
                else:
                    # Keep ownership when destruction failed; retry on the next tick.
                    car.set_autopilot(True, 8053)
            except RuntimeError as exc:
                self.stats['actor_access_errors'] += 1
                self.stats['events'].append(dict(type='actor_access_error', actor_id=actor_id,
                                                sim_time_s=sim_time, message=str(exc)))
                # An RPC failure is not evidence of departure. Keep ownership unless
                # the next completed world snapshot confirms the actor is absent.
        if len(self.vehicles) >= self.target or sim_time-self.last_spawn_sim_time < self.spawn_every_s:
            return events
        self.last_spawn_sim_time = sim_time
        for _ in range(len(self.routes)):
            route = self.routes[self.route_cursor % len(self.routes)]
            self.route_cursor += 1
            try:
                if not self._lane_available(route):
                    continue
                event = self._spawn(route, sim_time)
            except RuntimeError as exc:
                self.stats['spawn_failures'] += 1
                self.stats['events'].append(dict(type='error', sim_time_s=sim_time, message=str(exc)))
                continue
            if event:
                events.append(event)
                break
            self.stats['spawn_failures'] += 1
        return events
