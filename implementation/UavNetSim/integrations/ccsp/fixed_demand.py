"""A finite CCSP demand plan: never substitute routes or spawn replacement cars."""
import hashlib
import json
import math


def fixed_flow_class(base):
    class FixedDemandFlow(base):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            if self.target > len(self.routes):
                raise ValueError('Fixed demand exceeds unique inbound routes')
            self.plan = [{'index':i,'spawn_s':round(i*self.spawn_every_s,6),'route':r}
                         for i,r in enumerate(self.routes[:self.target])]
            self.next_spawn = 0
            self.stats.update(demand_plan=self.plan,
                demand_sha256=hashlib.sha256(json.dumps(self.plan,sort_keys=True).encode()).hexdigest(),
                demand_policy='Exact route/time or abort; finite cohort; no replacement vehicles',completed_trips=[])

        def update(self, sim_time):
            center=self.config['center'];events=[]
            for identifier,(car,record) in list(self.vehicles.items()):
                if not car.is_alive:raise RuntimeError('Demand actor disappeared')
                loc=car.get_location();near=self.map.get_waypoint(loc)
                radius=math.hypot(loc.x-center[0],loc.y-center[1])
                complete=near.road_id==record['out_road'] and radius>80
                if radius>120 and not complete:raise RuntimeError('Vehicle left observation area on wrong route')
                if complete:
                    car.set_autopilot(False,8053)
                    if not car.destroy():raise RuntimeError('Failed to remove completed car')
                    del self.vehicles[identifier];self.stats['despawned']+=1
                    trip={'actor_id':identifier,'spawn_sim_time_s':record['spawn_sim_time_s'],'exit_sim_time_s':sim_time,
                          'travel_s':sim_time-record['spawn_sim_time_s']}
                    self.stats['completed_trips'].append(trip)
                    event={'type':'despawn','actor_id':identifier,'sim_time_s':sim_time,'reason':'route_completed'}
                    self.stats['events'].append(event);events.append(event)
            while self.next_spawn<len(self.plan) and self.plan[self.next_spawn]['spawn_s']<=sim_time+1e-6:
                item=self.plan[self.next_spawn]
                if abs(item['spawn_s']-sim_time)>1e-6:raise RuntimeError('Missed planned spawn time')
                if not self._lane_available(item['route']):raise RuntimeError('Planned insertion occupied; refusing a substitute route')
                event=self._spawn(item['route'],sim_time)
                if event is None:raise RuntimeError('Planned spawn failed; refusing a substitute car')
                car=self.vehicles[event['actor_id']][0];p=car.get_transform()
                event['initial_transform']={'xyz':[p.location.x,p.location.y,p.location.z],
                    'rotation':[p.rotation.pitch,p.rotation.yaw,p.rotation.roll]}
                event['logical_id']='vehicle_'+str(item['index'])
                self.next_spawn+=1;events.append(event)
            return events
    return FixedDemandFlow
