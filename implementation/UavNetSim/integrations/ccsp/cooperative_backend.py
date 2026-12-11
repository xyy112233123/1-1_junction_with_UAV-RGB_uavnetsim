"""Optional adapter for the original CCSP cooperative application (Python 3.10)."""
import json
from pathlib import Path

from bridge import Worker, map_position, network_bus_class


def create_bus(base, port, logfile, output, options):
    backend = options.get('backend', 'uavnetsim')
    if backend not in ('application', 'uavnetsim'):
        raise ValueError('Unknown cooperative backend')
    parent = network_bus_class(base) if backend == 'uavnetsim' else base
    class CooperativeBus(parent):
        def __init__(self):
            base.__init__(self, port, logfile, delay_s=0, loss=0, seed=options.get('seed',353))
            self.worker = None
            self.world = self.tm = self.original_settings = None
            self.positions, self.inflight, self.latest = {}, {}, None
            self.outage_active = False
            if backend == 'uavnetsim':
                self.stats['transport'] = 'UavNetSim online Greedy/CSMA_CA/PHY; TCP carries accepted envelopes'
            self.stats['network_backend'] = backend

        def start(self, world, tm, config):
            scene = Path(options['scene']).resolve(strict=True)
            manifest = json.loads(scene.with_name('ccsp_manifest.json').read_text())
            self.origin = manifest['carla_origin']
            self.size = manifest['size_m']
            self.world, self.tm = world, tm
            if world.get_settings().synchronous_mode:
                raise RuntimeError('UavNetSim needs an idle asynchronous world; another tick owner is active')
            drones = list(world.get_actors().filter('airsim.drone'))
            if len(drones) != 1:
                raise RuntimeError('Expected exactly one CARLA-registered AirSim drone')
            self.drone_id = drones[0].id
            x,y,z = config['center']
            self.static = {'rsu_353':[x+35,y+35,z+6], 'signal_353':[x+25,y-25,z+6]}
            self.sample(world.get_snapshot(), {})
            nodes = [{'name':n, 'role':'drone' if n=='drone_1' else 'rsu', 'position':p}
                     for n,p in self.positions.items()]
            if backend == 'uavnetsim':
                self.worker = Worker(Path(__file__).resolve().parents[2], nodes,
                                     output/'uavnetsim_worker.log', scene_path=str(scene),
                                     samples=options.get('samples',10000), seed=options.get('seed',353),
                                     tx_power_w=options.get('tx_power_w'), dynamic=True)
            self.original_settings = world.get_settings()
            settings = world.get_settings()
            settings.synchronous_mode = True
            settings.fixed_delta_seconds = .05
            world.apply_settings(settings)
            tm.set_synchronous_mode(True)
            self.origin_time = world.get_snapshot().timestamp.elapsed_seconds
            self.stats.update(radio_scene=str(scene), radio_origin=self.origin,
                              radio_static_antennas_carla=self.static, fixed_delta_seconds=.05,
                              propagation_calibrated=False, vehicle_antenna_height_m=1.5)

        def pump(self, now):
            super().pump(now)
            outage = options.get('outage')
            if self.worker and outage:
                elapsed = now-self.origin_time
                active = outage[0] <= elapsed < outage[1]
                if active != self.outage_active:
                    result = self.worker.request(op='set_power', power_w=0 if active else None)
                    self.outage_active = active
                    self.record('scenario_radio_power', sim_time_s=now, elapsed_s=elapsed,
                                outage=active, **result)

        def tick(self):
            before = options.get('before_tick')
            if before:
                before(self.world.get_snapshot())
            self.world.tick(30)
            frame = self.world.get_snapshot()
            after = options.get('after_tick')
            if after:
                after(frame)
            return frame

        def sample(self, snapshot, vehicles):
            points = dict(self.static)
            actor = snapshot.find(self.drone_id)
            if actor is None:
                raise RuntimeError('Registered drone disappeared')
            p = actor.get_transform().location
            points['drone_1'] = [p.x,p.y,p.z+.3]
            for identifier in vehicles:
                actor = snapshot.find(identifier)
                if actor is None:
                    continue
                p = actor.get_transform().location
                points['vehicle_'+str(identifier)] = [p.x,p.y,p.z+1.5]
            self.positions = {n:map_position(p,self.origin) for n,p in points.items()}
            for name,p in self.positions.items():
                if not 0 <= p[0] <= self.size or not 0 <= p[1] <= self.size:
                    raise RuntimeError('Node outside exported radio scene: '+name)

        def close(self):
            self.stats['network_pending_at_shutdown'] = len(self.inflight)
            if self.latest:
                self.stats['network_metrics'] = self.latest['metrics']
            try:
                if self.worker:
                    self.worker.close()
            finally:
                try:
                    if self.original_settings is not None:
                        try:
                            self.tm.set_synchronous_mode(False)
                        finally:
                            self.world.apply_settings(self.original_settings)
                finally:
                    base.close(self)
    return CooperativeBus()
