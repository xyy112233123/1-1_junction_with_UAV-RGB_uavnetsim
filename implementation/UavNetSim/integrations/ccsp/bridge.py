"""Python 3.10 compatible CCSP client. Source is versioned in the UavNetSim repo."""
import heapq
import json
import math
import os
from pathlib import Path
import select
import signal
import subprocess
import sys


class Worker:
    def __init__(self, repo, nodes, logfile, channel_mode='online', timeout=90, **options):
        self.repo = Path(repo).resolve()
        self.timeout = timeout
        self.stderr = open(logfile, 'w')
        self.buffer = bytearray()
        self.process = subprocess.Popen(
            [str(self.repo.parent / '.venv/bin/python'), '-u', str(self.repo / 'scripts/ccsp_worker.py')],
            cwd=str(self.repo), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=self.stderr, start_new_session=True,
            env={**os.environ, 'MPLBACKEND': 'Agg'})
        try:
            self.request(op='init', nodes=nodes, channel_mode=channel_mode, **options)
        except BaseException:
            self.close()
            raise

    def request(self, **request):
        import time
        blob = (json.dumps(request, allow_nan=False, separators=(',', ':')) + '\n').encode()
        if len(blob) > 262144:
            raise ValueError('Request too large')
        self.process.stdin.write(blob)
        self.process.stdin.flush()
        deadline = time.monotonic() + self.timeout
        while b'\n' not in self.buffer:
            remaining = deadline - time.monotonic()
            if remaining <= 0 or not select.select([self.process.stdout], [], [], remaining)[0]:
                raise TimeoutError('UavNetSim worker timeout; abort session (no fallback delivery)')
            chunk = os.read(self.process.stdout.fileno(), 65536)
            if not chunk:
                raise RuntimeError('UavNetSim worker exited; inspect worker.log')
            self.buffer.extend(chunk)
            if len(self.buffer) > 4194304:
                raise RuntimeError('Worker response too large')
        line, _, self.buffer = self.buffer.partition(b'\n')
        result = json.loads(line)
        if not result['ok']:
            raise RuntimeError(result['error'])
        return result['result']

    def close(self):
        if self.process.poll() is None:
            try:
                self.process.stdin.write(b'{"op":"close"}\n')
                self.process.stdin.flush()
                self.process.wait(timeout=5)
            except (OSError, subprocess.TimeoutExpired):
                os.killpg(self.process.pid, signal.SIGTERM)
                try:
                    self.process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(self.process.pid, signal.SIGKILL)
                    self.process.wait(timeout=5)
        self.process.stdin.close()
        self.process.stdout.close()
        self.stderr.close()


def load_bus(ccsp_scripts):
    sys.path.insert(0, str(ccsp_scripts))
    from j353_network import Bus, Node
    return Bus, Node


def network_bus_class(base):
    class NetworkBus(base):
        """Preserve CCSP validation/TCP endpoints, gate delivery on UavNetSim events."""
        def __init__(self, worker, logfile, origin_time, positions, port=0):
            super().__init__(port, logfile, delay_s=0, loss=0)
            self.worker = worker
            self.origin_time = origin_time
            self.positions = positions
            self.inflight = {}
            self.latest = None
            self.stats['transport'] = 'localhost TCP JSONL gated by UavNetSim Greedy/CSMA_CA/PHY'

        @staticmethod
        def permitted(node, kind, destination):
            # Explicit diagnostic messages do not invoke vehicle control handlers.
            if node == 'drone_1' and kind == 'uav.notice' and destination.startswith('vehicle_'):
                return True
            if node.startswith('vehicle_') and kind == 'command.ack' and destination == 'drone_1':
                return True
            return base.permitted(node, kind, destination)

        def ingest(self, peer, data, now):
            # The base bus validates/authenticates and schedules into a heap. Capture only
            # this ingest's new entries, so none can reach base.pump's delivery loop early.
            previous = self.pending
            self.pending = []
            try:
                super().ingest(peer, data, now)
                scheduled = self.pending
            finally:
                self.pending = previous
            for _, _, target, message in scheduled:
                identity = message['message_id'] + '->' + target
                remaining = message['ttl_s'] - (now - message['sample_sim_time_s'])
                if remaining <= 0:
                    self.stats['expired'] += 1
                    continue
                if len(self.inflight) >= 10000:
                    raise RuntimeError('Gateway pending limit reached')
                # Do not let a failed network request be swallowed as a rejected TCP peer.
                try:
                    self.worker.request(op='submit', message_id=identity,
                        source=message['source'], destination=target,
                        length_bytes=len(json.dumps(message, ensure_ascii=False).encode()), ttl_s=remaining)
                except Exception as exc:
                    raise RuntimeError('Network submission failed; stopping delivery') from exc
                self.inflight[identity] = (target, message)
                self.record('network_submitted', message_id=message['message_id'], destination=target, sim_time_s=now)

        def pump(self, now):
            self.latest = self.worker.request(op='advance', time_s=now-self.origin_time, positions=self.positions)
            for result in self.latest['results']:
                target, message = self.inflight.pop(result['message_id'])
                receive_time = self.origin_time + result['sim_time_s']
                self.record('network_result', **result, ccsp_sim_time_s=receive_time)
                if result['status'] == 'delivered':
                    self.order += 1
                    heapq.heappush(self.pending, (receive_time, self.order, target,
                        {**message, 'network_receive_sim_time_s': receive_time,
                         'network_packet_id': result['packet_id']}))
                else:
                    self.stats['expired' if result['status'] == 'expired' else 'dropped'] += 1
            super().pump(now)
    return NetworkBus


def map_position(position, origin=(0, 0, 0), offset=(0, 0, 0), yaw_deg=0):
    """CARLA left-handed XYZ to local right-handed radio frame, metres, z up.

    Reflection of Y then optional CCW yaw and translation. Offset/rotation must
    be calibrated against the radio scene before claiming CCSP propagation accuracy.
    """
    values = list(position) + list(origin) + list(offset) + [yaw_deg]
    if any(not math.isfinite(v) for v in values):
        raise ValueError('Non-finite coordinate')
    x, y, z = (position[i] - origin[i] for i in range(3))
    angle = math.radians(yaw_deg)
    return [offset[0] + x*math.cos(angle) + y*math.sin(angle),
            offset[1] + x*math.sin(angle) - y*math.cos(angle), offset[2] + z]
