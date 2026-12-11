#!/usr/bin/env python3
"""Read-only, independent live monitor for a running CCSP benchmark case."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import threading
import time
from urllib.parse import urlsplit


FAILURES = {'dropped', 'expired', 'node_departed'}


class JsonlTail:
    def __init__(self, path):
        self.path = path
        self.offset = 0
        self.partial = b''
        self.identity = None

    def read(self):
        if not self.path.exists():
            return [], False
        stat = self.path.stat()
        identity = (stat.st_dev, stat.st_ino)
        reset = self.identity is not None and (identity != self.identity or stat.st_size < self.offset)
        if reset:
            self.offset = 0
            self.partial = b''
        self.identity = identity
        with self.path.open('rb') as stream:
            stream.seek(self.offset)
            chunk = stream.read()
            self.offset = stream.tell()
        parts = (self.partial + chunk).split(b'\n')
        self.partial = parts.pop()
        return [json.loads(part) for part in parts if part.strip()], reset


class CaseReader:
    def __init__(self, case):
        self.case = Path(case)
        self.frames = JsonlTail(self.case/'frames.jsonl')
        self.events = JsonlTail(self.case/'communication.jsonl')
        self.lock = threading.Lock()
        self.clear()

    def clear(self):
        self.frame = None
        self.origin = None
        self.frame_count = 0
        self.states = {}
        self.acks = {}
        self.unlogged_cancellations = {}
        self.event_count = 0

    def ingest(self, event):
        self.event_count += 1
        kind = event.get('event')
        if kind in ('sent','app_message_queued'):
            msg = event['message']
            self.unlogged_cancellations.pop(msg.get('message_id'),None)
            if msg['type'] == 'vehicle.state' and msg['destination'] == 'drone_1':
                if msg['message_id'] in self.states:
                    return
                self.states[msg['message_id']] = {
                    'id': msg['message_id'], 'vehicle': msg['source'],
                    'send_at': msg['send_sim_time_s'], 'sample_at': msg.get('sample_sim_time_s',msg['send_sim_time_s']), 'payload': msg['payload'],
                    'ttl_s': msg['ttl_s'], 'state_network': None,
                    'drone_at': None, 'ack_send_at': None, 'ack_at': None,
                    'ack_network': None, 'missing_at': None, 'departed_at':None}
            elif msg['type'] == 'vehicle.state.ack' and msg['source'] == 'drone_1':
                original = msg['payload'].get('ack_for')
                self.acks[msg['message_id']] = original
                if original in self.states:
                    self.states[original]['ack_send_at'] = msg['send_sim_time_s']
            return
        if kind == 'app_vehicle_state_departed':
            if event.get('message_id') in self.states:
                self.states[event['message_id']]['departed_at'] = event['sim_time_s']
            else:
                self.unlogged_cancellations[event['message_id']] = event
            return
        if kind in ('app_vehicle_state_received', 'app_vehicle_state_ack_received',
                    'app_vehicle_state_missing_ack'):
            key = event.get('ack_for') if kind.endswith('ack_received') else event.get('message_id')
            state = self.states.get(key)
            if state:
                field = {'app_vehicle_state_received': 'drone_at',
                         'app_vehicle_state_ack_received': 'ack_at',
                         'app_vehicle_state_missing_ack': 'missing_at'}[kind]
                state[field] = event['sim_time_s']
            return
        if kind not in ('network_result', 'dropped', 'expired', 'delivered'):
            return
        message_id = event.get('message_id', '')
        if kind == 'network_result':
            message_id, _, target = message_id.partition('->')
            result = event['status']
        else:
            target = event.get('destination')
            result = kind
        if target == 'drone_1':
            state = self.states.get(message_id)
            field = 'state_network'
        else:
            state = self.states.get(self.acks.get(message_id))
            field = 'ack_network'
        if state:
            state[field] = result

    @staticmethod
    def status(state, now):
        if state['ack_at'] is not None and state['ack_at'] <= now+.001:
            return 'ack_received'
        if state.get('departed_at') is not None and state['departed_at'] <= now+.001:
            return 'departed'
        if state['state_network'] in FAILURES:
            return 'state_failed'
        if state['ack_network'] in FAILURES:
            return 'ack_failed'
        if (state['missing_at'] is not None and state['missing_at'] <= now+.001) or now-state['send_at'] > 3:
            return 'timeout'
        if state['ack_send_at'] is not None and state['ack_send_at'] <= now+.001:
            return 'ack_returning'
        if state['drone_at'] is not None and state['drone_at'] <= now+.001:
            return 'drone_received'
        if state['state_network'] == 'delivered':
            return 'gateway_delivered'
        return 'sent'

    def snapshot(self):
        with self.lock:
            frames, frame_reset = self.frames.read()
            events, event_reset = self.events.read()
            if frame_reset or event_reset:
                self.clear()
                # A reset of either log means both files belong to a new run.
                self.frames.offset = self.events.offset = 0
                self.frames.partial = self.events.partial = b''
                frames, _ = self.frames.read()
                events, _ = self.events.read()
            if frames:
                if self.origin is None:
                    self.origin = frames[0]['world_s']-frames[0]['elapsed_s']
                self.frame = frames[-1]
                self.frame_count += len(frames)
            for event in events:
                self.ingest(event)
            result_path = self.case/'result.json'
            result = json.loads(result_path.read_text()) if result_path.exists() else None
            failure_path=self.case/'run_failure.json'
            failure=json.loads(failure_path.read_text()) if failure_path.exists() else None
            finished=bool(result or failure)
            metadata = {'case_path': str(self.case.resolve()), 'result_status': 'failed' if failure else result.get('status') if result else None,
                        'failure':failure.get('error') if failure else None,
                        'log_age_wall_s': round(time.time()-self.frames.path.stat().st_mtime,1) if self.frames.path.exists() else None}
            if self.frame is None:
                return {**metadata, 'case': self.case.name, 'waiting': True, 'finished': finished,
                        'frame_count': 0, 'event_count': self.event_count}
            now = self.frame['world_s']
            origin = self.origin
            visible = [state for state in self.states.values() if state['send_at'] <= now+.001]
            visible.sort(key=lambda state: (state['send_at'], state['id']))
            counts = {'sent': len(visible), 'drone_received': 0, 'ack_received': 0,
                      'state_failed': 0, 'ack_failed': 0, 'expired': 0,
                      'timeout': 0, 'pending': 0, 'departed': 0}
            one_way, round_trip = [], []
            latest = {}
            by_vehicle = {}
            def display(state):
                result = {'id': state['id'], 'vehicle': state['vehicle'],
                          'send_s': round(state['send_at']-origin, 3),
                          'drone_receive_s': None, 'ack_send_s': None, 'ack_receive_s': None,
                          'one_way_ms': None, 'round_trip_ms': None,
                          'state_network': state['state_network'],
                          'ack_network': state['ack_network'], 'status': self.status(state, now)}
                if state['drone_at'] is not None and state['drone_at'] <= now+.001:
                    result['drone_receive_s'] = round(state['drone_at']-origin, 3)
                    result['one_way_ms'] = round((state['drone_at']-state['send_at'])*1000, 1)
                if state['ack_send_at'] is not None and state['ack_send_at'] <= now+.001:
                    result['ack_send_s'] = round(state['ack_send_at']-origin, 3)
                if state['ack_at'] is not None and state['ack_at'] <= now+.001:
                    result['ack_receive_s'] = round(state['ack_at']-origin, 3)
                    result['round_trip_ms'] = round((state['ack_at']-state['send_at'])*1000, 1)
                return result
            for state in visible:
                v = by_vehicle.setdefault(state['vehicle'], {'sent':0,'received':0,'ack':0,'failed':0,'expired':0,'pending':0,'timeout':0,'departed':0,'active':state['vehicle'] in self.frame['radio_positions']})
                v['sent'] += 1
                if state['drone_at'] is not None and state['drone_at'] <= now+.001:
                    counts['drone_received'] += 1
                    v['received'] += 1
                    one_way.append((state['drone_at']-state['send_at'])*1000)
                    previous = latest.get(state['vehicle'])
                    if previous is None or previous['sample_at'] < state['sample_at']:
                        latest[state['vehicle']] = {'message_id': state['id'],
                            'receive_at': state['drone_at'], 'sample_at':state['sample_at'], 'ttl_s':state['ttl_s'], 'payload': state['payload']}
                if state['ack_at'] is not None and state['ack_at'] <= now+.001:
                    counts['ack_received'] += 1
                    v['ack'] += 1
                    round_trip.append((state['ack_at']-state['send_at'])*1000)
                status = self.status(state, now)
                if status in ('sent', 'gateway_delivered', 'drone_received', 'ack_returning'):
                    counts['pending'] += 1
                    v['pending'] += 1
                elif status=='departed':
                    counts['departed'] += 1
                    v['departed'] += 1
                elif status in ('state_failed', 'ack_failed', 'timeout'):
                    counts[status] += 1
                    v['timeout' if status=='timeout' else 'failed'] += 1
                if state['state_network'] == 'expired' or state['ack_network'] == 'expired':
                    counts['expired'] += 1
                    v['expired'] += 1
            for event in self.unlogged_cancellations.values():
                if event['sim_time_s']>now+.001:continue
                counts['sent']+=1;counts['departed']+=1
                v=by_vehicle.setdefault(event['source'],{'sent':0,'received':0,'ack':0,'failed':0,'expired':0,'pending':0,'timeout':0,'departed':0,'active':event['source'] in self.frame['radio_positions']})
                v['sent']+=1;v['departed']+=1
            for name,item in latest.items():
                item['sample_s'] = round(item['sample_at']-origin,3)
                item['sample_age_s'] = round(now-item['sample_at'],3)
                item['fresh'] = not failure and name in self.frame['radio_positions'] and now-item['sample_at'] <= item['ttl_s']+1e-6
                item.pop('sample_at')
                item['receive_s'] = round(item.pop('receive_at')-origin, 3)
                item['age_s'] = round(self.frame['elapsed_s']-item['receive_s'], 3)
            return {**metadata, 'case': self.case.name, 'waiting': False,
                    'per_vehicle': by_vehicle,
                    'finished': finished,
                    'frame_count': self.frame_count, 'event_count': self.event_count,
                    'time_s': self.frame['elapsed_s'],
                    'positions': self.frame['radio_positions'],
                    'metrics': {**counts,
                        'one_way_mean_ms': round(sum(one_way)/len(one_way), 1) if one_way else None,
                        'round_trip_mean_ms': round(sum(round_trip)/len(round_trip), 1) if round_trip else None},
                    'latest_received': latest,
                    'recent': [display(state) for state in visible[-150:]]}


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        path = urlsplit(self.path).path
        if path == '/api/snapshot':
            try:
                body = json.dumps(self.server.reader.snapshot(), ensure_ascii=False, allow_nan=False).encode()
            except (OSError, ValueError, KeyError) as exc:
                self.send_error(500, str(exc))
                return
            kind = 'application/json; charset=utf-8'
        elif path == '/':
            body = Path(__file__).with_name('live_direct.html').read_bytes()
            kind = 'text/html; charset=utf-8'
        else:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header('Content-Type', kind)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, format, *args):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', required=True, type=Path,
                        help='Case directory; it may be created after the viewer starts')
    parser.add_argument('--port', type=int, default=18766,
                        help='Local viewer port (default: 18766; CARLA uses 8765 for map files)')
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error('--port must be 1..65535')
    try:
        server = ThreadingHTTPServer(('127.0.0.1', args.port), Handler)
    except OSError as exc:
        parser.error(f'Cannot listen on 127.0.0.1:{args.port}: {exc}. Choose another --port.')
    server.reader = CaseReader(args.case)
    print(f'CCSP live view: http://127.0.0.1:{args.port}/  (case: {args.case})', flush=True)
    try:
        server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == '__main__':
    main()
