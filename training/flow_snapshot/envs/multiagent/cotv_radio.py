"""Episode-scoped UavNetSim transport for CoTV observations."""

import json
import os
import subprocess
from time import perf_counter


class CoTVRadio:
    TTL_S = 3.0

    def __init__(self, root, python, seed=353, scene_path=None):
        self.worker = os.path.join(root, "scripts", "ccsp_worker.py")
        self.python = python
        self.seed = seed
        self.scene_path = scene_path
        self.process = None
        self.time_s = 0.0
        self.pending = {}
        self.cache = {}
        self.events = []
        self.sequence = 0
        self.wall_s = 0.0

    def _request(self, op, **fields):
        if self.process is None or self.process.poll() is not None:
            raise RuntimeError("UavNetSim worker is not running")
        start = perf_counter()
        try:
            self.process.stdin.write(json.dumps(dict(op=op, **fields), allow_nan=False) + "\n")
            self.process.stdin.flush()
            response = self.process.stdout.readline()
            if not response:
                raise RuntimeError("UavNetSim worker closed")
            decoded = json.loads(response)
            if not decoded["ok"]:
                raise RuntimeError(decoded["error"])
            return decoded["result"]
        finally:
            self.wall_s += perf_counter() - start

    def reset(self, nodes):
        self.close()
        self.time_s = 0.0
        self.pending = {}
        self.cache = {}
        self.events = []
        self.sequence = 0
        self.wall_s = 0.0
        self.process = subprocess.Popen(
            [self.python, self.worker], stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
            universal_newlines=True, bufsize=1, cwd=os.path.dirname(os.path.dirname(self.worker)))
        try:
            options = dict(nodes=nodes, seed=self.seed, channel_mode="a2a",
                           samples=100, dynamic=True)
            if self.scene_path is not None:
                options["scene_path"] = self.scene_path
            self._request("init", **options)
        except Exception:
            self.close()
            raise

    def submit(self, source, destination, frame, generated_s):
        if generated_s > self.time_s + 1e-6:
            raise ValueError("Future observation")
        self.sequence += 1
        message_id = "cotv-{}".format(self.sequence)
        frozen = json.loads(json.dumps(frame, allow_nan=False))
        length = len(json.dumps(frozen, separators=(",", ":")).encode("utf-8"))
        self._request("submit", message_id=message_id, source=source,
                      destination=destination, length_bytes=max(1, length), ttl_s=self.TTL_S)
        self.pending[message_id] = dict(source=source, destination=destination,
                                        frame=frozen, generated_s=generated_s)
        self.events.append(dict(event="submitted", message_id=message_id,
                                source=source, destination=destination, time_s=self.time_s))

    def advance(self, time_s, positions):
        if time_s < self.time_s - 1e-6 or time_s - self.time_s > 1.0 + 1e-6:
            raise ValueError("Invalid SUMO/radio clock step")
        result = self._request("advance", time_s=time_s, positions=positions)
        self.time_s = result["time_s"]
        for item in result["results"]:
            pending = self.pending.pop(item["message_id"])
            event = dict(event=item["status"], message_id=item["message_id"],
                         source=pending["source"], destination=pending["destination"],
                         generated_s=pending["generated_s"], time_s=item["sim_time_s"],
                         reason=item["reason"])
            self.events.append(event)
            if item["status"] == "delivered":
                key = (pending["source"], pending["destination"])
                old = self.cache.get(key)
                if old is None or pending["generated_s"] > old["generated_s"]:
                    self.cache[key] = dict(frame=pending["frame"],
                                           generated_s=pending["generated_s"],
                                           arrived_s=item["sim_time_s"])
                else:
                    self.events.append(dict(event="ignored_stale", message_id=item["message_id"],
                                            time_s=self.time_s))
        self.events.extend(dict(event="radio_event", **event) for event in result["radio_events"])
        return result

    def received(self, source, destination):
        item = self.cache.get((source, destination))
        if item is None:
            return None
        if item["arrived_s"] > self.time_s + 1e-6:
            raise RuntimeError("Future wireless observation")
        if self.time_s - item["generated_s"] > self.TTL_S + 1e-6:
            return None
        return item["frame"]

    def aoi_s(self, source, destination):
        item = self.cache.get((source, destination))
        if item is None:
            return None
        age = self.time_s - item["generated_s"]
        return age if age <= self.TTL_S + 1e-6 else None

    def set_power(self, power_w):
        return self._request("set_power", power_w=power_w)

    def close(self):
        if self.process is not None:
            if self.process.poll() is None:
                try:
                    self._request("close")
                except (BrokenPipeError, RuntimeError):
                    pass
                self.process.wait(timeout=5)
            self.process.stdin.close()
            self.process.stdout.close()
            self.process = None
