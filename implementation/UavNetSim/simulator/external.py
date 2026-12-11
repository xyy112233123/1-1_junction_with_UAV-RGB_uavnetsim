"""Clock-driven packet gateway. One session per process (upstream config is global)."""
import math
from time import perf_counter

import simpy

from entities.packet import DataPacket
from simulator.simulator import Simulator
from telemetry import EventBus
from utils import config


def number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    return float(value)


def vector(value):
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError("position must contain three coordinates in metres")
    return [number(x, "coordinate") for x in value]


class DeliveryEvents(EventBus):
    def __init__(self, owner):
        # Dense multi-node CSMA produces >10k PHY events in one 0.1 s advance.
        super().__init__(history_size=100000)
        self.owner = owner

    def publish(self, event_type, sim_time_us, **data):
        event = super().publish(event_type, sim_time_us, **data)
        if event_type == "packet_delivered":
            self.owner.delivered(data["packet_id"], sim_time_us)
        return event


class ExternalSession:
    def __init__(self, nodes, channel_mode="online", seed=2025, samples=10000,
                 scene_path=None, tx_power_w=None, dynamic=False, max_active_nodes=64,
                 max_lifetime_nodes=256, max_session_messages=100000):
        if not isinstance(max_active_nodes, int) or isinstance(max_active_nodes, bool) or not 2 <= max_active_nodes <= 256:
            raise ValueError("max_active_nodes must be 2..256")
        self.max_active_nodes = max_active_nodes
        # Lifetime IDs are monotonic: never recycle retired IDs into in-flight packets.
        # This resource guard is independent of simultaneous radio population.
        if (not isinstance(max_lifetime_nodes, int) or isinstance(max_lifetime_nodes, bool)
                or max_lifetime_nodes < max_active_nodes):
            raise ValueError("max_lifetime_nodes must be an integer >= max_active_nodes")
        self.max_lifetime_nodes = max_lifetime_nodes
        if (not isinstance(max_session_messages, int) or isinstance(max_session_messages, bool)
                or max_session_messages < 1):
            raise ValueError("max_session_messages must be a positive integer")
        self.max_session_messages = max_session_messages
        if not 2 <= len(nodes) <= self.max_active_nodes:
            raise ValueError(f"Provide 2..{self.max_active_nodes} nodes")
        names = [node["name"] for node in nodes]
        if any(not isinstance(name, str) or not name for name in names) or len(set(names)) != len(names):
            raise ValueError("Node names must be unique nonempty strings")
        if any(node.get("role") not in ("vehicle", "drone", "rsu") for node in nodes):
            raise ValueError("Unknown node role")
        positions = [vector(node["position"]) for node in nodes]
        # External motion may place the camera UAV above the default 120 m map.
        # Keep the radio airspace envelope consistent with the supplied nodes.
        config.MAP_HEIGHT = max(config.MAP_HEIGHT,
                                max(position[2] for position in positions) + config.UAV_BOUNDARY_CLEARANCE + 1)
        if channel_mode not in ("online", "a2a"):
            raise ValueError("Gateway supports online or a2a")
        if not isinstance(samples, int) or not 100 <= samples <= 10000000:
            raise ValueError("samples must be 100..10000000")
        config.CHANNEL_MODE = channel_mode
        config.ROUTING_PROTOCOL = "Greedy"
        config.MAC_PROTOCOL = "CSMA_CA"
        config.SIONNA_SAMPLES_PER_SOURCE = samples
        config.SIONNA_MAX_DEPTH = 2
        if scene_path is not None:
            from pathlib import Path
            path = Path(scene_path).resolve(strict=True)
            if not path.with_name("scene.json").is_file():
                raise ValueError("Compiled scene.json required alongside scene.xml")
            config.SIONNA_SCENE_PATH = str(path)
        if tx_power_w is not None:
            power = number(tx_power_w, "tx_power_w")
            if not 0 <= power <= 100:
                raise ValueError("tx_power_w must be 0..100")
            config.TRANSMITTING_POWER = power
        self.initial_power_w = config.TRANSMITTING_POWER
        self.dynamic = dynamic
        self.retired = set()
        self.names = {name: index for index, name in enumerate(names)}
        self.pending = {}
        self.used = set()
        self.results = []
        self.env = simpy.Environment()
        self.events = DeliveryEvents(self)
        normalized = [{**node, "position": position} for node, position in zip(nodes, positions)]
        self.simulator = Simulator(seed, self.env, len(nodes), total_simulation_time=1e15,
                                   event_bus=self.events, drone_speed=0, external_nodes=normalized)
        self.event_cursor = self.events.sequence
        self.update_positions(dict(zip(names, positions)))

    def set_power(self, power_w=None):
        """Apply an RF outage/recovery at the current simulation boundary."""
        power = self.initial_power_w if power_w is None else number(power_w, 'power_w')
        if not 0 <= power <= 100:
            raise ValueError('power_w must be 0..100')
        config.TRANSMITTING_POWER = power
        return {'power_w': power, 'time_s': self.env.now / 1e6}

    def reconcile(self, positions):
        """Retired identifiers are never reused, including by in-flight packets."""
        from entities.drone import Drone
        removed = set(self.names) - set(positions)
        for name in removed:
            identifier = self.names.pop(name)
            self.retired.add(name)
            node = self.simulator.drones[identifier]
            node.sleep = True
            self.simulator.channel.retire_node(identifier)
            node.transmitting_queue.queue.clear()
            node.waiting_list.clear()
            for other in self.simulator.drones:
                other.routing_protocol.neighbor_table.table.pop(identifier, None)
        for packet_id, item in list(self.pending.items()):
            if item['source'] in removed or item['destination'] in removed:
                self.complete(packet_id, 'dropped', self.env.now, 'node_departed')
        for name in sorted(positions.keys() - self.names.keys()):
            identifier = len(self.simulator.drones)
            self.simulator.channel_states[identifier] = simpy.Resource(self.env, capacity=1)
            self.simulator.n_drones = identifier + 1
            node = Drone(env=self.env, node_id=identifier, coords=positions[name], speed=0,
                         inbox=self.simulator.channel.create_inbox_for_receiver(identifier),
                         simulator=self.simulator)
            self.simulator.drones.append(node)
            self.names[name] = identifier

    def update_positions(self, positions):
        if set(positions) != set(self.names):
            raise ValueError("Every registered node needs a position")
        parsed = {name: vector(position) for name, position in positions.items()}
        for name, position in parsed.items():
            node = self.simulator.drones[self.names[name]]
            # CARLA owns motion and collision. Never apply UAV altitude limits to ground vehicles.
            node._coords = position
            node.velocity = [0.0, 0.0, 0.0]

    def submit(self, message_id, source, destination, length_bytes, ttl_s, direct_only=False):
        if not isinstance(message_id, str) or not message_id or message_id in self.used:
            raise ValueError("Invalid or duplicate message_id")
        if len(self.used) >= self.max_session_messages:
            raise ValueError("Session message limit reached; start a new session")
        if source not in self.names or destination not in self.names or source == destination:
            raise ValueError("Unknown endpoint or self-send")
        if not isinstance(length_bytes, int) or not 1 <= length_bytes <= 65536:
            raise ValueError("length_bytes must be 1..65536")
        ttl = number(ttl_s, "ttl_s")
        if not 0 < ttl <= 30:
            raise ValueError("ttl_s must be 0..30")
        if not isinstance(direct_only, bool):
            raise ValueError("direct_only must be boolean")
        if len(self.pending) >= 10000:
            raise ValueError("Pending message limit reached")
        self.used.add(message_id)
        src = self.simulator.drones[self.names[source]]
        dst = self.simulator.drones[self.names[destination]]
        config.GL_ID_DATA_PACKET += 1
        packet = DataPacket(src, dst, self.env.now, config.GL_ID_DATA_PACKET,
                            length_bytes * 8 + config.IP_HEADER_LENGTH + config.MAC_HEADER_LENGTH + config.PHY_HEADER_LENGTH,
                            self.simulator, src.channel_assigner.channel_assign())
        packet.deadline = ttl * 1e6
        packet.transmission_mode = 0
        packet.direct_only = direct_only
        packet.waiting_start_time = self.env.now
        self.pending[packet.packet_id] = {"message_id": message_id, "source": source,
            "destination": destination, "expires_us": self.env.now + ttl * 1e6}
        self.simulator.metrics.record_generated(packet)
        if src.transmitting_queue.qsize() >= src.max_queue_size:
            self.complete(packet.packet_id, "dropped", self.env.now, "queue_full")
        else:
            src.transmitting_queue.put(packet)
        return {"packet_id": packet.packet_id}

    def complete(self, packet_id, status, time_us, reason=None):
        item = self.pending.pop(packet_id, None)
        if item is not None:
            if status == "dropped" and reason == "node_departed":
                self.simulator.channel.cancel_packet(packet_id)
            self.results.append({**item, "packet_id": packet_id, "status": status,
                                 "sim_time_s": time_us / 1e6, "reason": reason})

    def delivered(self, packet_id, time_us):
        item = self.pending.get(packet_id)
        if item and time_us <= item["expires_us"]:
            self.complete(packet_id, "delivered", time_us)
        elif item:
            self.complete(packet_id, "expired", item["expires_us"], "ttl")

    def advance(self, time_s, positions, include_snapshot=True):
        profile_start = perf_counter()
        target = round(number(time_s, "time_s") * 1e6, 6)
        if target < self.env.now:
            raise ValueError("Simulation clock moved backwards; start a new session")
        if target - self.env.now > 1e6:
            raise ValueError("Clock step exceeds 1 second; supply intermediate snapshots")
        # Validate before advancing. Previous sample is held over [previous_time, time_s).
        if not self.dynamic and set(positions) != set(self.names):
            raise ValueError("Every registered node needs a position")
        if not 2 <= len(positions) <= self.max_active_nodes or any(not isinstance(n, str) or not n for n in positions):
            raise ValueError(f"Provide 2..{self.max_active_nodes} named active nodes")
        if self.retired.intersection(positions):
            raise ValueError("Retired node names cannot be reused")
        if len(self.simulator.drones) + len(positions.keys() - self.names.keys()) > self.max_lifetime_nodes:
            raise ValueError(f"Session lifetime limit of {self.max_lifetime_nodes} nodes reached")
        positions = {name: vector(value) for name, value in positions.items()}
        validated_at = perf_counter()
        if target > self.env.now:
            self.env.run(until=target)
        simulated_at = perf_counter()
        if self.dynamic:
            self.reconcile(positions)
        self.update_positions(positions)
        reconciled_at = perf_counter()
        for packet_id, item in list(self.pending.items()):
            if item["expires_us"] <= self.env.now:
                self.complete(packet_id, "expired", item["expires_us"], "ttl_without_delivery")
        results, self.results = self.results, []
        radio_types = {"packet_generated", "packet_tx_started", "packet_rx_succeeded",
                       "packet_rx_failed", "packet_delivered", "channel_snapshot"}
        all_events = self.events.since(self.event_cursor)
        event_gap = max(0, all_events[0]["sequence"] - self.event_cursor - 1) if all_events else 0
        radio_events = [event for event in all_events
                        if event["event_type"] in radio_types]
        self.event_cursor = self.events.sequence
        collected_at = perf_counter()
        metrics = self.simulator.metrics.snapshot() if include_snapshot else None
        nodes = self.simulator.node_snapshot() if include_snapshot else None
        profiled_at = perf_counter()
        return {"time_s": self.env.now / 1e6, "results": results,
                "active_nodes": dict(self.names), "metrics": metrics,
                "nodes": nodes, "radio_events": radio_events,
                "event_gap": event_gap,
                "profile": {"validate_s": validated_at-profile_start,
                    "simpy_run_s": simulated_at-validated_at,
                    "reconcile_s": reconciled_at-simulated_at,
                    "event_collect_s": collected_at-reconciled_at,
                    "snapshot_s": profiled_at-collected_at,
                    "pending_simpy_events": len(self.env._queue),
                    "active_nodes": len(self.names),
                    "retired_nodes": len(self.retired),
                    "allocated_nodes": len(self.simulator.drones),
                    "pending_business_messages": len(self.pending),
                    "queued_packets": sum(node.transmitting_queue.qsize()
                                          for node in self.simulator.drones)}}

    def close(self):
        self.simulator.close()
