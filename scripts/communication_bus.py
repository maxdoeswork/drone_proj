#!/usr/bin/env python3
"""Standalone peer-to-peer UAV communication model (no PX4/ROS dependency).

Positions are world-frame metres. Supply (x, y) to place the radio antenna at
terrain_height + configured radio height, or (x, y, z) for an absolute world z.
Call advance(sim_time_ms) as simulation time moves to deliver due messages.
"""
from __future__ import annotations
import argparse
import heapq
import json
import math
import random
from dataclasses import dataclass, asdict
from pathlib import Path
from typing import Any, Iterable

import socket
import time

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = ROOT / "config" / "simulation.json"


def _terrain_height(x: float, y: float, world: dict) -> float:
    t = world["terrain"]
    h = float(t.get("base_height_m", 0.0))
    h += float(t.get("undulation_amplitude_m", 0.0)) * (
        0.55 * math.sin(x / 31.0) * math.cos(y / 27.0)
        + 0.25 * math.sin((x + y) / 17.0)
    )
    ridge = t.get("ridge", {})
    if ridge.get("enabled", True):
        cy = float(ridge["centerline_y_m"]) + float(ridge["slope_per_x"]) * x
        a = (y - cy) / float(ridge["width_sigma_m"])
        b = x / float(ridge["length_sigma_x_m"])
        h += float(ridge["height_m"]) * math.exp(-0.5 * a * a) * math.exp(-0.5 * b * b)
    river = t.get("river", {})
    if river.get("enabled", True):
        dy = abs(y - float(river["centerline_y_m"]))
        half = float(river["width_m"]) * 0.5
        if dy < half * 1.8:
            h -= float(river["bed_depth_m"]) * math.exp(-0.5 * (dy / max(half * 0.72, 0.1)) ** 4)
    return h


@dataclass(frozen=True)
class DronePosition:
    x: float
    y: float
    z: float


@dataclass(order=True)
class _QueuedMessage:
    deliver_at_ms: float
    sequence: int
    message: dict


class CommunicationBus:
    """Range-gated, lossy, delayed peer-to-peer message bus.

    The bus does not create or synchronize drone maps. It transports arbitrary
    JSON-serializable payloads supplied by the caller, e.g. a map delta.
    """
    def __init__(self, config_path: str | Path = DEFAULT_CONFIG,
                 event_log_path: str | Path | None = None, seed: int | None = None):
        with Path(config_path).open("r", encoding="utf-8") as f:
            self.config = json.load(f)
        self.world = self.config["world"]
        self.comm = self.config["communication"]
        self.range_m = float(self.comm["range_m"])
        self.loss_probability = float(self.comm["packet_loss_probability"])
        if not 0.0 <= self.loss_probability <= 1.0:
            raise ValueError("packet_loss_probability must be between 0 and 1")
        self.delay_ms = float(self.comm["delay_ms"])
        self.delay_jitter_ms = float(self.comm.get("delay_jitter_ms", 0))
        self.los_enabled = bool(self.comm.get("line_of_sight_enabled", False))
        self.los_step_m = max(0.25, float(self.comm.get("los_sample_step_m", 2.0)))
        self.radio_height_m = float(self.comm.get("drone_radio_height_m", 12.0))
        self.rng = random.Random(int(self.comm.get("random_seed", 7) if seed is None else seed))
        self.positions: dict[str, DronePosition] = {}
        self._queue: list[_QueuedMessage] = []
        self._sequence = 0
        self._message_counter = 0
        self.events: list[dict] = []
        self.delivered: list[dict] = []
        self.event_log_path = Path(event_log_path) if event_log_path else None
        if self.event_log_path:
            self.event_log_path.parent.mkdir(parents=True, exist_ok=True)

    def set_position(self, drone_id: str, position: Iterable[float]) -> None:
        values = tuple(float(v) for v in position)
        if len(values) == 2:
            x, y = values
            z = _terrain_height(x, y, self.world) + self.radio_height_m
        elif len(values) == 3:
            x, y, z = values
        else:
            raise ValueError("position must be (x, y) or (x, y, z)")
        self.positions[str(drone_id)] = DronePosition(x, y, z)

    def remove_drone(self, drone_id: str) -> None:
        self.positions.pop(str(drone_id), None)

    def _log(self, event: str, **fields) -> dict:
        record = {"event": event, **fields}
        self.events.append(record)
        if self.event_log_path:
            with self.event_log_path.open("a", encoding="utf-8") as f:
                f.write(json.dumps(record, separators=(",", ":"), default=str) + "\n")
        return record

    def _distance(self, a: DronePosition, b: DronePosition) -> float:
        return math.sqrt((a.x-b.x)**2 + (a.y-b.y)**2 + (a.z-b.z)**2)

    def _terrain_blocks_los(self, a: DronePosition, b: DronePosition) -> bool:
        dx, dy, dz = b.x-a.x, b.y-a.y, b.z-a.z
        horizontal = math.hypot(dx, dy)
        samples = max(2, int(math.ceil(horizontal / self.los_step_m)))
        # Endpoints are excluded: the radios are above the terrain surface.
        for i in range(1, samples):
            t = i / samples
            x, y = a.x + t*dx, a.y + t*dy
            line_z = a.z + t*dz
            if _terrain_height(x, y, self.world) >= line_z - 0.05:
                return True
        return False

    def link_status(self, drone_a: str, drone_b: str) -> tuple[bool, str, float | None]:
        if drone_a not in self.positions or drone_b not in self.positions:
            return False, "unknown_drone", None
        a, b = self.positions[drone_a], self.positions[drone_b]
        distance = self._distance(a, b)
        if distance > self.range_m:
            return False, "out_of_range", distance
        if self.los_enabled and self._terrain_blocks_los(a, b):
            return False, "blocked_by_terrain", distance
        return True, "connected", distance

    def connected_peers(self, drone_id: str) -> list[str]:
        return [other for other in self.positions if other != drone_id and self.link_status(drone_id, other)[0]]

    def send(self, sender_id: str, payload: Any, recipients: Iterable[str] | None = None,
             sim_time_ms: float = 0.0, message_type: str = "map_update") -> list[str]:
        """Attempt one message per recipient; return recipient IDs queued for delivery."""
        if sender_id not in self.positions:
            raise KeyError(f"Unknown sender drone: {sender_id}")
        if recipients is None:
            recipient_ids = [d for d in self.positions if d != sender_id]
        else:
            recipient_ids = list(dict.fromkeys(str(d) for d in recipients if str(d) != sender_id))
        if not recipient_ids:
            self._log("send", sim_time_ms=sim_time_ms, sender=sender_id, recipient=None,
                      message_id=None, message_type=message_type, outcome="no_recipients")
            return []
        queued = []
        for recipient_id in recipient_ids:
            self._message_counter += 1
            msg_id = f"msg_{self._message_counter:06d}"
            ok, reason, distance = self.link_status(sender_id, recipient_id)
            self._log("send", sim_time_ms=sim_time_ms, sender=sender_id, recipient=recipient_id,
                      message_id=msg_id, message_type=message_type, distance_m=distance,
                      outcome="eligible" if ok else reason)
            if not ok:
                self._log("drop", sim_time_ms=sim_time_ms, sender=sender_id, recipient=recipient_id,
                          message_id=msg_id, reason=reason, distance_m=distance)
                continue
            if self.rng.random() < self.loss_probability:
                self._log("drop", sim_time_ms=sim_time_ms, sender=sender_id, recipient=recipient_id,
                          message_id=msg_id, reason="random_packet_loss", distance_m=distance)
                continue
            jitter = self.rng.uniform(-self.delay_jitter_ms, self.delay_jitter_ms) if self.delay_jitter_ms else 0.0
            delay = max(0.0, self.delay_ms + jitter)
            message = {
                "message_id": msg_id,
                "message_type": message_type,
                "sender": sender_id,
                "recipient": recipient_id,
                "sent_at_ms": float(sim_time_ms),
                "deliver_at_ms": float(sim_time_ms) + delay,
                "distance_m": distance,
                "payload": payload
            }
            self._sequence += 1
            heapq.heappush(self._queue, _QueuedMessage(message["deliver_at_ms"], self._sequence, message))
            queued.append(recipient_id)
        return queued

    def advance(self, sim_time_ms: float) -> list[dict]:
        """Deliver all queued messages whose due time is <= sim_time_ms."""
        newly_delivered = []
        while self._queue and self._queue[0].deliver_at_ms <= float(sim_time_ms):
            item = heapq.heappop(self._queue)
            message = item.message
            # Re-check connectivity at delivery time. A link that disappears
            # during transit causes the in-flight packet to be discarded.
            ok, reason, distance = self.link_status(message["sender"], message["recipient"])
            if not ok:
                self._log("drop", sim_time_ms=sim_time_ms, sender=message["sender"],
                          recipient=message["recipient"], message_id=message["message_id"],
                          reason=f"link_lost_in_transit:{reason}", distance_m=distance)
                continue
            delivered = dict(message)
            delivered["delivered_at_ms"] = float(sim_time_ms)
            newly_delivered.append(delivered)
            self.delivered.append(delivered)
            self._log("delivery", sim_time_ms=sim_time_ms, sender=message["sender"],
                      recipient=message["recipient"], message_id=message["message_id"],
                      message_type=message["message_type"], distance_m=distance,
                      latency_ms=float(sim_time_ms)-message["sent_at_ms"], payload=message["payload"])
        return newly_delivered

    @property
    def pending_count(self) -> int:
        return len(self._queue)

    def summary(self) -> dict:
        counts = {}
        for event in self.events:
            counts[event["event"]] = counts.get(event["event"], 0) + 1
        return {"range_m": self.range_m, "packet_loss_probability": self.loss_probability,
                "delay_ms": self.delay_ms, "line_of_sight_enabled": self.los_enabled,
                "event_counts": counts, "pending_messages": self.pending_count,
                "delivered_messages": len(self.delivered)}

def start_communication():
    bus = CommunicationBus()

    # setting up socket for communication
    server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    server.bind(("127.0.0.1", 15000))
    server.settimeout(0.01)

    # keep track of drone socket addrs
    drone_sockets = {}
    # to measure time for advance()
    start_time = time.monotonic()

    found_targets = set()
    num_targets = bus.world["targets"]["count"]

    while True:
        try:
            # try to receive positions from drones, update if necessary
            data, addr = server.recvfrom(65535)
            msg = json.loads(data.decode())
            drone_id = str(msg["drone_id"])
            drone_sockets[drone_id] = addr

            # update position of drones if msg received
            bus.set_position(drone_id, msg["position"])

            for finding in msg["map_data"]["findings"]:
                found_targets.add(finding["finding_id"])
            if (len(found_targets) >= num_targets):
                finished_msg = {"message_type": "finished"}

                for addr in drone_sockets.values():
                    server.sendto(json.dumps(finished_msg).encode(), addr)

            sim_time_ms = (time.monotonic() - start_time) * 1000
            # queue messages (map data) for applicable drones
            bus.send(drone_id, msg["map_data"], sim_time_ms = sim_time_ms)
        except socket.timeout:
            pass

        # deliver the messages that have been waiting in the queue for long enough
        # (simulate transmissio ndelay)
        sim_time_ms = (time.monotonic() - start_time) * 1000
        for msg in bus.advance(sim_time_ms):
            if msg["recipient"] in drone_sockets:
                server.sendto(json.dumps(msg).encode(), drone_sockets[msg["recipient"]])


def demo():
    bus = CommunicationBus(event_log_path=ROOT / "data" / "communication_events.jsonl")
    bus.set_position("drone_1", (-40, 0, 15))
    bus.set_position("drone_2", (20, 0, 15))
    bus.set_position("drone_3", (90, 0, 15))
    print("Connected to drone_1:", bus.connected_peers("drone_1"))
    queued = bus.send("drone_1", {"kind": "map_delta", "visited_cells": [[2, 3], [2, 4]]}, sim_time_ms=0)
    print("Queued recipients:", queued)
    print("Delivered at 99 ms:", bus.advance(99))
    print("Delivered at 100 ms:", bus.advance(100))
    print("Summary:", json.dumps(bus.summary(), indent=2))

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demo", action="store_true", help="Run a small deterministic API demo")
    parser.add_argument("--run", action="store_true", help="Run communication bus for drones")
    args = parser.parse_args()

    if args.demo: demo()
    elif args.run: start_communication()
    else: print("Import CommunicationBus from scripts.communication_bus; use --demo for a quick test or --run to start communication between drones.")
