# Peer-to-Peer Communication Model

## Purpose and boundary

`CommunicationBus` models whether one drone can send a message to another drone. It is transport simulation only: it does not own drone maps, merge map state, choose routes, or connect to PX4 / ROS / Gazebo topics.

## Link eligibility

For each sender-recipient pair:

1. Both drones must have a registered position.
2. 3D Euclidean distance must be less than or equal to `communication.range_m` (default 80 m).
3. If `line_of_sight_enabled` is true, the straight segment between the two radio antennas is sampled at `los_sample_step_m` intervals. If the analytic terrain surface reaches or exceeds the interpolated radio-segment height at any interior sample, terrain blocks the link.

The optional LOS test currently checks terrain only. Trees and boulders do not block radio paths in this first implementation. The default is disabled, as requested.

## Packet loss and delay

An eligible message is dropped with probability `packet_loss_probability`. Otherwise, it is placed in a priority queue with:

`delivery_time = send_time + max(0, delay_ms + uniform(-delay_jitter_ms, +delay_jitter_ms))`

Default values are 5% packet loss, 100 ms fixed delay, and zero jitter. Set the loss probability to 0 for a no-loss baseline or to values such as 0.1 / 0.3 / 0.5 for experiments.

`advance(sim_time_ms)` delivers all due messages. Before delivery, the current link is checked again. If the pair has moved out of range or become terrain-occluded while the packet was in flight, the message is dropped as `link_lost_in_transit`.

## Logging

Every recipient attempt produces a `send` event. A failed range / LOS check or random packet-loss draw produces a `drop` event. A successful release from the queue produces a `delivery` event with observed latency. Events are retained in `bus.events` and optionally appended as JSON Lines to the path passed as `event_log_path`.

Event types:

- `send`: attempt and initial link outcome;
- `drop`: out of range, terrain blocked, random loss, or link lost in transit;
- `delivery`: successful payload delivery.

## API

- `set_position(drone_id, (x, y, z))` or `set_position(drone_id, (x, y))`
- `remove_drone(drone_id)`
- `link_status(drone_a, drone_b)`
- `connected_peers(drone_id)`
- `send(sender_id, payload, recipients=None, sim_time_ms=0, message_type="map_update")`
- `advance(sim_time_ms)`
- `summary()`

Payloads must be JSON-serializable if JSONL event logging is enabled. Map updates can be represented as full maps or compact deltas; the bus treats payloads as opaque.

## Reproducibility

The bus uses a dedicated `random.Random` instance. Its seed comes from `communication.random_seed` unless overridden in the constructor. Given the same call order, positions, configuration, and seed, packet-loss outcomes and delay jitter are reproducible.

## Interpretation caveat

This is a simplified application-level communication model, not a radio-frequency propagation simulator. It does not model bandwidth, contention, interference, antenna patterns, signal strength, retransmissions, routing protocols, or packet fragmentation. These can be introduced later if the research question requires them.
