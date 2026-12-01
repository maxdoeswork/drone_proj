# Decentralized Search Policy

## Alignment with the project proposal

The proposal specifies that each UAV makes its own route/search decisions, maintains its own map of searched sections, may increase the weight of areas near a discovered target, and receives map updates from nearby peers. The goal is to reduce time to target discovery and avoid searching the same grid areas, while evaluating the effect of packet loss.

`scripts/search_policy.py` implements that decision-making layer. It does not introduce a central route planner.

## Per-drone state

Each `DecentralizedSearchPolicy` instance owns an independent `DroneMap` from `scripts/map.py`, containing:

- the shared static obstacle occupancy derived from `config/simulation.json`;
- a `visited_by` map recording which drone(s) are known to have searched each cell;
- a set of unique target-finding reports, with the reporting drone and estimated detection location;
- grid geometry (30 × 30, 10 m cells, row zero at the south).

The obstacle map is initialized from shared configuration. Each drone has its own visitation map and target findings; these become more complete only when communication succeeds. `search_policy.py` no longer contains a second map implementation: it delegates map state, coordinate conversion, traversal, A*, findings, and snapshot merging to `DroneMap`.

## Goal-selection rule

At each decision point:

1. Convert the current world position to a grid cell and mark it searched.
2. Run one Dijkstra traversal from the current cell to enumerate reachable cells and obtain their obstacle-aware travel costs. This is goal-candidate enumeration, not the final route planner.
3. Exclude blocked cells, the current cell, and every cell this drone knows has already been searched by any drone.
4. Score each remaining cell with a weighted utility:

   `U = w_target*T + w_poi*P + w_swarm*S + w_local*L - w_travel*C + diversity_bonus`

   where every component is normalized to approximately `[0,1]`:

   - `T` — target-clustering evidence, retained from the earlier policy.
   - `P` — proximity to the nearest POI whose grid cell has not yet been searched. Each POI's configured `incentive` scales its attraction, which decays exponentially with distance using `poi_influence_radius_m`.
   - `S` — swarm separation/connectivity. It rewards increasing average distance from locally known peer positions up to a desired separation (`desired_separation_fraction_of_range`, default 0.5 × communication range), multiplied by the fraction of those peers still within communication range. A drone outside range reduces the score; it does not make a candidate illegal.
   - `L` — a bonus for an unsearched cell immediately adjacent (8-connected) to the drone's current cell.
   - `C` — normalized obstacle-aware route cost from the current cell.

5. Select the highest-utility candidate and call A* to construct the actual route.

**A*'s internal heuristic is unchanged.** It remains the admissible octile-distance estimate to the selected goal. The composite function is a goal-selection utility, not a replacement for A*'s `h(n)`. This separation preserves shortest-path behavior for each selected destination while allowing the swarm-search strategy to be tuned independently.

The policy also retains a small deterministic directional preference for drones with similar starting positions. It only helps diversify near-starting choices; it does not override reachability, visited-cell exclusions, or the weighted objective.

### Peer-position input

`choose_next_goal()` and `plan_next_path()` accept an optional `peer_positions` mapping:

```python
peer_positions = {
    "drone_1": (-35.0, 12.0, 15.0),
    "drone_2": (18.0, 44.0, 15.0),
}
path = policy.plan_next_path(current_cell, peer_positions=peer_positions)
```

Coordinates are world-frame metres; x and y are used for the search-separation calculation. These must be positions the drone has locally observed or received as peer telemetry/beacons. The policy does not query a central fleet state. If no peer positions are available, the separation/connectivity component receives a neutral score of 0.5 rather than assuming that the drone is disconnected.

### Initial configurable weights

The values are stored under `search_policy` in `config/simulation.json`:

| Parameter | Default | Meaning |
|---|---:|---|
| `target_clustering` | 1.5 | Strength of target-neighborhood evidence |
| `poi_proximity` | 1.2 | Attraction toward unvisited POIs |
| `swarm_separation_connectivity` | 1.0 | Balance separation with remaining in radio range |
| `local_unseen_neighbors` | 1.0 | Incentive to search immediately adjacent unseen cells |
| `travel_cost` | 0.5 | Penalty for longer routes |
| `poi_influence_radius_m` | 35 | Distance scale of POI attraction |
| `desired_separation_fraction_of_range` | 0.5 | Preferred average separation as a fraction of configured radio range |

These are initial engineering weights, not values specified by the proposal. They should be varied in controlled experiments. The current defaults intentionally keep the communication term soft: exploration can still be worthwhile when it takes a drone beyond range.

## Target-clustering update

When a drone reports a target finding, it records the estimated location at which the target was detected. For each candidate cell, each unique finding contributes a Gaussian spatial influence:

`influence = exp(-distance_squared / (2 × sigma_squared))`

The influences are summed. The policy uses this as a relative likelihood score; it is not normalized and should not be described as a calibrated probability. This directly implements the proposal's idea of giving nearby cells more weight after a target is found.

Use a stable `finding_id` across drones for the same target so that a target report received from multiple peers is not counted multiple times. In simulation, the target's configured ID can serve as that key. The estimated detection coordinates should be the drone's observed location, not the simulator's hidden exact target coordinates.

## Peer map exchange

`create_map_update()` returns a full snapshot of the drone's known visited cells and target findings. `receive_map_update(payload)` merges the snapshot into that drone's own map.

The snapshot is intentionally idempotent. It is safe to receive it more than once, and periodic full snapshots allow a later successful packet to recover information lost through packet loss. This avoids making correctness depend on a reliable delta-delivery mechanism.

The intended runtime flow with the existing `CommunicationBus` is:

```python
# Once per simulation update:
bus.set_position(drone_id, (x, y, z))

# Periodically, for each drone:
bus.send(
    drone_id,
    policies[drone_id].create_map_update(),
    sim_time_ms=sim_time_ms,
    message_type="search_map_snapshot",
)

# Each simulation tick:
for message in bus.advance(sim_time_ms):
    policies[message["recipient"]].receive_map_update(message["payload"])
```

The bus handles range, optional terrain LOS, random packet loss, and delay. The policy handles the meaning of the payload. The bus does not centrally own or reconcile map state.

## Important limitations / next integration work

- The policy core is tested independently; `scripts/drone_control.py` still uses a hard-coded destination and has not been changed to call it.
- The existing bus is in-memory. Since `control_drones.sh` starts one Python process per drone, live PX4 integration needs an IPC transport adapter. The adapter should relay messages without making search decisions.
- `report_target_found()` expects the detection layer to report a stable finding ID and estimated detection location. The policy does not itself inspect Gazebo models. `TargetProximityDetector` provides the proposal's simulation-side distance-to-target rule using configured target positions and the configured detection radius; the runtime then reports the detection to the policy using the drone's estimated location.
- A drone currently marks cells as searched when `observe_position()` or `mark_path_searched()` is called. The runtime must call these as the drone actually traverses cells, not mark an entire planned path as searched before arrival.
- The policy excludes cells known to be visited. It does not yet model partial coverage within a cell, localization uncertainty, battery cost, or drone failures. POI and peer-separation incentives are now part of goal selection.
- If all reachable cells are known visited, `choose_next_goal()` returns `None`. The caller should then report that its currently known search space is exhausted; it should not silently invent a destination.

## Validation

Run from the repository root:

```bash
python3 -m unittest discover -s tests -v
python3 -m py_compile scripts/*.py tests/*.py
```
