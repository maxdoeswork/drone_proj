# SAR Swarm Environment<!-- — Terrain + Communication 
(Phase 1)

This package intentionally implements **only** the two requested foundations:

1. A lightweight Gazebo Harmonic search-area world and its 30 × 30 logical grid.
2. A standalone Python peer-to-peer communication bus with range gating, optional terrain line-of-sight, packet loss, delay, and event logging.

It does **not** launch PX4, spawn drones, implement A*, maintain drone maps, detect targets from cameras, or simulate batteries/failures.
-->
## Problem
Search and rescue is a very important field of research. When attempting to search for people
who are missing or in distress, time is of utmost importance, as oftentimes, these people may be
in dangerous situations. This means that optimizing search methods is extremely necessary. In
many search and rescue operations, UAVs are used, due to their efficiency in covering ground
and ability to reach areas that humans may be unable to. The ability to attach various sensors also
allows people to receive data undetectable by the human eye.


Although UAVs are an effective method of search and rescue, they also come with tradeoffs. A
big problem is managing battery life, as a small UAV has a limit to how big its battery can be.
Additionally, one drone would only be able to do so much, much like how a single person would
not be able to search very far. A solution to this would obviously be to deploy multiple drones.
With UAV swarms, when utilizing a centralized system, a ground station manages the entire
swarm. Although this allows swarms to potentially be more coordinated and efficient, it may
prove inefficient in areas where communication isn’t as consistent or may fail often.

## Solution

The emerging platform that we are planning to use are UAVs, specifically trying to simulate a
group of UAVs where each UAV will make its own decision on where to go rather than utilizing
a central unit to plan out routes and manage communication. Each drone will have a map of the
search area, allowing it to know which sections have already been searched. The map may also
include some metric for determining which areas the search target is more likely to be in. The
drones will use their individual maps to determine where to travel next. There may be multiple
search targets at times, in which case the drones will update their map once they locate a target in
order to give more weight to the nearby areas where the target was found, under the assumption
that targets are likely to be close together.


Each drone will get map updates from other drones, potentially using methods such as peer to
peer communication protocols or broadcasting. Communication will be possible if two drones
are close enough to each other.


By implementing a drone swarm in such a way, the issue of communication failures becomes
less of a problem, allowing utilization of drones in areas where sending messages or packets may
fail frequently. Additionally, this implementation can be handy in case one of the drones in the
swarm runs into some issue and stops working, such as when the battery is drained.
Our main goal is to ensure that the drones are able to locate the given target as quickly as
possible. Our main metric in evaluating the drone swarm will be seeing how long the drones take
to locate the target. It is also important to see if the drones are able to avoid the same areas in the
grid. We will measure the drone performance by adjusting the amount of packet loss that occurs
and seeing how it affects the performance of the drones.

# TLDR Steps:
Detailed Instructions are in "Detailed Instructions" section.
## Requirements
- Ubuntu (we tested everything on WSL2)
- Python 3.10+ (standard library only)
- Gazebo Harmonic (`gz sim`)
## Setup
Install PX4, project is configured to use PX4 from ~/PX4-Autopilot. To change this, change the directory on the first line of "project/scripts/spawn_drones.sh".
```bash
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
```
install the necessary dependencies:
```bash
cd ~/PX4-Autopilot
bash ./Tools/setup/ubuntu.sh
make px4_sitl
```
A restart of the terminal may potentially be needed.

Next, from project directory, generate the Gazebo world.
```bash
python3 scripts/generate_terrain.py
```

In the drone_proj directory, create a virtual environment.
```bash
sudo apt install python3-venv
python3 -m venv .venv
```

Activate environment (must be done in directory that environment was created in):
```bash
source .venv/bin/activate
```
Install dependencies from project directory:
```bash
python -m pip install -r documentation/required_packages.txt
```
Create the Gazebo terrain.
```bash
python3 scripts/generate_terrain.py
```

## Running Simulation
Set Gazebo paths.
```bash
export GZ_SIM_RESOURCE_PATH="$PWD/worlds:$HOME/PX4-Autopilot/Tools/simulation/gz/models:$GZ_SIM_RESOURCE_PATH"
```
Running everything will require 4 terminals, each in the project directory "drone_proj/".
Launch Gazebo in one terminal.
```bash
gz sim worlds/swarm_world.sdf
```
Start communication bus in a different terminal.
```bash
python3 scripts/communication_bus.py --run
```
Spawn in drones in a third terminal. Change the variable <num_drones> to the desired amount of drones to spawn in.
```bash
bash scripts/spawn_drones.sh <num_drones>
```
In a fourth terminal, run the script to control the drones. <num_drones> must be the same value as the one used previously.
```bash
bash scripts/control_drones.sh <num_drones>
```










# Detailed Instructions
## World contents

- 300 m × 300 m terrain, represented by a generated COLLADA triangle mesh used for both visual and collision geometry.
- 30 × 30 logical cells at 10 m per cell, with a visible grid overlay.
- Mostly level plains, one low ridge (about 5 m maximum), and a shallow river corridor represented by a visual water surface over a depressed terrain bed.
- Four tree obstacles and four boulders, all static.
- One 14 m × 14 m takeoff pad.
- Two person-sized static target markers by default (1–3 supported through configuration).
- Five separate POI markers. POIs are landmarks / exploration-interest locations, **not** targets.

## Requirements

- Ubuntu
- Python 3.10+ (standard library only)
- Gazebo Harmonic (`gz sim`)

## Generate / regenerate the world

From this directory:

```bash
python3 scripts/generate_terrain.py
```

The command writes:

- `worlds/swarm_world.sdf`
- `worlds/meshes/terrain.dae`
- `worlds/meshes/terrain_collision.dae`
- `worlds/meshes/grid_overlay.dae`

It also fills derived `grid`, `obstacle_cells`, `target_cells`, and `poi_cells` fields in `config/simulation.json`. The obstacle-cell list is derived by intersecting each obstacle's configured circular footprint with the 10 m grid cells.

Run the world from this project directory:

```bash
GZ_SIM_RESOURCE_PATH="$PWD/worlds:$GZ_SIM_RESOURCE_PATH" gz sim worlds/swarm_world.sdf
```

If your shell does not have `GZ_SIM_RESOURCE_PATH` set, the command above still works because it appends an empty value. For a server-only check:

```bash
gz sim -s worlds/swarm_world.sdf
```

The world uses simple lighting and disables shadows. The terrain is a normal triangle mesh, not a Gazebo heightmap / Terra terrain object.

## Configure targets

Edit `world.targets.positions` in `config/simulation.json` to set exact coordinates. Keep `count` consistent with the number of entries and use 1–3 targets for the intended experiment.

For seeded random placement:

```bash
python3 scripts/generate_terrain.py --randomize-targets --seed 123
```

This generates target locations away from the river, takeoff pad, and obstacle footprints, then writes the exact generated positions back to the JSON file so that the world and config remain reproducible. Re-run with the same seed and unchanged terrain configuration to reproduce the same positions.

## Communication bus quick start

The communication layer is independent of Gazebo / PX4. 

```python
from scripts.communication_bus import CommunicationBus

bus = CommunicationBus(event_log_path="data/communication_events.jsonl")
bus.set_position("drone_1", (-40, 0, 15))
bus.set_position("drone_2", (20, 0, 15))

# Send a map delta at simulation time 0 ms.
bus.send(
    "drone_1",
    {"kind": "map_delta", "visited_cells": [[2, 3], [2, 4]]},
    sim_time_ms=0,
)

# Advance with simulation time; configured 100 ms delay means it is not due at 99 ms.
received = bus.advance(100)
print(received)
```

Or run the small demonstration:

```bash
python3 scripts/communication_bus.py --demo
```

### Position convention

- `set_position(id, (x, y, z))`: all values are world-frame metres; `z` is the absolute world height of the radio antenna.
- `set_position(id, (x, y))`: the bus estimates the antenna height as terrain height + `drone_radio_height_m` from the config.
- Range is 3D Euclidean distance and is inclusive at the configured maximum (`distance <= range_m`).
- A message is sent separately to each selected peer. The sender is never included as its own recipient.
- A packet is queued after range / LOS checks and the packet-loss draw. `advance(sim_time_ms)` releases due messages.
- The link is checked again at delivery time; if the drones have moved out of range (or become terrain-occluded), the in-flight message is dropped.

## Tests

From this directory:

```bash
python3 -m unittest discover -s tests -v
```

The tests exercise the Python generator and communication logic. They do not replace opening the world in your local Gazebo Harmonic installation; rendering and mesh-collision behavior must be verified on the target WSL machine.

## Decentralized search policy

The policy implementation is in `scripts/search_policy.py`; its map state and pathfinding are provided by `scripts/map.py` (`DroneMap`). Read `SEARCH_POLICY.md` for the decision rules and API.

A minimal example:

```python
import json
from scripts.search_policy import DecentralizedSearchPolicy, TargetProximityDetector

with open("config/simulation.json", encoding="utf-8") as f:
    config = json.load(f)

policy = DecentralizedSearchPolicy("drone_0", config)
detector = TargetProximityDetector(config)
current_x, current_y = -118.0, -118.0
current_cell = policy.observe_position(current_x, current_y)
# Supply only peer positions this drone has locally observed/received.
known_peer_positions = {
    "drone_1": (-35.0, 12.0, 15.0),
    "drone_2": (18.0, 44.0, 15.0),
}
path = policy.plan_next_path(current_cell, peer_positions=known_peer_positions)
print("Next path:", path)

# The simulator-side proximity detector checks the configured 10 m radius.
# When it reports a target, pass the drone's estimated location to the policy.
for target_id in detector.detect(current_x, current_y):
    policy.report_target_found(target_id, current_x, current_y)

# In the flight loop, mark each cell only after the drone reaches it:
for next_cell in (path or [])[1:]:
    # await fly_to_cell(next_cell)
    policy.map.mark_visited(next_cell, policy.drone_id)

# After the simulator reports a target detection, use the estimated
# detection location (not the hidden exact target coordinate):
policy.report_target_found("target_01", estimated_x=-40.0, estimated_y=35.0)

# Periodically broadcast the full, idempotent knowledge snapshot.
snapshot = policy.create_map_update()
```

A received snapshot is merged with `policy.receive_map_update(payload)`. The policy never reads another drone's in-memory map directly. Full snapshots are intentionally repeatable: a later successful transmission can recover facts lost in an earlier packet.

The goal-selection utility combines target-clustering evidence, attraction toward unvisited configured POIs, average separation from locally known peer positions while rewarding peers remaining within communication range, nearby unexplored cells, and normalized travel cost. The POI incentive and policy weights are configurable under `search_policy` in `config/simulation.json`. A*'s internal octile-distance heuristic remains unchanged; the composite utility chooses the goal, then A* finds the obstacle-aware route. The target-clustering score is a relative Gaussian influence, not a statistically calibrated probability distribution.


# Drone Instructions


## Setup Virtual Environment
There are a number of python packages that need to be installed for the drone to work.

In the drone_proj directory, create a virtual environment 
```bash
sudo apt install python3-venv
python3 -m venv .venv
```

Activate environment (must be done in directory that environment was created in):
```bash
source .venv/bin/activate
```
Install dependencies:
```bash
python -m pip install -r documentation/required_packages.txt
```

Use
```bash
deactivate
```
to deactivate the virtual environment.
## Install PX4 Autopilot

PX4 is installed through cloning a github repository:

```bash
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
```
The project is configured to use PX4 from ~/PX4-Autopilot. To change this, change the directory on the first line of "project/scripts/spawn_drones.sh".

Then install the necessary dependencies:
```bash
cd ~/PX4-Autopilot
bash ./Tools/setup/ubuntu.sh
make px4_sitl
```
A restart of the terminal may potentially be needed.

## Set Up Communication Bus
We chose to simulate communication through the creation of a communication bus that would take care of sending and receiving messages between drones. It also allows us to change parameters such as message loss and communication range. To start up communication, run the command:
```bash
python3 scripts/communication_bus.py --run
```
Run this before spawning in drones.


## Spawning Drones

Before launching Gazebo, use the following command:
```bash
export GZ_SIM_RESOURCE_PATH="$PWD/worlds:$HOME/PX4-Autopilot/Tools/simulation/gz/models:$GZ_SIM_RESOURCE_PATH"
```
This command allows Gazebo to know where the path of the drone model is.

Then, run Gazebo:
```bash
gz sim worlds/swarm_world.sdf
```
Alternatively, use this command if the first fails:
```bash
gz sim -r --render-engine ogre -v 4 worlds/swarm_world.sdf
```
This launches Gazebo with a different rendering engine.

Next, go the the PX4 directory. To spawn in a single drone (for spawning multiple drones, skip to next section), use the following command :
```bash
PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=sar_search_area PX4_GZ_MODEL_POSE="-118,-118,0.6,0,0,0" make px4_sitl gz_x500
```
PX4_GZ_STANDALONE = 1 makes PX4 connect to an already open Gazebo simulation.

PX4_GZ_WORLD specifies the Gazebo world.

PX4_GZ_MODEL_POSE tells the drone where to spawn.

gz_x500 is the drone model.

## Spawning in Multiple Drones
In order to spawn in multiple drones, utilize the shell script file spawn_drones.sh in the scripts/ folder of the project.
```bash
bash scripts/spawn_drones.sh <num_drones>
```
Assuming all the prior setup up to launching Gazebo is done, the script should spawn in <num_drones> drones. To stop the PX4 processes, simply use Ctrl+C, or use the following command in a separate terminal:
```bash
pkill -x px4
```

# Drone Controller
The code that controls the drone is located at scripts/drone_control.py. In order to run it, simply use the command:
```bash
python3 scripts/drone_control.py <drone_id>
```
For a single spawned in drone, the drone_id will be 0, so use <drone_id> = 0.

For multiple spawned in drones, instead use the shell script file scripts/control_drones.sh.
```bash
bash scripts/control_drones.sh <num_drones>
```
However many drones were spawned in using the spawn_drones.sh script should be used as <num_drones>. The script will automatically launch python processes with drone_ids that correspond to each drone.
