# Terrain and World Design

## Coordinate system

The world is a square from x = -150 m to +150 m and y = -150 m to +150 m. The logical grid has 30 rows and 30 columns. Cell size is 10 m. Row 0 is the southernmost row; column 0 is the westernmost column. A cell's center is used for grid indexing and visualization.

## Geometry

`generate_terrain.py` evaluates a deterministic analytic surface on a 61 × 61 vertex lattice and triangulates each lattice quad into two faces. This produces a 300 m × 300 m mesh with 5 m vertex spacing. The terrain surface combines:

- a low-amplitude smooth plain undulation;
- one Gaussian-shaped ridge, with configured maximum height of 5 m;
- a shallow depression under the river corridor.

The same terrain surface is written as `terrain.dae` for rendering and `terrain_collision.dae` for collision. `grid_overlay.dae` is a separate visual-only mesh with thin raised strips at each 10 m grid boundary; it is not part of the collision geometry.

The river is a visual-only blue surface at the configured water height. The terrain mesh underneath is depressed to suggest a river bed. The river surface itself is intentionally not a collision object in this phase.

## Static features

- Takeoff pad: 14 m × 14 m flat box at the configured location.
- Trees: cylinder trunks and spherical canopies; trunk collision is included.
- Boulders: spherical visual and collision geometry.
- Targets: simple person-sized static visual markers (torso, head, and legs). Target detection is not implemented here; use the configured target coordinates and 10 m radius in a later detector.
- POIs: yellow vertical markers, separate from targets. Their `type`, `description`, and `incentive` fields are metadata for a later exploration policy; no reward is calculated in this phase.

## Grid occupancy extraction

After world generation, `simulation.json` contains:

- `grid`: dimensions, cell size, origin, and row convention;
- `obstacle_cells`: every logical cell whose square intersects an obstacle's configured circular footprint;
- `target_cells`: cell index for each configured target;
- `poi_cells`: cell index for each POI.

These are derived from world coordinates. They are not a path planner and do not add obstacle inflation for a particular drone size. A later A* implementation can apply its own safety margin.

## Target randomization

The default config uses two explicit target coordinates. `--randomize-targets --seed N` samples 1–3 positions from the map, rejecting positions too close to the river, takeoff pad, obstacles, or another target. Exact sampled positions are written back to the config for reproducibility.

## Performance choices

The terrain is a modest 61 × 61 vertex mesh (3,721 vertices and 7,200 triangles). Lighting is simple, shadows are disabled, and the world has no camera or physics sensors. This is intended to keep the static environment manageable under WSL software rendering. Actual GUI performance depends on the host graphics stack and should be checked locally.
