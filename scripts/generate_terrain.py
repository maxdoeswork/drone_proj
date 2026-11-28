#!/usr/bin/env python3
"""Generate a lightweight Gazebo Harmonic SDF world and COLLADA terrain meshes.

No Gazebo Python bindings are required. Only the Python standard library is used.
"""
from __future__ import annotations
import argparse
import json
import math
import random
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = ROOT / "config" / "simulation.json"
WORLD_PATH = ROOT / "worlds" / "swarm_world.sdf"
MESH_DIR = ROOT / "worlds" / "meshes"


def load_config(path: Path = CONFIG_PATH) -> dict:
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def terrain_height(x: float, y: float, world: dict) -> float:
    t = world["terrain"]
    h = float(t.get("base_height_m", 0.0))
    h += float(t.get("undulation_amplitude_m", 0.0)) * (
        0.55 * math.sin(x / 31.0) * math.cos(y / 27.0)
        + 0.25 * math.sin((x + y) / 17.0)
    )
    ridge = t.get("ridge", {})
    if ridge.get("enabled", True):
        center_y = float(ridge["centerline_y_m"]) + float(ridge["slope_per_x"]) * x
        across = (y - center_y) / float(ridge["width_sigma_m"])
        along = x / float(ridge["length_sigma_x_m"])
        h += float(ridge["height_m"]) * math.exp(-0.5 * across * across) * math.exp(-0.5 * along * along)
    river = t.get("river", {})
    if river.get("enabled", True):
        dy = abs(y - float(river["centerline_y_m"]))
        half = float(river["width_m"]) * 0.5
        # Smooth depression beneath the visual water surface.
        if dy < half * 1.8:
            depth = float(river["bed_depth_m"])
            h -= depth * math.exp(-0.5 * (dy / max(half * 0.72, 0.1)) ** 4)
    return h


def write_dae(path: Path, vertices: list[tuple[float, float, float]], triangles: list[tuple[int, int, int]]) -> None:
    """Write a minimal COLLADA 1.4.1 triangle mesh."""
    ns = "http://www.collada.org/2005/11/COLLADASchema"
    ET.register_namespace("", ns)
    tag = lambda name: f"{{{ns}}}{name}"
    root = ET.Element(tag("COLLADA"), {"version": "1.4.1"})
    asset = ET.SubElement(root, tag("asset"))
    ET.SubElement(asset, tag("unit"), {"name": "meter", "meter": "1"})
    ET.SubElement(asset, tag("up_axis")).text = "Z_UP"
    lib = ET.SubElement(root, tag("library_geometries"))
    geom = ET.SubElement(lib, tag("geometry"), {"id": "terrain_geometry", "name": "terrain"})
    mesh = ET.SubElement(geom, tag("mesh"))
    source = ET.SubElement(mesh, tag("source"), {"id": "terrain_positions"})
    arr = ET.SubElement(source, tag("float_array"), {"id": "terrain_positions_array", "count": str(len(vertices) * 3)})
    arr.text = " ".join(f"{v:.6f}" for p in vertices for v in p)
    accessor = ET.SubElement(ET.SubElement(source, tag("technique_common")), tag("accessor"),
                              {"source": "#terrain_positions_array", "count": str(len(vertices)), "stride": "3"})
    for axis in ("X", "Y", "Z"):
        ET.SubElement(accessor, tag("param"), {"name": axis, "type": "float"})
    vertices_node = ET.SubElement(mesh, tag("vertices"), {"id": "terrain_vertices"})
    ET.SubElement(vertices_node, tag("input"), {"semantic": "POSITION", "source": "#terrain_positions"})
    # Calculate vertex normals from adjacent triangle faces.
    normals = [[0.0, 0.0, 0.0] for _ in vertices]

    for a, b, c in triangles:
        u = [vertices[b][i] - vertices[a][i] for i in range(3)]
        v = [vertices[c][i] - vertices[a][i] for i in range(3)]

        normal = [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0]
        ]

        for idx in (a, b, c):
            for i in range(3):
                normals[idx][i] += normal[i]

    for normal in normals:
        length = math.sqrt(sum(v * v for v in normal))
        if length > 0:
            for i in range(3):
                normal[i] /= length
        else:
            normal[:] = [0.0, 0.0, 1.0]

    # Export normals to COLLADA.
    source = ET.SubElement(mesh, tag("source"),
                           {"id": "terrain_normals"})

    arr = ET.SubElement(source, tag("float_array"), {
        "id": "terrain_normals_array",
        "count": str(len(normals) * 3)
    })

    arr.text = " ".join(f"{v:.6f}" for n in normals for v in n)

    accessor = ET.SubElement(
        ET.SubElement(source, tag("technique_common")),
        tag("accessor"),
        {
            "source": "#terrain_normals_array",
            "count": str(len(normals)),
            "stride": "3"
        }
    )

    for axis in ("X", "Y", "Z"):
        ET.SubElement(accessor, tag("param"),
                      {"name": axis, "type": "float"})

    # Keep COLLADA sources before the vertices element.
    mesh.remove(source)
    mesh.insert(list(mesh).index(vertices_node), source)

    tris = ET.SubElement(mesh, tag("triangles"),
                         {"count": str(len(triangles))})

    ET.SubElement(tris, tag("input"), {
        "semantic": "VERTEX",
        "source": "#terrain_vertices",
        "offset": "0"
    })

    ET.SubElement(tris, tag("input"), {
        "semantic": "NORMAL",
        "source": "#terrain_normals",
        "offset": "1"
    })

    ET.SubElement(tris, tag("p")).text = " ".join(
        f"{i} {i}" for tri in triangles for i in tri
    )
    scene = ET.SubElement(root, tag("library_visual_scenes"))
    visual_scene = ET.SubElement(scene, tag("visual_scene"), {"id": "Scene", "name": "Scene"})
    node = ET.SubElement(visual_scene, tag("node"), {"id": "terrain_node", "name": "terrain"})
    inst = ET.SubElement(node, tag("instance_geometry"), {"url": "#terrain_geometry"})
    sc = ET.SubElement(root, tag("scene"))
    ET.SubElement(sc, tag("instance_visual_scene"), {"url": "#Scene"})
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)


def make_mesh(world: dict, vertices_per_axis: int) -> tuple[list, list]:
    size = float(world["size_m"])
    half = size / 2.0
    n = max(2, vertices_per_axis)
    vertices = []
    for j in range(n):
        y = -half + size * j / (n - 1)
        for i in range(n):
            x = -half + size * i / (n - 1)
            vertices.append((x, y, terrain_height(x, y, world)))
    triangles = []
    for j in range(n - 1):
        for i in range(n - 1):
            a = j * n + i
            b = a + 1
            c = a + n
            d = c + 1
            triangles.extend(((a, b, d), (a, d, c)))
    return vertices, triangles


def xml_pose(x: float, y: float, z: float = 0.0) -> str:
    return f"{x:.3f} {y:.3f} {z:.3f} 0 0 0"


def add_visual(link: ET.Element, name: str, geom_xml: str, color: str) -> None:
    visual = ET.SubElement(link, "visual", {"name": name})
    ET.SubElement(visual, "geometry").append(ET.fromstring(geom_xml))
    mat = ET.SubElement(visual, "material")
    ET.SubElement(mat, "ambient").text = color
    ET.SubElement(mat, "diffuse").text = color


def add_box_model(world_el, name, x, y, z, sx, sy, sz, color, collision=True):
    model = ET.SubElement(world_el, "model", {"name": name})
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", {"name": "link"})
    ET.SubElement(link, "pose").text = xml_pose(x, y, z)
    add_visual(link, "visual", f'<box><size>{sx} {sy} {sz}</size></box>', color)
    if collision:
        col = ET.SubElement(link, "collision", {"name": "collision"})
        ET.SubElement(col, "geometry").append(ET.fromstring(f'<box><size>{sx} {sy} {sz}</size></box>'))


def add_obstacle(world_el, ob, world):
    x, y = float(ob["x"]), float(ob["y"])
    ground = terrain_height(x, y, world)
    radius, height = float(ob["radius_m"]), float(ob["height_m"])
    model = ET.SubElement(world_el, "model", {"name": ob["id"]})
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", {"name": "link"})
    ET.SubElement(link, "pose").text = xml_pose(x, y, ground)
    if ob["type"] == "tree":
        trunk = ET.SubElement(link, "visual", {"name": "trunk"})
        ET.SubElement(trunk, "pose").text = xml_pose(0, 0, height * 0.34)
        ET.SubElement(ET.SubElement(trunk, "geometry"), "cylinder")
        cyl = trunk.find("geometry/cylinder")
        ET.SubElement(cyl, "radius").text = str(radius * 0.22)
        ET.SubElement(cyl, "length").text = str(height * 0.68)
        m = ET.SubElement(trunk, "material")
        ET.SubElement(m, "ambient").text = "0.28 0.13 0.05 1"
        ET.SubElement(m, "diffuse").text = "0.28 0.13 0.05 1"
        canopy = ET.SubElement(link, "visual", {"name": "canopy"})
        ET.SubElement(canopy, "pose").text = xml_pose(0, 0, height * 0.78)
        ET.SubElement(ET.SubElement(canopy, "geometry"), "sphere")
        ET.SubElement(canopy.find("geometry/sphere"), "radius").text = str(radius * 1.35)
        m2 = ET.SubElement(canopy, "material")
        ET.SubElement(m2, "ambient").text = "0.12 0.32 0.12 1"
        ET.SubElement(m2, "diffuse").text = "0.12 0.32 0.12 1"
        c = ET.SubElement(link, "collision", {"name": "trunk_collision"})
        ET.SubElement(c, "pose").text = xml_pose(0, 0, height * 0.34)
        cg = ET.SubElement(c, "geometry"); cc = ET.SubElement(cg, "cylinder")
        ET.SubElement(cc, "radius").text = str(radius * 0.22); ET.SubElement(cc, "length").text = str(height * 0.68)
    else:
        vis = ET.SubElement(link, "visual", {"name": "rock"})
        ET.SubElement(vis, "pose").text = xml_pose(0, 0, height * 0.35)
        sph = ET.SubElement(ET.SubElement(vis, "geometry"), "sphere")
        ET.SubElement(sph, "radius").text = str(radius)
        mat = ET.SubElement(vis, "material")
        ET.SubElement(mat, "ambient").text = "0.38 0.39 0.40 1"
        ET.SubElement(mat, "diffuse").text = "0.38 0.39 0.40 1"
        c = ET.SubElement(link, "collision", {"name": "rock_collision"})
        ET.SubElement(c, "pose").text = xml_pose(0, 0, height * 0.35)
        cs = ET.SubElement(ET.SubElement(c, "geometry"), "sphere")
        ET.SubElement(cs, "radius").text = str(radius)


def add_person_target(world_el, target, world):
    x, y = float(target["x"]), float(target["y"])
    z = terrain_height(x, y, world)
    model = ET.SubElement(world_el, "model", {"name": target["id"]})
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", {"name": "person_marker"})
    ET.SubElement(model, "pose").text = xml_pose(x, y, z)
    parts = [
        ("torso", "cylinder", 0.95, 0.19, 0.42, "0.85 0.12 0.08 1", (0, 0, 0.92)),
        ("head", "sphere", 0.15, None, None, "0.95 0.72 0.52 1", (0, 0, 1.27)),
        ("left_leg", "cylinder", 0.10, 0.12, 0.52, "0.12 0.16 0.22 1", (-0.10, 0, 0.26)),
        ("right_leg", "cylinder", 0.10, 0.12, 0.52, "0.12 0.16 0.22 1", (0.10, 0, 0.26)),
    ]
    for name, kind, a, b, c, color, pos in parts:
        vis = ET.SubElement(link, "visual", {"name": name})
        ET.SubElement(vis, "pose").text = xml_pose(*pos)
        geo = ET.SubElement(vis, "geometry")
        shape = ET.SubElement(geo, kind)
        if kind == "sphere": ET.SubElement(shape, "radius").text = str(a)
        else:
            ET.SubElement(shape, "radius").text = str(b); ET.SubElement(shape, "length").text = str(c)
        mat = ET.SubElement(vis, "material")
        ET.SubElement(mat, "ambient").text = color; ET.SubElement(mat, "diffuse").text = color


def add_poi(world_el, poi, world):
    x, y = float(poi["x"]), float(poi["y"])
    z = terrain_height(x, y, world)
    model = ET.SubElement(world_el, "model", {"name": poi["id"]})
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", {"name": "marker"})
    ET.SubElement(model, "pose").text = xml_pose(x, y, z)
    cyl = ET.SubElement(link, "visual", {"name": "base"})
    ET.SubElement(cyl, "pose").text = xml_pose(0, 0, 0.45)
    cg = ET.SubElement(ET.SubElement(cyl, "geometry"), "cylinder")
    ET.SubElement(cg, "radius").text = "0.28"; ET.SubElement(cg, "length").text = "0.9"
    m = ET.SubElement(cyl, "material"); ET.SubElement(m, "ambient").text = "0.95 0.62 0.08 1"; ET.SubElement(m, "diffuse").text = "0.95 0.62 0.08 1"
    ball = ET.SubElement(link, "visual", {"name": "top"})
    ET.SubElement(ball, "pose").text = xml_pose(0, 0, 1.05)
    sp = ET.SubElement(ET.SubElement(ball, "geometry"), "sphere")
    ET.SubElement(sp, "radius").text = "0.22"
    m2 = ET.SubElement(ball, "material"); ET.SubElement(m2, "ambient").text = "0.98 0.85 0.18 1"; ET.SubElement(m2, "diffuse").text = "0.98 0.85 0.18 1"


def derive_grid_metadata(cfg: dict, target_positions: list[dict]) -> None:
    world = cfg["world"]
    size = float(world["size_m"])
    cell = float(world["grid_cell_m"])
    rows = cols = int(round(size / cell))
    half = size / 2.0
    def cell_of(x, y):
        col = min(cols - 1, max(0, int(math.floor((float(x) + half) / cell))))
        row = min(rows - 1, max(0, int(math.floor((float(y) + half) / cell))))
        return row, col
    occupied = []
    for ob in world.get("obstacles", []):
        ox, oy, radius = float(ob["x"]), float(ob["y"]), float(ob["radius_m"])
        for row in range(rows):
            cy = -half + (row + 0.5) * cell
            for col in range(cols):
                cx = -half + (col + 0.5) * cell
                dx = max(abs(cx - ox) - cell / 2.0, 0.0)
                dy = max(abs(cy - oy) - cell / 2.0, 0.0)
                if dx * dx + dy * dy <= radius * radius:
                    occupied.append({"row": row, "col": col, "obstacle_id": ob["id"]})
    cfg["grid"] = {"rows": rows, "cols": cols, "cell_size_m": cell,
                   "origin_x_m": -half, "origin_y_m": -half,
                   "row_zero_is_south": True}
    cfg["obstacle_cells"] = occupied
    cfg["target_cells"] = [{"target_id": t["id"], "row": cell_of(t["x"], t["y"])[0],
                            "col": cell_of(t["x"], t["y"])[1]} for t in target_positions]
    cfg["poi_cells"] = [{"poi_id": p["id"], "row": cell_of(p["x"], p["y"])[0],
                         "col": cell_of(p["x"], p["y"])[1]} for p in world.get("points_of_interest", [])]


def make_grid_overlay(world: dict, spacing_m: float = 5.0, width_m: float = 0.07):
    size = float(world["size_m"]); half = size / 2.0
    verts, tris = [], []
    def quad(p0, p1, p2, p3):
        base = len(verts); verts.extend((p0, p1, p2, p3))
        tris.extend(((base, base + 1, base + 2), (base, base + 2, base + 3)))
    coords = [-half + i * float(world["grid_cell_m"]) for i in range(int(round(size / float(world["grid_cell_m"]))) + 1)]
    steps = max(1, int(math.ceil(size / spacing_m)))
    for gx in coords:
        for k in range(steps):
            y0 = -half + size * k / steps; y1 = -half + size * (k + 1) / steps
            z0 = terrain_height(gx, y0, world) + 0.07; z1 = terrain_height(gx, y1, world) + 0.07
            hw = width_m / 2.0
            quad((gx-hw, y0, z0), (gx+hw, y0, z0), (gx+hw, y1, z1), (gx-hw, y1, z1))
    for gy in coords:
        for k in range(steps):
            x0 = -half + size * k / steps; x1 = -half + size * (k + 1) / steps
            z0 = terrain_height(x0, gy, world) + 0.07; z1 = terrain_height(x1, gy, world) + 0.07
            hw = width_m / 2.0
            quad((x0, gy-hw, z0), (x1, gy-hw, z1), (x1, gy+hw, z1), (x0, gy+hw, z0))
    return verts, tris


def build_world(cfg: dict, config_path: Path = CONFIG_PATH) -> None:
    world = cfg["world"]
    MESH_DIR.mkdir(parents=True, exist_ok=True)
    vertices, triangles = make_mesh(world, int(world.get("mesh_vertices_per_axis", 61)))
    write_dae(MESH_DIR / "terrain.dae", vertices, triangles)
    write_dae(MESH_DIR / "terrain_collision.dae", vertices, triangles)
    grid_vertices, grid_triangles = make_grid_overlay(world)
    write_dae(MESH_DIR / "grid_overlay.dae", grid_vertices, grid_triangles)

    sdf = ET.Element("sdf", {"version": "1.9"})
    w = ET.SubElement(sdf, "world", {"name": world.get("name", "sar_search_area")})
    physics = ET.SubElement(w, "physics", {"name": "fast_physics", "type": "ignored"})
    ET.SubElement(physics, "max_step_size").text = "0.004"
    ET.SubElement(physics, "real_time_factor").text = "1.0"
    for filename, name in [
        ("gz-sim-physics-system", "gz::sim::systems::Physics"),
        ("gz-sim-user-commands-system", "gz::sim::systems::UserCommands"),
        ("gz-sim-scene-broadcaster-system", "gz::sim::systems::SceneBroadcaster"),
        ("gz-sim-imu-system", "gz::sim::systems::Imu"),
        ("gz-sim-air-pressure-system", "gz::sim::systems::AirPressure"),
        ("gz-sim-magnetometer-system", "gz::sim::systems::Magnetometer"),
        ("gz-sim-navsat-system", "gz::sim::systems::NavSat")
    ]:
        ET.SubElement(w, "plugin", {"filename": filename, "name": name})
    light = ET.SubElement(w, "light", {"type": "directional", "name": "sun"})
    ET.SubElement(light, "cast_shadows").text = "false"
    ET.SubElement(light, "pose").text = "0 0 180 0 0 0"
    ET.SubElement(light, "diffuse").text = "0.85 0.85 0.82 1"
    ET.SubElement(light, "specular").text = "0.05 0.05 0.05 1"
    ET.SubElement(light, "direction").text = "-0.3 0.2 -1"
    ET.SubElement(w, "gravity").text = "0 0 -9.8"
    spherical = ET.SubElement(w, "spherical_coordinates")
    ET.SubElement(spherical, "surface_model").text = "EARTH_WGS84"
    ET.SubElement(spherical, "world_frame_orientation").text = "ENU"
    ET.SubElement(spherical, "latitude_deg").text = "47.397742"
    ET.SubElement(spherical, "longitude_deg").text = "8.545594"
    ET.SubElement(spherical, "elevation").text = "0"
    ET.SubElement(spherical, "heading_deg").text = "0"

    terrain_model = ET.SubElement(w, "model", {"name": "terrain"})
    ET.SubElement(terrain_model, "static").text = "true"
    link = ET.SubElement(terrain_model, "link", {"name": "terrain_link"})
    visual = ET.SubElement(link, "visual", {"name": "terrain_visual"})
    mesh = ET.SubElement(ET.SubElement(visual, "geometry"), "mesh")
    ET.SubElement(mesh, "uri").text = "meshes/terrain.dae"
    mat = ET.SubElement(visual, "material")
    ET.SubElement(mat, "ambient").text = "0.42 0.52 0.30 1"
    ET.SubElement(mat, "diffuse").text = "0.42 0.52 0.30 1"
    grid_visual = ET.SubElement(link, "visual", {"name": "10m_grid_overlay"})
    grid_mesh = ET.SubElement(ET.SubElement(grid_visual, "geometry"), "mesh")
    ET.SubElement(grid_mesh, "uri").text = "meshes/grid_overlay.dae"
    grid_mat = ET.SubElement(grid_visual, "material")
    ET.SubElement(grid_mat, "ambient").text = "0.18 0.20 0.16 1"
    ET.SubElement(grid_mat, "diffuse").text = "0.18 0.20 0.16 1"
    collision = ET.SubElement(link, "collision", {"name": "terrain_collision"})
    cm = ET.SubElement(ET.SubElement(collision, "geometry"), "mesh")
    ET.SubElement(cm, "uri").text = "meshes/terrain_collision.dae"

    # Water is a visual-only surface; the terrain mesh remains the collision surface.
    river = world["terrain"].get("river", {})
    if river.get("enabled", True):
        size = float(world["size_m"])
        add_box_model(w, "river_visual", 0.0, float(river["centerline_y_m"]), float(river["water_height_m"]),
                      size, float(river["width_m"]), 0.035, "0.12 0.38 0.62 0.72", collision=False)

    pad = world["takeoff_pad"]
    px, py = float(pad["x"]), float(pad["y"])
    pz = terrain_height(px, py, world) + 0.12
    add_box_model(w, "takeoff_pad", px, py, pz, float(pad["size_x_m"]), float(pad["size_y_m"]), 0.24,
                  "0.24 0.27 0.29 1", collision=True)

    for ob in world.get("obstacles", []): add_obstacle(w, ob, world)
    targets = world["targets"]
    target_positions = list(targets.get("positions", []))
    if targets.get("randomize_on_generation", False):
        target_positions = randomized_targets(world, int(targets.get("count", 2)), int(targets.get("random_seed", 42)))
    for target in target_positions: add_person_target(w, target, world)
    derive_grid_metadata(cfg, target_positions)
    # Persist derived grid occupancy and exact target coordinates for reproducibility.
    cfg["world"]["targets"]["positions"] = target_positions
    cfg["world"]["targets"]["count"] = len(target_positions)
    cfg["world"]["targets"]["randomize_on_generation"] = False
    with config_path.open("w", encoding="utf-8") as f:
        json.dump(cfg, f, indent=2)
        f.write("\n")
    for poi in world.get("points_of_interest", []): add_poi(w, poi, world)


    WORLD_PATH.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(sdf, space="  ")
    ET.ElementTree(sdf).write(WORLD_PATH, encoding="utf-8", xml_declaration=True)
    print(f"Generated {WORLD_PATH}")
    print(f"Terrain: {world['size_m']:.0f} m x {world['size_m']:.0f} m; {world['size_m']/world['grid_cell_m']:.0f} x {world['size_m']/world['grid_cell_m']:.0f} logical cells")
    print(f"Obstacles: {len(world.get('obstacles', []))}; targets: {len(target_positions)}; POIs: {len(world.get('points_of_interest', []))}")


def randomized_targets(world: dict, count: int, seed: int) -> list[dict]:
    rng = random.Random(seed)
    half = float(world["size_m"]) / 2.0
    obstacles = world.get("obstacles", [])
    pad = world["takeoff_pad"]
    river = world["terrain"].get("river", {})
    results = []
    attempts = 0
    while len(results) < count and attempts < 10000:
        attempts += 1
        x, y = rng.uniform(-half + 12, half - 12), rng.uniform(-half + 12, half - 12)
        if river.get("enabled", True) and abs(y - float(river["centerline_y_m"])) < float(river["width_m"]) / 2 + 5:
            continue
        if abs(x - float(pad["x"])) < float(pad["size_x_m"]) + 8 and abs(y - float(pad["y"])) < float(pad["size_y_m"]) + 8:
            continue
        if any(math.hypot(x - o["x"], y - o["y"]) < float(o["radius_m"]) + 7 for o in obstacles):
            continue
        if any(math.hypot(x - t["x"], y - t["y"]) < 18 for t in results):
            continue
        results.append({"id": f"target_{len(results)+1:02d}", "x": round(x, 2), "y": round(y, 2)})
    if len(results) != count:
        raise RuntimeError("Could not place all random targets; reduce count or adjust exclusions")
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG_PATH)
    parser.add_argument("--randomize-targets", action="store_true", help="Generate seeded target positions for this world build")
    parser.add_argument("--seed", type=int, help="Override target random seed")
    args = parser.parse_args()
    cfg = load_config(args.config)
    if args.randomize_targets:
        cfg["world"]["targets"]["randomize_on_generation"] = True
    if args.seed is not None:
        cfg["world"]["targets"]["random_seed"] = args.seed
    build_world(cfg, args.config)

if __name__ == "__main__":
    main()
