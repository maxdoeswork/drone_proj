"""Per-drone occupancy/search map and grid path-planning utilities.

DroneMap is the single source of truth for map geometry, obstacle occupancy,
visited-cell provenance, target findings, peer snapshot merging, and A*.
Each drone should own a separate DroneMap instance. Maps are shared only by
exporting and explicitly merging snapshots received from peers.
"""
from __future__ import annotations

import heapq
import json
import math
from pathlib import Path
from typing import Any, Mapping

import numpy as np

CARDINAL_COST = 1.0
DIAGONAL_COST = math.sqrt(2.0)


class DroneMap:
    def __init__(self, rows: int | Mapping[str, Any], columns: int | None = None):
        # Preserve the original DroneMap(rows, columns) constructor while also
        # allowing DroneMap(config) for the integrated search-policy API.
        self.terrain_map = np.zeros((1, 1), dtype=np.uint8)
        self.visitation_map = np.zeros((1, 1), dtype=np.uint8)
        self.visited_by: dict[tuple[int, int], set[str]] = {}
        self.findings: dict[str, dict[str, Any]] = {}
        self._applied_update_ids: set[str] = set()
        self.cell_size = 1.0
        self.origin_x = 0.0
        self.origin_y = 0.0
        if isinstance(rows, Mapping):
            self.set_config(rows)
        else:
            if columns is None:
                raise ValueError("columns is required when constructing DroneMap with row count")
            self.rows = int(rows)
            self.columns = int(columns)
            self.terrain_map = np.zeros((self.rows, self.columns), dtype=np.uint8)
            self.visitation_map = np.zeros((self.rows, self.columns), dtype=np.uint8)

    @classmethod
    def from_config(cls, config: Mapping[str, Any]) -> "DroneMap":
        return cls(config)

    @classmethod
    def from_file(cls, config_path: str | Path) -> "DroneMap":
        with Path(config_path).open("r", encoding="utf-8") as handle:
            return cls(json.load(handle))

    @property
    def cols(self) -> int:
        return self.columns

    @property
    def cell_size_m(self) -> float:
        return self.cell_size

    @property
    def origin_x_m(self) -> float:
        return self.origin_x

    @property
    def origin_y_m(self) -> float:
        return self.origin_y

    @property
    def blocked(self) -> set[tuple[int, int]]:
        rows, cols = np.where(self.terrain_map == 1)
        return set(zip(rows.tolist(), cols.tolist()))

    def set_config(self, contents: Mapping[str, Any]) -> None:
        grid = contents["grid"]
        self.rows = int(grid["rows"])
        self.columns = int(grid["cols"])
        self.cell_size = float(grid["cell_size_m"])
        self.origin_x = float(grid["origin_x_m"])
        self.origin_y = float(grid["origin_y_m"])
        if self.rows <= 0 or self.columns <= 0 or self.cell_size <= 0:
            raise ValueError("Grid dimensions and cell size must be positive")

        self.terrain_map = np.zeros((self.rows, self.columns), dtype=np.uint8)
        self.visitation_map = np.zeros((self.rows, self.columns), dtype=np.uint8)
        self.visited_by = {}
        self.findings = {}
        self._applied_update_ids = set()
        for obstacle in contents.get("obstacle_cells", []):
            row, col = int(obstacle["row"]), int(obstacle["col"])
            if 0 <= row < self.rows and 0 <= col < self.columns:
                self.terrain_map[row, col] = 1

    def set_map(self, json_file: str | Path) -> None:
        """Load the grid and obstacle cells from a simulation JSON file."""
        with Path(json_file).open("r", encoding="utf-8") as handle:
            self.set_config(json.load(handle))

    def in_bounds(self, cell: tuple[int, int]) -> bool:
        row, col = int(cell[0]), int(cell[1])
        return 0 <= row < self.rows and 0 <= col < self.columns

    def is_blocked(self, cell: tuple[int, int]) -> bool:
        return self.in_bounds(cell) and bool(self.terrain_map[cell[0], cell[1]] == 1)

    def is_traversable(self, cell: tuple[int, int]) -> bool:
        return self.in_bounds(cell) and not self.is_blocked(cell)

    def visitable_cell(self, row: int, col: int) -> bool:
        return self.is_traversable((row, col))

    def convert_cell_to_coordinates(self, row: int, col: int) -> tuple[float, float]:
        x = self.origin_x + (int(col) + 0.5) * self.cell_size
        y = self.origin_y + (int(row) + 0.5) * self.cell_size
        return x, y

    def cell_to_coordinate(self, cell: tuple[int, int]) -> tuple[float, float]:
        return self.convert_cell_to_coordinates(cell[0], cell[1])

    def convert_coordinates_to_cell(self, x: float, y: float) -> tuple[int, int]:
        col = math.floor((float(x) - self.origin_x) / self.cell_size)
        row = math.floor((float(y) - self.origin_y) / self.cell_size)
        return row, col

    def coordinate_to_cell(self, x: float, y: float) -> tuple[int, int]:
        return self.convert_coordinates_to_cell(x, y)

    def get_valid_neighbors(self, row: int, col: int):
        yield from self.neighbors((row, col))

    def neighbors(self, cell: tuple[int, int]):
        row, col = cell
        for dr, dc in (
            (-1, 0), (1, 0), (0, -1), (0, 1),
            (-1, -1), (-1, 1), (1, -1), (1, 1),
        ):
            nxt = (row + dr, col + dc)
            if not self.is_traversable(nxt):
                continue
            # Do not allow a diagonal move through the corner of an obstacle.
            if dr and dc:
                if self.is_blocked((row + dr, col)) or self.is_blocked((row, col + dc)):
                    continue
                cost = DIAGONAL_COST
            else:
                cost = CARDINAL_COST
            yield nxt, cost

    def heuristic(self, start: tuple[int, int], end: tuple[int, int]) -> float:
        dr = abs(int(start[0]) - int(end[0]))
        dc = abs(int(start[1]) - int(end[1]))
        return max(dr, dc) + (DIAGONAL_COST - 1.0) * min(dr, dc)

    def reachable_costs(self, start: tuple[int, int]) -> dict[tuple[int, int], float]:
        """Shortest obstacle-aware costs from start to every reachable cell."""
        start = (int(start[0]), int(start[1]))
        if not self.is_traversable(start):
            return {}
        costs = {start: 0.0}
        frontier = [(0.0, start)]
        while frontier:
            cost, current = heapq.heappop(frontier)
            if cost != costs.get(current):
                continue
            for nxt, step_cost in self.neighbors(current):
                new_cost = cost + step_cost
                if new_cost < costs.get(nxt, math.inf):
                    costs[nxt] = new_cost
                    heapq.heappush(frontier, (new_cost, nxt))
        return costs

    def a_star(self, start_coords: tuple[int, int], end_coords: tuple[int, int]):
        """Return an optimal 8-connected path including start and destination."""
        start = (int(start_coords[0]), int(start_coords[1]))
        goal = (int(end_coords[0]), int(end_coords[1]))
        if not self.is_traversable(start) or not self.is_traversable(goal):
            return None
        frontier = [(self.heuristic(start, goal), 0.0, start)]
        predecessors: dict[tuple[int, int], tuple[int, int]] = {}
        g_score = {start: 0.0}
        closed: set[tuple[int, int]] = set()
        while frontier:
            _, _, current = heapq.heappop(frontier)
            if current in closed:
                continue
            if current == goal:
                path = [current]
                while current in predecessors:
                    current = predecessors[current]
                    path.append(current)
                return list(reversed(path))
            closed.add(current)
            for nxt, step_cost in self.neighbors(current):
                if nxt in closed:
                    continue
                tentative = g_score[current] + step_cost
                if tentative < g_score.get(nxt, math.inf):
                    predecessors[nxt] = current
                    g_score[nxt] = tentative
                    heapq.heappush(
                        frontier,
                        (tentative + self.heuristic(nxt, goal), -tentative, nxt),
                    )
        return None

    def mark_visited(self, row, col=None, drone_id: str | None = None) -> bool:
        """Mark a cell visited, preserving both old and integrated call forms.

        Legacy: mark_visited(row, col)
        Integrated: mark_visited((row, col), drone_id)
        """
        if isinstance(row, (tuple, list)):
            cell = (int(row[0]), int(row[1]))
            source = str(col if col is not None else drone_id or "local")
        else:
            if col is None or isinstance(col, str):
                raise TypeError("Legacy mark_visited requires row and integer column")
            cell = (int(row), int(col))
            source = str(drone_id or "local")
        if not self.is_traversable(cell):
            return False
        sources = self.visited_by.setdefault(cell, set())
        before = len(sources)
        sources.add(source)
        self.visitation_map[cell[0], cell[1]] = 1
        return len(sources) > before

    def is_visited(self, row: int, col: int) -> bool:
        return bool(self.visitation_map[int(row), int(col)] == 1)

    def is_known_visited(self, cell: tuple[int, int]) -> bool:
        return bool(self.visitation_map[cell[0], cell[1]] == 1) if self.in_bounds(cell) else False

    def visited_cells(self) -> set[tuple[int, int]]:
        rows, cols = np.where(self.visitation_map == 1)
        return set(zip(rows.tolist(), cols.tolist()))

    def record_target_finding(self, finding_id: str, x: float, y: float, source: str) -> bool:
        key = str(finding_id)
        if key in self.findings:
            return False
        self.findings[key] = {
            "finding_id": key,
            "x": float(x),
            "y": float(y),
            "source": str(source),
        }
        return True

    def target_likelihood(self, cell: tuple[int, int], sigma_m: float = 20.0) -> float:
        x, y = self.cell_to_coordinate(cell)
        sigma = max(float(sigma_m), 1e-6)
        sigma2 = sigma * sigma
        return sum(
            math.exp(-((x - finding["x"]) ** 2 + (y - finding["y"]) ** 2) / (2.0 * sigma2))
            for finding in self.findings.values()
        )

    def export_update(self, sender_id: str) -> dict[str, Any]:
        return {
            "kind": "search_map_snapshot",
            "version": 1,
            "sender": str(sender_id),
            "visited": [
                {"row": row, "col": col, "sources": sorted(sources)}
                for (row, col), sources in sorted(self.visited_by.items())
            ],
            "findings": [dict(value) for _, value in sorted(self.findings.items())],
        }

    def merge_update(self, update: Mapping[str, Any]) -> int:
        if update.get("kind") != "search_map_snapshot":
            raise ValueError("Unsupported map update kind")
        sender = str(update.get("sender", "unknown"))
        update_id = str(update.get("update_id", ""))
        if update_id and update_id in self._applied_update_ids:
            return 0
        changed = 0
        for item in update.get("visited", []):
            cell = (int(item["row"]), int(item["col"]))
            for source in (item.get("sources") or [sender]):
                changed += int(self.mark_visited(cell, str(source)))
        for finding in update.get("findings", []):
            changed += int(self.record_target_finding(
                finding["finding_id"], finding["x"], finding["y"],
                finding.get("source", sender),
            ))
        if update_id:
            self._applied_update_ids.add(update_id)
        return changed


class SearchMap(DroneMap):
    """Backward-compatible name; all map behavior now lives in DroneMap."""

    def __init__(self, config: Mapping[str, Any]):
        super().__init__(config)
