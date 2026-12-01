#!/usr/bin/env python3
"""Decentralized, per-drone search policy for the SAR swarm.

This module deliberately has no PX4, Gazebo, ROS, or network dependency.
Each drone owns one DecentralizedSearchPolicy instance and makes decisions
from its own DroneMap. A policy exports an idempotent map snapshot; the
existing CommunicationBus transports that snapshot to peers in range.

Grid convention matches scripts/map.py:
  row 0 is the southernmost row; col 0 is the westernmost column.
"""
from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
from typing import Iterable, Mapping, Any, Sequence


try:  # package import: python -m scripts.search_policy
    from .map import DroneMap, SearchMap
except ImportError:  # direct script import from scripts/
    from map import DroneMap, SearchMap


class TargetProximityDetector:
    """Simulation-side target detector using the proposal's radius rule.

    This component is an oracle for the simulator: it knows configured target
    ground-truth positions, but returns only target IDs when the drone enters
    the detection radius. The policy should receive the drone's estimated
    current position as the finding location, never the hidden target coords.
    """

    def __init__(self, config: Mapping[str, Any], detection_radius_m: float | None = None):
        target_config = config["world"]["targets"]
        self.detection_radius_m = float(
            target_config["detection_radius_m"]
            if detection_radius_m is None else detection_radius_m
        )
        if self.detection_radius_m <= 0:
            raise ValueError("detection_radius_m must be positive")
        self.targets = {
            str(target["id"]): (float(target["x"]), float(target["y"]))
            for target in target_config.get("positions", [])
        }

    def detect(self, drone_x: float, drone_y: float) -> list[str]:
        """Return IDs of targets within the configured horizontal radius."""
        found = []
        radius_sq = self.detection_radius_m ** 2
        for target_id, (target_x, target_y) in self.targets.items():
            dx = float(drone_x) - target_x
            dy = float(drone_y) - target_y
            if dx * dx + dy * dy <= radius_sq:
                found.append(target_id)
        return found


class DecentralizedSearchPolicy:
    """Independent search decision-maker for one drone.

    Goal selection uses a multi-objective utility score. A* itself retains its
    admissible octile-distance heuristic and is used only after a goal is chosen.
    Peer positions are optional, locally known estimates in world-frame metres;
    the policy never reads another drone's live state directly.
    """

    def __init__(
        self,
        drone_id: str,
        config: Mapping[str, Any],
        *,
        clustering_sigma_m: float | None = None,
        target_weight: float | None = None,
        distance_weight: float | None = None,
        poi_weight: float | None = None,
        separation_weight: float | None = None,
        local_exploration_weight: float | None = None,
        poi_influence_radius_m: float | None = None,
        desired_separation_fraction: float | None = None,
        tie_break_weight: float = 1e-4,
        directional_diversity_weight: float = 0.02,
    ):
        self.drone_id = str(drone_id)
        self.map: DroneMap = DroneMap.from_config(config)
        policy_cfg = config.get("search_policy", {})
        weights = policy_cfg.get("weights", {})
        self.clustering_sigma_m = float(
            clustering_sigma_m if clustering_sigma_m is not None
            else policy_cfg.get("clustering_sigma_m", 20.0)
        )
        self.target_weight = float(
            target_weight if target_weight is not None
            else weights.get("target_clustering", 1.5)
        )
        self.distance_weight = float(
            distance_weight if distance_weight is not None
            else weights.get("travel_cost", 0.5)
        )
        self.poi_weight = float(
            poi_weight if poi_weight is not None
            else weights.get("poi_proximity", 1.2)
        )
        self.separation_weight = float(
            separation_weight if separation_weight is not None
            else weights.get("swarm_separation_connectivity", 1.0)
        )
        self.local_exploration_weight = float(
            local_exploration_weight if local_exploration_weight is not None
            else weights.get("local_unseen_neighbors", 1.0)
        )
        self.poi_influence_radius_m = float(
            poi_influence_radius_m if poi_influence_radius_m is not None
            else policy_cfg.get("poi_influence_radius_m", 35.0)
        )
        self.desired_separation_fraction = float(
            desired_separation_fraction if desired_separation_fraction is not None
            else policy_cfg.get("desired_separation_fraction_of_range", 0.5)
        )
        if self.poi_influence_radius_m <= 0:
            raise ValueError("poi_influence_radius_m must be positive")
        if not 0.0 < self.desired_separation_fraction <= 1.0:
            raise ValueError("desired_separation_fraction must be in (0, 1]")

        self.communication_range_m = float(
            config.get("communication", {}).get("range_m", 80.0)
        )
        if self.communication_range_m <= 0:
            raise ValueError("communication.range_m must be positive")

        world = config.get("world", {})
        self.points_of_interest: list[dict[str, Any]] = []
        for poi in world.get("points_of_interest", []):
            x, y = float(poi["x"]), float(poi["y"])
            cell = self.map.coordinate_to_cell(x, y)
            self.points_of_interest.append({
                "id": str(poi["id"]),
                "x": x,
                "y": y,
                "cell": cell,
                "incentive": max(0.0, float(poi.get("incentive", 1.0))),
            })
        self.max_poi_incentive = max(
            (poi["incentive"] for poi in self.points_of_interest), default=1.0
        ) or 1.0

        self.tie_break_weight = float(tie_break_weight)
        self.directional_diversity_weight = float(directional_diversity_weight)
        self.last_goal: tuple[int, int] | None = None
        self.decisions = 0

    @classmethod
    def from_file(cls, drone_id: str, config_path: str | Path, **kwargs):
        with Path(config_path).open("r", encoding="utf-8") as handle:
            config = json.load(handle)
        return cls(drone_id, config, **kwargs)

    def observe_position(self, x: float, y: float) -> tuple[int, int]:
        """Mark the drone's current grid cell as searched by this drone."""
        cell = self.map.coordinate_to_cell(x, y)
        self.map.mark_visited(cell, self.drone_id)
        return cell

    def report_target_found(self, finding_id: str, estimated_x: float, estimated_y: float) -> bool:
        """Update local target-clustering evidence after a detection."""
        return self.map.record_target_finding(
            finding_id, estimated_x, estimated_y, self.drone_id
        )

    def receive_map_update(self, payload: Mapping[str, Any]) -> int:
        return self.map.merge_update(payload)

    def create_map_update(self) -> dict[str, Any]:
        return self.map.export_update(self.drone_id)

    def _tie_break(self, cell: tuple[int, int]) -> float:
        raw = f"{self.drone_id}:{self.decisions}:{cell[0]}:{cell[1]}".encode()
        value = int(hashlib.sha256(raw).hexdigest()[:8], 16) / 0xFFFFFFFF
        return value * self.tie_break_weight

    def _directional_diversity_bonus(
        self, candidate: tuple[int, int], current_cell: tuple[int, int]
    ) -> float:
        """Give co-located drones a tiny deterministic preference for different first steps."""
        directions = (
            (1, 0), (1, 1), (0, 1), (-1, 1),
            (-1, 0), (-1, -1), (0, -1), (1, -1),
        )
        suffix = self.drone_id.rsplit("_", 1)[-1]
        if suffix.isdigit():
            preferred = int(suffix) % len(directions)
        else:
            preferred = int(hashlib.sha256(self.drone_id.encode()).hexdigest()[:8], 16) % len(directions)
        delta = (candidate[0] - current_cell[0], candidate[1] - current_cell[1])
        if delta == directions[preferred]:
            return self.directional_diversity_weight
        return 0.0

    @staticmethod
    def _normalize_peer_positions(
        peer_positions: Mapping[str, Sequence[float]] | None,
        own_id: str,
    ) -> list[tuple[float, float]]:
        """Accept {drone_id: (x,y[,z])}; ignore self and malformed entries."""
        peers = []
        for peer_id, position in (peer_positions or {}).items():
            if str(peer_id) == own_id or len(position) < 2:
                continue
            peers.append((float(position[0]), float(position[1])))
        return peers

    def _poi_proximity_score(self, candidate: tuple[int, int]) -> float:
        """Return [0,1] attraction to the nearest still-unvisited POI."""
        if not self.points_of_interest:
            return 0.0
        x, y = self.map.cell_to_coordinate(candidate)
        best = 0.0
        for poi in self.points_of_interest:
            # Once the POI's grid cell has been searched, stop attracting drones
            # to it. This avoids repeatedly selecting an already-visited marker.
            if self.map.is_known_visited(poi["cell"]):
                continue
            distance = math.hypot(x - poi["x"], y - poi["y"])
            proximity = math.exp(-distance / self.poi_influence_radius_m)
            weighted = (poi["incentive"] / self.max_poi_incentive) * proximity
            best = max(best, weighted)
        return best

    def _separation_connectivity_score(
        self,
        candidate: tuple[int, int],
        peer_positions: Mapping[str, Sequence[float]] | None,
    ) -> float:
        """Reward moderate separation while retaining links to known peers.

        The separation component rises until the desired fraction of radio
        range. The connectivity component is the fraction of known peers that
        remain within range. Out-of-range peers reduce the score but do not
        make a candidate illegal. With no peer positions, return a neutral 0.5.
        """
        peers = self._normalize_peer_positions(peer_positions, self.drone_id)
        if not peers:
            return 0.5
        x, y = self.map.cell_to_coordinate(candidate)
        distances = [math.hypot(x - px, y - py) for px, py in peers]
        average_distance = sum(distances) / len(distances)
        desired_distance = max(
            self.cell_size_m,
            self.desired_separation_fraction * self.communication_range_m,
        )
        separation_reward = min(average_distance / desired_distance, 1.0)
        connected_fraction = sum(
            distance <= self.communication_range_m for distance in distances
        ) / len(distances)
        return separation_reward * connected_fraction

    @property
    def cell_size_m(self) -> float:
        return self.map.cell_size_m

    def _local_unseen_neighbor_score(
        self, candidate: tuple[int, int], current_cell: tuple[int, int]
    ) -> float:
        """Reward an unsearched cell immediately adjacent to the drone."""
        dr = abs(candidate[0] - current_cell[0])
        dc = abs(candidate[1] - current_cell[1])
        return float(max(dr, dc) == 1 and not self.map.is_known_visited(candidate))

    def score_goal(
        self,
        candidate: tuple[int, int],
        current_cell: tuple[int, int],
        path_cost: float,
        peer_positions: Mapping[str, Sequence[float]] | None = None,
    ) -> dict[str, float]:
        """Expose normalized objective components for diagnostics and tests."""
        target_likelihood = self.map.target_likelihood(
            candidate, self.clustering_sigma_m
        )
        target_score = 1.0 - math.exp(-target_likelihood)
        poi_score = self._poi_proximity_score(candidate)
        separation_score = self._separation_connectivity_score(
            candidate, peer_positions
        )
        local_score = self._local_unseen_neighbor_score(candidate, current_cell)
        max_route_cost = math.hypot(self.map.rows, self.map.cols)
        travel_score = min(
            (float(path_cost) * self.map.cell_size_m)
            / (max_route_cost * self.map.cell_size_m),
            1.0,
        )
        utility = (
            self.target_weight * target_score
            + self.poi_weight * poi_score
            + self.separation_weight * separation_score
            + self.local_exploration_weight * local_score
            - self.distance_weight * travel_score
        )
        return {
            "target_clustering": target_score,
            "poi_proximity": poi_score,
            "swarm_separation_connectivity": separation_score,
            "local_unseen_neighbors": local_score,
            "travel_cost": travel_score,
            "utility": utility,
        }

    def choose_next_goal(
        self,
        current_cell: tuple[int, int],
        peer_positions: Mapping[str, Sequence[float]] | None = None,
    ) -> tuple[int, int] | None:
        """Select an unsearched reachable goal using the composite utility.

        Candidate scoring combines target-clustering evidence, POI proximity,
        average separation/connectivity to locally known peers, unexplored
        immediate neighbors, and normalized route cost. The A* heuristic is
        deliberately not modified: it remains octile distance to the chosen goal.
        """
        current_cell = (int(current_cell[0]), int(current_cell[1]))
        if not self.map.is_traversable(current_cell):
            raise ValueError(f"Current cell {current_cell} is not traversable")

        self.map.mark_visited(current_cell, self.drone_id)
        best_goal = None
        best_score = -math.inf
        reachable = self.map.reachable_costs(current_cell)
        for candidate, path_cost in reachable.items():
            if candidate == current_cell or self.map.is_known_visited(candidate):
                continue
            components = self.score_goal(
                candidate, current_cell, path_cost, peer_positions
            )
            score = (
                components["utility"]
                + self._directional_diversity_bonus(candidate, current_cell)
                + self._tie_break(candidate)
            )
            if score > best_score:
                best_score, best_goal = score, candidate

        self.decisions += 1
        self.last_goal = best_goal
        return best_goal

    def plan_next_path(
        self,
        current_cell: tuple[int, int],
        peer_positions: Mapping[str, Sequence[float]] | None = None,
    ):
        """Select a goal with the composite policy, then route to it with A*."""
        goal = self.choose_next_goal(current_cell, peer_positions=peer_positions)
        if goal is None:
            return None
        return self.map.a_star(current_cell, goal)

    def mark_path_searched(self, path: Iterable[tuple[int, int]]) -> None:
        """Call as cells are actually traversed, not merely when planned."""
        for cell in path:
            self.map.mark_visited(cell, self.drone_id)
