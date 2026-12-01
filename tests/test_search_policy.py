import json
import unittest
from pathlib import Path

from scripts.search_policy import DecentralizedSearchPolicy, SearchMap, TargetProximityDetector
from scripts.map import DroneMap
from scripts.communication_bus import CommunicationBus

ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = ROOT / "config" / "simulation.json"


def load_config():
    return json.loads(CONFIG_PATH.read_text(encoding="utf-8"))


class SearchMapTests(unittest.TestCase):
    def test_policy_uses_shared_drone_map_implementation(self):
        policy = DecentralizedSearchPolicy("drone-a", load_config())
        self.assertIsInstance(policy.map, DroneMap)
        self.assertIs(type(policy.map), DroneMap)

    def test_legacy_drone_map_api_remains_available(self):
        drone_map = DroneMap(30, 30)
        drone_map.set_map(CONFIG_PATH)
        x, y = drone_map.convert_cell_to_coordinates(10, 12)
        self.assertEqual(drone_map.convert_coordinates_to_cell(x, y), (10, 12))
        drone_map.mark_visited(10, 12)
        self.assertTrue(drone_map.is_visited(10, 12))
        self.assertIsNotNone(drone_map.a_star((2, 2), (4, 4)))

    def setUp(self):
        self.config = load_config()

    def test_coordinate_cell_round_trip(self):
        search_map = SearchMap(self.config)
        cell = (18, 10)
        x, y = search_map.cell_to_coordinate(cell)
        self.assertEqual(search_map.coordinate_to_cell(x, y), cell)

    def test_obstacle_cells_are_not_traversable(self):
        search_map = SearchMap(self.config)
        blocked = next(iter(search_map.blocked))
        self.assertFalse(search_map.is_traversable(blocked))

    def test_astar_avoids_blocked_cells(self):
        search_map = SearchMap(self.config)
        start, goal = (0, 0), (4, 4)
        path = search_map.a_star(start, goal)
        self.assertIsNotNone(path)
        self.assertEqual(path[0], start)
        self.assertEqual(path[-1], goal)
        self.assertTrue(all(search_map.is_traversable(cell) for cell in path))

    def test_target_proximity_detector_uses_configured_radius(self):
        detector = TargetProximityDetector(self.config)
        target = self.config["world"]["targets"]["positions"][0]
        self.assertIn(target["id"], detector.detect(target["x"] + 9.0, target["y"]))
        self.assertNotIn(target["id"], detector.detect(target["x"] + 10.1, target["y"]))

    def test_target_finding_increases_nearby_likelihood(self):
        search_map = SearchMap(self.config)
        search_map.record_target_finding("target-a", -42, 34, "drone-1")
        near = search_map.coordinate_to_cell(-42, 34)
        far = search_map.coordinate_to_cell(120, -120)
        self.assertGreater(
            search_map.target_likelihood(near),
            search_map.target_likelihood(far),
        )

    def test_peer_snapshot_merges_visits_and_findings_idempotently(self):
        a = DecentralizedSearchPolicy("drone-a", self.config)
        b = DecentralizedSearchPolicy("drone-b", self.config)
        a.map.mark_visited((10, 10), "drone-a")
        a.report_target_found("target-a", -42, 34)
        snapshot = a.create_map_update()

        first = b.receive_map_update(snapshot)
        second = b.receive_map_update(snapshot)
        self.assertGreaterEqual(first, 2)
        self.assertEqual(second, 0)
        self.assertTrue(b.map.is_known_visited((10, 10)))
        self.assertIn("target-a", b.map.findings)
        self.assertEqual(b.map.findings["target-a"]["source"], "drone-a")

    def test_local_map_does_not_implicitly_share_state(self):
        a = DecentralizedSearchPolicy("drone-a", self.config)
        b = DecentralizedSearchPolicy("drone-b", self.config)
        a.map.mark_visited((10, 10), "drone-a")
        self.assertFalse(b.map.is_known_visited((10, 10)))

    def test_policy_selects_reachable_unsearched_goal(self):
        policy = DecentralizedSearchPolicy("drone-a", self.config)
        start = (2, 2)
        goal = policy.choose_next_goal(start)
        self.assertIsNotNone(goal)
        self.assertNotEqual(goal, start)
        self.assertTrue(policy.map.is_traversable(goal))
        self.assertFalse(policy.map.is_known_visited(goal))
        path = policy.map.a_star(start, goal)
        self.assertIsNotNone(path)
        self.assertEqual(path[0], start)
        self.assertEqual(path[-1], goal)



    def test_poi_proximity_score_uses_instantiated_pois(self):
        policy = DecentralizedSearchPolicy("drone-a", self.config)
        poi = self.config["world"]["points_of_interest"][0]
        near = policy.map.coordinate_to_cell(poi["x"], poi["y"])
        far = policy.map.coordinate_to_cell(120.0, 120.0)
        self.assertGreater(
            policy.score_goal(near, (0, 0), 1.0)["poi_proximity"],
            policy.score_goal(far, (0, 0), 1.0)["poi_proximity"],
        )

    def test_separation_score_rewards_moderate_distance_but_penalizes_out_of_range(self):
        policy = DecentralizedSearchPolicy("drone-a", self.config)
        # A candidate about half the configured 80 m range from the peer is
        # preferred over one colocated with the peer.
        near_peer = policy.map.coordinate_to_cell(0.0, 0.0)
        separated = policy.map.coordinate_to_cell(40.0, 0.0)
        out_of_range = policy.map.coordinate_to_cell(100.0, 0.0)
        peers = {"drone-b": (0.0, 0.0)}
        near_score = policy.score_goal(near_peer, (0, 0), 1.0, peers)[
            "swarm_separation_connectivity"
        ]
        separated_score = policy.score_goal(separated, (0, 0), 1.0, peers)[
            "swarm_separation_connectivity"
        ]
        far_score = policy.score_goal(out_of_range, (0, 0), 1.0, peers)[
            "swarm_separation_connectivity"
        ]
        self.assertGreater(separated_score, near_score)
        self.assertEqual(far_score, 0.0)

    def test_local_unseen_neighbor_bonus_only_applies_to_adjacent_cells(self):
        policy = DecentralizedSearchPolicy("drone-a", self.config)
        current = (10, 10)
        adjacent = (10, 11)
        distant = (10, 13)
        self.assertEqual(
            policy.score_goal(adjacent, current, 1.0)["local_unseen_neighbors"],
            1.0,
        )
        self.assertEqual(
            policy.score_goal(distant, current, 3.0)["local_unseen_neighbors"],
            0.0,
        )

    def test_goal_selection_accepts_locally_known_peer_positions(self):
        policy = DecentralizedSearchPolicy("drone-a", self.config)
        start = (3, 3)
        goal = policy.choose_next_goal(start, peer_positions={"drone-b": (-110.0, -110.0)})
        self.assertIsNotNone(goal)
        path = policy.plan_next_path(start, peer_positions={"drone-b": (-110.0, -110.0)})
        self.assertIsNotNone(path)
        self.assertEqual(path[0], start)
        self.assertEqual(path[-1], policy.last_goal)

    def test_snapshot_moves_through_communication_bus(self):
        import tempfile
        config = self.config
        config["communication"]["range_m"] = 80.0
        config["communication"]["packet_loss_probability"] = 0.0
        config["communication"]["delay_ms"] = 100.0
        with tempfile.TemporaryDirectory() as tmp:
            config_path = Path(tmp) / "simulation.json"
            config_path.write_text(json.dumps(config), encoding="utf-8")
            bus = CommunicationBus(config_path=config_path)
            a = DecentralizedSearchPolicy("drone-a", config)
            b = DecentralizedSearchPolicy("drone-b", config)
            a.map.mark_visited((10, 10), "drone-a")
            bus.set_position("drone-a", (-118.0, -118.0, 15.0))
            bus.set_position("drone-b", (-113.0, -113.0, 15.0))
            queued = bus.send(
                "drone-a", a.create_map_update(), sim_time_ms=0,
                message_type="search_map_snapshot",
            )
            self.assertEqual(queued, ["drone-b"])
            self.assertEqual(bus.advance(99), [])
            delivered = bus.advance(100)
            self.assertEqual(len(delivered), 1)
            b.receive_map_update(delivered[0]["payload"])
            self.assertTrue(b.map.is_known_visited((10, 10)))

    def test_same_starting_cell_gets_diverse_initial_goals(self):
        start = (3, 3)
        goals = {
            DecentralizedSearchPolicy(f"drone_{i}", self.config).choose_next_goal(start)
            for i in range(4)
        }
        self.assertEqual(len(goals), 4)

    def test_peer_visited_cells_are_excluded_from_goal_selection(self):
        policy = DecentralizedSearchPolicy("drone-b", self.config)
        start = (2, 2)
        policy.map.mark_visited((2, 3), "drone-a")
        goal = policy.choose_next_goal(start)
        self.assertNotEqual(goal, (2, 3))


if __name__ == "__main__":
    unittest.main()
